/* SPDX-License-Identifier: Apache-2.0 */
/* Watchdog (IWDG) feeder, thread heartbeats, reset cause and the fatal error handler. */
#include <zephyr/kernel.h>
#include <zephyr/sys/reboot.h>
#include <zephyr/drivers/watchdog.h>
#include <zephyr/drivers/hwinfo.h>
#include <zephyr/fatal.h>

#include <zephyr/linker/linker-defs.h>

#include "health.h"

#define WDT_TIMEOUT_MS   16000
#define HB_SERVO_MAX_MS  10000   /* servo loops at least every ~4 s */
#define HB_NTP_MAX_MS    10000   /* ntp polls every 1 s */
#define HB_UP_MAX_MS     120000
  /* upstream: per query <= ~1 s, sleeps in 1 s steps; DNS may stall */

static const struct device *const wdt = DEVICE_DT_GET(DT_NODELABEL(iwdg));

static const struct {
	const char *name;
	int32_t max_ms;
} hb_cfg[HB_COUNT] = {
	[HB_SERVO] = {"servo", HB_SERVO_MAX_MS},
	[HB_NTP] = {"ntp", HB_NTP_MAX_MS},
	[HB_UPSTREAM] = {"upstream", HB_UP_MAX_MS},
	[HB_WEB] = {"web", 20000},
	[HB_GNSS] = {"gnss", 60000},
	[HB_GNSS_RX] = {"gnss-rx", 10000},  /* wakes at least every 0.5 s */
	[HB_TEMPCO] = {"tempco", 30000},    /* loops every second */
};
static volatile uint32_t hb_ctr[HB_COUNT];
static struct {
	uint32_t last;
	int64_t seen_ms;
	bool dumped;
} hbs[HB_COUNT];
static int chan = -1;
static uint32_t boot_reset_cause;

static k_tid_t hb_tid[HB_COUNT];

void health_beat(enum hb_id id)
{
	hb_ctr[id]++;
	hb_tid[id] = k_current_get();
}

/* Where each switched-out thread is, printed once per stall:
 * - pc/lr from the exception frame at its saved PSP (r0-r3, r12, lr, pc, xpsr; FP registers
 *   are kept in the thread struct, not on the stack). For a blocked thread these point into
 *   the context switch, so also:
 * - the mutex it waits for and that mutex's owner (priority-inheritance bookkeeping), and
 * - up to 10 code addresses found on its stack: a heuristic backtrace (some are stale).
 * Resolve with: addr2line -fipe build/ntp_server/zephyr/zephyr.elf <addr>...
 */
static void dump_cb(const struct k_thread *t, void *user)
{
	const char *name = k_thread_name_get((k_tid_t)t);
	char st[32];

	ARG_UNUSED(user);
	if (t == k_current_get()) {
		return;
	}
	const uint32_t *f = (const uint32_t *)t->callee_saved.psp;
	const uint32_t *top = (const uint32_t *)(t->stack_info.start + t->stack_info.size);
	uint32_t pc = 0U, lr = 0U;
	bool ok = f != NULL && (uintptr_t)f >= t->stack_info.start && f + 8 <= top;

	if (ok) {
		lr = f[5];
		pc = f[6];
	}
	printk("  %-14s %-9s pc %08x lr %08x", name ? name : "?",
	       k_thread_state_str((k_tid_t)t, st, sizeof(st)), pc, lr);
#if Z_MUTEX_PI_ENABLED
	const struct k_mutex *m = t->mutex_pended_on;

	if (m != NULL) {
		const char *on = m->owner ? k_thread_name_get(m->owner) : NULL;

		printk(" mutex %p owner %s", (void *)m, on ? on : (m->owner ? "?" : "none"));
	}
#endif
	if (t->base.pended_on != NULL) {
		printk(" waitq %p", (void *)t->base.pended_on);
	}
	if (ok) {
		int k = 0;

		printk(" bt");
		for (const uint32_t *q = f + 8; q < top && k < 10; q++) {
			uint32_t v = *q;

			if ((v & 1U) != 0U && v > (uint32_t)(uintptr_t)__text_region_start &&
			    v < (uint32_t)(uintptr_t)__text_region_end) {
				printk(" %08x", v & ~1U);
				k++;
			}
		}
	}
	printk("\n");
}

static void dump_threads(enum hb_id id)
{
	printk("watchdog: %s stalled; threads (web/ntp tids %p/%p):\n", hb_cfg[id].name,
	       (void *)hb_tid[HB_WEB], (void *)hb_tid[HB_NTP]);
	k_thread_foreach_unlocked(dump_cb, NULL);
}

void health_dump_threads(void)
{
	printk("threads (on request):\n");
	k_thread_foreach_unlocked(dump_cb, NULL);
}

uint32_t health_reset_cause(void)
{
	return boot_reset_cause;
}

static void print_reset_cause(void)
{
	uint32_t cause = 0U;

	if (hwinfo_get_reset_cause(&cause) == 0) {
		boot_reset_cause = cause;
		printk("reset cause 0x%x%s%s%s%s\n", cause,
		       (cause & RESET_WATCHDOG) ? " WATCHDOG" : "",
		       (cause & RESET_PIN) ? " PIN" : "",
		       (cause & RESET_POR) ? " POWER-ON" : "",
		       (cause & RESET_SOFTWARE) ? " SOFTWARE" : "");
		hwinfo_clear_reset_cause();
	}
}

void health_init(void)
{
	struct wdt_timeout_cfg cfg = {
		.window = {.min = 0U, .max = WDT_TIMEOUT_MS},
		.flags = WDT_FLAG_RESET_SOC,
	};

	print_reset_cause();
	if (device_is_ready(wdt)) {
		chan = wdt_install_timeout(wdt, &cfg);
		if (chan >= 0 && wdt_setup(wdt, WDT_OPT_PAUSE_HALTED_BY_DBG) == 0) {
			printk("watchdog: %d ms, feeding only while all threads are alive\n",
			       WDT_TIMEOUT_MS);
		} else {
			printk("watchdog: setup failed (%d)\n", chan);
			chan = -1;
		}
	}
	for (size_t i = 0; i < ARRAY_SIZE(hbs); i++) {
		hbs[i].seen_ms = k_uptime_get();
	}
}

bool health_tick(void)
{
	bool healthy = true;
	int64_t now;

	now = k_uptime_get();
	for (size_t i = 0; i < ARRAY_SIZE(hbs); i++) {
		uint32_t v = hb_ctr[i];

		if (v != hbs[i].last) {
			hbs[i].last = v;
			hbs[i].seen_ms = now;
			hbs[i].dumped = false;
		} else if (now - hbs[i].seen_ms > hb_cfg[i].max_ms) {
			if (healthy) {
				printk("watchdog: thread %s stalled %lld ms, not feeding\n",
				       hb_cfg[i].name, (long long)(now - hbs[i].seen_ms));
				if (!hbs[i].dumped) {
					hbs[i].dumped = true;
					dump_threads((enum hb_id)i);
				}
			}
			healthy = false;
		}
	}
	if (healthy && chan >= 0) {
		wdt_feed(wdt, chan);
	}
	return healthy;
}

/* Reboot right away on a fatal error instead of halting until the watchdog fires. */
void k_sys_fatal_error_handler(unsigned int reason, const struct arch_esf *esf)
{
	const char *name = k_thread_name_get(k_current_get());

	if (esf != NULL) {
		printk("fatal error %u in %s: pc %08x lr %08x; rebooting\n", reason,
		       name ? name : "?", esf->basic.pc, esf->basic.lr);
	} else {
		printk("fatal error %u in %s; rebooting\n", reason, name ? name : "?");
	}
	sys_reboot(SYS_REBOOT_COLD);
}
