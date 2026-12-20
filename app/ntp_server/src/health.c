/* Watchdog (IWDG) feeder, thread heartbeats, reset cause and the fatal error handler. */
#include <zephyr/kernel.h>
#include <zephyr/sys/reboot.h>
#include <zephyr/drivers/watchdog.h>
#include <zephyr/drivers/hwinfo.h>
#include <zephyr/fatal.h>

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
	[HB_WEB] = {"web", 60000},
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

/* Where each switched-out thread is: on Cortex-M its PC and LR are in the exception frame
 * at its saved PSP (r0-r3, r12, lr, pc, xpsr). Printed once per stall, so the log shows what
 * a stalled thread waits for (resolve with addr2line on zephyr.elf).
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
	uint32_t pc = 0U, lr = 0U;

	if (f != NULL && (uintptr_t)f >= t->stack_info.start &&
	    (uintptr_t)(f + 8) <= t->stack_info.start + t->stack_info.size) {
		lr = f[5];
		pc = f[6];
	}
	printk("  thread %-16s %-10s pc %08x lr %08x\n", name ? name : "?",
	       k_thread_state_str((k_tid_t)t, st, sizeof(st)), pc, lr);
}

static void dump_threads(enum hb_id id)
{
	printk("watchdog: %s stalled; threads (web/ntp tids %p/%p):\n", hb_cfg[id].name,
	       (void *)hb_tid[HB_WEB], (void *)hb_tid[HB_NTP]);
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
	ARG_UNUSED(esf);
	printk("fatal error %u: rebooting\n", reason);
	sys_reboot(SYS_REBOOT_COLD);
}
