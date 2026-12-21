/* SPDX-License-Identifier: Apache-2.0 */
/*
 * Console copy for /log: every printk character also goes into a 16 KiB RAM ring, with the
 * uptime at the start of each line. Needed once the board runs without the ST-LINK console.
 * The ring survives soft resets.
 */
#include <zephyr/kernel.h>
#include <zephyr/init.h>
#include <zephyr/sys/printk-hooks.h>
#include <zephyr/sys/atomic.h>
#include <stdio.h>

#include "netlog.h"

#define RING 16384U

/* in .noinit: survives a soft reset (watchdog, fatal error), so /log shows what happened
 * before it; lost on power loss. Not DTCM: the STM32H7 SoC init zeroes all of DTCM at every
 * boot (ECC initialisation).
 */
#define NETLOG_MAGIC 0x4E4C4F48U /* "NLOH": changed with the ring size */
static __noinit char ring[RING];
static __noinit atomic_t head;          /* total characters written */
static __noinit uint32_t magic, magic_inv;
static printk_hook_fn_t orig;
static bool bol = true;

static void put(char c)
{
	ring[(uint32_t)atomic_inc(&head) % RING] = c;
}

static int hook(int c)
{
	if (bol) {
		char ts[16];
		int n = snprintf(ts, sizeof(ts), "[%7u] ", (unsigned int)(k_uptime_get() / 1000));

		for (int i = 0; i < n; i++) {
			put(ts[i]);
		}
	}
	put((char)c);
	bol = (c == '\n');
	return orig != NULL ? orig(c) : c;
}

static int netlog_init(void)
{
	if (magic != NETLOG_MAGIC || magic_inv != ~NETLOG_MAGIC) {
		atomic_set(&head, 0);
		magic = NETLOG_MAGIC;
		magic_inv = ~NETLOG_MAGIC;
	} else {
		static const char sep[] = "\n----- reboot (log above is from before the reset) -----\n";

		for (size_t i = 0; i < sizeof(sep) - 1; i++) {
			put(sep[i]);
		}
	}
	orig = __printk_get_hook();
	__printk_hook_install(hook);
	return 0;
}
SYS_INIT(netlog_init, APPLICATION, 0);

/* position range currently held by the ring: [*first, return value) */
uint32_t netlog_span(uint32_t *first)
{
	uint32_t h = (uint32_t)atomic_get(&head);

	*first = h - MIN(h, RING);
	return h;
}

/* copy up to max characters starting at absolute position pos; returns the count */
size_t netlog_read_at(uint32_t pos, char *out, size_t max)
{
	uint32_t h = (uint32_t)atomic_get(&head);
	size_t n = 0;

	if (h - pos > RING) { /* overwritten meanwhile: skip to the oldest still held */
		pos = h - RING;
	}
	while (n < max && pos + n != h) {
		out[n] = ring[(pos + n) % RING];
		n++;
	}
	return n;
}
