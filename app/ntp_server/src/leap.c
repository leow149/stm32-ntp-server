/* SPDX-License-Identifier: Apache-2.0 */
/*
 * Leap seconds. The u-blox receiver announces them (UBX-NAV-TIMELS, decoded in gnss.c); the
 * majority vote of the upstream NTP servers is the backup. The NTP leap indicator is only
 * set during the last UTC day before the event (clients arm their kernel for the end of the
 * current day), and the step is done on the PTP clock exactly at the boundary:
 * insertion: 00:00:00 becomes 23:59:59 again; deletion: 23:59:59 is skipped.
 */
#include <zephyr/kernel.h>
#include <time.h>

#include "leap.h"
#include "gnss.h"
#include "timebase.h"
#include "upstream.h"

#define DAY_S 86400LL

static int64_t done_day = -1;

static bool last_day_of_jun_dec(int64_t utc_s)
{
	time_t t = (time_t)(utc_s + DAY_S); /* tomorrow is the 1st of July/January */
	struct tm tm;

	gmtime_r(&t, &tm);
	return tm.tm_mday == 1 && (tm.tm_mon == 6 || tm.tm_mon == 0);
}

uint8_t leap_pending(void)
{
	int64_t now_s = timebase_now_ns() / NSEC_PER_SEC;
	int8_t change;
	int32_t to_event_s;

	if (now_s / DAY_S == done_day) {
		return 0U;
	}
	if (gnss_leap(&change, &to_event_s)) {
		/* the receiver knows: trust it (and its "no leap") over the upstream vote */
		if (change == 0 || to_event_s <= 0 || to_event_s > DAY_S) {
			return 0U;
		}
		return change > 0 ? 1U : 2U;
	}
	struct fallback_state fbs;

	upstream_get_state(&fbs);
	return (fbs.leap != 0U && last_day_of_jun_dec(now_s)) ? fbs.leap : 0U;
}

void leap_tick(void)
{
	uint8_t li = leap_pending();
	int64_t now, target;

	if (li == 0U) {
		return;
	}
	now = timebase_now_ns();
	target = (now / NSEC_PER_SEC / DAY_S + 1) * DAY_S * NSEC_PER_SEC; /* next midnight */
	if (li == 2U) {
		target -= NSEC_PER_SEC; /* 23:59:59 is skipped */
	}
	if (target - now > 1500000000LL) {
		return; /* called again in a second */
	}
	if (target - now > 2000000LL) {
		k_sleep(K_NSEC(target - now - 2000000LL));
	}
	while (timebase_now_ns() < target) {
		k_busy_wait(2);
	}
	timebase_step(li == 1U ? -(int64_t)NSEC_PER_SEC : (int64_t)NSEC_PER_SEC);
	done_day = (target / NSEC_PER_SEC - 1) / DAY_S;
	printk("leap: second %s executed at %lld\n", li == 1U ? "inserted" : "deleted",
	       (long long)(target / NSEC_PER_SEC));
}
