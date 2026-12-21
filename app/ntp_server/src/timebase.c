/* SPDX-License-Identifier: Apache-2.0 */
/* PTP hardware clock access and the shared time/NTP-format helpers. */
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/ptp_clock.h>

#include "timebase.h"

static const struct device *const ptp = DEVICE_DT_GET(DT_NODELABEL(ptp_clock));
static double cur_rate_ppb;   /* last rate written to the PTP addend */
static atomic_t steps;                  /* clock steps, see timebase_steps() */

bool timebase_ready(void)
{
	return device_is_ready(ptp);
}

void timebase_get(struct net_ptp_time *t)
{
	ptp_clock_get(ptp, t);
}

void timebase_set(const struct net_ptp_time *t)
{
	struct net_ptp_time tmp = *t;

	ptp_clock_set(ptp, &tmp);
}

void timebase_adjust(int ns)
{
	ptp_clock_adjust(ptp, ns);
}

static struct k_spinlock rate_lock; /* a double store is two words: no torn reads */

int timebase_set_rate(double ppb)
{
	K_SPINLOCK(&rate_lock) {
		cur_rate_ppb = ppb;
	}
	return ptp_clock_rate_adjust(ptp, 1.0 + ppb * 1e-9);
}

double timebase_rate_ppb(void)
{
	double r;

	K_SPINLOCK(&rate_lock) {
		r = cur_rate_ppb;
	}
	return r;
}

void timebase_step(int64_t delta_ns)
{
	atomic_inc(&steps);
	if (delta_ns > -4 * (int64_t)NSEC_PER_SEC && delta_ns < 4 * (int64_t)NSEC_PER_SEC) {
		/* hardware add/subtract: exact, no read-modify-write window. The driver takes
		 * less than 1 s per call, so a leap second is two steps
		 */
		while (delta_ns != 0) {
			int64_t d = CLAMP(delta_ns, -(int64_t)NSEC_PER_SEC + 1, (int64_t)NSEC_PER_SEC - 1);

			ptp_clock_adjust(ptp, (int)d);
			delta_ns -= d;
		}
		return;
	}
	/* read, add, write with interrupts off: the window is a few register accesses */
	unsigned int key = irq_lock();
	struct net_ptp_time t;
	int64_t ns;

	ptp_clock_get(ptp, &t);
	ns = (int64_t)t.second * NSEC_PER_SEC + t.nanosecond + delta_ns;
	t.second = (uint64_t)(ns / NSEC_PER_SEC);
	t.nanosecond = (uint32_t)(ns % NSEC_PER_SEC);
	ptp_clock_set(ptp, &t);
	irq_unlock(key);
}

uint32_t timebase_steps(void)
{
	return (uint32_t)atomic_get(&steps);
}

int64_t timebase_now_ns(void)
{
	struct net_ptp_time t;

	ptp_clock_get(ptp, &t);
	return (int64_t)t.second * NSEC_PER_SEC + t.nanosecond;
}

/* Same as the NTP server's former ns_to_ntp(sec, ns). */
uint64_t timebase_ntp_from_sec_ns(uint64_t sec, uint32_t ns)
{
	uint64_t frac = ((uint64_t)ns << 32) / NSEC_PER_SEC;

	return ((sec + NTP_UNIX_OFFSET) << 32) | (frac & 0xFFFFFFFFULL);
}

/* Same as the upstream client's former ns_to_ntp(ns): not defined for negative ns. */
uint64_t timebase_ntp_from_ns(int64_t ns)
{
	uint64_t sec = (uint64_t)(ns / NSEC_PER_SEC) + NTP_UNIX_OFFSET;
	uint64_t frac = ((uint64_t)(ns % NSEC_PER_SEC) << 32) / NSEC_PER_SEC;

	return (sec << 32) | frac;
}

int64_t timebase_ntp_to_ns(uint64_t ntp)
{
	int64_t sec = (int64_t)(ntp >> 32) - (int64_t)NTP_UNIX_OFFSET;

	/* era pivot: this clock never runs before 2026, so a seconds field with the top bit
	 * clear is era 1 (2036-02-07 .. 2104), not 1900..1968
	 */
	if ((ntp >> 63) == 0U) {
		sec += 1LL << 32;
	}
	uint64_t ns = ((ntp & 0xFFFFFFFFULL) * NSEC_PER_SEC + (1ULL << 31)) >> 32;

	return sec * NSEC_PER_SEC + (int64_t)ns;
}

uint64_t timebase_now_ntp(int32_t add_ns)
{
	struct net_ptp_time t;
	int64_t ns;

	ptp_clock_get(ptp, &t);
	ns = (int64_t)t.second * NSEC_PER_SEC + t.nanosecond + add_ns;
	return timebase_ntp_from_sec_ns((uint64_t)(ns / NSEC_PER_SEC), (uint32_t)(ns % NSEC_PER_SEC));
}
