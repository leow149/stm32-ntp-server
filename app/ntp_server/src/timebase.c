/* PTP hardware clock access and the shared time/NTP-format helpers. */
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/ptp_clock.h>

#include "timebase.h"

static const struct device *const ptp = DEVICE_DT_GET(DT_NODELABEL(ptp_clock));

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

int timebase_set_rate(double ppb)
{
	return ptp_clock_rate_adjust(ptp, 1.0 + ppb * 1e-9);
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
