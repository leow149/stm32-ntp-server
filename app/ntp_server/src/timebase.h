/* SPDX-License-Identifier: Apache-2.0 */
/* PTP hardware clock access and the shared time/NTP-format helpers. */
#ifndef TIMEBASE_H_
#define TIMEBASE_H_

#include <stdint.h>
#include <stdbool.h>
#include <zephyr/net/ptp_time.h>

#define NTP_UNIX_OFFSET 2208988800ULL
#define ADDR_STR_LEN    48   /* text form of an IPv4/IPv6 address */

bool timebase_ready(void);
void timebase_get(struct net_ptp_time *t);
void timebase_set(const struct net_ptp_time *t);
void timebase_adjust(int ns);
int timebase_set_rate(double ppb);
double timebase_rate_ppb(void);                  /* rate last set, whoever steers */
void timebase_step(int64_t delta_ns);             /* atomic step; counts in timebase_steps() */
uint32_t timebase_steps(void);                    /* changes whenever the clock is stepped */
int64_t timebase_now_ns(void);                    /* PTP clock, ns since the Unix epoch */
uint64_t timebase_now_ntp(int32_t add_ns);        /* PTP clock + add_ns as NTP timestamp */
uint64_t timebase_ntp_from_sec_ns(uint64_t sec, uint32_t ns);
uint64_t timebase_ntp_from_ns(int64_t ns);        /* same, for a non-negative ns count */
int64_t timebase_ntp_to_ns(uint64_t ntp);

#endif /* TIMEBASE_H_ */
