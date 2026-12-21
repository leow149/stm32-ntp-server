/* SPDX-License-Identifier: Apache-2.0 */
/* NTP upstream client: fallback reference when PPS is lost, monitor otherwise. */
#ifndef UPSTREAM_H_
#define UPSTREAM_H_

#include <stdint.h>
#include <stdbool.h>
#include "timebase.h"

struct fallback_state {
	bool active;            /* currently steering the PTP clock */
	uint8_t nservers;       /* servers in the last combined estimate */
	uint8_t stratum;        /* stratum to announce while active */
	uint32_t refid;         /* IPv4 of the selected upstream, network order */
	int64_t offset_ns;      /* combined upstream offset (upstream - ours) */
	int64_t updated_ms;     /* k_uptime_get() of the last combined estimate */
	uint32_t disp_us;       /* root dispersion to announce while active */
	uint32_t delay_us;      /* root delay to announce while active */
	uint8_t leap;           /* 0 none, 1 insert, 2 delete (upstream majority) */
	int64_t bias_ns;        /* learnt upstream offset while GPS is good (path asymmetry) */
	bool have_bias;
};

/* consistent copy, published after every poll */
void upstream_get_state(struct fallback_state *out);

struct up_info {
	const char *name;
	char addr[ADDR_STR_LEN];
	bool have_addr;
	uint8_t n, stratum, li;
	int64_t off_ns, dly_ns;  /* best (minimum-delay) sample */
	int32_t age_s;           /* since last good reply, -1 never */
};

int upstream_get(struct up_info *o, int max);
int64_t upstream_last_reply_ms(void); /* k_uptime_get() of the last good reply, 0 never */
void upstream_start(void);

#endif /* UPSTREAM_H_ */
