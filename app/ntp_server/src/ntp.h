/* SPDX-License-Identifier: Apache-2.0 */
/* NTP server: counters, client table and the transmit timestamp correction. */
#ifndef NTP_H_
#define NTP_H_

#include <stdint.h>
#include "timebase.h"

struct ntp_counters {
	uint32_t rx, tx, bad, unsync, rx_hw, rx_sw, tx_hw;
	uint32_t xleave;        /* interleaved responses */
	uint32_t xleave_nots;   /* interleaved request, no HW TX timestamp: answered basic */
	uint32_t late_ts;       /* replies stamped in the Ethernet driver right before DMA */
	uint32_t tx_res_big;    /* TX residuals over 1 ms (not in the RMS) */
	uint32_t ratelimited;   /* requests dropped by the per-client rate limit */
	uint32_t no_dst;        /* IPv6 requests without a destination address (pktinfo) */
	int32_t tx_corr_ns;
	float tx_res_rms_ns;    /* last 60 s window */
	int32_t tx_res_max_ns;
};

struct ntp_client_info {
	char addr[ADDR_STR_LEN];
	uint32_t req, xl;
	uint32_t age_s;
};

int32_t ntp_tx_corr_ns(void);
void ntp_get_counters(struct ntp_counters *c);
int ntp_get_clients(struct ntp_client_info *c, int max);
void ntp_start(void);

#endif /* NTP_H_ */
