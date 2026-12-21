/* SPDX-License-Identifier: Apache-2.0 */
/* Policy: which reference the NTP server announces. */
#ifndef REFERENCE_H_
#define REFERENCE_H_

#include <stdint.h>
#include <stdbool.h>

struct ref_info {
	bool sync;
	uint8_t stratum;
	uint8_t li;
	uint32_t refid;    /* network order */
	uint32_t disp_us;
	uint32_t delay_us; /* root delay */
	uint64_t ref_ntp;  /* reference timestamp (NTP format), 0 while unsynchronised */
};

void ntp_select_ref(struct ref_info *r);

#endif /* REFERENCE_H_ */
