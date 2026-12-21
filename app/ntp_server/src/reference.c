/* SPDX-License-Identifier: Apache-2.0 */
/* Policy: which reference the NTP server announces. */
#include <zephyr/kernel.h>
#include <string.h>
#include <stdlib.h>

#include "reference.h"
#include "servo.h"
#include "tempco.h"
#include "upstream.h"
#include "leap.h"
#include "timebase.h"

#define SYNC_ERR_MAX_NS   1000   /* phase error limit for "synchronised" */

/* Reference selection: GPS/PPS, else GPS holdover on the temperature model while the
 * estimated error is below HOLDOVER_ERR_MAX_NS, else NTP fallback, else unsynchronised.
 */
void ntp_select_ref(struct ref_info *r)
{
	struct servo_state sv;
	struct fallback_state fbs;
	int64_t now = k_uptime_get();

	servo_get(&sv);
	upstream_get_state(&fbs);

	int64_t age_ms = now - sv.last_pps_ms;
	bool gps_ok = sv.stepped && sv.locked_n >= 10U && sv.last_pps_ms != 0 &&
		      !(age_ms < 3000 && llabs(sv.last_err_ns) > SYNC_ERR_MAX_NS);

	memset(r, 0, sizeof(*r));
	r->li = leap_pending();
	if (sv.pending > 0U && age_ms < PPS_LOST_MS) {
		/* the PPS labels disagree with the clock (step pending, e.g. unannounced leap
		 * second): the clock may be a second off, so do not claim to be synchronised
		 */
	} else if (gps_ok && age_ms < PPS_LOST_MS) {
		r->sync = true;
		r->stratum = 1U;
		memcpy(&r->refid, "GPS", 4);
		r->disp_us = 1U + (uint32_t)(age_ms / 1000);
		r->ref_ntp = timebase_ntp_from_sec_ns(sv.ref_sec, 0U);
		return;
	} else if (gps_ok && !fbs.active && holdover_ok()) {
		r->sync = true;
		r->stratum = 1U;
		memcpy(&r->refid, "GPS", 4);
		r->disp_us = 1U + (uint32_t)(holdover_err_ns(age_ms) / 1000);
		r->ref_ntp = timebase_ntp_from_sec_ns(sv.ref_sec, 0U);
		return;
	} else if (fbs.active && fbs.nservers >= 2U && now - fbs.updated_ms < 300000) {
		r->sync = true;
		r->stratum = fbs.stratum;
		r->refid = fbs.refid;
		r->disp_us = fbs.disp_us;
		r->delay_us = fbs.delay_us;
		r->ref_ntp = timebase_ntp_from_ns(timebase_now_ns() -
						  (now - fbs.updated_ms) * NSEC_PER_MSEC);
		return;
	}
	r->li = 3U;
	r->stratum = 16U;
	memcpy(&r->refid, "INIT", 4);
}
