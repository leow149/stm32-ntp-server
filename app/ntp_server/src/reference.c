/* Policy: which reference the NTP server announces. */
#include <zephyr/kernel.h>
#include <string.h>
#include <stdlib.h>

#include "reference.h"
#include "servo.h"
#include "tempco.h"
#include "upstream.h"

#define SYNC_ERR_MAX_NS   1000   /* phase error limit for "synchronised" */

/* Reference selection: GPS/PPS, else GPS holdover on the temperature model while the
 * estimated error is below HOLDOVER_ERR_MAX_NS, else NTP fallback, else unsynchronised.
 */
void ntp_select_ref(struct ref_info *r)
{
	int64_t age_ms = k_uptime_get() - servo.last_pps_ms;
	bool gps_ok = servo.stepped && servo.locked_n >= 10U && servo.last_pps_ms != 0 &&
		      !(age_ms < 3000 && llabs(servo.last_err_ns) > SYNC_ERR_MAX_NS);

	memset(r, 0, sizeof(*r));
	r->li = fb.leap;
	if (gps_ok && age_ms < PPS_LOST_MS) {
		r->sync = true;
		r->stratum = 1U;
		memcpy(&r->refid, "GPS", 4);
		r->disp_us = 1U + (uint32_t)(age_ms / 1000);
	} else if (gps_ok && !fb.active && holdover_ok()) {
		r->sync = true;
		r->stratum = 1U;
		memcpy(&r->refid, "GPS", 4);
		r->disp_us = 1U + (uint32_t)(holdover_err_ns(age_ms) / 1000);
	} else if (fb.active && fb.nservers >= 2U && k_uptime_get() - fb.updated_ms < 300000) {
		r->sync = true;
		r->stratum = fb.stratum;
		r->refid = fb.refid;
		r->disp_us = fb.disp_us;
	} else {
		r->li = 3U;
		r->stratum = 16U;
		memcpy(&r->refid, "INIT", 4);
	}
}
