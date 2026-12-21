/* SPDX-License-Identifier: Apache-2.0 */
/* Internal to the web modules: buffered writer, page snapshot and the page writers. */
#ifndef WEB_PRIV_H_
#define WEB_PRIV_H_

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#include "timebase.h"
#include "reference.h"
#include "ntp.h"
#include "gnss.h"
#include "tempco.h"
#include "servo.h"
#include "upstream.h"
#include "upstream.h"

#define MAX_UP     6
#define MAX_CL     32

struct wbuf {
	int fd;
	size_t n;
	bool err;
	char b[1024];
	int64_t deadline_ms;    /* k_uptime_get() limit for the whole connection */
};

void wflush(struct wbuf *w);
void wput(struct wbuf *w, const void *d, size_t len);
void wpr(struct wbuf *w, const char *fmt, ...);

/* snapshot of everything the pages show */
struct snap {
	int64_t now_unix;
	int64_t uptime_s;
	struct ref_info ref;
	char refid[16];
	struct ntp_counters nc;
	int fix, sats;
	uint32_t nmea_lines, nmea_bad;
	int64_t pps_age_ms;
	struct up_info up[MAX_UP];
	int nup;
	struct ntp_client_info cl[MAX_CL];
	int ncl;
	float min_rms, min_max;  /* last complete minute */
	struct gnss_info g;
	struct tempco_info tc;
	bool have_min;
	struct servo_state sv;      /* rate_ppb = rate actually set (servo, holdover or fallback) */
	struct fallback_state fb;
};

extern struct snap web_snap;
void take_snap(struct snap *s);

/* page writers */
void send_metrics(struct wbuf *w);   /* metrics.c */
void send_status(struct wbuf *w);    /* status.c */
void send_sky(struct wbuf *w);
void send_log(struct wbuf *w);
void send_history(struct wbuf *w);   /* history.c */

#endif /* WEB_PRIV_H_ */
