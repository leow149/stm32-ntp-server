/* SPDX-License-Identifier: Apache-2.0 */
/* Buffered socket writer for the web pages and the snapshot of everything they show. */
#include <zephyr/kernel.h>
#include <zephyr/net/socket.h>
#include <stdarg.h>
#include <string.h>

#include "web_priv.h"
#include "health.h"
#include "servo.h"
#include "ntp.h"
#include "reference.h"
#include "gnss.h"
#include "nmea.h"
#include "tempco.h"
#include "upstream.h"
#include "history.h"
#include "timebase.h"

struct snap web_snap; /* web thread only */

void wflush(struct wbuf *w)
{
	size_t off = 0;

	while (off < w->n && !w->err) {
		ssize_t r;

		health_beat(HB_WEB);
		if (k_uptime_get() > w->deadline_ms) {
			w->err = true; /* slow reader: give up instead of blocking the web thread */
			break;
		}
		r = zsock_send(w->fd, w->b + off, w->n - off, 0);

		if (r <= 0) {
			w->err = true;
			break;
		}
		off += (size_t)r;
	}
	w->n = 0;
}

void wput(struct wbuf *w, const void *d, size_t len)
{
	const char *p = d;

	while (len > 0 && !w->err) {
		size_t c = MIN(len, sizeof(w->b) - w->n);

		memcpy(w->b + w->n, p, c);
		w->n += c;
		p += c;
		len -= c;
		if (w->n == sizeof(w->b)) {
			wflush(w);
		}
	}
}

/* Formats straight into the output buffer; if the text does not fit in what is left, sends the
 * buffer and formats again. One call can write up to sizeof(w->b) - 1 characters. More than that
 * closes the connection: a visibly broken page is better than silently cut JSON. */
void wpr(struct wbuf *w, const char *fmt, ...)
{
	while (!w->err) {
		size_t room = sizeof(w->b) - w->n; /* never 0: wput() sends a full buffer */
		va_list ap;
		int n;

		va_start(ap, fmt);
		n = vsnprintk(w->b + w->n, room, fmt, ap);
		va_end(ap);
		if (n >= 0 && (size_t)n < room) {
			w->n += (size_t)n;
			return;
		}
		if (n < 0 || w->n == 0U) {
			printk("web: output of %d characters does not fit\n", n);
			w->err = true;
			return;
		}
		wflush(w);
	}
}

void take_snap(struct snap *s)
{
	struct net_ptp_time t;

	timebase_get(&t);
	s->now_unix = (int64_t)t.second;
	s->uptime_s = k_uptime_get() / 1000;
	ntp_select_ref(&s->ref);
	if (s->ref.stratum <= 1U || s->ref.stratum >= 16U) { /* ASCII refid (GPS, INIT) */
		memcpy(s->refid, &s->ref.refid, 4);
		s->refid[4] = '\0';
	} else {
		net_addr_ntop(NET_AF_INET, &s->ref.refid, s->refid, sizeof(s->refid));
	}
	ntp_get_counters(&s->nc);
	gps_get(&s->fix, &s->sats, &s->nmea_lines, &s->nmea_bad);
	gnss_get(&s->g);
	tempco_get(&s->tc);
	servo_get(&s->sv);
	s->sv.rate_ppb = timebase_rate_ppb();
	upstream_get_state(&s->fb);
	s->pps_age_ms = s->sv.last_pps_ms ? k_uptime_get() - s->sv.last_pps_ms : -1;
	s->nup = upstream_get(s->up, MAX_UP);
	s->ncl = ntp_get_clients(s->cl, MAX_CL);
	s->have_min = hist_last_minute(&s->min_rms, &s->min_max);
}
