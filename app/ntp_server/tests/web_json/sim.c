/* SPDX-License-Identifier: Apache-2.0 */
/* Prints /status.json as the firmware writes it, with counters at argv[1] (small, or max). */
#include <zephyr/kernel.h>
#include <zephyr/net/net_if.h>
#include <zephyr/net/socket.h>
#include <stdlib.h>
#include <unistd.h>
#include "web_priv.h"
#include "health.h"
#include "netlog.h"
#include "history.h"
#include "nmea.h"
#include "fwupdate.h"
#include "storage.h"

static int64_t now_ms;
static uint32_t C; /* value for every counter */
static struct net_if_ipv6 v6;
static struct net_if nif;
static struct in_addr v4;

int64_t k_uptime_get(void) { return now_ms; }
/* accepts at most 100 bytes per call, so partial sends are covered too */
ssize_t zsock_send(int fd, const void *b, size_t n, int f) { return write(fd, b, MIN(n, 100)); }
struct net_if *net_if_get_default(void) { return &nif; }
struct in_addr *net_if_ipv4_get_global_addr(struct net_if *i, int s) { return &v4; }
bool net_if_is_up(struct net_if *i) { return true; }
void health_beat(enum hb_id id) { }
uint32_t health_reset_cause(void) { return C; }
const char *fwupdate_image(void) { return "255.255.65535+4294967295 (slot 0)"; }
const char *storage_scratch_state(void) { return "image not confirmed"; }
uint32_t netlog_span(uint32_t *p) { *p = 0; return 0; }
size_t netlog_read_at(uint32_t p, char *o, size_t m) { return 0; }
void gnss_sky_get(uint8_t *c, uint32_t *n) { }
bool holdover_ok(void) { return false; }
int64_t holdover_err_ns(int64_t a) { return INT64_MAX; }
void timebase_get(struct net_ptp_time *t) { }
void ntp_select_ref(struct ref_info *r) { }
void ntp_get_counters(struct ntp_counters *c) { }
int ntp_get_clients(struct ntp_client_info *c, int m) { return 0; }
void gps_get(int *a, int *b, uint32_t *c, uint32_t *d) { }
void gnss_get(struct gnss_info *g) { }
void tempco_get(struct tempco_info *t) { }
void servo_get(struct servo_state *s) { }
double timebase_rate_ppb(void) { return 0; }
void upstream_get_state(struct fallback_state *f) { }
int upstream_get(struct up_info *u, int m) { return 0; }
bool hist_last_minute(float *a, float *b) { return false; }

int main(int argc, char **argv)
{
	struct snap *s = &web_snap;
	struct gnss_info *g = &s->g;
	static struct wbuf w;
	const float F = -99999.9f;
	bool max = argc > 1 && strcmp(argv[1], "max") == 0;

	C = max ? UINT32_MAX : (uint32_t)strtoul(argc > 1 ? argv[1] : "0", NULL, 0);
	now_ms = max ? 4000000000000LL : 1000000;
	nif.config.ip.ipv6 = &v6;
	memset(&v4, 0xff, sizeof(v4));
	memset(&v6, 0xff, sizeof(v6));
	for (int i = 0; i < NET_IF_MAX_IPV6_ADDR; i++) {
		v6.unicast[i].is_used = true;
	}
	s->now_unix = 4102444800LL; s->uptime_s = now_ms / 1000; s->pps_age_ms = now_ms;
	s->ref = (struct ref_info){ .sync = false, .stratum = 16, .li = 3, .disp_us = C };
	strcpy(s->refid, "255.255.255.255");
	s->nc = (struct ntp_counters){ C, C, C, C, C, C, C, C, C, C, C, C, C, INT32_MIN, F, INT32_MIN };
	s->fix = 8; s->sats = 99; s->nmea_lines = s->nmea_bad = C;
	s->have_min = true; s->min_rms = s->min_max = F;
	s->sv = (struct servo_state){ .last_pps_ms = 1, .last_err_ns = INT64_MIN, .rate_ppb = F,
		.locked_n = C, .xtal_ppm = F, .steps = C, .jumps = C, .outliers = C, .rx_invalid = C,
		.qerr_ns = F, .qerr_applied = C, .qerr_missing = C, .tow_mismatch = C,
		.rms_used = F, .rms_plus = F, .rms_minus = F };
	s->tc = (struct tempco_info){ F, { F, F, F }, F, F, F, F, false, true };
	s->fb = (struct fallback_state){ .nservers = 255, .stratum = 255, .offset_ns = INT64_MIN,
		.updated_ms = 1, .leap = 255, .bias_ns = INT64_MIN, .have_bias = true };
	memset(g->ver, 'v', sizeof(g->ver) - 1); memset(g->fwver, 'f', sizeof(g->fwver) - 1);
	g->ubx_frames = g->ubx_bad = g->ubx_other = g->rx_overrun = g->acks = g->naks = C;
	g->tim_tp = g->nav_sat = g->mon_rf = g->sec_sig = g->tim_svin = g->nav_timeutc = C;
	g->last_other = 0xffff;
	g->nsv = GNSS_MAXSV; g->used = 48; g->cno_max = 99; g->cno_mean_used = F; g->sat_ms = 1;
	for (int i = 0; i < GNSS_MAXSV; i++) {
		g->sv[i] = (struct gnss_sv){ 255, 255, 255, 255, -128, INT16_MIN };
	}
	g->have_rf = g->have_sec = true;
	g->rf_jam = g->rf_ant = g->rf_antpwr = g->rf_noise = g->rf_agc = g->rf_cw = INT32_MIN;
	g->sec_ver = g->sec_jam = g->sec_spf = g->tmode = INT32_MIN;
	g->svin_dur = g->svin_obs = g->fixed_dur_s = C;
	g->svin_acc_m = g->fixed_acc_m = F;
	g->tacc_ns = C; g->tacc_valid = true; g->tacc_ms = g->osnma_ms = g->tt_ms = now_ms;
	g->osnma_nsv = g->osnma_auth_svs = g->osnma_tim_result = g->osnma_nma_status = 255;
	g->osnma_tesla = 255; g->tt_tacc_ms = C;
	g->dbd_entries = g->dbd_bytes = g->dbd_saves = g->dbd_restores = C;
	g->dbd_restored = g->dbd_rejected = C; g->dbd_saved_ms = 1;
	s->nup = MAX_UP; s->ncl = MAX_CL;
	for (int i = 0; i < MAX_UP; i++) {
		s->up[i] = (struct up_info){ .name = "de.pool.ntp.org", .n = 255, .stratum = 255,
			.li = 3, .off_ns = INT64_MIN, .dly_ns = INT64_MIN, .age_s = INT32_MIN };
		memset(s->up[i].addr, 'f', sizeof(s->up[i].addr) - 1);
	}
	for (int i = 0; i < MAX_CL; i++) {
		s->cl[i].req = s->cl[i].xl = s->cl[i].age_s = C;
		memset(s->cl[i].addr, 'f', sizeof(s->cl[i].addr) - 1);
	}
	w.fd = 1;
	w.deadline_ms = INT64_MAX;
	send_status(&w);
	wflush(&w);
	return w.err;
}
