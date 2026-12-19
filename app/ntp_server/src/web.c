/*
 * HTTP on port 80: dashboard (/), Prometheus metrics (/metrics), /status.json, /history.json.
 * One connection at a time; Connection: close. History rings are filled by the servo.
 */
#include <zephyr/kernel.h>
#include <zephyr/net/socket.h>
#include <zephyr/net/net_if.h>
#include <zephyr/drivers/ptp_clock.h>
#include <zephyr/drivers/hwinfo.h>
#include <zephyr/version.h>
#include <zephyr/sys/printk.h>
#include <stdarg.h>
#include <string.h>
#include <math.h>

#include "timing.h"

#define HTTP_PORT  80
#define SEC_HIST   3600      /* 1 s PPS error, last hour */
#define MIN_HIST   1440      /* per-minute stats, last 24 h */
#define MAX_UP     6
#define MAX_CL     32

static const uint8_t dashboard_gz[] = {
#include "dashboard.html.gz.inc"
};

static const struct device *const ptp = DEVICE_DT_GET(DT_NODELABEL(ptp_clock));
volatile uint32_t hb_web;

/* ---- history ---- */
struct min_slot {
	uint32_t minute;  /* unix minute, 0 = empty */
	uint16_t n;
	float sum2, maxabs, rate;
	uint16_t gn;          /* NAV-SAT samples in this minute */
	float used_sum, cno_sum;
	float temp;           /* mean die temperature, NAN if none */
};
static uint32_t sec_t[SEC_HIST];
static int16_t sec_err[SEC_HIST];
static struct min_slot mins[MIN_HIST];
static struct k_spinlock hlock;

static struct min_slot *slot(uint32_t m)
{
	struct min_slot *ms = &mins[m % MIN_HIST];

	if (ms->minute != m) {
		*ms = (struct min_slot){.minute = m, .temp = NAN};
	}
	return ms;
}

/* called once a minute, for the minute that just ended */
void hist_temp(float temp_c)
{
	if (servo.ref_sec < 60U) {
		return;
	}
	k_spinlock_key_t k = k_spin_lock(&hlock);

	slot((uint32_t)(servo.ref_sec / 60U) - 1U)->temp = temp_c;
	k_spin_unlock(&hlock, k);
}

void hist_gnss(int used, float cno_mean)
{
	if (servo.ref_sec == 0U) {
		return; /* no UTC yet */
	}
	k_spinlock_key_t k = k_spin_lock(&hlock);
	struct min_slot *ms = slot((uint32_t)(servo.ref_sec / 60U));

	ms->gn++;
	ms->used_sum += (float)used;
	ms->cno_sum += cno_mean;
	k_spin_unlock(&hlock, k);
}

void hist_pps(uint64_t sec, int64_t err_ns, double rate_ppb)
{
	uint32_t m = (uint32_t)(sec / 60U);
	k_spinlock_key_t k = k_spin_lock(&hlock);
	struct min_slot *ms = slot(m);

	sec_t[sec % SEC_HIST] = (uint32_t)sec;
	sec_err[sec % SEC_HIST] = (int16_t)CLAMP(err_ns, INT16_MIN, INT16_MAX);
	ms->n++;
	ms->sum2 += (float)err_ns * (float)err_ns;
	ms->maxabs = MAX(ms->maxabs, fabsf((float)err_ns));
	ms->rate = (float)rate_ppb;
	k_spin_unlock(&hlock, k);
}

/* ---- buffered writer ---- */
struct wbuf {
	int fd;
	size_t n;
	bool err;
	char b[1024];
};

static void wflush(struct wbuf *w)
{
	size_t off = 0;

	while (off < w->n && !w->err) {
		ssize_t r = zsock_send(w->fd, w->b + off, w->n - off, 0);

		if (r <= 0) {
			w->err = true;
			break;
		}
		off += (size_t)r;
	}
	w->n = 0;
}

static void wput(struct wbuf *w, const void *d, size_t len)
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

static void wpr(struct wbuf *w, const char *fmt, ...)
{
	char tmp[256];
	va_list ap;
	int n;

	va_start(ap, fmt);
	n = vsnprintk(tmp, sizeof(tmp), fmt, ap);
	va_end(ap);
	if (n > 0) {
		wput(w, tmp, MIN((size_t)n, sizeof(tmp) - 1));
	}
}

/* ---- snapshot of everything the pages show ---- */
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
};

static struct snap sn; /* web thread only */

static void take_snap(struct snap *s)
{
	struct net_ptp_time t;

	ptp_clock_get(ptp, &t);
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
	s->pps_age_ms = servo.last_pps_ms ? k_uptime_get() - servo.last_pps_ms : -1;
	s->nup = upstream_get(s->up, MAX_UP);
	s->ncl = ntp_get_clients(s->cl, MAX_CL);
	{
		uint32_t m = (uint32_t)(servo.ref_sec / 60U) - 1U;
		k_spinlock_key_t k = k_spin_lock(&hlock);
		struct min_slot ms = mins[m % MIN_HIST];

		k_spin_unlock(&hlock, k);
		s->have_min = ms.minute == m && ms.n > 0U;
		s->min_rms = s->have_min ? sqrtf(ms.sum2 / ms.n) : 0.0f;
		s->min_max = ms.maxabs;
	}
}

/* ---- Prometheus ---- */
static void mh(struct wbuf *w, const char *name, const char *type, const char *help)
{
	wpr(w, "# HELP ntpnucleo_%s %s\n# TYPE ntpnucleo_%s %s\n", name, help, name, type);
}

static void send_tempco_metrics(struct wbuf *w)
{
	const struct tempco_info *t = &sn.tc;
	int64_t age_ms = servo.last_pps_ms ? k_uptime_get() - servo.last_pps_ms : -1;

	if (!isnan(t->temp_c)) {
		mh(w, "die_temperature_celsius", "gauge", "STM32 die temperature (crystal proxy)");
		wpr(w, "ntpnucleo_die_temperature_celsius %.2f\n", (double)t->temp_c);
	}
	mh(w, "tempco_samples", "gauge", "Effective minute samples in the crystal temperature model");
	wpr(w, "ntpnucleo_tempco_samples %.0f\n", (double)t->neff);
	mh(w, "tempco_slope_ppb_per_celsius", "gauge", "Model slope at 40 C");
	wpr(w, "ntpnucleo_tempco_slope_ppb_per_celsius %.3f\n", (double)t->theta[1]);
	if (t->resid_ppb >= 0.0f) {
		mh(w, "tempco_residual_ppb", "gauge", "RMS error of the model's frequency prediction");
		wpr(w, "ntpnucleo_tempco_residual_ppb %.2f\n", (double)t->resid_ppb);
	}
	if (t->predict_ok) {
		mh(w, "tempco_predicted_frequency_ppb", "gauge", "Frequency correction predicted from temperature");
		wpr(w, "ntpnucleo_tempco_predicted_frequency_ppb %.1f\n", t->predict_ppb);
	}
	mh(w, "holdover_sigma_ppb", "gauge", "Frequency uncertainty assumed in holdover");
	wpr(w, "ntpnucleo_holdover_sigma_ppb %.1f\n", (double)t->sigma_ppb);
	mh(w, "holdover_active", "gauge", "1 while serving stratum 1 without PPS on the model");
	wpr(w, "ntpnucleo_holdover_active %d\n",
	    (age_ms > PPS_LOST_MS && sn.ref.stratum == 1U) ? 1 : 0);
	if (age_ms > PPS_LOST_MS) {
		mh(w, "holdover_error_estimate_seconds", "gauge", "Estimated phase error in holdover");
		wpr(w, "ntpnucleo_holdover_error_estimate_seconds %.9f\n",
		    holdover_err_ns(age_ms) / 1e9);
	}
	if (fb.have_bias) {
		mh(w, "upstream_bias_seconds", "gauge", "Learnt upstream offset vs GPS, removed in fallback");
		wpr(w, "ntpnucleo_upstream_bias_seconds %.9f\n", fb.bias_ns / 1e9);
	}
}

static void send_gnss_metrics(struct wbuf *w)
{
	const struct gnss_info *g = &sn.g;
	bool sat_fresh = g->sat_ms && k_uptime_get() - g->sat_ms < 10000;

	mh(w, "gnss_receiver_info", "gauge", "u-blox receiver version (MON-VER)");
	wpr(w, "ntpnucleo_gnss_receiver_info{sw=\"%s\",fw=\"%s\"} 1\n", g->ver, g->fwver);
	mh(w, "gnss_config_ok", "gauge", "1 if the receiver answered on its RX line (config applied)");
	wpr(w, "ntpnucleo_gnss_config_ok %d\n", g->tx_ok ? 1 : 0);
	mh(w, "gnss_ubx_messages_total", "counter", "UBX messages received per type");
	wpr(w, "ntpnucleo_gnss_ubx_messages_total{msg=\"TIM-TP\"} %u\n", g->tim_tp);
	wpr(w, "ntpnucleo_gnss_ubx_messages_total{msg=\"NAV-SAT\"} %u\n", g->nav_sat);
	wpr(w, "ntpnucleo_gnss_ubx_messages_total{msg=\"MON-RF\"} %u\n", g->mon_rf);
	wpr(w, "ntpnucleo_gnss_ubx_messages_total{msg=\"SEC-SIG\"} %u\n", g->sec_sig);
	wpr(w, "ntpnucleo_gnss_ubx_messages_total{msg=\"TIM-SVIN\"} %u\n", g->tim_svin);
	wpr(w, "ntpnucleo_gnss_ubx_messages_total{msg=\"other\"} %u\n", g->ubx_other);
	mh(w, "gnss_ubx_bad_total", "counter", "UBX frames with bad checksum or length");
	wpr(w, "ntpnucleo_gnss_ubx_bad_total %u\n", g->ubx_bad);
	if (sat_fresh) {
		mh(w, "gnss_sats_tracked", "gauge", "Satellites tracked (C/N0 > 0, NAV-SAT)");
		wpr(w, "ntpnucleo_gnss_sats_tracked %d\n", g->nsv);
		mh(w, "gnss_sats_used", "gauge", "Satellites used in the solution (NAV-SAT)");
		wpr(w, "ntpnucleo_gnss_sats_used %d\n", g->used);
		mh(w, "gnss_cno_used_mean_dbhz", "gauge", "Mean C/N0 of the used satellites");
		wpr(w, "ntpnucleo_gnss_cno_used_mean_dbhz %.1f\n", (double)g->cno_mean_used);
		mh(w, "gnss_cno_max_dbhz", "gauge", "Strongest C/N0");
		wpr(w, "ntpnucleo_gnss_cno_max_dbhz %d\n", g->cno_max);
	}
	if (g->have_rf) {
		mh(w, "gnss_rf_noise_per_ms", "gauge", "MON-RF noise level");
		wpr(w, "ntpnucleo_gnss_rf_noise_per_ms %d\n", g->rf_noise);
		mh(w, "gnss_rf_agc_count", "gauge", "MON-RF AGC monitor (0..8191)");
		wpr(w, "ntpnucleo_gnss_rf_agc_count %d\n", g->rf_agc);
		mh(w, "gnss_rf_cw_suppression", "gauge", "MON-RF CW interference suppression level (0..255)");
		wpr(w, "ntpnucleo_gnss_rf_cw_suppression %d\n", g->rf_cw);
		mh(w, "gnss_rf_jamming_state", "gauge", "MON-RF jamming state (0 unknown, 1 ok, 2 warning, 3 critical)");
		wpr(w, "ntpnucleo_gnss_rf_jamming_state %d\n", g->rf_jam);
		mh(w, "gnss_rf_antenna_status", "gauge", "MON-RF antenna status (0 init, 1 dontknow, 2 ok, 3 short, 4 open)");
		wpr(w, "ntpnucleo_gnss_rf_antenna_status %d\n", g->rf_ant);
	}
	if (g->have_sec) {
		mh(w, "gnss_sec_jamming_state", "gauge", "SEC-SIG jamming state (0 unknown, 1 none, 2 interference, 3 jamming)");
		wpr(w, "ntpnucleo_gnss_sec_jamming_state %d\n", g->sec_jam);
		mh(w, "gnss_sec_spoofing_state", "gauge", "SEC-SIG spoofing state (0 unknown, 1 none, 2 indicated, 3 affirmed)");
		wpr(w, "ntpnucleo_gnss_sec_spoofing_state %d\n", g->sec_spf);
	}
	mh(w, "gnss_timing_mode", "gauge", "Receiver time mode (0 off, 1 survey-in, 2 fixed position)");
	wpr(w, "ntpnucleo_gnss_timing_mode %d\n", g->tmode);
	if (g->tmode == 1) {
		mh(w, "gnss_survey_duration_seconds", "gauge", "Survey-in duration so far");
		wpr(w, "ntpnucleo_gnss_survey_duration_seconds %u\n", g->svin_dur);
		mh(w, "gnss_survey_accuracy_meters", "gauge", "Survey-in mean position accuracy");
		wpr(w, "ntpnucleo_gnss_survey_accuracy_meters %.3f\n", (double)g->svin_acc_m);
	} else if (g->tmode == 2) {
		mh(w, "gnss_fixed_position_accuracy_meters", "gauge", "Accuracy of the fixed position");
		wpr(w, "ntpnucleo_gnss_fixed_position_accuracy_meters %.3f\n", (double)g->fixed_acc_m);
	}
	mh(w, "pps_qerr_seconds", "gauge", "TIM-TP quantisation error applied to the last PPS edge");
	wpr(w, "ntpnucleo_pps_qerr_seconds %.12f\n", (double)servo.qerr_ns / 1e9);
	mh(w, "pps_qerr_applied_total", "counter", "PPS edges corrected by qErr");
	wpr(w, "ntpnucleo_pps_qerr_applied_total %u\n", servo.qerr_applied);
	mh(w, "pps_qerr_missing_total", "counter", "PPS edges without a matching TIM-TP");
	wpr(w, "ntpnucleo_pps_qerr_missing_total %u\n", servo.qerr_missing);
}

static void send_metrics(struct wbuf *w)
{
	struct snap *s = &sn;
	int active = 0;

	mh(w, "build_info", "gauge", "Firmware build");
	wpr(w, "ntpnucleo_build_info{zephyr=\"%s\",built=\"%s %s\",image=\"%s\"} 1\n",
	    KERNEL_VERSION_STRING, __DATE__, __TIME__, fw_image);
	mh(w, "uptime_seconds", "gauge", "Seconds since boot");
	wpr(w, "ntpnucleo_uptime_seconds %lld\n", s->uptime_s);
	mh(w, "reset_cause", "gauge", "hwinfo reset cause bits of the last reset");
	wpr(w, "ntpnucleo_reset_cause %u\n", boot_reset_cause);

	mh(w, "synchronized", "gauge", "1 if the server announces a synchronised reference");
	wpr(w, "ntpnucleo_synchronized %d\n", s->ref.sync ? 1 : 0);
	mh(w, "stratum", "gauge", "Announced stratum");
	wpr(w, "ntpnucleo_stratum %u\n", s->ref.stratum);
	mh(w, "leap_indicator", "gauge", "Announced leap indicator (0 none, 1 insert, 2 delete, 3 unsync)");
	wpr(w, "ntpnucleo_leap_indicator %u\n", s->ref.li);
	mh(w, "reference_info", "gauge", "Announced reference id");
	wpr(w, "ntpnucleo_reference_info{refid=\"%s\"} 1\n", s->refid);
	mh(w, "root_dispersion_seconds", "gauge", "Announced root dispersion");
	wpr(w, "ntpnucleo_root_dispersion_seconds %.6f\n", s->ref.disp_us / 1e6);

	mh(w, "clock_stepped", "gauge", "1 once the clock has been set to UTC");
	wpr(w, "ntpnucleo_clock_stepped %d\n", servo.stepped ? 1 : 0);
	mh(w, "clock_steps_total", "counter", "Clock steps since boot");
	wpr(w, "ntpnucleo_clock_steps_total %u\n", servo.steps);
	mh(w, "clock_phase_jumps_total", "counter", "Phase jumps (20 us .. 0.5 ms) since boot");
	wpr(w, "ntpnucleo_clock_phase_jumps_total %u\n", servo.jumps);
	mh(w, "pps_outliers_total", "counter", "PPS seconds dropped as outliers (inconsistent single seconds)");
	wpr(w, "ntpnucleo_pps_outliers_total %u\n", servo.outliers);
	mh(w, "pps_offset_seconds", "gauge", "Last PPS phase error (clock - GPS)");
	wpr(w, "ntpnucleo_pps_offset_seconds %.9f\n", servo.last_err_ns / 1e9);
	if (s->have_min) {
		mh(w, "pps_rms_offset_seconds", "gauge", "RMS PPS error over the last full minute");
		wpr(w, "ntpnucleo_pps_rms_offset_seconds %.9f\n", (double)s->min_rms / 1e9);
		mh(w, "pps_max_abs_offset_seconds", "gauge", "Max |PPS error| over the last full minute");
		wpr(w, "ntpnucleo_pps_max_abs_offset_seconds %.9f\n", (double)s->min_max / 1e9);
	}
	mh(w, "pps_age_seconds", "gauge", "Seconds since the last disciplined PPS (-1 never)");
	wpr(w, "ntpnucleo_pps_age_seconds %.1f\n", s->pps_age_ms < 0 ? -1.0 : s->pps_age_ms / 1e3);
	mh(w, "pps_locked_seconds", "gauge", "Consecutive disciplined seconds");
	wpr(w, "ntpnucleo_pps_locked_seconds %u\n", servo.locked_n);
	mh(w, "frequency_ppb", "gauge", "Rate correction applied to the PTP clock");
	wpr(w, "ntpnucleo_frequency_ppb %.1f\n", servo.rate_ppb);
	mh(w, "crystal_offset_ppm", "gauge", "Measured HSE crystal offset");
	wpr(w, "ntpnucleo_crystal_offset_ppm %.3f\n", servo.xtal_ppm);

	mh(w, "gnss_fix_quality", "gauge", "NMEA GGA fix quality (0 none)");
	wpr(w, "ntpnucleo_gnss_fix_quality %d\n", s->fix);
	mh(w, "gnss_num_sv", "gauge", "Satellites used (GGA)");
	wpr(w, "ntpnucleo_gnss_num_sv %d\n", s->sats);
	mh(w, "gnss_nmea_lines_total", "counter", "NMEA sentences received");
	wpr(w, "ntpnucleo_gnss_nmea_lines_total %u\n", s->nmea_lines);
	mh(w, "gnss_nmea_bad_total", "counter", "NMEA sentences with bad checksum");
	wpr(w, "ntpnucleo_gnss_nmea_bad_total %u\n", s->nmea_bad);
	send_gnss_metrics(w);
	send_tempco_metrics(w);

	mh(w, "ntp_requests_total", "counter", "NTP packets received");
	wpr(w, "ntpnucleo_ntp_requests_total %u\n", s->nc.rx);
	mh(w, "ntp_responses_total", "counter", "NTP responses sent");
	wpr(w, "ntpnucleo_ntp_responses_total %u\n", s->nc.tx);
	mh(w, "ntp_interleaved_responses_total", "counter", "Responses in interleaved mode");
	wpr(w, "ntpnucleo_ntp_interleaved_responses_total %u\n", s->nc.xleave);
	mh(w, "ntp_interleaved_fallback_total", "counter",
	   "Interleaved requests answered in basic mode (no HW TX timestamp)");
	wpr(w, "ntpnucleo_ntp_interleaved_fallback_total %u\n", s->nc.xleave_nots);
	mh(w, "ntp_bad_total", "counter", "Ignored packets (not client mode or short)");
	wpr(w, "ntpnucleo_ntp_bad_total %u\n", s->nc.bad);
	mh(w, "ntp_unsync_responses_total", "counter", "Responses sent while unsynchronised");
	wpr(w, "ntpnucleo_ntp_unsync_responses_total %u\n", s->nc.unsync);
	mh(w, "ntp_rx_timestamps_total", "counter", "Request receive timestamps by source");
	wpr(w, "ntpnucleo_ntp_rx_timestamps_total{source=\"hw\"} %u\n", s->nc.rx_hw);
	wpr(w, "ntpnucleo_ntp_rx_timestamps_total{source=\"sw\"} %u\n", s->nc.rx_sw);
	mh(w, "ntp_tx_hw_timestamps_total", "counter", "Responses with a MAC TX timestamp");
	wpr(w, "ntpnucleo_ntp_tx_hw_timestamps_total %u\n", s->nc.tx_hw);
	mh(w, "ntp_tx_correction_seconds", "gauge", "Transmit timestamp correction");
	wpr(w, "ntpnucleo_ntp_tx_correction_seconds %.9f\n", s->nc.tx_corr_ns / 1e9);
	mh(w, "ntp_tx_residual_rms_seconds", "gauge",
	   "RMS of basic-mode transmit timestamp error vs MAC TX timestamp (last 60 s)");
	wpr(w, "ntpnucleo_ntp_tx_residual_rms_seconds %.9f\n", (double)s->nc.tx_res_rms_ns / 1e9);

	mh(w, "ntp_client_requests_total", "counter", "Requests per client (last 32 clients)");
	for (int i = 0; i < s->ncl; i++) {
		wpr(w, "ntpnucleo_ntp_client_requests_total{client=\"%s\"} %u\n", s->cl[i].addr,
		    s->cl[i].req);
	}
	mh(w, "ntp_client_last_seconds", "gauge", "Seconds since the client's last request");
	for (int i = 0; i < s->ncl; i++) {
		wpr(w, "ntpnucleo_ntp_client_last_seconds{client=\"%s\"} %u\n", s->cl[i].addr,
		    s->cl[i].age_s);
		active += s->cl[i].age_s < 900U;
	}
	mh(w, "ntp_clients_active", "gauge", "Clients seen in the last 15 minutes");
	wpr(w, "ntpnucleo_ntp_clients_active %d\n", active);

	mh(w, "fallback_active", "gauge", "1 while the NTP fallback steers the clock (PPS lost)");
	wpr(w, "ntpnucleo_fallback_active %d\n", fb.active ? 1 : 0);
	mh(w, "upstream_servers", "gauge", "Servers in the last combined upstream estimate");
	wpr(w, "ntpnucleo_upstream_servers %u\n", fb.nservers);
	if (fb.nservers > 0U) {
		mh(w, "upstream_offset_seconds", "gauge",
		   "Combined upstream offset (upstream - our clock); GPS vs NTP while PPS is good");
		wpr(w, "ntpnucleo_upstream_offset_seconds %.9f\n", fb.offset_ns / 1e9);
	}
	mh(w, "upstream_source_offset_seconds", "gauge", "Best-sample offset per upstream server");
	for (int i = 0; i < s->nup; i++) {
		if (s->up[i].n > 0U) {
			wpr(w, "ntpnucleo_upstream_source_offset_seconds{name=\"%s\",addr=\"%s\"} %.9f\n",
			    s->up[i].name, s->up[i].addr, s->up[i].off_ns / 1e9);
		}
	}
	mh(w, "upstream_source_delay_seconds", "gauge", "Best-sample round-trip delay");
	for (int i = 0; i < s->nup; i++) {
		if (s->up[i].n > 0U) {
			wpr(w, "ntpnucleo_upstream_source_delay_seconds{name=\"%s\",addr=\"%s\"} %.9f\n",
			    s->up[i].name, s->up[i].addr, s->up[i].dly_ns / 1e9);
		}
	}
	mh(w, "upstream_source_stratum", "gauge", "Upstream server stratum");
	for (int i = 0; i < s->nup; i++) {
		if (s->up[i].n > 0U) {
			wpr(w, "ntpnucleo_upstream_source_stratum{name=\"%s\",addr=\"%s\"} %u\n",
			    s->up[i].name, s->up[i].addr, s->up[i].stratum);
		}
	}
	mh(w, "upstream_source_last_rx_seconds", "gauge", "Seconds since the last good reply");
	for (int i = 0; i < s->nup; i++) {
		if (s->up[i].age_s >= 0) {
			wpr(w, "ntpnucleo_upstream_source_last_rx_seconds{name=\"%s\",addr=\"%s\"} %d\n",
			    s->up[i].name, s->up[i].addr, s->up[i].age_s);
		}
	}
}

/* ---- JSON ---- */
static void send_gnss_json(struct wbuf *w)
{
	const struct gnss_info *g = &sn.g;

	wpr(w, "\"rx\":{\"ver\":\"%s\",\"fw\":\"%s\",\"cfg_ok\":%s,\"acks\":%u,\"naks\":%u,"
	    "\"ubx\":%u,\"ubx_bad\":%u,\"overrun\":%u,\"tim_tp\":%u,\"nav_sat\":%u,"
	    "\"mon_rf\":%u,\"sec_sig\":%u,\"tim_svin\":%u,\"other\":%u,\"last_other\":\"%04x\"},",
	    g->ver, g->fwver, g->tx_ok ? "true" : "false", g->acks, g->naks, g->ubx_frames,
	    g->ubx_bad, g->rx_overrun, g->tim_tp, g->nav_sat, g->mon_rf, g->sec_sig, g->tim_svin,
	    g->ubx_other, g->last_other);
	wpr(w, "\"used\":%d,\"cno_mean\":%.1f,\"cno_max\":%d,\"sat_age_ms\":%lld,\"sv\":[",
	    g->used, (double)g->cno_mean_used, g->cno_max,
	    g->sat_ms ? k_uptime_get() - g->sat_ms : -1LL);
	for (int i = 0; i < g->nsv; i++) {
		wpr(w, "%s[%u,%u,%u,%d,%d,%u]", i ? "," : "", g->sv[i].gnss, g->sv[i].sv,
		    g->sv[i].cno, g->sv[i].elev, g->sv[i].azim, g->sv[i].used);
	}
	wpr(w, "],");
	if (g->have_rf) {
		wpr(w, "\"rf\":{\"jam\":%d,\"ant\":%d,\"antpwr\":%d,\"noise\":%d,\"agc\":%d,"
		    "\"cw\":%d},", g->rf_jam, g->rf_ant, g->rf_antpwr, g->rf_noise, g->rf_agc,
		    g->rf_cw);
	}
	if (g->have_sec) {
		wpr(w, "\"sec\":{\"jam\":%d,\"spf\":%d,\"ver\":%d},", g->sec_jam, g->sec_spf,
		    g->sec_ver);
	}
	wpr(w, "\"tmode\":{\"mode\":%d,\"svin_dur\":%u,\"svin_acc_m\":%.2f,\"svin_obs\":%u,"
	    "\"svin_valid\":%s,\"svin_active\":%s,\"fixed_acc_m\":%.2f,\"fixed_dur_s\":%u,"
	    "\"svin_min_s\":%u,\"svin_acc_target_m\":%.0f},",
	    g->tmode, g->svin_dur, (double)g->svin_acc_m, g->svin_obs,
	    g->svin_valid ? "true" : "false", g->svin_active ? "true" : "false",
	    (double)g->fixed_acc_m, g->fixed_dur_s, SVIN_MIN_DUR_S, SVIN_ACC_01MM / 1e4);
	wpr(w, "\"qerr\":{\"last_ns\":%.3f,\"applied\":%u,\"missing\":%u,\"tow_mismatch\":%u,"
	    "\"rms_used\":%.1f,\"rms_plus\":%.1f,\"rms_minus\":%.1f}",
	    (double)servo.qerr_ns, servo.qerr_applied, servo.qerr_missing, servo.tow_mismatch,
	    (double)servo.rms_used, (double)servo.rms_plus, (double)servo.rms_minus);
}

static void send_tempco_json(struct wbuf *w)
{
	const struct tempco_info *t = &sn.tc;
	int64_t age_ms = servo.last_pps_ms ? k_uptime_get() - servo.last_pps_ms : -1;

	wpr(w, "\"tempco\":{\"temp_c\":");
	wpr(w, isnan(t->temp_c) ? "null" : "%.2f", (double)t->temp_c);
	wpr(w, ",\"theta\":[%.2f,%.4f,%.5f],\"t0\":40,\"neff\":%.0f,\"resid_ppb\":%.2f,"
	    "\"sigma_ppb\":%.1f,\"loaded\":%s,\"predict_ppb\":",
	    (double)t->theta[0], (double)t->theta[1], (double)t->theta[2], (double)t->neff,
	    (double)t->resid_ppb, (double)t->sigma_ppb, t->loaded ? "true" : "false");
	wpr(w, t->predict_ok ? "%.1f" : "null", t->predict_ppb);
	wpr(w, ",\"holdover_ok\":%s,\"holdover_err_ns\":%lld,\"holdover_max_ns\":%lld,"
	    "\"bias_ns\":",
	    holdover_ok() ? "true" : "false",
	    age_ms >= 0 ? (long long)holdover_err_ns(age_ms) : -1LL, HOLDOVER_ERR_MAX_NS);
	wpr(w, fb.have_bias ? "%lld" : "null", (long long)fb.bias_ns);
	wpr(w, "},");
}

static void send_log(struct wbuf *w)
{
	static char buf[8192];
	size_t n = netlog_read(buf, sizeof(buf));

	wput(w, buf, n);
}

static void send_sky(struct wbuf *w)
{
	static uint8_t cno[SKY_AZ * SKY_EL];
	static uint32_t n[SKY_AZ * SKY_EL];

	gnss_sky_get(cno, n);
	wpr(w, "{\"az\":%d,\"el\":%d,\"cno\":[", SKY_AZ, SKY_EL);
	for (int i = 0; i < SKY_AZ * SKY_EL; i++) {
		wpr(w, i ? ",%u" : "%u", cno[i]);
	}
	wpr(w, "],\"n\":[");
	for (int i = 0; i < SKY_AZ * SKY_EL; i++) {
		wpr(w, i ? ",%u" : "%u", n[i]);
	}
	wpr(w, "]}");
}
static void send_status(struct wbuf *w)
{
	struct snap *s = &sn;
	struct net_if *iface = net_if_get_default();
	struct net_in_addr *a4 = net_if_ipv4_get_global_addr(iface, NET_ADDR_PREFERRED);
	struct net_if_ipv6 *ip6 = iface ? iface->config.ip.ipv6 : NULL;
	char buf[ADDR_STR_LEN];
	bool first = true;

	wpr(w, "{\"now\":%lld,\"uptime_s\":%lld,\"reset_cause\":%u,\"zephyr\":\"%s\","
	    "\"image\":\"%s\",\"outliers\":%u,",
	    s->now_unix, s->uptime_s, boot_reset_cause, KERNEL_VERSION_STRING, fw_image,
	    servo.outliers);
	wpr(w, "\"ref\":{\"sync\":%s,\"stratum\":%u,\"refid\":\"%s\",\"li\":%u,\"disp_us\":%u},",
	    s->ref.sync ? "true" : "false", s->ref.stratum, s->refid, s->ref.li, s->ref.disp_us);
	wpr(w, "\"servo\":{\"stepped\":%s,\"locked_s\":%u,\"err_ns\":%lld,\"rate_ppb\":%.1f,"
	    "\"xtal_ppm\":%.3f,\"pps_age_ms\":%lld,\"steps\":%u,\"jumps\":%u,",
	    servo.stepped ? "true" : "false", servo.locked_n, (long long)servo.last_err_ns,
	    servo.rate_ppb, servo.xtal_ppm, s->pps_age_ms, servo.steps, servo.jumps);
	if (s->have_min) {
		wpr(w, "\"min_rms_ns\":%.1f,\"min_max_ns\":%.0f},", (double)s->min_rms, (double)s->min_max);
	} else {
		wpr(w, "\"min_rms_ns\":null,\"min_max_ns\":null},");
	}
	wpr(w, "\"gnss\":{\"fix\":%d,\"sats\":%d,\"nmea_lines\":%u,\"nmea_bad\":%u,", s->fix,
	    s->sats, s->nmea_lines, s->nmea_bad);
	send_gnss_json(w);
	wpr(w, "},");
	wpr(w, "\"ntp\":{\"rx\":%u,\"tx\":%u,\"bad\":%u,\"unsync\":%u,\"rx_hw\":%u,\"rx_sw\":%u,"
	    "\"tx_hw\":%u,\"xleave\":%u,\"xleave_nots\":%u,\"tx_corr_ns\":%d,"
	    "\"tx_res_rms_ns\":%.0f,\"tx_res_max_ns\":%d},",
	    s->nc.rx, s->nc.tx, s->nc.bad, s->nc.unsync, s->nc.rx_hw, s->nc.rx_sw, s->nc.tx_hw,
	    s->nc.xleave, s->nc.xleave_nots, s->nc.tx_corr_ns, (double)s->nc.tx_res_rms_ns,
	    s->nc.tx_res_max_ns);
	send_tempco_json(w);
	wpr(w, "\"fallback\":{\"active\":%s,\"nservers\":%u,\"offset_ns\":%lld,\"stratum\":%u,"
	    "\"age_s\":%lld,\"leap\":%u},",
	    fb.active ? "true" : "false", fb.nservers, (long long)fb.offset_ns, fb.stratum,
	    fb.updated_ms ? (k_uptime_get() - fb.updated_ms) / 1000 : -1LL, fb.leap);
	wpr(w, "\"upstream\":[");
	for (int i = 0; i < s->nup; i++) {
		wpr(w, "%s{\"name\":\"%s\",\"addr\":\"%s\",\"n\":%u,\"stratum\":%u,\"li\":%u,"
		    "\"offset_ns\":%lld,\"delay_ns\":%lld,\"age_s\":%d}",
		    i ? "," : "", s->up[i].name, s->up[i].addr, s->up[i].n, s->up[i].stratum,
		    s->up[i].li, (long long)s->up[i].off_ns, (long long)s->up[i].dly_ns,
		    s->up[i].age_s);
	}
	wpr(w, "],\"clients\":[");
	for (int i = 0; i < s->ncl; i++) {
		wpr(w, "%s{\"addr\":\"%s\",\"req\":%u,\"xl\":%u,\"age_s\":%u}", i ? "," : "",
		    s->cl[i].addr, s->cl[i].req, s->cl[i].xl, s->cl[i].age_s);
	}
	wpr(w, "],\"net\":{\"link\":%s,\"ipv4\":\"%s\",\"ipv6\":[",
	    (iface && net_if_is_up(iface)) ? "true" : "false",
	    a4 ? net_addr_ntop(NET_AF_INET, a4, buf, sizeof(buf)) : "");
	for (int i = 0; ip6 != NULL && i < NET_IF_MAX_IPV6_ADDR; i++) {
		if (ip6->unicast[i].is_used) {
			wpr(w, "%s\"%s\"", first ? "" : ",",
			    net_addr_ntop(NET_AF_INET6, &ip6->unicast[i].address.in6_addr, buf,
					  sizeof(buf)));
			first = false;
		}
	}
	wpr(w, "]}}");
}

static void send_history(struct wbuf *w)
{
	int64_t now = (int64_t)servo.ref_sec;
	uint32_t m_now = (uint32_t)(now / 60);

	/* last hour of 1 s errors, null for gaps */
	wpr(w, "{\"t0\":%lld,\"err\":[", now - SEC_HIST + 1);
	for (int64_t t = now - SEC_HIST + 1; t <= now; t++) {
		uint32_t i = (uint32_t)(t % SEC_HIST);
		k_spinlock_key_t k = k_spin_lock(&hlock);
		bool ok = t > 0 && sec_t[i] == (uint32_t)t;
		int16_t e = sec_err[i];

		k_spin_unlock(&hlock, k);
		if (ok) {
			wpr(w, t == now - SEC_HIST + 1 ? "%d" : ",%d", e);
		} else {
			wput(w, t == now - SEC_HIST + 1 ? "null" : ",null", t == now - SEC_HIST + 1 ? 4 : 5);
		}
	}
	/* last 24 h per minute: rms, max |err|, rate */
	wpr(w, "],\"m0\":%u,\"min\":[", m_now - MIN_HIST + 1U);
	for (uint32_t m = m_now - MIN_HIST + 1U; m <= m_now; m++) {
		k_spinlock_key_t k = k_spin_lock(&hlock);
		struct min_slot ms = mins[m % MIN_HIST];

		k_spin_unlock(&hlock, k);
		if (m != m_now - MIN_HIST + 1U) {
			wput(w, ",", 1);
		}
		if (ms.minute == m && ms.n > 0U && now > 0) {
			wpr(w, "[%.1f,%.0f,%.1f", (double)sqrtf(ms.sum2 / ms.n), (double)ms.maxabs,
			    (double)ms.rate);
			if (ms.gn > 0U) {
				wpr(w, ",%.1f,%.1f", (double)(ms.used_sum / ms.gn),
				    (double)(ms.cno_sum / ms.gn));
			} else {
				wpr(w, ",null,null");
			}
			wpr(w, isnan(ms.temp) ? ",null]" : ",%.2f]", (double)ms.temp);
		} else if (ms.minute == m && (ms.gn > 0U || !isnan(ms.temp)) && now > 0) {
			wpr(w, ms.gn ? "[null,null,null,%.1f,%.1f" : "[null,null,null,null,null",
			    (double)(ms.gn ? ms.used_sum / ms.gn : 0.0f),
			    (double)(ms.gn ? ms.cno_sum / ms.gn : 0.0f));
			wpr(w, isnan(ms.temp) ? ",null]" : ",%.2f]", (double)ms.temp);
		} else {
			wput(w, "null", 4);
		}
	}
	wpr(w, "]}");
}

/* ---- HTTP ---- */
static void hdr(struct wbuf *w, const char *status, const char *type, const char *extra)
{
	wpr(w, "HTTP/1.1 %s\r\nContent-Type: %s\r\nCache-Control: no-store\r\n%s"
	    "Connection: close\r\n\r\n", status, type, extra);
}

static void serve(int fd)
{
	static struct wbuf w;
	char req[768];
	size_t n = 0;
	char *path, *end;
	struct zsock_timeval tv = {.tv_sec = 3};

	(void)zsock_setsockopt(fd, ZSOCK_SOL_SOCKET, ZSOCK_SO_RCVTIMEO, &tv, sizeof(tv));
	(void)zsock_setsockopt(fd, ZSOCK_SOL_SOCKET, ZSOCK_SO_SNDTIMEO, &tv, sizeof(tv));
	while (n < sizeof(req) - 1) {
		ssize_t r = zsock_recv(fd, req + n, sizeof(req) - 1 - n, 0);

		if (r <= 0) {
			break;
		}
		n += (size_t)r;
		req[n] = '\0';
		if (strstr(req, "\r\n\r\n") != NULL) {
			break;
		}
	}
	req[n] = '\0';
	w = (struct wbuf){.fd = fd};
	if (strncmp(req, "POST /survey/restart ", 21) == 0) {
		gnss_survey_restart();
		hdr(&w, "200 OK", "application/json", "");
		wpr(&w, "{\"ok\":true}");
		wflush(&w);
		return;
	}
	if (strncmp(req, "GET ", 4) != 0) {
		hdr(&w, "405 Method Not Allowed", "text/plain", "");
		wflush(&w);
		return;
	}
	path = req + 4;
	end = strpbrk(path, " ?\r\n");
	if (end != NULL) {
		*end = '\0';
	}
	if (strcmp(path, "/") == 0 || strcmp(path, "/index.html") == 0) {
		char extra[64];

		snprintk(extra, sizeof(extra), "Content-Encoding: gzip\r\nContent-Length: %u\r\n",
			 (unsigned int)sizeof(dashboard_gz));
		hdr(&w, "200 OK", "text/html; charset=utf-8", extra);
		wput(&w, dashboard_gz, sizeof(dashboard_gz));
	} else if (strcmp(path, "/metrics") == 0) {
		take_snap(&sn);
		hdr(&w, "200 OK", "text/plain; version=0.0.4", "");
		send_metrics(&w);
	} else if (strcmp(path, "/status.json") == 0) {
		take_snap(&sn);
		hdr(&w, "200 OK", "application/json", "");
		send_status(&w);
	} else if (strcmp(path, "/log") == 0) {
		hdr(&w, "200 OK", "text/plain; charset=utf-8", "");
		send_log(&w);
	} else if (strcmp(path, "/sky.json") == 0) {
		hdr(&w, "200 OK", "application/json", "");
		send_sky(&w);
	} else if (strcmp(path, "/history.json") == 0) {
		hdr(&w, "200 OK", "application/json", "");
		send_history(&w);
	} else {
		hdr(&w, "404 Not Found", "text/plain", "");
		wpr(&w, "not found\n");
	}
	wflush(&w);
}

static int listen_on(int family)
{
	int s = zsock_socket(family, NET_SOCK_STREAM, NET_IPPROTO_TCP);
	int one = 1;
	int ret;

	if (s < 0) {
		printk("web: socket(%d) failed %d\n", family, errno);
		return -1;
	}
	(void)zsock_setsockopt(s, ZSOCK_SOL_SOCKET, ZSOCK_SO_REUSEADDR, &one, sizeof(one));
	if (family == NET_AF_INET6) {
		struct net_sockaddr_in6 a = {.sin6_family = NET_AF_INET6,
					     .sin6_port = net_htons(HTTP_PORT)};

		(void)zsock_setsockopt(s, NET_IPPROTO_IPV6, ZSOCK_IPV6_V6ONLY, &one, sizeof(one));
		a.sin6_addr = net_in6addr_any;
		ret = zsock_bind(s, (struct net_sockaddr *)&a, sizeof(a));
	} else {
		struct net_sockaddr_in a = {.sin_family = NET_AF_INET,
					    .sin_port = net_htons(HTTP_PORT)};

		ret = zsock_bind(s, (struct net_sockaddr *)&a, sizeof(a));
	}
	if (ret < 0 || zsock_listen(s, 2) < 0) {
		printk("web: bind/listen(%d) failed %d\n", family, errno);
		zsock_close(s);
		return -1;
	}
	return s;
}

static void web_main(void)
{
	struct zsock_pollfd fds[2];
	int nfds = 0;

	fds[nfds].fd = listen_on(NET_AF_INET);
	if (fds[nfds].fd >= 0) {
		fds[nfds++].events = ZSOCK_POLLIN;
	}
	fds[nfds].fd = listen_on(NET_AF_INET6);
	if (fds[nfds].fd >= 0) {
		fds[nfds++].events = ZSOCK_POLLIN;
	}
	printk("web: HTTP on port %d (%d sockets), dashboard %u bytes gz\n", HTTP_PORT, nfds,
	       (unsigned int)sizeof(dashboard_gz));

	while (true) {
		hb_web++;
		if (zsock_poll(fds, nfds, 1000) <= 0) {
			continue;
		}
		for (int i = 0; i < nfds; i++) {
			if ((fds[i].revents & ZSOCK_POLLIN) != 0) {
				int c = zsock_accept(fds[i].fd, NULL, NULL);

				if (c >= 0) {
					serve(c);
					zsock_close(c);
				}
			}
		}
	}
}

K_THREAD_DEFINE(web_tid, 6144, web_main, NULL, NULL, NULL, 8, 0, 2000);
