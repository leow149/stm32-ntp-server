/* SPDX-License-Identifier: Apache-2.0 */
/* Prometheus text exposition (/metrics). */
#include <zephyr/kernel.h>
#include <zephyr/version.h>
#include <zephyr/net/net_pkt.h>
#include <zephyr/net_buf.h>
#include <math.h>

#include "web_priv.h"
#include "servo.h"
#include "fwupdate.h"
#include "health.h"

static void mh(struct wbuf *w, const char *name, const char *type, const char *help)
{
	wpr(w, "# HELP ntpnucleo_%s %s\n# TYPE ntpnucleo_%s %s\n", name, help, name, type);
}

static void send_tempco_metrics(struct wbuf *w)
{
	const struct tempco_info *t = &web_snap.tc;
	int64_t age_ms = web_snap.sv.last_pps_ms ? k_uptime_get() - web_snap.sv.last_pps_ms : -1;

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
	    (age_ms > PPS_LOST_MS && web_snap.ref.stratum == 1U) ? 1 : 0);
	if (age_ms > PPS_LOST_MS) {
		mh(w, "holdover_error_estimate_seconds", "gauge", "Estimated phase error in holdover");
		wpr(w, "ntpnucleo_holdover_error_estimate_seconds %.9f\n",
		    holdover_err_ns(age_ms) / 1e9);
	}
	if (web_snap.fb.have_bias) {
		mh(w, "upstream_bias_seconds", "gauge", "Learnt upstream offset vs GPS, removed in fallback");
		wpr(w, "ntpnucleo_upstream_bias_seconds %.9f\n", web_snap.fb.bias_ns / 1e9);
	}
}

static void send_gnss_metrics(struct wbuf *w)
{
	const struct gnss_info *g = &web_snap.g;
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
	wpr(w, "ntpnucleo_gnss_ubx_messages_total{msg=\"NAV-TIMEUTC\"} %u\n", g->nav_timeutc);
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
	if (g->tacc_ms != 0 && k_uptime_get() - g->tacc_ms < 5000 && g->tacc_valid) {
		mh(w, "gnss_time_accuracy_seconds", "gauge",
		   "Receiver's own time accuracy estimate (NAV-TIMEUTC tAcc)");
		wpr(w, "ntpnucleo_gnss_time_accuracy_seconds %.9f\n", (double)g->tacc_ns * 1e-9);
	}
	if (g->osnma_ms != 0 && k_uptime_get() - g->osnma_ms < 60000) {
		mh(w, "gnss_osnma_authenticated_svs", "gauge", "Galileo satellites authenticated by OSNMA");
		wpr(w, "ntpnucleo_gnss_osnma_authenticated_svs %u\n", g->osnma_auth_svs);
		mh(w, "gnss_osnma_keys_valid", "gauge", "OSNMA Merkle root and public key valid (0-2)");
		wpr(w, "ntpnucleo_gnss_osnma_keys_valid %u\n",
		    (unsigned)g->osnma_merkle_ok + (unsigned)g->osnma_pubkey_ok);
	}
	if (g->tt_ms != 0 && k_uptime_get() - g->tt_ms < 60000) {
		mh(w, "gnss_time_trusted", "gauge", "NAV-TIMETRUSTED trustedTimeValid");
		wpr(w, "ntpnucleo_gnss_time_trusted %u\n", g->tt_valid ? 1U : 0U);
	}
	mh(w, "gnss_dbd_saves_total", "counter", "Navigation database dumps saved to flash");
	wpr(w, "ntpnucleo_gnss_dbd_saves_total %u\n", g->dbd_saves);
	mh(w, "gnss_dbd_bytes", "gauge", "Size of the last saved navigation database dump");
	wpr(w, "ntpnucleo_gnss_dbd_bytes %u\n", g->dbd_bytes);
	mh(w, "gnss_dbd_restored_entries", "gauge", "Database entries accepted at the last restore");
	wpr(w, "ntpnucleo_gnss_dbd_restored_entries %u\n", g->dbd_restored);
	mh(w, "pps_qerr_seconds", "gauge", "TIM-TP quantisation error applied to the last PPS edge");
	wpr(w, "ntpnucleo_pps_qerr_seconds %.12f\n", (double)web_snap.sv.qerr_ns / 1e9);
	mh(w, "pps_qerr_applied_total", "counter", "PPS edges corrected by qErr");
	wpr(w, "ntpnucleo_pps_qerr_applied_total %u\n", web_snap.sv.qerr_applied);
	mh(w, "pps_qerr_missing_total", "counter", "PPS edges without a matching TIM-TP");
	wpr(w, "ntpnucleo_pps_qerr_missing_total %u\n", web_snap.sv.qerr_missing);
}

/* unused stack per thread (stacks are pre-filled, CONFIG_INIT_STACKS): the low-water mark */
static struct {
	const char *name;
	size_t unused, size;
} stk[40];
static int nstk;

static void stack_cb(const struct k_thread *t, void *user)
{
	size_t unused;

	ARG_UNUSED(user);
	if (nstk < (int)ARRAY_SIZE(stk) &&
	    k_thread_stack_space_get(t, &unused) == 0) {
		const char *n = k_thread_name_get((k_tid_t)t);

		stk[nstk].name = (n != NULL && n[0] != '\0') ? n : "unnamed";
		stk[nstk].unused = unused;
		stk[nstk].size = t->stack_info.size;
		nstk++;
	}
}

static void send_stack_metrics(struct wbuf *w)
{
	nstk = 0;
	/* unlocked: scanning the stacks takes a while; threads here are never deleted */
	k_thread_foreach_unlocked(stack_cb, NULL);
	mh(w, "thread_stack_unused_bytes", "gauge", "Stack never used since boot, per thread");
	for (int i = 0; i < nstk; i++) {
		wpr(w, "ntpnucleo_thread_stack_unused_bytes{thread=\"%s\"} %u\n", stk[i].name,
		    (unsigned int)stk[i].unused);
	}
	mh(w, "thread_stack_size_bytes", "gauge", "Stack size per thread");
	for (int i = 0; i < nstk; i++) {
		wpr(w, "ntpnucleo_thread_stack_size_bytes{thread=\"%s\"} %u\n", stk[i].name,
		    (unsigned int)stk[i].size);
	}
}

/* network packet/buffer pools: running out of RX ones drops frames ("Failed to obtain RX
 * buffer"); max_used is the high-water mark since boot */
static void send_pool_metrics(struct wbuf *w)
{
	struct k_mem_slab *rx, *tx;
	struct net_buf_pool *rxd, *txd;
	static const char *const name[4] = {"rx_pkt", "tx_pkt", "rx_buf", "tx_buf"};
	uint32_t fr[4], sz[4], mx[4];

	net_pkt_get_info(&rx, &tx, &rxd, &txd);
	fr[0] = k_mem_slab_num_free_get(rx);
	sz[0] = rx->info.num_blocks;
	mx[0] = k_mem_slab_max_used_get(rx);
	fr[1] = k_mem_slab_num_free_get(tx);
	sz[1] = tx->info.num_blocks;
	mx[1] = k_mem_slab_max_used_get(tx);
	fr[2] = (uint32_t)atomic_get(&rxd->avail_count);
	sz[2] = rxd->buf_count;
	mx[2] = rxd->max_used;
	fr[3] = (uint32_t)atomic_get(&txd->avail_count);
	sz[3] = txd->buf_count;
	mx[3] = txd->max_used;
	mh(w, "net_pool_free", "gauge", "Free network packets/buffers per pool");
	for (int i = 0; i < 4; i++) {
		wpr(w, "ntpnucleo_net_pool_free{pool=\"%s\"} %u\n", name[i], fr[i]);
	}
	mh(w, "net_pool_size", "gauge", "Network packets/buffers per pool");
	for (int i = 0; i < 4; i++) {
		wpr(w, "ntpnucleo_net_pool_size{pool=\"%s\"} %u\n", name[i], sz[i]);
	}
	mh(w, "net_pool_max_used", "gauge", "Most network packets/buffers in use at once since boot");
	for (int i = 0; i < 4; i++) {
		wpr(w, "ntpnucleo_net_pool_max_used{pool=\"%s\"} %u\n", name[i], mx[i]);
	}
}

void send_metrics(struct wbuf *w)
{
	struct snap *s = &web_snap;
	int active = 0;

	mh(w, "build_info", "gauge", "Firmware build");
	wpr(w, "ntpnucleo_build_info{zephyr=\"%s\",built=\"%s %s\",image=\"%s\"} 1\n",
	    KERNEL_VERSION_STRING, __DATE__, __TIME__, fwupdate_image());
	mh(w, "uptime_seconds", "gauge", "Seconds since boot");
	wpr(w, "ntpnucleo_uptime_seconds %lld\n", s->uptime_s);
	send_stack_metrics(w);
	send_pool_metrics(w);
	mh(w, "reset_cause", "gauge", "hwinfo reset cause bits of the last reset");
	wpr(w, "ntpnucleo_reset_cause %u\n", health_reset_cause());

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
	wpr(w, "ntpnucleo_clock_stepped %d\n", web_snap.sv.stepped ? 1 : 0);
	mh(w, "clock_steps_total", "counter", "Clock steps since boot");
	wpr(w, "ntpnucleo_clock_steps_total %u\n", web_snap.sv.steps);
	mh(w, "clock_phase_jumps_total", "counter", "Phase jumps (20 us .. 0.5 ms) since boot");
	wpr(w, "ntpnucleo_clock_phase_jumps_total %u\n", web_snap.sv.jumps);
	mh(w, "pps_outliers_total", "counter", "PPS seconds dropped as outliers (inconsistent single seconds)");
	wpr(w, "ntpnucleo_pps_outliers_total %u\n", web_snap.sv.outliers);
	mh(w, "pps_rx_invalid_total", "counter", "PPS seconds ignored because the receiver time was not valid");
	wpr(w, "ntpnucleo_pps_rx_invalid_total %u\n", web_snap.sv.rx_invalid);
	mh(w, "pps_offset_seconds", "gauge", "Last PPS phase error (clock - GPS)");
	wpr(w, "ntpnucleo_pps_offset_seconds %.9f\n", web_snap.sv.last_err_ns / 1e9);
	if (s->have_min) {
		mh(w, "pps_rms_offset_seconds", "gauge", "RMS PPS error over the last full minute");
		wpr(w, "ntpnucleo_pps_rms_offset_seconds %.9f\n", (double)s->min_rms / 1e9);
		mh(w, "pps_max_abs_offset_seconds", "gauge", "Max |PPS error| over the last full minute");
		wpr(w, "ntpnucleo_pps_max_abs_offset_seconds %.9f\n", (double)s->min_max / 1e9);
	}
	mh(w, "pps_age_seconds", "gauge", "Seconds since the last disciplined PPS (-1 never)");
	wpr(w, "ntpnucleo_pps_age_seconds %.1f\n", s->pps_age_ms < 0 ? -1.0 : s->pps_age_ms / 1e3);
	mh(w, "pps_locked_seconds", "gauge", "Consecutive disciplined seconds");
	wpr(w, "ntpnucleo_pps_locked_seconds %u\n", web_snap.sv.locked_n);
	mh(w, "frequency_ppb", "gauge", "Rate correction applied to the PTP clock");
	wpr(w, "ntpnucleo_frequency_ppb %.1f\n", web_snap.sv.rate_ppb);
	mh(w, "crystal_offset_ppm", "gauge", "Measured HSE crystal offset");
	wpr(w, "ntpnucleo_crystal_offset_ppm %.3f\n", web_snap.sv.xtal_ppm);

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
	mh(w, "ntp_late_tx_timestamps_total", "counter",
	   "Basic-mode replies stamped in the Ethernet driver right before DMA (should follow tx)");
	wpr(w, "ntpnucleo_ntp_late_tx_timestamps_total %u\n", s->nc.late_ts);
	mh(w, "ntp_tx_residual_over_1ms_total", "counter",
	   "Replies whose HW TX timestamp was more than 1 ms off the written one");
	wpr(w, "ntpnucleo_ntp_tx_residual_over_1ms_total %u\n", s->nc.tx_res_big);
	mh(w, "ntp_ratelimited_total", "counter", "Requests dropped by the per-client rate limit");
	wpr(w, "ntpnucleo_ntp_ratelimited_total %u\n", s->nc.ratelimited);
	mh(w, "ntp_no_dst_total", "counter",
	   "IPv6 requests without pktinfo: reply source left to address selection");
	wpr(w, "ntpnucleo_ntp_no_dst_total %u\n", s->nc.no_dst);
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
	wpr(w, "ntpnucleo_fallback_active %d\n", web_snap.fb.active ? 1 : 0);
	mh(w, "upstream_servers", "gauge", "Servers in the last combined upstream estimate");
	wpr(w, "ntpnucleo_upstream_servers %u\n", web_snap.fb.nservers);
	if (web_snap.fb.nservers > 0U) {
		mh(w, "upstream_offset_seconds", "gauge",
		   "Combined upstream offset (upstream - our clock); GPS vs NTP while PPS is good");
		wpr(w, "ntpnucleo_upstream_offset_seconds %.9f\n", web_snap.fb.offset_ns / 1e9);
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

