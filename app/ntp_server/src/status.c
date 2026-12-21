/* SPDX-License-Identifier: Apache-2.0 */
/* JSON status page, sky view and the console log endpoint. */
#include <zephyr/kernel.h>
#include <zephyr/net/net_if.h>
#include <zephyr/version.h>
#include <math.h>

#include "web_priv.h"
#include "servo.h"
#include "fwupdate.h"
#include "health.h"
#include "netlog.h"
#include "storage.h"

static void send_gnss_json(struct wbuf *w)
{
	const struct gnss_info *g = &web_snap.g;

	wpr(w, "\"rx\":{\"ver\":\"%s\",\"fw\":\"%s\",\"cfg_ok\":%s,\"acks\":%u,\"naks\":%u,"
	    "\"ubx\":%u,\"ubx_bad\":%u,\"overrun\":%u,\"tim_tp\":%u,\"nav_sat\":%u,"
	    "\"mon_rf\":%u,\"sec_sig\":%u,\"tim_svin\":%u,\"nav_timeutc\":%u,\"other\":%u,\"last_other\":\"%04x\"},",
	    g->ver, g->fwver, g->tx_ok ? "true" : "false", g->acks, g->naks, g->ubx_frames,
	    g->ubx_bad, g->rx_overrun, g->tim_tp, g->nav_sat, g->mon_rf, g->sec_sig, g->tim_svin,
	    g->nav_timeutc, g->ubx_other, g->last_other);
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
	if (g->osnma_ms != 0 && k_uptime_get() - g->osnma_ms < 60000) {
		wpr(w, "\"osnma\":{\"enabled\":%s,\"svs\":%u,\"auth_svs\":%u,\"timing\":%u,"
		    "\"nma\":%u,\"tesla\":%u,\"merkle_root\":%s,\"pubkey\":%s},",
		    g->osnma_en ? "true" : "false", g->osnma_nsv, g->osnma_auth_svs,
		    g->osnma_tim_result, g->osnma_nma_status, g->osnma_tesla,
		    g->osnma_merkle_ok ? "true" : "false", g->osnma_pubkey_ok ? "true" : "false");
	}
	if (g->tt_ms != 0 && k_uptime_get() - g->tt_ms < 60000) {
		wpr(w, "\"trusted\":{\"valid\":%s,\"tacc_ms\":%u},", g->tt_valid ? "true" : "false",
		    g->tt_tacc_ms);
	}
	{
		bool fresh = g->tacc_ms != 0 && k_uptime_get() - g->tacc_ms < 5000 && g->tacc_valid;

		/* -1: no valid NAV-TIMEUTC in the last 5 s */
		wpr(w, "\"tacc_ns\":%lld,", fresh ? (long long)g->tacc_ns : -1LL);
	}
	wpr(w, "\"dbd\":{\"entries\":%u,\"bytes\":%u,\"saved_ago_s\":%lld,\"saves\":%u,"
	    "\"restores\":%u,\"restored\":%u,\"rejected\":%u,\"scratch\":\"%s\"},",
	    g->dbd_entries, g->dbd_bytes,
	    g->dbd_saved_ms ? (long long)((k_uptime_get() - g->dbd_saved_ms) / 1000) : -1LL,
	    g->dbd_saves, g->dbd_restores, g->dbd_restored, g->dbd_rejected,
	    storage_scratch_state());
	wpr(w, "\"qerr\":{\"last_ns\":%.3f,\"applied\":%u,\"missing\":%u,\"tow_mismatch\":%u,"
	    "\"rms_used\":%.1f,\"rms_plus\":%.1f,\"rms_minus\":%.1f}",
	    (double)web_snap.sv.qerr_ns, web_snap.sv.qerr_applied, web_snap.sv.qerr_missing, web_snap.sv.tow_mismatch,
	    (double)web_snap.sv.rms_used, (double)web_snap.sv.rms_plus, (double)web_snap.sv.rms_minus);
}

static void send_tempco_json(struct wbuf *w)
{
	const struct tempco_info *t = &web_snap.tc;
	int64_t age_ms = web_snap.sv.last_pps_ms ? k_uptime_get() - web_snap.sv.last_pps_ms : -1;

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
	wpr(w, web_snap.fb.have_bias ? "%lld" : "null", (long long)web_snap.fb.bias_ns);
	wpr(w, "},");
}

void send_log(struct wbuf *w)
{
	char buf[256];
	uint32_t pos, end = netlog_span(&pos);

	while (pos != end) {
		size_t n = netlog_read_at(pos, buf, MIN(sizeof(buf), (size_t)(end - pos)));

		if (n == 0U) {
			break;
		}
		wput(w, buf, n);
		pos += (uint32_t)n;
	}
}

void send_sky(struct wbuf *w)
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
void send_status(struct wbuf *w)
{
	struct snap *s = &web_snap;
	struct net_if *iface = net_if_get_default();
	struct net_in_addr *a4 = net_if_ipv4_get_global_addr(iface, NET_ADDR_PREFERRED);
	struct net_if_ipv6 *ip6 = iface ? iface->config.ip.ipv6 : NULL;
	char buf[ADDR_STR_LEN];
	bool first = true;

	wpr(w, "{\"now\":%lld,\"uptime_s\":%lld,\"reset_cause\":%u,\"zephyr\":\"%s\","
	    "\"image\":\"%s\",\"outliers\":%u,\"rx_invalid\":%u,",
	    s->now_unix, s->uptime_s, health_reset_cause(), KERNEL_VERSION_STRING, fwupdate_image(),
	    web_snap.sv.outliers, web_snap.sv.rx_invalid);
	wpr(w, "\"ref\":{\"sync\":%s,\"stratum\":%u,\"refid\":\"%s\",\"li\":%u,\"disp_us\":%u},",
	    s->ref.sync ? "true" : "false", s->ref.stratum, s->refid, s->ref.li, s->ref.disp_us);
	wpr(w, "\"servo\":{\"stepped\":%s,\"locked_s\":%u,\"err_ns\":%lld,\"rate_ppb\":%.1f,"
	    "\"xtal_ppm\":%.3f,\"pps_age_ms\":%lld,\"steps\":%u,\"jumps\":%u,",
	    web_snap.sv.stepped ? "true" : "false", web_snap.sv.locked_n, (long long)web_snap.sv.last_err_ns,
	    web_snap.sv.rate_ppb, web_snap.sv.xtal_ppm, s->pps_age_ms, web_snap.sv.steps, web_snap.sv.jumps);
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
	    "\"tx_res_rms_ns\":%.0f,\"tx_res_max_ns\":%d,\"late_ts\":%u,\"tx_res_big\":%u,"
	    "\"ratelimited\":%u,\"no_dst\":%u},",
	    s->nc.rx, s->nc.tx, s->nc.bad, s->nc.unsync, s->nc.rx_hw, s->nc.rx_sw, s->nc.tx_hw,
	    s->nc.xleave, s->nc.xleave_nots, s->nc.tx_corr_ns, (double)s->nc.tx_res_rms_ns,
	    s->nc.tx_res_max_ns, s->nc.late_ts, s->nc.tx_res_big, s->nc.ratelimited, s->nc.no_dst);
	send_tempco_json(w);
	wpr(w, "\"fallback\":{\"active\":%s,\"nservers\":%u,\"offset_ns\":%lld,\"stratum\":%u,"
	    "\"age_s\":%lld,\"leap\":%u},",
	    web_snap.fb.active ? "true" : "false", web_snap.fb.nservers, (long long)web_snap.fb.offset_ns, web_snap.fb.stratum,
	    web_snap.fb.updated_ms ? (k_uptime_get() - web_snap.fb.updated_ms) / 1000 : -1LL, web_snap.fb.leap);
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

