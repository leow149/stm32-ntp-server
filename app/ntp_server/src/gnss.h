/* SPDX-License-Identifier: Apache-2.0 */
/* u-blox NEO-F10T receiver: UBX decoding, sky view, qErr, survey-in/fixed position. */
#ifndef GNSS_H_
#define GNSS_H_

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#define GNSS_MAXSV 48
/* Survey-in before fixed-position mode. The F10T's survey accuracy is the spread of the
 * single fixes (tens of metres at a window), not the accuracy of the mean, so the duration
 * is the real criterion; 24 h of fixes average to a few metres (~10 ns of constant offset).
 */
#define SVIN_MIN_DUR_S 86400U
#define SVIN_ACC_01MM  500000U  /* 50 m */
#define SKY_AZ 36   /* 10 degree azimuth cells */
#define SKY_EL 9    /* 10 degree elevation cells */
struct gnss_sv {
	uint8_t gnss, sv, cno, used;
	int8_t elev;
	int16_t azim;
};
struct gnss_info {
	char ver[32], fwver[32];
	bool tx_ok;
	uint32_t ubx_frames, ubx_bad, ubx_other, rx_overrun, acks, naks;
	uint16_t last_other;
	uint32_t tim_tp, nav_sat, mon_rf, sec_sig, tim_svin;
	uint8_t tp_flags;
	int nsv, used, cno_max;
	float cno_mean_used;
	int64_t sat_ms;
	struct gnss_sv sv[GNSS_MAXSV];
	bool have_rf, have_sec;
	int rf_jam, rf_ant, rf_antpwr, rf_noise, rf_agc, rf_cw;
	int sec_ver, sec_jam, sec_spf;
	int tmode;                 /* 0 off, 1 survey-in, 2 fixed position */
	uint32_t svin_dur, svin_obs;
	int32_t svin_x, svin_y, svin_z; /* ECEF cm, internal only (never published) */
	float svin_acc_m;
	bool svin_valid, svin_active;
	float fixed_acc_m;
	uint32_t fixed_dur_s;
	uint32_t nav_timeutc;
	uint32_t tacc_ns;          /* receiver's time accuracy estimate (NAV-TIMEUTC) */
	bool tacc_valid;           /* validTOW and validUTC set */
	int64_t tacc_ms;           /* uptime of the last NAV-TIMEUTC, 0 = never */
	/* Galileo OSNMA (SEC-OSNMA, TIM 3.02; layout as in pyubx2) */
	int64_t osnma_ms;          /* uptime of the last SEC-OSNMA, 0 = never */
	bool osnma_en, osnma_merkle_ok, osnma_pubkey_ok;
	uint8_t osnma_nsv, osnma_auth_svs, osnma_tim_result, osnma_nma_status, osnma_tesla;
	/* trusted time (NAV-TIMETRUSTED, TIM 3.02) */
	int64_t tt_ms;             /* uptime of the last NAV-TIMETRUSTED, 0 = never */
	bool tt_valid;
	uint32_t tt_tacc_ms;       /* propTAcc, ms */
	/* navigation database backup (gnss_dbd.c) */
	uint32_t dbd_entries, dbd_bytes; /* last saved dump */
	int64_t dbd_saved_ms;      /* uptime of the last save, 0 = none this boot */
	uint32_t dbd_saves, dbd_restores;
	uint32_t dbd_restored, dbd_rejected; /* entries of the last restore */
};
void gnss_get(struct gnss_info *out);
/* the receiver reports valid UTC (NAV-TIMEUTC validTOW+validUTC, at most 2.5 s old) with a
 * time accuracy below max_tacc_ns; *tacc_ns gets the reported accuracy (UINT32_MAX if none)
 */
bool gnss_time_ok(uint32_t max_tacc_ns, uint32_t *tacc_ns);
void gnss_sky_get(uint8_t *cno, uint32_t *n);
int gnss_qerr_for(uint32_t edge_ms, int32_t *qerr_ps, uint32_t *tow_ms);
void gnss_survey_restart(void);
/* next leap second from NAV-TIMELS: +1/-1/0 and seconds until it; false if unknown */
bool gnss_leap(int8_t *change, int32_t *to_event_s);
uint32_t tp_tow_offset_s(void);
void gnss_start(void);

/* network UART bridge (uart_bridge.c): raw access to the module */
void gnss_tap_enable(bool on);                  /* copy every received byte to the tap */
uint32_t gnss_tap_get(uint8_t *buf, uint32_t max);
uint32_t gnss_tap_overruns(void);
void gnss_uart_write(const uint8_t *buf, size_t len);
int gnss_uart_set_baud(uint32_t baud);
uint32_t gnss_uart_baud(void);
/* stop/resume this firmware's own module traffic (configuration, database backup);
 * true once the configuration thread has stopped; resuming configures the module again
 */
bool gnss_bridge_pause(bool on);

#endif /* GNSS_H_ */
