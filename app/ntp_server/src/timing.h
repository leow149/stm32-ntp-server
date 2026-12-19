/* Shared state between the PPS servo and the NTP server. */
#ifndef TIMING_H_
#define TIMING_H_

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

struct servo_state {
	bool stepped;           /* PTP clock has been set to UTC */
	int64_t last_pps_ms;    /* k_uptime_get() at the last disciplined PPS */
	int64_t last_err_ns;    /* last PPS phase error */
	uint64_t ref_sec;       /* UTC second of the last disciplined PPS */
	double rate_ppb;        /* current rate correction */
	uint32_t locked_n;      /* consecutive disciplined seconds */
	double xtal_ppm;        /* measured crystal offset */
	uint32_t steps, jumps;  /* clock steps and phase jumps since boot */
	uint32_t outliers;      /* PPS seconds dropped as outliers */
	float qerr_ns;          /* TIM-TP quantisation error applied to the last PPS */
	uint32_t qerr_applied, qerr_missing, tow_mismatch;
	float rms_used, rms_plus, rms_minus; /* last stats window: err as used, err +/- qErr */
};

extern volatile struct servo_state servo;

/* NTP upstream (fallback reference when PPS is lost, monitor otherwise) */
struct fallback_state {
	bool active;            /* currently steering the PTP clock */
	uint8_t nservers;       /* servers in the last combined estimate */
	uint8_t stratum;        /* stratum to announce while active */
	uint32_t refid;         /* IPv4 of the selected upstream, network order */
	int64_t offset_ns;      /* combined upstream offset (upstream - ours) */
	int64_t updated_ms;     /* k_uptime_get() of the last combined estimate */
	uint32_t disp_us;       /* root dispersion to announce while active */
	uint8_t leap;           /* 0 none, 1 insert, 2 delete (upstream majority) */
	int64_t bias_ns;        /* learnt upstream offset while GPS is good (path asymmetry) */
	bool have_bias;
};

extern volatile struct fallback_state fb;

#define PPS_LOST_MS 30000   /* PPS older than this: holdover */
#define HOLDOVER_ERR_MAX_NS 200000LL /* stay stratum 1 in holdover up to this estimated error */

/* crystal temperature model and holdover (tempco.c) */
struct tempco_info {
	float temp_c, theta[3], neff, resid_ppb, sigma_ppb;
	double predict_ppb;
	bool loaded, predict_ok;
};
void tempco_add_pps(double freq_ppb);
bool tempco_predict(double *freq_ppb);
float tempco_temp(void);
void tempco_get(struct tempco_info *o);
int64_t holdover_err_ns(int64_t age_ms);
bool holdover_ok(void);
void hist_temp(float temp_c);
size_t netlog_read(char *out, size_t max);
extern char fw_image[40];   /* MCUboot image version and slot */

int32_t ntp_tx_corr_ns(void);

/* Reference the NTP server currently announces (ntp.c) */
struct ref_info {
	bool sync;
	uint8_t stratum;
	uint8_t li;
	uint32_t refid;    /* network order */
	uint32_t disp_us;
};
void ntp_select_ref(struct ref_info *r);

struct ntp_counters {
	uint32_t rx, tx, bad, unsync, rx_hw, rx_sw, tx_hw;
	uint32_t xleave;        /* interleaved responses */
	uint32_t xleave_nots;   /* interleaved request, no HW TX timestamp: answered basic */
	int32_t tx_corr_ns;
	float tx_res_rms_ns;    /* last 60 s window */
	int32_t tx_res_max_ns;
};
void ntp_get_counters(struct ntp_counters *c);

#define ADDR_STR_LEN 48
struct ntp_client_info {
	char addr[ADDR_STR_LEN];
	uint32_t req, xl;
	uint32_t age_s;
};
int ntp_get_clients(struct ntp_client_info *c, int max);

/* upstream.c */
struct up_info {
	const char *name;
	char addr[ADDR_STR_LEN];
	bool have_addr;
	uint8_t n, stratum, li;
	int64_t off_ns, dly_ns;  /* best (minimum-delay) sample */
	int32_t age_s;           /* since last good reply, -1 never */
};
int upstream_get(struct up_info *o, int max);

/* servo.c */
void gps_get(int *fix, int *sats, uint32_t *lines, uint32_t *bad);

/* web.c: history recorder, called by the servo for each disciplined PPS */
void hist_pps(uint64_t sec, int64_t err_ns, double rate_ppb);
void hist_gnss(int used, float cno_mean);

/* u-blox receiver (gnss.c) */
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
};
void gnss_get(struct gnss_info *out);
void gnss_sky_get(uint8_t *cno, uint32_t *n);
int gnss_qerr_for(uint32_t edge_ms, int32_t *qerr_ps, uint32_t *tow_ms);
void gnss_survey_restart(void);
uint32_t tp_tow_offset_s(void);
void nmea_parse(const char *s);

/* persistent records (storage.c), 20 bytes each */
#define STORAGE_DATA_LEN 20
#define STORAGE_POS    1   /* surveyed antenna position */
#define STORAGE_TEMPCO 2   /* crystal temperature model */
int storage_iid_get(uint8_t *secret, size_t len);
int storage_get(uint8_t type, void *data);
int storage_put(uint8_t type, const void *data);

/* main.c */
extern uint32_t boot_reset_cause;

/* thread heartbeats, checked by the watchdog feeder in main.c */
extern volatile uint32_t hb_servo, hb_ntp, hb_up, hb_web, hb_gnss;

#endif /* TIMING_H_ */
