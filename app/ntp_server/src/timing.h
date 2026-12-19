/* Shared state between the PPS servo and the NTP server. */
#ifndef TIMING_H_
#define TIMING_H_

#include <stdint.h>
#include <stdbool.h>

struct servo_state {
	bool stepped;           /* PTP clock has been set to UTC */
	int64_t last_pps_ms;    /* k_uptime_get() at the last disciplined PPS */
	int64_t last_err_ns;    /* last PPS phase error */
	uint64_t ref_sec;       /* UTC second of the last disciplined PPS */
	double rate_ppb;        /* current rate correction */
	uint32_t locked_n;      /* consecutive disciplined seconds */
	double xtal_ppm;        /* measured crystal offset */
	uint32_t steps, jumps;  /* clock steps and phase jumps since boot */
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
};

extern volatile struct fallback_state fb;

#define PPS_LOST_MS 30000   /* PPS older than this: NTP fallback may take over */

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

/* main.c */
extern uint32_t boot_reset_cause;

/* thread heartbeats, checked by the watchdog feeder in main.c */
extern volatile uint32_t hb_servo, hb_ntp, hb_up, hb_web;

#endif /* TIMING_H_ */
