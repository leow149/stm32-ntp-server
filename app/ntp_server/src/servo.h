/* SPDX-License-Identifier: Apache-2.0 */
/* PI servo disciplining the PTP clock to the GPS PPS, and the state it publishes. */
#ifndef SERVO_H_
#define SERVO_H_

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
	uint32_t outliers;      /* PPS seconds dropped as outliers */
	uint32_t rx_invalid;    /* PPS seconds ignored: receiver time not valid (gate below) */
	float qerr_ns;          /* TIM-TP quantisation error applied to the last PPS */
	uint32_t qerr_applied, qerr_missing, tow_mismatch;
	float rms_used, rms_plus, rms_minus; /* last stats window: err as used, err +/- qErr */
	uint8_t pending;        /* consecutive seconds disagreeing with the clock (step pending) */
};

/* consistent copy of the state, published by the servo thread once per second */
void servo_get(struct servo_state *out);

#define PPS_LOST_MS 30000   /* PPS older than this: holdover */

void servo_start(void);

#endif /* SERVO_H_ */
