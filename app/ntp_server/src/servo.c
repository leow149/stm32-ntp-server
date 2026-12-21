/* SPDX-License-Identifier: Apache-2.0 */
/*
 * GPS-disciplined PTP hardware clock on NUCLEO-H723ZG.
 * F10T NMEA on LPUART1 (D0/D1), TIMEPULSE on PA3 (A0) -> TIM2_CH4 capture (275 MHz).
 * The ETH PTP clock (UTC, 4 ns steps) is stepped to GPS time once, then held on the
 * PPS edge by a PI loop on its addend (rate) register.
 */
#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/sys/timeutil.h>
#include <math.h>
#include <stdlib.h>

#include "servo.h"
#include "health.h"
#include "timebase.h"
#include "pps.h"
#include "nmea.h"
#include "gnss.h"
#include "tempco.h"
#include "upstream.h"
#include "history.h"

/* the servo thread works on 'servo' (no other writer) and publishes a copy each second */
static struct servo_state servo, shared;
static struct k_spinlock slock;

void servo_get(struct servo_state *out)
{
	K_SPINLOCK(&slock) {
		*out = shared;
	}
}

static void publish(void)
{
	K_SPINLOCK(&slock) {
		shared = servo;
	}
}

#define TIM_HZ      275000000U
#define NS_PER_TICK (1e9 / TIM_HZ)
#define STEP_NS     500000LL  /* step instead of slew above 0.5 ms */
#define SLEW_NS     20000LL   /* one-off phase jump above 20 us */
/* A pulse is used (to set, step or steer the clock) only while the receiver itself reports
 * valid UTC with an accuracy below this. After a power cut the F10T got the time from the
 * Nucleo (database restore, +/-100 ms) and emitted pulses off by up to 0.5 s before it had
 * GNSS time; two runs of 3 "consistent" seconds stepped the clock by -172 and +118 ms
 * (2026-12-21). GPS-only on TIM 3.02 reports about 4.4 us, so the limit is not tighter.
 */
#define RX_TACC_MAX_NS 100000U
#define KP          0.3       /* ppb per ns of error */
#define KI          0.03      /* ppb per ns per second */
/* TIM-TP qErr correction: err_used = err_raw + QERR_SIGN * qErr. The sign was checked
 * empirically (the shadow RMS of err +/- qErr printed every minute must be larger than the
 * RMS of err as used).
 */
#define QERR_SIGN   (+1)
#define QERR_MAX_PS 50000



/* ---- servo ---- */
static double integ_ppb; /* integral term, starts at the measured crystal offset */

static int set_rate(double ppb)
{
	return timebase_set_rate(ppb);
}

/* no usable PPS: steer the frequency from the temperature model (the NTP fallback steers
 * instead once the holdover error estimate is too big)
 */
static void holdover_steer(bool stepped, const struct fallback_state *fbs)
{
	double f;

	if (stepped && !fbs->active && tempco_predict(&f)) {
		integ_ppb = f;
		set_rate(f);
		servo.rate_ppb = f;
	}
}

static void servo_main(void)
{
	struct pps_evt e;
	uint32_t prev_cap = 0U;
	bool have_prev = false, stepped = false, have_rate = false;
	uint32_t locked_n = 0U, cnt = 0U;
	double sum2 = 0.0, maxabs = 0.0;
	double w_u = 0.0, w_p = 0.0, w_m = 0.0; /* 60 s window: err used, +q, -q */
	uint32_t w_n = 0U;
	int64_t pend_err = 0; /* candidate step/jump: needs 3 consistent seconds */
	uint32_t pend_n = 0U;
	bool took_over = false; /* rate taken over from the NTP fallback */

	printk("\n=== servo: PTP clock disciplined to GPS PPS (KP %.3f, KI %.4f) ===\n", KP, KI);
	if (!timebase_ready()) {
		printk("GPS UART or PTP clock not ready\n");
		return;
	}
	pps_init();

	/* 'continue' runs publish(): every path through the loop publishes its state */
	for (;; servo.pending = (uint8_t)MIN(pend_n, 255U), publish()) {
		int64_t edge_ns, err;
		double ppm = 0.0, rate;
		struct fallback_state fbs;

		health_beat(HB_SERVO);
		upstream_get_state(&fbs);
		if (!fbs.active) {
			took_over = false;
		}
		if (pps_get(&e, K_SECONDS(3)) != 0) {
			have_prev = false;
			pend_n = 0U;
			holdover_steer(stepped, &fbs);
			printk("no PPS | fix=%d sats=%d | holdover %s, est. error %lld us\n",
			       nmea_fix(), nmea_sats(), holdover_ok() ? "ok" : "expired",
			       (long long)(servo.last_pps_ms ?
				holdover_err_ns(k_uptime_get() - servo.last_pps_ms) / 1000 : -1));
			continue;
		}
		cnt++;

		/* quantisation error of this edge (TIM-TP arrived during the previous second) */
		int32_t q_ps = 0;
		uint32_t tow_ms = 0U;
		bool have_q = gnss_qerr_for(e.ms, &q_ps, &tow_ms) && q_ps > -QERR_MAX_PS &&
			      q_ps < QERR_MAX_PS;
		double q_ns = have_q ? q_ps / 1000.0 : 0.0;
		if (have_prev) {
			/* whole seconds since the previous edge (a missed pulse makes it 2..15) */
			uint32_t d = e.cap - prev_cap;
			uint32_t k = (uint32_t)lround((double)d / TIM_HZ);

			if (k >= 1U && k <= 15U) {
				ppm = ((double)d - (double)k * TIM_HZ) / ((double)k * TIM_HZ) * 1e6;
			}
		}
		prev_cap = e.cap;
		have_prev = true;

		/* PTP time at the PPS edge: latched time minus edge-to-read delay */
		edge_ns = (int64_t)e.s * NSEC_PER_SEC + e.ns -
			  (int64_t)llround(((double)(int32_t)(e.c1 - e.cap) +
					    (double)(int32_t)(e.c2 - e.cap)) / 2.0 * NS_PER_TICK);

		/* label: the RMC for this epoch arrives within ~0.5 s after the edge.
		 * Needed for the initial step; afterwards only the fractional second
		 * matters, so the loop keeps running through short fix losses.
		 */
		nmea_rmc_flush();
		bool have_rmc = (nmea_rmc_wait(K_MSEC(900)) == 0);

		if (have_rmc) {
			err = edge_ns - nmea_rmc_epoch() * NSEC_PER_SEC;
		} else if (stepped) {
			err = edge_ns % NSEC_PER_SEC;
			if (err > NSEC_PER_SEC / 2) {
				err -= NSEC_PER_SEC;
			}
		} else {
			printk("PPS %u: waiting for valid RMC (fix=%d sats=%d)\n", cnt, nmea_fix(),
			       nmea_sats());
			continue;
		}
		{
			uint32_t tacc;

			if (!gnss_time_ok(RX_TACC_MAX_NS, &tacc)) {
				pend_n = 0U;
				if (servo.rx_invalid++ % 30U == 0U) {
					printk("PPS %u: receiver time not valid (tAcc %lld ns): pulse "
					       "ignored (%u so far)\n", cnt,
					       tacc == UINT32_MAX ? -1LL : (long long)tacc,
					       servo.rx_invalid);
				}
				holdover_steer(stepped, &fbs);
				continue;
			}
		}
		if (have_q) {
			err += (int64_t)llround(QERR_SIGN * q_ns);
			servo.qerr_ns = (float)q_ns;
			servo.qerr_applied++;
			/* TIM-TP must describe this edge: its time of week (GPS/Galileo/BeiDou
			 * time or UTC) has to match this second
			 */
			if (stepped) {
				int64_t utc = (edge_ns - err + NSEC_PER_SEC / 2) / NSEC_PER_SEC;
				uint32_t ref = tp_tow_offset_s();
				if ((uint32_t)((tow_ms / 1000U) % 60U) != (uint32_t)((utc + ref) % 60)) {
					servo.tow_mismatch++;
				}
			}
		} else if (stepped) {
			servo.qerr_missing++;
		}
		if (!have_rate && ppm != 0.0 && fabs(ppm) < 100.0) {
			integ_ppb = -ppm * 1000.0; /* PTP runs off the same crystal */
			set_rate(integ_ppb);
			have_rate = true;
		}

		/* Once stepped, a step or phase jump needs 3 consecutive seconds that agree within
		 * 1 ms: a single mislabelled second (NMEA lost while a flash erase stalls the CPU,
		 * garbled RMC) is dropped instead of stepping the clock by a second.
		 */
		if (stepped && llabs(err) > SLEW_NS) {
			if (pend_n > 0U && llabs(err - pend_err) < 1000000) {
				pend_n++;
			} else {
				pend_n = 1U;
			}
			pend_err = err;
			if (pend_n < 3U) {
				servo.outliers++;
				printk("PPS %u: outlier %lld ns ignored (%u/3)\n", cnt, (long long)err,
				       pend_n);
				continue;
			}
		} else {
			pend_n = 0U;
		}

		if (!stepped || llabs(err) > STEP_NS) {
			pend_n = 0U;
			timebase_step(-err);
			set_rate(integ_ppb);
			stepped = true;
			locked_n = 0U;
			servo.stepped = true;
			servo.locked_n = 0U;
			servo.steps++;
			printk("PPS %u: STEP by %lld ns to %lld (UTC), rate %+.1f ppb\n", cnt,
			       (long long)-err, (long long)nmea_rmc_epoch(), integ_ppb);
			continue;
		}
		if (llabs(err) > SLEW_NS) {
			pend_n = 0U;
			timebase_step(-err);
			servo.jumps++;
			printk("PPS %u: phase jump %lld ns\n", cnt, (long long)-err);
			continue;
		}

		if (fbs.active && !took_over) {
			/* PPS back while the NTP fallback steers: continue from its rate (the
			 * fallback sees the fresh PPS and stops steering at its next poll)
			 */
			integ_ppb = timebase_rate_ppb();
			took_over = true;
			printk("PPS %u: PPS back, taking over from the NTP fallback\n", cnt);
		}
		integ_ppb -= KI * (double)err;
		rate = integ_ppb - KP * (double)err;
		set_rate(rate);

		locked_n++;
		tempco_add_pps(integ_ppb, locked_n);
		servo.last_err_ns = err;
		servo.rate_ppb = rate;
		servo.ref_sec = (uint64_t)((edge_ns - err + NSEC_PER_SEC / 2) / NSEC_PER_SEC);
		servo.locked_n = locked_n;
		servo.last_pps_ms = k_uptime_get();
		servo.xtal_ppm = ppm;
		hist_pps(servo.ref_sec, err, rate);
		if (locked_n > 60U) { /* stats after settling */
			sum2 += (double)err * err;
			if (fabs((double)err) > maxabs) {
				maxabs = fabs((double)err);
			}
			if (have_q) {
				w_u += (double)err * err;
				w_p += ((double)err + q_ns) * ((double)err + q_ns);
				w_m += ((double)err - q_ns) * ((double)err - q_ns);
				w_n++;
			}
		}
		/* the console is a polled 115200 Bd UART: every line blocks this thread ~8 ms */
		if (locked_n <= 10U || locked_n % 60U == 0U || llabs(err) > 200)
		printk("PPS %u: err %+6lld ns  rate %+9.1f ppb  xtal %+.3f ppm  fix=%d sats=%d%s\n",
		       cnt, (long long)err, rate, ppm, nmea_fix(), nmea_sats(), have_rmc ? "" : " (no RMC)");
		if (locked_n > 60U && (locked_n - 60U) % 60U == 0U) {
			printk("--- last %u s locked: rms err %.1f ns, max |err| %.0f ns\n",
			       locked_n - 60U, sqrt(sum2 / (locked_n - 60U)), maxabs);
			if (w_n > 0U) {
				servo.rms_used = (float)sqrt(w_u / w_n);
				servo.rms_plus = (float)sqrt(w_p / w_n);
				servo.rms_minus = (float)sqrt(w_m / w_n);
				printk("--- qErr: rms used %.1f, +q %.1f, -q %.1f ns (n %u, missing %u, "
				       "tow mismatch %u)\n", (double)servo.rms_used, (double)servo.rms_plus,
				       (double)servo.rms_minus, w_n, servo.qerr_missing,
				       servo.tow_mismatch);
			}
			w_u = w_p = w_m = 0.0;
			w_n = 0U;
		}
	}
}

K_THREAD_DEFINE(servo_tid, 4096, servo_main, NULL, NULL, NULL, 2, 0, K_TICKS_FOREVER);

void servo_start(void)
{
	k_thread_start(servo_tid);
}
