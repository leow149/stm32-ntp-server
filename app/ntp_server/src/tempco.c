/*
 * Crystal temperature model for holdover.
 *
 * While the PPS servo is locked, every minute contributes one sample (mean die temperature,
 * mean frequency correction of the servo's integrator). The model is a quadratic in
 * (T - 40 C), fitted by exponentially weighted least squares (time constant 3 days, so it
 * follows crystal aging) with a ridge towards a prior: the model saved in flash, or for the
 * very first start a flat line with a strongly damped quadratic term.
 *
 * Without PPS the servo steers the frequency from this model, and the NTP server keeps
 * announcing stratum 1 as long as the estimated phase error stays below HOLDOVER_ERR_MAX_NS.
 * The die sensor is in the STM32, the crystal is on the ST-LINK part of the board: same PCB,
 * so the die temperature is a (slightly lagging) proxy for the crystal temperature.
 */
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/sensor.h>
#include <string.h>
#include <math.h>

#include "tempco.h"
#include "servo.h"
#include "upstream.h"
#include "storage.h"
#include "history.h"
#include "health.h"

#define T0_C        40.0
#define TAU_MIN     4320.0     /* forgetting time constant: 3 days of minute samples */
#define SAVE_MIN    60U        /* save the model hourly (updates reboot the board) */
#define MIN_PPS     45U        /* locked PPS needed for a minute sample */
#define TRAINED_N   60.0       /* effective samples before the model is trusted */
#define SIGMA_UNTRAINED_PPB 200.0
#define SIGMA_MIN_PPB 5.0

static const struct device *const dts = DEVICE_DT_GET(DT_NODELABEL(digi_die_temp));

static struct k_spinlock lock;
static double S[3][3], B[3];   /* decayed sums of x x^T and x y */
static double prior[3], ridge[3];
static double theta[3];
static double neff;            /* decayed sample count */
static double resid2 = -1.0;   /* EWMA of squared prediction error (ppb^2) */
static bool loaded;
static volatile float temp_c = NAN;
static double pps_sum;
static uint32_t pps_n;

struct tco_rec {
	float th[3];
	float resid_ppb;
	uint32_t n;
};
BUILD_ASSERT(sizeof(struct tco_rec) == STORAGE_DATA_LEN);

static void feat(double t, double x[3])
{
	double d = t - T0_C;

	x[0] = 1.0;
	x[1] = d;
	x[2] = d * d;
}

static double predict_at(double t)
{
	double x[3];

	feat(t, x);
	return theta[0] + theta[1] * x[1] + theta[2] * x[2];
}

/* theta = (S + R)^-1 (B + R prior), 3x3 Gauss-Jordan with partial pivoting */
static void solve(void)
{
	double a[3][4];

	for (int i = 0; i < 3; i++) {
		for (int j = 0; j < 3; j++) {
			a[i][j] = S[i][j] + (i == j ? ridge[i] : 0.0);
		}
		a[i][3] = B[i] + ridge[i] * prior[i];
	}
	for (int c = 0; c < 3; c++) {
		int p = c;

		for (int r = c + 1; r < 3; r++) {
			if (fabs(a[r][c]) > fabs(a[p][c])) {
				p = r;
			}
		}
		if (fabs(a[p][c]) < 1e-12) {
			return; /* singular: keep the old model */
		}
		for (int j = 0; j < 4; j++) {
			double t = a[c][j];

			a[c][j] = a[p][j];
			a[p][j] = t;
		}
		for (int r = 0; r < 3; r++) {
			if (r != c) {
				double f = a[r][c] / a[c][c];

				for (int j = c; j < 4; j++) {
					a[r][j] -= f * a[c][j];
				}
			}
		}
	}
	for (int i = 0; i < 3; i++) {
		theta[i] = a[i][3] / a[i][i];
	}
}

static void add_sample(double t, double y)
{
	double x[3], lam = exp(-1.0 / TAU_MIN);
	k_spinlock_key_t k = k_spin_lock(&lock);

	if (neff >= 10.0 || loaded) { /* score the model on data it has not seen */
		double e = y - predict_at(t);

		resid2 = resid2 < 0.0 ? e * e : 0.95 * resid2 + 0.05 * e * e;
	}
	if (!loaded && neff == 0.0) {
		prior[0] = y; /* first start: flat line at the first measured frequency */
	}
	feat(t, x);
	for (int i = 0; i < 3; i++) {
		for (int j = 0; j < 3; j++) {
			S[i][j] = lam * S[i][j] + x[i] * x[j];
		}
		B[i] = lam * B[i] + x[i] * y;
	}
	neff = lam * neff + 1.0;
	solve();
	k_spin_unlock(&lock, k);
}

void tempco_add_pps(double freq_ppb, uint32_t locked_n)
{
	if (locked_n < 300U) {
		return; /* servo still settling after boot or a step */
	}
	k_spinlock_key_t k = k_spin_lock(&lock);

	pps_sum += freq_ppb;
	pps_n++;
	k_spin_unlock(&lock, k);
}

bool tempco_predict(double *freq_ppb)
{
	float t = temp_c;
	bool ok;
	k_spinlock_key_t k = k_spin_lock(&lock);

	ok = !isnan(t) && (loaded || neff >= 10.0);
	if (ok) {
		*freq_ppb = predict_at(t);
	}
	k_spin_unlock(&lock, k);
	return ok;
}

/* 1 sigma frequency error expected in holdover */
static double sigma_ppb(void)
{
	if (!(loaded || neff >= TRAINED_N) || resid2 < 0.0) {
		return SIGMA_UNTRAINED_PPB;
	}
	return MAX(2.0 * sqrt(resid2), SIGMA_MIN_PPB);
}

int64_t holdover_err_ns(int64_t age_ms)
{
	struct servo_state sv;

	servo_get(&sv);
	return llabs(sv.last_err_ns) + (int64_t)(sigma_ppb() * (double)age_ms / 1000.0);
}

bool holdover_ok(void)
{
	struct servo_state sv;

	servo_get(&sv);
	int64_t age_ms = k_uptime_get() - sv.last_pps_ms;

	return sv.stepped && sv.last_pps_ms != 0 && sv.locked_n >= 60U &&
	       holdover_err_ns(age_ms) < HOLDOVER_ERR_MAX_NS;
}

void tempco_get(struct tempco_info *o)
{
	k_spinlock_key_t k = k_spin_lock(&lock);

	o->temp_c = temp_c;
	for (int i = 0; i < 3; i++) {
		o->theta[i] = (float)theta[i];
	}
	o->neff = (float)neff;
	o->resid_ppb = resid2 < 0.0 ? -1.0f : (float)sqrt(resid2);
	o->loaded = loaded;
	k_spin_unlock(&lock, k);
	o->sigma_ppb = (float)sigma_ppb();
	o->predict_ok = tempco_predict(&o->predict_ppb);
}

static void save(void)
{
	struct tco_rec r;
	k_spinlock_key_t k = k_spin_lock(&lock);

	for (int i = 0; i < 3; i++) {
		r.th[i] = (float)theta[i];
	}
	r.resid_ppb = resid2 < 0.0 ? -1.0f : (float)sqrt(resid2);
	r.n = (uint32_t)neff;
	k_spin_unlock(&lock, k);
	printk("tempco: model saved (%d): %.1f %+.2f/C %+.3f/C^2 ppb, resid %.1f ppb\n",
	       storage_put(STORAGE_TEMPCO, &r), (double)r.th[0], (double)r.th[1],
	       (double)r.th[2], (double)r.resid_ppb);
}

static void tempco_main(void)
{
	struct tco_rec r;
	double tsum = 0.0;
	uint32_t tn = 0U, minutes = 0U;
	int64_t next = k_uptime_get() + 60000;

	/* prior: saved model, else a flat line with a damped quadratic term */
	ridge[0] = 1e-6;
	ridge[1] = 1.0;
	ridge[2] = 50.0;
	if (storage_get(STORAGE_TEMPCO, &r) == 0 && r.n > 0U) {
		for (int i = 0; i < 3; i++) {
			theta[i] = prior[i] = r.th[i];
		}
		ridge[0] = 30.0; /* about half an hour of data pulls it away */
		ridge[1] = 120.0;
		ridge[2] = 500.0;
		if (r.resid_ppb >= 0.0f) {
			resid2 = (double)r.resid_ppb * (double)r.resid_ppb;
		}
		loaded = true;
		printk("tempco: model from flash: %.1f %+.2f/C %+.3f/C^2 ppb at %.0f C, resid %.1f ppb\n",
		       (double)r.th[0], (double)r.th[1], (double)r.th[2], T0_C, (double)r.resid_ppb);
	}
	if (!device_is_ready(dts)) {
		printk("tempco: die temperature sensor not ready\n");
		return;
	}
	while (true) {
		health_beat(HB_TEMPCO);
		struct sensor_value v;

		k_sleep(K_SECONDS(1));
		if (sensor_sample_fetch(dts) == 0 &&
		    sensor_channel_get(dts, SENSOR_CHAN_DIE_TEMP, &v) == 0) {
			double t = sensor_value_to_double(&v);

			temp_c = isnan(temp_c) ? (float)t : (float)(0.9 * (double)temp_c + 0.1 * t);
			tsum += t;
			tn++;
		}
		if (k_uptime_get() < next) {
			continue;
		}
		next += 60000;

		k_spinlock_key_t k = k_spin_lock(&lock);
		double f = pps_n ? pps_sum / pps_n : 0.0;
		uint32_t n = pps_n;

		pps_sum = 0.0;
		pps_n = 0U;
		k_spin_unlock(&lock, k);
		if (tn > 0U) {
			double t = tsum / tn;

			hist_temp((float)t);
			if (n >= MIN_PPS) {
				add_sample(t, f);
				if (++minutes % SAVE_MIN == 0U) {
					save();
				}
			}
		}
		tsum = 0.0;
		tn = 0U;
	}
}
K_THREAD_DEFINE(tempco_tid, 2048, tempco_main, NULL, NULL, NULL, 9, 0, K_TICKS_FOREVER);

void tempco_start(void)
{
	k_thread_start(tempco_tid);
}
