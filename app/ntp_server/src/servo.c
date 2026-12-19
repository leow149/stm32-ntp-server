/*
 * GPS-disciplined PTP hardware clock on NUCLEO-H723ZG.
 * F10T NMEA on LPUART1 (D0/D1), TIMEPULSE on PA3 (A0) -> TIM2_CH4 capture (275 MHz).
 * The ETH PTP clock (UTC, 4 ns steps) is stepped to GPS time once, then held on the
 * PPS edge by a PI loop on its addend (rate) register.
 */
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/ptp_clock.h>
#include <zephyr/sys/timeutil.h>
#include <zephyr/irq.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>
#include <stm32_ll_bus.h>
#include <stm32_ll_gpio.h>

#include "timing.h"

volatile struct servo_state servo;
volatile uint32_t hb_servo;

#define TIM_HZ      275000000U
#define NS_PER_TICK (1e9 / TIM_HZ)
#define STEP_NS     500000LL  /* step instead of slew above 0.5 ms */
#define SLEW_NS     20000LL   /* one-off phase jump above 20 us */
#define KP          0.3       /* ppb per ns of error */
#define KI          0.03      /* ppb per ns per second */
/* TIM-TP qErr correction: err_used = err_raw + QERR_SIGN * qErr. The sign was checked
 * empirically (the shadow RMS of err +/- qErr printed every minute must be larger than the
 * RMS of err as used).
 */
#define QERR_SIGN   (+1)
#define QERR_MAX_PS 50000

static const struct device *const ptp = DEVICE_DT_GET(DT_NODELABEL(ptp_clock));
static const struct gpio_dt_spec led = GPIO_DT_SPEC_GET(DT_ALIAS(led0), gpios);

/* ---- PPS capture ---- */
struct pps_evt {
	uint32_t cap;
	uint32_t c1, c2;
	uint32_t s, ns;
	uint32_t ms;
};
K_MSGQ_DEFINE(pps_q, sizeof(struct pps_evt), 4, 4);

static void tim2_isr(const void *arg)
{
	struct pps_evt e;
	uint32_t s2;

	ARG_UNUSED(arg);
	if ((TIM2->SR & TIM_SR_CC4IF) == 0U) {
		TIM2->SR = 0U;
		return;
	}
	e.cap = TIM2->CCR4;
	e.ms = k_uptime_get_32();
	e.c1 = TIM2->CNT;
	e.s = ETH->MACSTSR;
	e.ns = ETH->MACSTNR;
	s2 = ETH->MACSTSR;
	e.c2 = TIM2->CNT;
	if (s2 != e.s) { /* second rolled over between reads */
		e.s = s2;
		e.ns = ETH->MACSTNR;
		e.c2 = TIM2->CNT;
	}
	(void)k_msgq_put(&pps_q, &e, K_NO_WAIT);
}

static void pps_capture_init(void)
{
	LL_AHB4_GRP1_EnableClock(LL_AHB4_GRP1_PERIPH_GPIOA);
	LL_GPIO_SetPinMode(GPIOA, LL_GPIO_PIN_3, LL_GPIO_MODE_ALTERNATE);
	LL_GPIO_SetAFPin_0_7(GPIOA, LL_GPIO_PIN_3, LL_GPIO_AF_1);
	/* no pull: on the F10T board TIMEPULSE doubles as SAFEBOOT_N */
	LL_GPIO_SetPinPull(GPIOA, LL_GPIO_PIN_3, LL_GPIO_PULL_NO);

	LL_APB1_GRP1_EnableClock(LL_APB1_GRP1_PERIPH_TIM2);
	TIM2->CR1 = 0U;
	TIM2->PSC = 0U;
	TIM2->ARR = 0xFFFFFFFFU;
	TIM2->CCMR2 = (1U << TIM_CCMR2_CC4S_Pos) | (2U << TIM_CCMR2_IC4F_Pos);
	TIM2->CCER = TIM_CCER_CC4E;
	TIM2->EGR = TIM_EGR_UG;
	TIM2->SR = 0U;
	TIM2->DIER = TIM_DIER_CC4IE;
	IRQ_CONNECT(TIM2_IRQn, 0, tim2_isr, NULL, 0);
	irq_enable(TIM2_IRQn);
	TIM2->CR1 = TIM_CR1_CEN;
}

/* ---- NMEA ---- */
K_SEM_DEFINE(rmc_sem, 0, 1);
static volatile int64_t rmc_epoch; /* UTC seconds of the latest valid RMC */
static volatile int gps_fix, gps_sats;
static uint32_t nmea_lines, nmea_bad;

void gps_get(int *fix, int *sats, uint32_t *lines, uint32_t *bad)
{
	*fix = gps_fix;
	*sats = gps_sats;
	*lines = nmea_lines;
	*bad = nmea_bad;
}

static bool nmea_ok(const char *s)
{
	uint8_t x = 0U;
	const char *p = s + 1;

	while (*p != '\0' && *p != '*') {
		x ^= (uint8_t)*p++;
	}
	return (*p == '*') && (strtoul(p + 1, NULL, 16) == x);
}

static const char *field(const char *s, int idx)
{
	while (idx-- > 0) {
		s = strchr(s, ',');
		if (s == NULL) {
			return "";
		}
		s++;
	}
	return s;
}

static int dd(const char *p)
{
	return (p[0] - '0') * 10 + (p[1] - '0');
}

void nmea_parse(const char *s)
{
	nmea_lines++;
	if (!nmea_ok(s)) {
		nmea_bad++;
		return;
	}
	if (strncmp(s + 3, "RMC", 3) == 0) {
		const char *t = field(s, 1), *v = field(s, 2), *d = field(s, 9);
		struct tm tm = {0};

		if (*v != 'A' || strlen(t) < 6 || strlen(d) < 6) {
			return;
		}
		tm.tm_hour = dd(t);
		tm.tm_min = dd(t + 2);
		tm.tm_sec = dd(t + 4);
		tm.tm_mday = dd(d);
		tm.tm_mon = dd(d + 2) - 1;
		tm.tm_year = dd(d + 4) + 100;
		rmc_epoch = timeutil_timegm64(&tm);
		k_sem_give(&rmc_sem);
	} else if (strncmp(s + 3, "GGA", 3) == 0) {
		gps_fix = atoi(field(s, 6));
		gps_sats = atoi(field(s, 7));
	}
}

/* ---- servo ---- */
static double integ_ppb; /* integral term, starts at the measured crystal offset */

static int set_rate(double ppb)
{
	return ptp_clock_rate_adjust(ptp, 1.0 + ppb * 1e-9);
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

	printk("\n=== servo: PTP clock disciplined to GPS PPS (KP %.3f, KI %.4f) ===\n", KP, KI);
	gpio_pin_configure_dt(&led, GPIO_OUTPUT_INACTIVE);
	if (!device_is_ready(ptp)) {
		printk("GPS UART or PTP clock not ready\n");
		return;
	}
	pps_capture_init();

	while (true) {
		int64_t edge_ns, err;
		double ppm = 0.0, rate;

		hb_servo++;
		if (k_msgq_get(&pps_q, &e, K_SECONDS(3)) != 0) {
			double f;

			have_prev = false;
			/* holdover: steer the frequency from the temperature model (the NTP
			 * fallback steers instead once the holdover error estimate is too big)
			 */
			if (stepped && !fb.active && tempco_predict(&f)) {
				integ_ppb = f;
				set_rate(f);
				servo.rate_ppb = f;
			}
			printk("no PPS | fix=%d sats=%d | holdover %s, est. error %lld us\n",
			       gps_fix, gps_sats, holdover_ok() ? "ok" : "expired",
			       (long long)(servo.last_pps_ms ?
				holdover_err_ns(k_uptime_get() - servo.last_pps_ms) / 1000 : -1));
			continue;
		}
		cnt++;
		gpio_pin_toggle_dt(&led);

		/* quantisation error of this edge (TIM-TP arrived during the previous second) */
		int32_t q_ps = 0;
		uint32_t tow_ms = 0U;
		bool have_q = gnss_qerr_for(e.ms, &q_ps, &tow_ms) && q_ps > -QERR_MAX_PS &&
			      q_ps < QERR_MAX_PS;
		double q_ns = have_q ? q_ps / 1000.0 : 0.0;
		if (have_prev) {
			ppm = ((double)(e.cap - prev_cap) - TIM_HZ) / TIM_HZ * 1e6;
		}
		prev_cap = e.cap;
		have_prev = true;

		/* PTP time at the PPS edge: latched time minus edge-to-read delay */
		edge_ns = (int64_t)e.s * NSEC_PER_SEC + e.ns -
			  (int64_t)llround((((double)e.c1 + e.c2) / 2.0 - e.cap) * NS_PER_TICK);

		/* label: the RMC for this epoch arrives within ~0.5 s after the edge.
		 * Needed for the initial step; afterwards only the fractional second
		 * matters, so the loop keeps running through short fix losses.
		 */
		k_sem_reset(&rmc_sem);
		bool have_rmc = (k_sem_take(&rmc_sem, K_MSEC(900)) == 0);

		if (have_rmc) {
			err = edge_ns - rmc_epoch * NSEC_PER_SEC;
		} else if (stepped) {
			err = edge_ns % NSEC_PER_SEC;
			if (err > NSEC_PER_SEC / 2) {
				err -= NSEC_PER_SEC;
			}
		} else {
			printk("PPS %u: waiting for valid RMC (fix=%d sats=%d)\n", cnt, gps_fix,
			       gps_sats);
			continue;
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
			struct net_ptp_time now;
			int64_t now_ns;

			ptp_clock_get(ptp, &now);
			now_ns = (int64_t)now.second * NSEC_PER_SEC + now.nanosecond - err;
			now.second = (uint64_t)(now_ns / NSEC_PER_SEC);
			now.nanosecond = (uint32_t)(now_ns % NSEC_PER_SEC);
			ptp_clock_set(ptp, &now);
			set_rate(integ_ppb);
			stepped = true;
			locked_n = 0U;
			servo.stepped = true;
			servo.locked_n = 0U;
			servo.steps++;
			printk("PPS %u: STEP by %lld ns to %lld (UTC), rate %+.1f ppb\n", cnt,
			       (long long)-err, (long long)rmc_epoch, integ_ppb);
			continue;
		}
		if (llabs(err) > SLEW_NS) {
			ptp_clock_adjust(ptp, (int)-err);
			servo.jumps++;
			printk("PPS %u: phase jump %lld ns\n", cnt, (long long)-err);
			continue;
		}

		if (fb.active) { /* PPS back after NTP fallback: continue from its rate */
			integ_ppb = servo.rate_ppb;
			fb.active = false;
			printk("PPS %u: PPS back, NTP fallback off\n", cnt);
		}
		integ_ppb -= KI * (double)err;
		rate = integ_ppb - KP * (double)err;
		set_rate(rate);

		locked_n++;
		tempco_add_pps(integ_ppb);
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
		if (locked_n <= 10U || locked_n % 10U == 0U || llabs(err) > 200)
		printk("PPS %u: err %+6lld ns  rate %+9.1f ppb  xtal %+.3f ppm  fix=%d sats=%d%s\n",
		       cnt, (long long)err, rate, ppm, gps_fix, gps_sats, have_rmc ? "" : " (no RMC)");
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

K_THREAD_DEFINE(servo_tid, 4096, servo_main, NULL, NULL, NULL, 2, 0, 0);
