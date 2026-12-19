/* History rings (1 s PPS error, last hour; per-minute stats, last 24 h) and their JSON writer. */
#include <zephyr/kernel.h>
#include <math.h>

#include "history.h"
#include "web_priv.h"
#include "servo.h"

#define SEC_HIST   3600      /* 1 s PPS error, last hour */
#define MIN_HIST   1440      /* per-minute stats, last 24 h */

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

bool hist_last_minute(float *rms, float *max)
{
	bool have;
	uint32_t m = (uint32_t)(servo.ref_sec / 60U) - 1U;
	k_spinlock_key_t k = k_spin_lock(&hlock);
	struct min_slot ms = mins[m % MIN_HIST];

	k_spin_unlock(&hlock, k);
	have = ms.minute == m && ms.n > 0U;
	*rms = have ? sqrtf(ms.sum2 / ms.n) : 0.0f;
	*max = ms.maxabs;
	return have;
}

void send_history(struct wbuf *w)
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

