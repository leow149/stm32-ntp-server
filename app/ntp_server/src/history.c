/* SPDX-License-Identifier: Apache-2.0 */
/* History rings (1 s PPS error, last hour; per-minute stats, last 24 h) and their JSON writer.
 * Keyed on the PTP clock (UTC), so holdover and fallback periods are recorded too.
 */
#include <zephyr/kernel.h>
#include <math.h>
#include <stdlib.h>

#include "history.h"
#include "web_priv.h"
#include "timebase.h"

#define SEC_HIST   3600      /* 1 s PPS error, last hour */
#define MIN_HIST   1440      /* per-minute stats, last 24 h */
#define NO_ERR     INT16_MIN /* 1 s ring: no PPS in that second */
#define NO_TEMP    INT16_MIN
#define CLOCK_SET_S 1577836800LL /* 2020-01-01: the PTP clock holds UTC */
#define BLK        64        /* entries copied per lock in send_history */

struct min_slot {            /* 24 bytes */
	uint32_t minute;         /* unix minute, 0 = empty */
	float sum2;              /* sum of err^2, ns^2 */
	float rate;              /* last rate, ppb */
	uint16_t maxabs;         /* max |err|, ns (clamped) */
	uint16_t used_sum;       /* NAV-SAT samples: sum of satellites used */
	uint16_t cno_sum10;      /* ... sum of mean C/N0, 0.1 dB-Hz */
	int16_t temp_c100;       /* mean die temperature, 0.01 degC, NO_TEMP if none */
	uint8_t n;               /* PPS samples */
	uint8_t gn;              /* NAV-SAT samples */
};
BUILD_ASSERT(sizeof(struct min_slot) == 24);

static int16_t sec_err[SEC_HIST];
static int64_t sec_last;     /* newest second written to sec_err */
static struct min_slot mins[MIN_HIST];
static struct k_spinlock hlock;

static int64_t clock_s(void)
{
	int64_t s = timebase_now_ns() / NSEC_PER_SEC;

	return s > CLOCK_SET_S ? s : 0;
}

static struct min_slot *slot(uint32_t m)
{
	struct min_slot *ms = &mins[m % MIN_HIST];

	if (ms->minute != m) {
		*ms = (struct min_slot){.minute = m, .temp_c100 = NO_TEMP};
	}
	return ms;
}

/* called once a minute, for the minute that just ended */
void hist_temp(float temp_c)
{
	int64_t now = clock_s();

	if (now == 0 || isnan(temp_c)) {
		return;
	}
	K_SPINLOCK(&hlock) {
		slot((uint32_t)(now / 60) - 1U)->temp_c100 =
			(int16_t)CLAMP(lroundf(temp_c * 100.0f), INT16_MIN + 1, INT16_MAX);
	}
}

void hist_gnss(int used, float cno_mean)
{
	int64_t now = clock_s();

	if (now == 0) {
		return;
	}
	K_SPINLOCK(&hlock) {
		struct min_slot *ms = slot((uint32_t)(now / 60));

		if (ms->gn < UINT8_MAX) {
			ms->gn++;
			ms->used_sum += (uint16_t)CLAMP(used, 0, 255);
			ms->cno_sum10 += (uint16_t)CLAMP(lroundf(cno_mean * 10.0f), 0, 999);
		}
	}
}

void hist_pps(uint64_t sec, int64_t err_ns, double rate_ppb)
{
	K_SPINLOCK(&hlock) {
		struct min_slot *ms = slot((uint32_t)(sec / 60U));

		/* first sample since boot: everything before it is a gap, not 0 ns */
		if (sec_last == 0) {
			for (int i = 0; i < SEC_HIST; i++) {
				sec_err[i] = NO_ERR;
			}
		}
		/* mark skipped seconds as gaps (at most one ring's worth) */
		if (sec_last != 0 && (int64_t)sec > sec_last) {
			for (int64_t t = MAX(sec_last + 1, (int64_t)sec - SEC_HIST + 1);
			     t < (int64_t)sec; t++) {
				sec_err[t % SEC_HIST] = NO_ERR;
			}
		}
		if ((int64_t)sec >= sec_last) {
			sec_last = (int64_t)sec;
		}
		sec_err[sec % SEC_HIST] = (int16_t)CLAMP(err_ns, INT16_MIN + 1, INT16_MAX);
		if (ms->n < UINT8_MAX) {
			ms->n++;
			ms->sum2 += (float)err_ns * (float)err_ns;
		}
		ms->maxabs = (uint16_t)MAX(ms->maxabs, MIN(llabs(err_ns), UINT16_MAX));
		ms->rate = (float)rate_ppb;
	}
}

bool hist_last_minute(float *rms, float *max)
{
	struct min_slot ms;
	uint32_t m = (uint32_t)(clock_s() / 60) - 1U;
	bool have;

	K_SPINLOCK(&hlock) {
		ms = mins[m % MIN_HIST];
	}
	have = clock_s() != 0 && ms.minute == m && ms.n > 0U;
	*rms = have ? sqrtf(ms.sum2 / ms.n) : 0.0f;
	*max = ms.maxabs;
	return have;
}

void send_history(struct wbuf *w)
{
	static int16_t eb[BLK];          /* web thread only */
	static struct min_slot mb[BLK];
	int64_t now = clock_s();
	int64_t t0 = now - SEC_HIST + 1, last;
	uint32_t m_now = (uint32_t)(now / 60), m0 = m_now - MIN_HIST + 1U;

	if (now == 0) { /* clock not set yet: nothing recorded (and t0 would index below 0) */
		wpr(w, "{\"t0\":0,\"err\":[],\"m0\":0,\"min\":[]}");
		return;
	}

	/* last hour of 1 s errors, null for gaps */
	wpr(w, "{\"t0\":%lld,\"err\":[", t0);
	for (int64_t b = t0; b <= now; b += BLK) {
		int cnt = (int)MIN((int64_t)BLK, now - b + 1);

		K_SPINLOCK(&hlock) {
			last = sec_last;
			for (int i = 0; i < cnt; i++) {
				eb[i] = sec_err[(b + i) % SEC_HIST];
			}
		}
		for (int i = 0; i < cnt; i++) {
			int64_t t = b + i;
			bool ok = now != 0 && t <= last && t > last - SEC_HIST && eb[i] != NO_ERR;
			const char *sep = t == t0 ? "" : ",";

			if (ok) {
				wpr(w, "%s%d", sep, eb[i]);
			} else {
				wpr(w, "%snull", sep);
			}
		}
	}
	/* last 24 h per minute: rms, max |err|, rate, sats used, C/N0, temperature */
	wpr(w, "],\"m0\":%u,\"min\":[", m0);
	for (uint32_t b = m0; b <= m_now; b += BLK) {
		int cnt = (int)MIN(BLK, m_now - b + 1U);

		K_SPINLOCK(&hlock) {
			for (int i = 0; i < cnt; i++) {
				mb[i] = mins[(b + i) % MIN_HIST];
			}
		}
		for (int i = 0; i < cnt; i++) {
			const struct min_slot *ms = &mb[i];
			bool mine = now != 0 && ms->minute == b + i;
			bool has_t = ms->temp_c100 != NO_TEMP;

			if (b + i != m0) {
				wput(w, ",", 1);
			}
			if (!mine || (ms->n == 0U && ms->gn == 0U && !has_t)) {
				wput(w, "null", 4);
				continue;
			}
			if (ms->n > 0U) {
				wpr(w, "[%.1f,%u,%.1f", (double)sqrtf(ms->sum2 / ms->n), ms->maxabs,
				    (double)ms->rate);
			} else {
				wput(w, "[null,null,null", 15);
			}
			if (ms->gn > 0U) {
				wpr(w, ",%.1f,%.1f", (double)ms->used_sum / ms->gn,
				    (double)ms->cno_sum10 / 10.0 / ms->gn);
			} else {
				wput(w, ",null,null", 10);
			}
			if (has_t) {
				wpr(w, ",%.2f]", ms->temp_c100 / 100.0);
			} else {
				wput(w, ",null]", 6);
			}
		}
	}
	wpr(w, "]}");
}
