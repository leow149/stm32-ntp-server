/* SPDX-License-Identifier: Apache-2.0 */
/*
 * NTP upstream client: monitors GPS time against public servers, steers the PTP
 * clock when PPS is lost, forwards upstream leap-second warnings and executes the
 * leap at UTC midnight.
 */
#include <zephyr/kernel.h>
#include <zephyr/net/socket.h>
#include <zephyr/sys/byteorder.h>
#include <string.h>
#include <stdlib.h>
#include <time.h>

#include "upstream.h"
#include "ntp.h"
#include "servo.h"
#include "tempco.h"
#include "timebase.h"
#include "health.h"

#define POLL_S          64
#define RESOLVE_EVERY   16        /* polls between DNS refreshes */
#define NSAMP           8         /* samples kept per server, best by delay */
#define MAX_SRV         6
#define STEP_NS         128000000LL
#define KP_F            (1.0 / (8.0 * POLL_S))   /* remove offset over ~8 polls */
#define KI_F            (KP_F / 16.0)

static const char *const names[] = {
	"ptbtime1.ptb.de", "ptbtime2.ptb.de", "ptbtime3.ptb.de", "de.pool.ntp.org",
};

struct srv {
	const char *name;
	struct net_sockaddr_in addr;
	bool have_addr;
	int64_t off[NSAMP], dly[NSAMP];
	uint32_t seq[NSAMP];    /* sample number, to use each sample for steering only once */
	uint32_t nseq, used_seq;
	uint32_t root_dly_us;   /* the server's own root delay */
	uint8_t n, idx, stratum, li;
	uint32_t gen;           /* timebase_steps() the samples were measured under */
	bool ok;                /* last query answered (for logging changes) */
	int64_t last_ok_ms;
};

static struct fallback_state fb, fb_shared; /* fb: upstream thread only */
static struct k_spinlock fblock;
static bool fb_stepped; /* the fallback has set the clock itself (GPS may never have) */
static int64_t fb_span_ns; /* spread of the servers' offsets (max - min) */

void upstream_get_state(struct fallback_state *out)
{
	K_SPINLOCK(&fblock) {
		*out = fb_shared;
	}
}

static void fb_publish(void)
{
	K_SPINLOCK(&fblock) {
		fb_shared = fb;
	}
}
static struct srv srvs[MAX_SRV];
static int nsrv;
static double fb_integ;
static atomic_t last_reply_s;  /* uptime in s of the last good reply, 0 never */
static int64_t fresh_off;      /* median over servers with a sample not yet steered on */
static int fresh_cnt;

int64_t upstream_last_reply_ms(void)
{
	return (int64_t)(uint32_t)atomic_get(&last_reply_s) * 1000;
}

static K_MUTEX_DEFINE(srv_lock); /* srvs[]/nsrv: written by the upstream thread */

/* DNS takes seconds: resolve into a copy, swap it in under the lock */
static void resolve_all(void)
{
	static struct srv rs[MAX_SRV]; /* upstream thread only */
	int rn = 0;

	k_mutex_lock(&srv_lock, K_FOREVER);
	memcpy(rs, srvs, sizeof(rs));
	k_mutex_unlock(&srv_lock);
	for (size_t i = 0; i < ARRAY_SIZE(names) && rn < MAX_SRV; i++) {
		struct zsock_addrinfo hints = {.ai_family = NET_AF_INET,
					       .ai_socktype = NET_SOCK_DGRAM};
		struct zsock_addrinfo *res = NULL, *ai;
		int take = (strstr(names[i], "pool") != NULL) ? 2 : 1;

		int ret = zsock_getaddrinfo(names[i], "123", &hints, &res);

		if (ret != 0) {
			printk("upstream: cannot resolve %s (%d, errno %d)\n", names[i], ret, errno);
			continue;
		}
		for (ai = res; ai != NULL && take > 0 && rn < MAX_SRV; ai = ai->ai_next, take--) {
			struct srv *s = &rs[rn++];
			struct net_sockaddr_in *sin = (struct net_sockaddr_in *)ai->ai_addr;

			if (!s->have_addr || s->addr.sin_addr.s_addr != sin->sin_addr.s_addr) {
				memset(s, 0, sizeof(*s));
				memcpy(&s->addr, sin, sizeof(s->addr));
				s->have_addr = true;
			}
			s->name = names[i];
		}
		zsock_freeaddrinfo(res);
	}
	k_mutex_lock(&srv_lock, K_FOREVER);
	memcpy(srvs, rs, sizeof(rs));
	nsrv = rn;
	k_mutex_unlock(&srv_lock);
}

/* One request/response exchange; returns 0 and fills offset/delay on success. */
static int query(int sock, struct srv *s)
{
	uint8_t pkt[48] = {0x23}; /* LI 0, VN 4, mode 3 */
	uint8_t rsp[48 + 64];
	uint8_t cbuf[NET_CMSG_SPACE(sizeof(struct net_ptp_time))];
	struct net_iovec iov = {.iov_base = rsp, .iov_len = sizeof(rsp)};
	struct net_msghdr msg = {.msg_iov = &iov, .msg_iovlen = 1,
				 .msg_control = cbuf, .msg_controllen = sizeof(cbuf)};
	struct zsock_pollfd pfd = {.fd = sock, .events = ZSOCK_POLLIN};
	struct net_cmsghdr *cm;
	int64_t t1, t2, t3, t4 = 0;
	uint64_t t1_ntp;
	ssize_t n;

	/* drain stale replies */
	while (zsock_recv(sock, rsp, sizeof(rsp), ZSOCK_MSG_DONTWAIT) > 0) {
	}
	/* a clock step (PPS logic, phase jump or the fallback itself) between t1 and t4 makes
	 * the sample meaningless; samples from before a step refer to the old clock
	 * (2026-12-21: samples from before a PPS step were combined after it: a -291 ms step)
	 */
	uint32_t gen = timebase_steps();

	t1 = timebase_now_ns() + ntp_tx_corr_ns();
	t1_ntp = timebase_ntp_from_ns(t1);
	sys_put_be64(t1_ntp, &pkt[40]);
	if (zsock_sendto(sock, pkt, sizeof(pkt), 0, (struct net_sockaddr *)&s->addr,
			 sizeof(s->addr)) != sizeof(pkt)) {
		return -EIO;
	}
	if (zsock_poll(&pfd, 1, 1000) <= 0) {
		return -ETIMEDOUT;
	}
	memset(cbuf, 0, sizeof(cbuf)); /* cmsg goes into the first slot with cmsg_len 0 */
	n = zsock_recvmsg(sock, &msg, 0);
	for (cm = NET_CMSG_FIRSTHDR(&msg); cm != NULL; cm = NET_CMSG_NXTHDR(&msg, cm)) {
		if (cm->cmsg_level == ZSOCK_SOL_SOCKET && cm->cmsg_type == ZSOCK_SO_TIMESTAMPING) {
			struct net_ptp_time ts;

			memcpy(&ts, NET_CMSG_DATA(cm), sizeof(ts));
			if (ts.second != UINT64_MAX && ts.second != 0U) {
				t4 = (int64_t)ts.second * NSEC_PER_SEC + ts.nanosecond;
			}
		}
	}
	if (t4 == 0) {
		t4 = timebase_now_ns();
	}
	if (n < 48 || (rsp[0] & 0x7) != 4 || rsp[1] == 0U || rsp[1] > 15U ||
	    (rsp[0] >> 6) == 3U || sys_get_be64(&rsp[24]) != t1_ntp) {
		return -EINVAL;
	}
	if (timebase_steps() != gen) {
		return -EAGAIN;
	}
	if (s->gen != gen) {
		s->n = 0U;              /* older samples were measured before a step */
		s->used_seq = s->nseq;
		s->gen = gen;
	}
	t2 = timebase_ntp_to_ns(sys_get_be64(&rsp[32]));
	t3 = timebase_ntp_to_ns(sys_get_be64(&rsp[40]));
	s->off[s->idx] = ((t2 - t1) + (t3 - t4)) / 2;
	s->dly[s->idx] = (t4 - t1) - (t3 - t2);
	s->seq[s->idx] = ++s->nseq;
	s->idx = (s->idx + 1U) % NSAMP;
	if (s->n < NSAMP) {
		s->n++;
	}
	s->stratum = rsp[1];
	s->li = rsp[0] >> 6;
	s->root_dly_us = (uint32_t)(((uint64_t)sys_get_be32(&rsp[4]) * 1000000U) >> 16);
	s->last_ok_ms = k_uptime_get();
	atomic_set(&last_reply_s, (atomic_val_t)MAX(s->last_ok_ms / 1000, 1));
	return 0;
}

/* min-delay sample among the n newest (the ring is written at idx, so after a reset of n
 * the valid samples are not slots 0..n-1)
 */
static int best_idx(const struct srv *s)
{
	int b = (s->idx + NSAMP - 1U) % NSAMP;

	for (int k = 1; k < s->n; k++) {
		int j = (s->idx + NSAMP - 1U - k) % NSAMP;

		if (s->dly[j] < s->dly[b]) {
			b = j;
		}
	}
	return b;
}

static int cmp64(const void *a, const void *b)
{
	int64_t x = *(const int64_t *)a, y = *(const int64_t *)b;

	return (x > y) - (x < y);
}

/* Combine: per server the min-delay sample, then the median across servers. */
int upstream_get(struct up_info *o, int max)
{
	int n = 0;

	k_mutex_lock(&srv_lock, K_FOREVER);
	for (int i = 0; i < nsrv && n < max; i++, n++) {
		struct srv *s = &srvs[i];
		int b = best_idx(s);

		o[n].name = s->name;
		o[n].have_addr = s->have_addr;
		o[n].addr[0] = '\0';
		if (s->have_addr) {
			net_addr_ntop(NET_AF_INET, &s->addr.sin_addr, o[n].addr, sizeof(o[n].addr));
		}
		o[n].n = s->n;
		o[n].stratum = s->stratum;
		o[n].li = s->li;
		o[n].off_ns = s->n ? s->off[b] : 0;
		o[n].dly_ns = s->n ? s->dly[b] : 0;
		o[n].age_s = s->last_ok_ms ? (int32_t)((k_uptime_get() - s->last_ok_ms) / 1000) : -1;
	}
	k_mutex_unlock(&srv_lock);
	return n;
}

static int64_t median(int64_t *v, int cnt)
{
	qsort(v, cnt, sizeof(v[0]), cmp64);
	return (cnt % 2) ? v[cnt / 2] : (v[cnt / 2 - 1] + v[cnt / 2]) / 2;
}

static void combine(void)
{
	int64_t offs[MAX_SRV], fresh[MAX_SRV];
	uint8_t best_st = 16U;
	int64_t best_dly = INT64_MAX;
	uint32_t refid = 0U, best_root_us = 0U;
	int cnt = 0, ins = 0, del = 0;

	fresh_cnt = 0;
	for (int i = 0; i < nsrv; i++) {
		struct srv *s = &srvs[i];
		int b = best_idx(s);

		if (s->n == 0U || k_uptime_get() - s->last_ok_ms > 4 * POLL_S * 1000 ||
		    s->gen != timebase_steps()) {
			continue;       /* nothing measured since the last clock step */
		}
		offs[cnt++] = s->off[b];
		/* steering uses each sample once (RFC 5905 clock filter): a best sample that was
		 * already used was measured before the last correction and would act twice
		 */
		if (s->seq[b] > s->used_seq) {
			fresh[fresh_cnt++] = s->off[b];
			s->used_seq = s->seq[b];
		}
		if (s->stratum < best_st || (s->stratum == best_st && s->dly[b] < best_dly)) {
			best_st = s->stratum;
			best_dly = s->dly[b];
			best_root_us = s->root_dly_us;
			refid = s->addr.sin_addr.s_addr;
		}
		ins += (s->li == 1U);
		del += (s->li == 2U);
	}
	fb.nservers = (uint8_t)cnt;
	if (cnt == 0) {
		return;
	}
	fresh_off = fresh_cnt > 0 ? median(fresh, fresh_cnt) : 0;
	fb.offset_ns = median(offs, cnt);
	fb_span_ns = offs[cnt - 1] - offs[0];
	fb.stratum = (uint8_t)MIN(best_st + 1U, 15U);
	fb.refid = refid;
	fb.disp_us = (uint32_t)MIN((llabs(offs[cnt - 1] - offs[0]) / 2 + best_dly / 2) / 1000 + 100,
				   UINT32_MAX);
	fb.delay_us = (uint32_t)MIN((uint64_t)best_root_us + (uint64_t)best_dly / 1000U, UINT32_MAX);
	fb.updated_ms = k_uptime_get();
	/* learn the upstream offset against GPS (mostly DSL path asymmetry, ~6 h average),
	 * so that the fallback steers to GPS time rather than to the biased NTP time
	 */
	struct servo_state sv;

	servo_get(&sv);
	if (sv.last_pps_ms != 0 && k_uptime_get() - sv.last_pps_ms < 5000 &&
	    sv.locked_n > 300U) {
		if (!fb.have_bias) {
			fb.bias_ns = fb.offset_ns;
			fb.have_bias = true;
		} else {
			fb.bias_ns += (fb.offset_ns - fb.bias_ns) * POLL_S / 21600;
		}
	}
	/* leap warning only when a majority of servers agree */
	fb.leap = (ins * 2 > cnt) ? 1U : (del * 2 > cnt) ? 2U : 0U;
}

/* PPS lost after the clock was locked and the holdover has run out: true once per PPS loss
 * (an early poll, not a poll every few seconds if steer() then refuses to take over)
 */
static bool fallback_due(void)
{
	static int64_t done_for_pps;
	struct servo_state sv;

	servo_get(&sv);
	if (!sv.stepped || sv.last_pps_ms == 0 || sv.last_pps_ms == done_for_pps ||
	    k_uptime_get() - sv.last_pps_ms <= PPS_LOST_MS || holdover_ok() || fb.nservers < 2U) {
		return false;
	}
	done_for_pps = sv.last_pps_ms;
	return true;
}

static void steer(void)
{
	struct servo_state sv;

	servo_get(&sv);
	bool pps_lost = (sv.last_pps_ms == 0) ||
			(k_uptime_get() - sv.last_pps_ms > PPS_LOST_MS);
	int64_t bias = fb.have_bias ? fb.bias_ns : 0;
	int64_t off = fb.offset_ns - bias;
	double rate;

	/* fallback only after the temperature-compensated holdover has run out */
	if (!pps_lost || (sv.stepped && holdover_ok()) || fb.nservers < 2U) {
		fb.active = false;
		return;
	}
	if (!fb.active) {
		fb_integ = timebase_rate_ppb(); /* continue from the rate the servo left */
		fb.active = true;
		printk("upstream: PPS lost and holdover expired, NTP fallback active (rate %.1f ppb, "
		       "bias %lld us)\n", fb_integ, (long long)(fb.bias_ns / 1000));
	}
	if ((fb_stepped || sv.stepped) && llabs(off) > 1000LL * NSEC_PER_SEC &&
	    (fb.nservers < 3U || fb_span_ns > NSEC_PER_SEC)) {
		/* the clock was set before (GPS or NTP): a jump this large needs at least three
		 * servers agreeing within 1 s, otherwise it is bad data. Agreement still lets a
		 * wrong first step be corrected.
		 */
		printk("upstream: refusing implausible step %+lld s\n", (long long)(off / NSEC_PER_SEC));
		fb.active = false;
		return;
	}
	if ((!sv.stepped && !fb_stepped) || llabs(off) > STEP_NS) {
		timebase_step(off);
		fb_stepped = true;
		printk("upstream: STEP %+lld ns from NTP\n", (long long)off);
		k_mutex_lock(&srv_lock, K_FOREVER);
		for (int i = 0; i < nsrv; i++) {
			srvs[i].n = 0U; /* old samples refer to the old clock */
			srvs[i].idx = 0U;
			srvs[i].used_seq = srvs[i].nseq;
		}
		k_mutex_unlock(&srv_lock);
		return;
	}
	if (fresh_cnt == 0) {
		/* no new measurement since the last correction: hold the frequency, without
		 * the proportional term that was based on the old offset
		 */
		timebase_set_rate(fb_integ);
		return;
	}
	off = fresh_off - bias;
	fb_integ += KI_F * (double)off;
	rate = fb_integ + KP_F * (double)off;
	timebase_set_rate(rate);
}

static void upstream_main(void)
{
	k_sleep(K_MSEC(15000)); /* let the network and the GPS lock come up first */
	uint8_t ts = ZSOCK_SOF_TIMESTAMPING_RX_HARDWARE;
	int sock = zsock_socket(NET_AF_INET, NET_SOCK_DGRAM, NET_IPPROTO_UDP);
	uint32_t polls = 0U;
	char ip[NET_INET_ADDRSTRLEN];

	if (sock < 0) {
		printk("upstream: socket failed %d\n", errno);
		return;
	}
	(void)zsock_setsockopt(sock, ZSOCK_SOL_SOCKET, ZSOCK_SO_TIMESTAMPING, &ts, sizeof(ts));

	while (true) {
		if (polls % RESOLVE_EVERY == 0U || nsrv == 0) {
				resolve_all();
		}
		/* /log: full detail hourly, while the fallback steers, and on changes, so the
		 * ring keeps hours of context instead of minutes
		 */
		bool verbose = (polls % 56U == 0U) || fb.active;

		polls++;
		for (int i = 0; i < nsrv; i++) {
			health_beat(HB_UPSTREAM);
			struct srv tmp = srvs[i];
			int r = query(sock, &tmp); /* network wait outside the lock */
			struct srv *s = &srvs[i];

			k_mutex_lock(&srv_lock, K_FOREVER);
			*s = tmp;
			k_mutex_unlock(&srv_lock);
			net_addr_ntop(NET_AF_INET, &s->addr.sin_addr, ip, sizeof(ip));
			if (r == 0 && (verbose || !s->ok)) {
				int k = (s->idx + NSAMP - 1U) % NSAMP;

				printk("upstream: %-16s %-15s st %u off %+8lld us dly %5lld us li %u\n",
				       s->name, ip, s->stratum, (long long)(s->off[k] / 1000),
				       (long long)(s->dly[k] / 1000), s->li);
			} else if (r != 0 && (verbose || s->ok)) {
				printk("upstream: %-16s %-15s no reply (%d)\n", s->name, ip, r);
			}
			s->ok = r == 0;
		}
		k_mutex_lock(&srv_lock, K_FOREVER);
		combine();
		k_mutex_unlock(&srv_lock);
		if (fb.nservers > 0U && (verbose || fb.active)) {
			printk("upstream: %u servers, median offset %+lld us (NTP - local), "
			       "stratum %u if used, leap %u, fallback %s\n", fb.nservers,
			       (long long)(fb.offset_ns / 1000), fb.stratum, fb.leap,
			       fb.active ? "ACTIVE" : "standby");
		}
		steer();
		fb_publish();
		for (int i = 0; i < POLL_S; i++) {
			health_beat(HB_UPSTREAM);
			k_sleep(K_SECONDS(1));
			/* holdover just ran out: poll and take over now instead of up to
			 * POLL_S s later (the server would announce unsynchronised meanwhile)
			 */
			if (!fb.active && i >= 5 && fallback_due()) {
				printk("upstream: holdover expired, polling now\n");
				break;
			}
		}
	}
}

K_THREAD_DEFINE(upstream_tid, 4096, upstream_main, NULL, NULL, NULL, 6, 0, K_TICKS_FOREVER);

void upstream_start(void)
{
	k_thread_start(upstream_tid);
}
