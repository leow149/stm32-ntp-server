/*
 * NTP upstream client: monitors GPS time against public servers, steers the PTP
 * clock when PPS is lost, forwards upstream leap-second warnings and executes the
 * leap at UTC midnight.
 */
#include <zephyr/kernel.h>
#include <zephyr/net/socket.h>
#include <zephyr/drivers/ptp_clock.h>
#include <zephyr/sys/byteorder.h>
#include <string.h>
#include <stdlib.h>
#include <time.h>

#include "timing.h"

#define POLL_S          64
#define RESOLVE_EVERY   16        /* polls between DNS refreshes */
#define NSAMP           8         /* samples kept per server, best by delay */
#define MAX_SRV         6
#define STEP_NS         128000000LL
#define KP_F            (1.0 / (8.0 * POLL_S))   /* remove offset over ~8 polls */
#define KI_F            (KP_F / 16.0)
#define NTP_UNIX_OFFSET 2208988800ULL

static const char *const names[] = {
	"ptbtime1.ptb.de", "ptbtime2.ptb.de", "ptbtime3.ptb.de", "de.pool.ntp.org",
};

struct srv {
	const char *name;
	struct net_sockaddr_in addr;
	bool have_addr;
	int64_t off[NSAMP], dly[NSAMP];
	uint8_t n, idx, stratum, li;
	int64_t last_ok_ms;
};

volatile struct fallback_state fb;
volatile uint32_t hb_up;
static struct srv srvs[MAX_SRV];
static int nsrv;
static const struct device *const ptp = DEVICE_DT_GET(DT_NODELABEL(ptp_clock));
static double fb_integ;
static bool leap_done_this_month;

static int64_t ptp_ns(void)
{
	struct net_ptp_time t;

	ptp_clock_get(ptp, &t);
	return (int64_t)t.second * NSEC_PER_SEC + t.nanosecond;
}

static uint64_t ns_to_ntp(int64_t ns)
{
	uint64_t sec = (uint64_t)(ns / NSEC_PER_SEC) + NTP_UNIX_OFFSET;
	uint64_t frac = ((uint64_t)(ns % NSEC_PER_SEC) << 32) / NSEC_PER_SEC;

	return (sec << 32) | frac;
}

static int64_t ntp_to_ns(uint64_t ntp)
{
	int64_t sec = (int64_t)(ntp >> 32) - (int64_t)NTP_UNIX_OFFSET;

	return sec * NSEC_PER_SEC +
	       (int64_t)(((ntp & 0xFFFFFFFFULL) * NSEC_PER_SEC + (1ULL << 31)) >> 32);
}

static void resolve_all(void)
{
	nsrv = 0;
	for (size_t i = 0; i < ARRAY_SIZE(names) && nsrv < MAX_SRV; i++) {
		struct zsock_addrinfo hints = {.ai_family = NET_AF_INET,
					       .ai_socktype = NET_SOCK_DGRAM};
		struct zsock_addrinfo *res = NULL, *ai;
		int take = (strstr(names[i], "pool") != NULL) ? 2 : 1;

		int ret = zsock_getaddrinfo(names[i], "123", &hints, &res);

		if (ret != 0) {
			printk("upstream: cannot resolve %s (%d, errno %d)\n", names[i], ret, errno);
			continue;
		}
		for (ai = res; ai != NULL && take > 0 && nsrv < MAX_SRV; ai = ai->ai_next, take--) {
			struct srv *s = &srvs[nsrv++];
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
	t1 = ptp_ns() + ntp_tx_corr_ns();
	t1_ntp = ns_to_ntp(t1);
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
		t4 = ptp_ns();
	}
	if (n < 48 || (rsp[0] & 0x7) != 4 || rsp[1] == 0U || rsp[1] > 15U ||
	    (rsp[0] >> 6) == 3U || sys_get_be64(&rsp[24]) != t1_ntp) {
		return -EINVAL;
	}
	t2 = ntp_to_ns(sys_get_be64(&rsp[32]));
	t3 = ntp_to_ns(sys_get_be64(&rsp[40]));
	s->off[s->idx] = ((t2 - t1) + (t3 - t4)) / 2;
	s->dly[s->idx] = (t4 - t1) - (t3 - t2);
	s->idx = (s->idx + 1U) % NSAMP;
	if (s->n < NSAMP) {
		s->n++;
	}
	s->stratum = rsp[1];
	s->li = rsp[0] >> 6;
	s->last_ok_ms = k_uptime_get();
	return 0;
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

	for (int i = 0; i < nsrv && n < max; i++, n++) {
		struct srv *s = &srvs[i];
		int b = 0;

		o[n].name = s->name;
		o[n].have_addr = s->have_addr;
		o[n].addr[0] = '\0';
		if (s->have_addr) {
			net_addr_ntop(NET_AF_INET, &s->addr.sin_addr, o[n].addr, sizeof(o[n].addr));
		}
		o[n].n = s->n;
		o[n].stratum = s->stratum;
		o[n].li = s->li;
		for (int k = 1; k < s->n; k++) {
			if (s->dly[k] < s->dly[b]) {
				b = k;
			}
		}
		o[n].off_ns = s->n ? s->off[b] : 0;
		o[n].dly_ns = s->n ? s->dly[b] : 0;
		o[n].age_s = s->last_ok_ms ? (int32_t)((k_uptime_get() - s->last_ok_ms) / 1000) : -1;
	}
	return n;
}

static void combine(void)
{
	int64_t offs[MAX_SRV];
	uint8_t best_st = 16U;
	int64_t best_dly = INT64_MAX;
	uint32_t refid = 0U;
	int cnt = 0, ins = 0, del = 0;

	for (int i = 0; i < nsrv; i++) {
		struct srv *s = &srvs[i];
		int b = 0;

		if (s->n == 0U || k_uptime_get() - s->last_ok_ms > 4 * POLL_S * 1000) {
			continue;
		}
		for (int k = 1; k < s->n; k++) {
			if (s->dly[k] < s->dly[b]) {
				b = k;
			}
		}
		offs[cnt++] = s->off[b];
		if (s->stratum < best_st || (s->stratum == best_st && s->dly[b] < best_dly)) {
			best_st = s->stratum;
			best_dly = s->dly[b];
			refid = s->addr.sin_addr.s_addr;
		}
		ins += (s->li == 1U);
		del += (s->li == 2U);
	}
	fb.nservers = (uint8_t)cnt;
	if (cnt == 0) {
		return;
	}
	qsort(offs, cnt, sizeof(offs[0]), cmp64);
	fb.offset_ns = (cnt % 2) ? offs[cnt / 2] : (offs[cnt / 2 - 1] + offs[cnt / 2]) / 2;
	fb.stratum = (uint8_t)MIN(best_st + 1U, 15U);
	fb.refid = refid;
	fb.disp_us = (uint32_t)MIN((llabs(offs[cnt - 1] - offs[0]) / 2 + best_dly / 2) / 1000 + 100,
				   UINT32_MAX);
	fb.updated_ms = k_uptime_get();
	/* learn the upstream offset against GPS (mostly DSL path asymmetry, ~6 h average),
	 * so that the fallback steers to GPS time rather than to the biased NTP time
	 */
	if (servo.last_pps_ms != 0 && k_uptime_get() - servo.last_pps_ms < 5000 &&
	    servo.locked_n > 300U) {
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

static void steer(void)
{
	bool pps_lost = (servo.last_pps_ms == 0) ||
			(k_uptime_get() - servo.last_pps_ms > PPS_LOST_MS);
	int64_t off = fb.offset_ns - (fb.have_bias ? fb.bias_ns : 0);
	double rate;

	/* fallback only after the temperature-compensated holdover has run out */
	if (!pps_lost || (servo.stepped && holdover_ok()) || fb.nservers < 2U) {
		fb.active = false;
		return;
	}
	if (!fb.active) {
		fb_integ = servo.rate_ppb; /* continue from the last PPS-derived rate */
		fb.active = true;
		printk("upstream: PPS lost and holdover expired, NTP fallback active (rate %.1f ppb, "
		       "bias %lld us)\n", fb_integ, (long long)(fb.bias_ns / 1000));
	}
	if (!servo.stepped || llabs(off) > STEP_NS) {
		struct net_ptp_time t;
		int64_t ns = ptp_ns() + off;

		t.second = (uint64_t)(ns / NSEC_PER_SEC);
		t.nanosecond = (uint32_t)(ns % NSEC_PER_SEC);
		ptp_clock_set(ptp, &t);
		printk("upstream: STEP %+lld ns from NTP\n", (long long)off);
		for (int i = 0; i < nsrv; i++) {
			srvs[i].n = 0U; /* old samples refer to the old clock */
		}
		return;
	}
	fb_integ += KI_F * (double)off;
	rate = fb_integ + KP_F * (double)off;
	ptp_clock_rate_adjust(ptp, 1.0 + rate * 1e-9);
	servo.rate_ppb = rate;
}

/* Leap second: at 00:00:00 UTC after the last day of June/December. */
static void leap_check(void)
{
	time_t now = (time_t)(ptp_ns() / NSEC_PER_SEC);
	struct tm tm;
	int64_t to_midnight;

	gmtime_r(&now, &tm);
	if (tm.tm_mday == 1 && tm.tm_hour == 0 && tm.tm_min < 5) {
		leap_done_this_month = false;
	}
	if (fb.leap == 0U || leap_done_this_month || !(tm.tm_mon == 5 || tm.tm_mon == 11)) {
		return;
	}
	if (!((tm.tm_mon == 5 && tm.tm_mday == 30) || (tm.tm_mon == 11 && tm.tm_mday == 31))) {
		return;
	}
	to_midnight = 86400 - (tm.tm_hour * 3600 + tm.tm_min * 60 + tm.tm_sec);
	if (to_midnight > POLL_S + 5) {
		return;
	}
	k_sleep(K_MSEC((to_midnight - 1) * 1000));
	while ((ptp_ns() / NSEC_PER_SEC) % 86400 != 0) {
		k_busy_wait(50);
	}
	{
		struct net_ptp_time t;
		int64_t ns = ptp_ns() + (fb.leap == 1U ? -NSEC_PER_SEC : NSEC_PER_SEC);

		t.second = (uint64_t)(ns / NSEC_PER_SEC);
		t.nanosecond = (uint32_t)(ns % NSEC_PER_SEC);
		ptp_clock_set(ptp, &t);
	}
	printk("upstream: LEAP SECOND %s executed\n", fb.leap == 1U ? "insert" : "delete");
	leap_done_this_month = true;
	fb.leap = 0U;
}

static void upstream_main(void)
{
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
		polls++;
		for (int i = 0; i < nsrv; i++) {
			hb_up++;
			int r = query(sock, &srvs[i]);
			struct srv *s = &srvs[i];

			net_addr_ntop(NET_AF_INET, &s->addr.sin_addr, ip, sizeof(ip));
			if (r == 0) {
				int k = (s->idx + NSAMP - 1U) % NSAMP;

				printk("upstream: %-16s %-15s st %u off %+8lld us dly %5lld us li %u\n",
				       s->name, ip, s->stratum, (long long)(s->off[k] / 1000),
				       (long long)(s->dly[k] / 1000), s->li);
			} else {
				printk("upstream: %-16s %-15s no reply (%d)\n", s->name, ip, r);
			}
		}
		combine();
		if (fb.nservers > 0U) {
			printk("upstream: %u servers, median offset %+lld us (NTP - local), "
			       "stratum %u if used, leap %u, fallback %s\n", fb.nservers,
			       (long long)(fb.offset_ns / 1000), fb.stratum, fb.leap,
			       fb.active ? "ACTIVE" : "standby");
		}
		steer();
		leap_check();
		for (int i = 0; i < POLL_S; i++) {
			hb_up++;
			k_sleep(K_SECONDS(1));
		}
	}
}

K_THREAD_DEFINE(upstream_tid, 4096, upstream_main, NULL, NULL, NULL, 6, 0, 15000);
