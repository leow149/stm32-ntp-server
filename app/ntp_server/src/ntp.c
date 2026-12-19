/*
 * Stratum-1 NTP server (RFC 5905, server mode only) on the GPS-disciplined PTP clock.
 *
 * Receive timestamp: MAC hardware timestamp of the request (SO_TIMESTAMPING).
 * Transmit timestamp: PTP clock read just before sending plus tx_corr_ns, where
 * tx_corr_ns tracks the measured gap to the MAC's hardware TX timestamp of each reply.
 *
 * Interleaved mode (RFC 9769, chrony "xleave"): every response's (receive, HW transmit)
 * timestamp pair is saved; a request whose origin matches a saved receive timestamp of the
 * same client gets that earlier response's exact HW transmit timestamp.
 */
#include <zephyr/kernel.h>
#include <zephyr/net/socket.h>
#include <zephyr/net/net_if.h>
#include <zephyr/net/net_pkt.h>
#include <zephyr/drivers/ptp_clock.h>
#include <zephyr/sys/byteorder.h>
#include <string.h>
#include <math.h>

#include "timing.h"

#define NTP_PORT          123
#define NTP_LEN           48
#define NTP_UNIX_OFFSET   2208988800ULL
#define HOLDOVER_MAX_S    1000   /* serve stratum 1 this long after the last PPS */
#define SYNC_ERR_MAX_NS   1000   /* phase error limit for "synchronised" */
#define PRECISION_LOG2    (-25)  /* ~30 ns */

static const struct device *const ptp = DEVICE_DT_GET(DT_NODELABEL(ptp_clock));

static int32_t tx_corr_ns = 150000; /* measured ~150-200 us; converges from HW TX timestamps */

int32_t ntp_tx_corr_ns(void)
{
	return tx_corr_ns;
}
static struct net_if_timestamp_cb tx_ts_cb;

struct ntp_stats {
	uint32_t rx, tx, bad, rx_hw, rx_sw, tx_hw, unsync, xleave, xleave_nots;
	double tx_res_sum2;
	uint32_t tx_res_n;
	int32_t tx_res_max;
	float last_rms;
	int32_t last_max;
};
static struct ntp_stats st;

/* interleaved mode: saved (receive, HW transmit) pairs, newest at xl_head - 1 */
#define XL_SLOTS 256
struct xl_ent {
	uint64_t rx;     /* our receive timestamp of the request (NTP format), 0 = free/used */
	uint64_t tx;     /* HW transmit timestamp of the response, 0 = not (yet) known */
	uint32_t peer;   /* client address hash */
};
static struct xl_ent xl[XL_SLOTS];
static uint32_t xl_head;
static struct k_spinlock lock;   /* xl[] and clients[] */

#define NCLIENT 32
struct client {
	uint8_t family;
	uint8_t addr[16];
	uint32_t req, xl;
	int64_t last_ms;
};
static struct client clients[NCLIENT];

static uint32_t peer_hash(const struct net_sockaddr *sa)
{
	const uint8_t *p;
	size_t n;
	uint32_t h = 2166136261U;

	if (sa->sa_family == NET_AF_INET6) {
		p = (const uint8_t *)&((const struct net_sockaddr_in6 *)sa)->sin6_addr;
		n = 16;
	} else {
		p = (const uint8_t *)&((const struct net_sockaddr_in *)sa)->sin_addr;
		n = 4;
	}
	for (size_t i = 0; i < n; i++) {
		h = (h ^ p[i]) * 16777619U;
	}
	return h;
}

static void client_note(const struct net_sockaddr *sa, bool il)
{
	uint8_t a[16] = {0};
	struct client *c = NULL, *oldest = &clients[0];
	k_spinlock_key_t k;

	if (sa->sa_family == NET_AF_INET6) {
		memcpy(a, &((const struct net_sockaddr_in6 *)sa)->sin6_addr, 16);
	} else {
		memcpy(a, &((const struct net_sockaddr_in *)sa)->sin_addr, 4);
	}
	k = k_spin_lock(&lock);
	for (int i = 0; i < NCLIENT; i++) {
		if (clients[i].family == sa->sa_family && memcmp(clients[i].addr, a, 16) == 0) {
			c = &clients[i];
			break;
		}
		if (clients[i].last_ms < oldest->last_ms) {
			oldest = &clients[i];
		}
	}
	if (c == NULL) {
		c = oldest;
		memset(c, 0, sizeof(*c));
		c->family = sa->sa_family;
		memcpy(c->addr, a, 16);
	}
	c->req++;
	c->xl += il ? 1U : 0U;
	c->last_ms = k_uptime_get();
	k_spin_unlock(&lock, k);
}

int ntp_get_clients(struct ntp_client_info *out, int max)
{
	int n = 0;
	int64_t now = k_uptime_get();
	k_spinlock_key_t k = k_spin_lock(&lock);
	struct client copy[NCLIENT];

	memcpy(copy, clients, sizeof(copy));
	k_spin_unlock(&lock, k);
	for (int i = 0; i < NCLIENT && n < max; i++) {
		if (copy[i].family == 0U) {
			continue;
		}
		net_addr_ntop(copy[i].family, copy[i].addr, out[n].addr, sizeof(out[n].addr));
		out[n].req = copy[i].req;
		out[n].xl = copy[i].xl;
		out[n].age_s = (uint32_t)((now - copy[i].last_ms) / 1000);
		n++;
	}
	return n;
}

void ntp_get_counters(struct ntp_counters *c)
{
	c->rx = st.rx;
	c->tx = st.tx;
	c->bad = st.bad;
	c->unsync = st.unsync;
	c->rx_hw = st.rx_hw;
	c->rx_sw = st.rx_sw;
	c->tx_hw = st.tx_hw;
	c->xleave = st.xleave;
	c->xleave_nots = st.xleave_nots;
	c->tx_corr_ns = tx_corr_ns;
	c->tx_res_rms_ns = st.last_rms;
	c->tx_res_max_ns = st.last_max;
}
volatile uint32_t hb_ntp;

static uint64_t ns_to_ntp(uint64_t sec, uint32_t ns)
{
	uint64_t frac = ((uint64_t)ns << 32) / NSEC_PER_SEC;

	return ((sec + NTP_UNIX_OFFSET) << 32) | (frac & 0xFFFFFFFFULL);
}

static int64_t ntp_to_ns(uint64_t ntp)
{
	int64_t sec = (int64_t)(ntp >> 32) - (int64_t)NTP_UNIX_OFFSET;
	uint64_t ns = ((ntp & 0xFFFFFFFFULL) * NSEC_PER_SEC + (1ULL << 31)) >> 32;

	return sec * NSEC_PER_SEC + (int64_t)ns;
}

static uint64_t ptp_now_ntp(int32_t add_ns)
{
	struct net_ptp_time t;
	int64_t ns;

	ptp_clock_get(ptp, &t);
	ns = (int64_t)t.second * NSEC_PER_SEC + t.nanosecond + add_ns;
	return ns_to_ntp((uint64_t)(ns / NSEC_PER_SEC), (uint32_t)(ns % NSEC_PER_SEC));
}

/* MAC TX timestamp of a sent reply: compare with the transmit field we wrote. */
static void tx_timestamp_cb(struct net_pkt *pkt)
{
	uint8_t ntp[NTP_LEN];
	size_t len = net_pkt_get_len(pkt);
	struct net_pkt_cursor backup;
	int64_t written, hw, res;

	if (pkt->timestamp.second == UINT64_MAX || len < NTP_LEN) {
		return;
	}
	net_pkt_cursor_backup(pkt, &backup);
	net_pkt_cursor_init(pkt);
	if (net_pkt_skip(pkt, len - NTP_LEN) != 0 || net_pkt_read(pkt, ntp, NTP_LEN) != 0) {
		net_pkt_cursor_restore(pkt, &backup);
		return;
	}
	net_pkt_cursor_restore(pkt, &backup);
	if ((ntp[0] & 0x7) != 4) {
		return;
	}
	hw = (int64_t)pkt->timestamp.second * NSEC_PER_SEC + pkt->timestamp.nanosecond;
	{
		uint64_t key = sys_get_be64(&ntp[32]);
		uint64_t hw_ntp = ns_to_ntp((uint64_t)(hw / NSEC_PER_SEC),
					    (uint32_t)(hw % NSEC_PER_SEC));
		k_spinlock_key_t k = k_spin_lock(&lock);

		for (uint32_t i = 1; i <= XL_SLOTS; i++) {
			struct xl_ent *e = &xl[(xl_head - i) % XL_SLOTS];

			if (e->rx == key && e->tx == 0U) {
				e->tx = hw_ntp;
				break;
			}
		}
		k_spin_unlock(&lock, k);
	}
	st.tx_hw++;
	/* interleaved replies carry an older transmit timestamp: no residual */
	written = ntp_to_ns(sys_get_be64(&ntp[40]));
	res = hw - written;
	if (llabs(res) > 1000000) {
		return; /* interleaved, not ours or clock stepped */
	}
	st.tx_res_sum2 += (double)res * res;
	st.tx_res_n++;
	if (llabs(res) > llabs(st.tx_res_max)) {
		st.tx_res_max = (int32_t)res;
	}
	/* converge fast on the first replies, then track the systematic part slowly */
	tx_corr_ns += (int32_t)(st.tx_hw <= 16U ? res / 2 : res / 8);
}

/* Reference selection: GPS/PPS (holdover 30 s), else NTP fallback, else GPS holdover. */
void ntp_select_ref(struct ref_info *r)
{
	int64_t age_ms = k_uptime_get() - servo.last_pps_ms;
	bool gps_ok = servo.stepped && servo.locked_n >= 10U && servo.last_pps_ms != 0 &&
		      !(age_ms < 3000 && llabs(servo.last_err_ns) > SYNC_ERR_MAX_NS);

	memset(r, 0, sizeof(*r));
	r->li = fb.leap;
	if (gps_ok && age_ms < PPS_LOST_MS) {
		r->sync = true;
		r->stratum = 1U;
		memcpy(&r->refid, "GPS", 4);
		r->disp_us = 1U + (uint32_t)(age_ms / 1000);
	} else if (fb.active && fb.nservers >= 2U && k_uptime_get() - fb.updated_ms < 300000) {
		r->sync = true;
		r->stratum = fb.stratum;
		r->refid = fb.refid;
		r->disp_us = fb.disp_us;
	} else if (gps_ok && age_ms / 1000 <= HOLDOVER_MAX_S) {
		r->sync = true;
		r->stratum = 1U;
		memcpy(&r->refid, "GPS", 4);
		r->disp_us = 1U + (uint32_t)(age_ms / 1000); /* 1 ppm holdover drift */
	} else {
		r->li = 3U;
		r->stratum = 16U;
		memcpy(&r->refid, "INIT", 4);
	}
}

static void handle(int sock)
{
	uint8_t req[NTP_LEN + 64], rsp[NTP_LEN];
	struct net_sockaddr_storage peer;
	uint8_t cbuf[NET_CMSG_SPACE(sizeof(struct net_ptp_time))];
	struct net_iovec iov = {.iov_base = req, .iov_len = sizeof(req)};
	struct net_msghdr msg = {
		.msg_name = &peer, .msg_namelen = sizeof(peer),
		.msg_iov = &iov, .msg_iovlen = 1,
		.msg_control = cbuf, .msg_controllen = sizeof(cbuf),
	};
	struct net_cmsghdr *cm;
	uint64_t rx_ntp = 0, req_org, req_rx, req_tx, prev_tx = 0;
	uint32_t ph;
	bool il = false;
	struct ref_info ref;
	ssize_t n;

	/* Zephyr places the cmsg in the first slot with cmsg_len 0: the buffer must be zeroed */
	memset(cbuf, 0, sizeof(cbuf));
	n = zsock_recvmsg(sock, &msg, 0);
	if (n < 0) {
		return;
	}
	st.rx++;
	for (cm = NET_CMSG_FIRSTHDR(&msg); cm != NULL; cm = NET_CMSG_NXTHDR(&msg, cm)) {
		if (cm->cmsg_level == ZSOCK_SOL_SOCKET && cm->cmsg_type == ZSOCK_SO_TIMESTAMPING) {
			struct net_ptp_time ts;

			memcpy(&ts, NET_CMSG_DATA(cm), sizeof(ts));
			if (ts.second != UINT64_MAX && ts.second != 0U) {
				rx_ntp = ns_to_ntp(ts.second, ts.nanosecond);
				st.rx_hw++;
			}
		}
	}
	if (rx_ntp == 0U) {
		rx_ntp = ptp_now_ntp(0);
		st.rx_sw++;
	}
	if (n < NTP_LEN || (req[0] & 0x7) != 3) { /* clients only */
		st.bad++;
		return;
	}

	ntp_select_ref(&ref);
	if (!ref.sync) {
		st.unsync++;
	}
	req_org = sys_get_be64(&req[24]);
	req_rx = sys_get_be64(&req[32]);
	req_tx = sys_get_be64(&req[40]);
	ph = peer_hash((struct net_sockaddr *)&peer);
	{
		k_spinlock_key_t k = k_spin_lock(&lock);

		/* RFC 9769: interleaved if origin matches a saved receive timestamp */
		if (req_org != 0U && req_rx != req_tx) {
			for (uint32_t i = 1; i <= XL_SLOTS; i++) {
				struct xl_ent *e = &xl[(xl_head - i) % XL_SLOTS];

				if (e->rx == req_org && e->peer == ph) {
					if (e->tx != 0U) {
						prev_tx = e->tx;
						il = true;
					} else {
						st.xleave_nots++;
					}
					e->rx = 0U; /* never used twice */
					break;
				}
			}
		}
		/* save this response's receive timestamp; HW TX filled in by tx_timestamp_cb */
		xl[xl_head % XL_SLOTS] = (struct xl_ent){.rx = rx_ntp, .tx = 0U, .peer = ph};
		xl_head++;
		k_spin_unlock(&lock, k);
	}
	client_note((struct net_sockaddr *)&peer, il);
	memset(rsp, 0, sizeof(rsp));
	rsp[0] = (uint8_t)((ref.li << 6) | (req[0] & 0x38) | 4U); /* LI, VN, server */
	rsp[1] = ref.stratum;
	rsp[2] = req[2];                      /* poll */
	rsp[3] = (uint8_t)PRECISION_LOG2;
	/* root delay 0; root dispersion in 16.16 seconds */
	sys_put_be32((uint32_t)(((uint64_t)ref.disp_us << 16) / 1000000U + 1U), &rsp[8]);
	memcpy(&rsp[12], &ref.refid, 4);
	sys_put_be64(ns_to_ntp(servo.ref_sec, 0U), &rsp[16]);
	sys_put_be64(rx_ntp, &rsp[32]);
	if (il) {
		sys_put_be64(req_rx, &rsp[24]);
		sys_put_be64(prev_tx, &rsp[40]);
		st.xleave++;
	} else {
		uint64_t tx = ptp_now_ntp(tx_corr_ns);

		sys_put_be64(req_tx, &rsp[24]);
		sys_put_be64(tx == rx_ntp ? tx + 1U : tx, &rsp[40]);
	}
	if (zsock_sendto(sock, rsp, sizeof(rsp), 0, (struct net_sockaddr *)&peer,
			 msg.msg_namelen) == sizeof(rsp)) {
		st.tx++;
	}
}

static int open_sock(int family)
{
	int s = zsock_socket(family, NET_SOCK_DGRAM, NET_IPPROTO_UDP);
	uint8_t ts = ZSOCK_SOF_TIMESTAMPING_RX_HARDWARE | ZSOCK_SOF_TIMESTAMPING_TX_HARDWARE;
	int one = 1;
	int ret;

	if (s < 0) {
		printk("ntp: socket(%d) failed %d\n", family, errno);
		return -1;
	}
	if (zsock_setsockopt(s, ZSOCK_SOL_SOCKET, ZSOCK_SO_TIMESTAMPING, &ts, sizeof(ts)) < 0) {
		printk("ntp: SO_TIMESTAMPING failed %d\n", errno);
	}
	if (family == NET_AF_INET6) {
		struct net_sockaddr_in6 a = {.sin6_family = NET_AF_INET6,
					     .sin6_port = net_htons(NTP_PORT)};

		(void)zsock_setsockopt(s, NET_IPPROTO_IPV6, ZSOCK_IPV6_V6ONLY, &one, sizeof(one));
		a.sin6_addr = net_in6addr_any;
		ret = zsock_bind(s, (struct net_sockaddr *)&a, sizeof(a));
	} else {
		struct net_sockaddr_in a = {.sin_family = NET_AF_INET,
					    .sin_port = net_htons(NTP_PORT)};

		ret = zsock_bind(s, (struct net_sockaddr *)&a, sizeof(a));
	}
	if (ret < 0) {
		printk("ntp: bind(%d) failed %d\n", family, errno);
		zsock_close(s);
		return -1;
	}
	return s;
}

static void ntp_main(void)
{
	struct zsock_pollfd fds[2];
	int nfds = 0;
	int64_t next_stats = k_uptime_get() + 60000;

	net_if_register_timestamp_cb(&tx_ts_cb, NULL, NULL, tx_timestamp_cb);
	fds[nfds].fd = open_sock(NET_AF_INET);
	if (fds[nfds].fd >= 0) {
		fds[nfds++].events = ZSOCK_POLLIN;
	}
	fds[nfds].fd = open_sock(NET_AF_INET6);
	if (fds[nfds].fd >= 0) {
		fds[nfds++].events = ZSOCK_POLLIN;
	}
	printk("ntp: listening on UDP %d (%d sockets)\n", NTP_PORT, nfds);

	while (true) {
		hb_ntp++;
		if (zsock_poll(fds, nfds, 1000) > 0) {
			for (int i = 0; i < nfds; i++) {
				if ((fds[i].revents & ZSOCK_POLLIN) != 0) {
					handle(fds[i].fd);
				}
			}
		}
		if (k_uptime_get() >= next_stats) {
			next_stats += 60000;
			printk("ntp: rx %u tx %u (xleave %u) bad %u unsync %u | rx ts hw %u sw %u | tx ts hw %u, "
			       "tx_corr %d ns, residual rms %.0f ns max %d ns\n",
			       st.rx, st.tx, st.xleave, st.bad, st.unsync, st.rx_hw, st.rx_sw, st.tx_hw,
			       tx_corr_ns,
			       st.tx_res_n ? sqrt(st.tx_res_sum2 / st.tx_res_n) : 0.0,
			       st.tx_res_max);
			st.last_rms = st.tx_res_n ? (float)sqrt(st.tx_res_sum2 / st.tx_res_n) : 0.0f;
			st.last_max = st.tx_res_max;
			st.tx_res_sum2 = 0.0;
			st.tx_res_n = 0U;
			st.tx_res_max = 0;
		}
	}
}

K_THREAD_DEFINE(ntp_tid, 4096, ntp_main, NULL, NULL, NULL, 4, 0, 1000);
