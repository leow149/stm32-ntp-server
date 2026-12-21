/* SPDX-License-Identifier: Apache-2.0 */
/*
 * Stratum-1 NTP server (RFC 5905, server mode only) on the GPS-disciplined PTP clock.
 *
 * Receive timestamp: MAC hardware timestamp of the request (SO_TIMESTAMPING).
 * Transmit timestamp: the PTP clock is read in the Ethernet driver right before the DMA
 * starts (eth_stm32_tx_frame_hook, after the network stack has run), plus tx_corr_ns, which
 * tracks the remaining gap to the MAC's hardware TX timestamp of each reply. Reading it in
 * the NTP thread before sendto() was 100-300 us early and jittery: the stack's code runs
 * cold from flash when requests are seconds apart.
 *
 * Interleaved mode (RFC 9769, chrony "xleave"): the (receive, HW transmit) timestamp pair
 * of the last response to each client is kept in its client slot; a request whose origin
 * matches that receive timestamp gets the earlier response's exact HW transmit timestamp.
 */
#include <zephyr/kernel.h>
#include <zephyr/net/socket.h>
#include <zephyr/net/net_if.h>
#include <zephyr/net/net_pkt.h>
#include <zephyr/sys/byteorder.h>
#include <string.h>
#include <math.h>

#include "ntp.h"
#include "reference.h"
#include "timebase.h"
#include "health.h"
#include "upstream.h"

#define NTP_PORT          123
#define NTP_LEN           48
#define PRECISION_LOG2    (-25)  /* ~30 ns */

#define SW_TX_CORR_NS 150000   /* typical stack latency, only if the driver hook did not run */
#define RATE_BURST    32       /* per-client rate limit: burst, then ... */
#define RATE_PER_S    2        /* ... requests per second sustained */
#define NET_DEAD_MS   (15 * 60 * 1000) /* no request and no upstream reply: network is stuck */

static int32_t tx_corr_ns;     /* driver hook to MAC TX timestamp, converges from HW stamps */

int32_t ntp_tx_corr_ns(void)
{
	return tx_corr_ns;
}
static struct net_if_timestamp_cb tx_ts_cb;

struct ntp_stats {
	uint32_t rx, tx, bad, rx_hw, rx_sw, tx_hw, unsync, xleave, xleave_nots;
	uint32_t late_ts, tx_res_big, ratelimited, no_dst;
	double tx_res_sum2;
	uint32_t tx_res_n;
	int32_t tx_res_max;
	float last_rms;
	int32_t last_max;
};
static struct ntp_stats st;

static K_MUTEX_DEFINE(lock);     /* clients[] (threads only) */
static struct k_spinlock stlock; /* residual statistics */
/*
 * Basic-mode replies waiting for their transmit timestamp in the driver hook, keyed by their
 * receive timestamp (several can be pending while one waits for ARP/ND), and the last
 * replies the hook stamped with the value it wrote.
 */
#define LATE_SLOTS 4
static struct k_spinlock late_lock;
static uint64_t late_key[LATE_SLOTS];
static uint32_t late_next;
static struct {
	uint64_t key, tx;
} patched[LATE_SLOTS];
static uint32_t patched_next;

#define NCLIENT 32
struct client {
	uint8_t family;
	uint8_t addr[16];
	uint32_t req, xl;
	int64_t last_ms;
	int32_t tokens_ms;  /* rate limit bucket, in ms of credit (1000 per request) */
	/* interleaved mode: the last response to this client */
	uint64_t xl_rx;     /* our receive timestamp of its request (NTP format), 0 = none/used */
	uint64_t xl_tx;     /* HW transmit timestamp of that response, 0 = not (yet) known */
	uint32_t xl_gen;    /* timebase_steps() then: void after a clock step */
};
static struct client clients[NCLIENT];

/* Account a request; returns its client slot, or -1 if the client exceeds the rate limit. */
static int client_note(const struct net_sockaddr *sa)
{
	uint8_t a[16] = {0};
	struct client *c = NULL, *oldest = &clients[0];
	int64_t now = k_uptime_get();
	int idx;

	if (sa->sa_family == NET_AF_INET6) {
		memcpy(a, &((const struct net_sockaddr_in6 *)sa)->sin6_addr, 16);
	} else {
		memcpy(a, &((const struct net_sockaddr_in *)sa)->sin_addr, 4);
	}
	k_mutex_lock(&lock, K_FOREVER);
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
		c->tokens_ms = RATE_BURST * 1000;
	} else {
		c->tokens_ms = (int32_t)MIN((int64_t)c->tokens_ms +
					    (now - c->last_ms) * RATE_PER_S, RATE_BURST * 1000);
	}
	c->last_ms = now;
	if (c->tokens_ms < 1000) {
		k_mutex_unlock(&lock);
		return -1;
	}
	c->tokens_ms -= 1000;
	c->req++;
	idx = (int)(c - clients);
	k_mutex_unlock(&lock);
	return idx;
}

int ntp_get_clients(struct ntp_client_info *out, int max)
{
	int n = 0;
	int64_t now = k_uptime_get();
	static struct client copy[NCLIENT]; /* web thread only */

	k_mutex_lock(&lock, K_FOREVER);
	memcpy(copy, clients, sizeof(copy));
	k_mutex_unlock(&lock);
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
	c->late_ts = st.late_ts;
	c->tx_res_big = st.tx_res_big;
	c->ratelimited = st.ratelimited;
	c->no_dst = st.no_dst;
	c->tx_corr_ns = tx_corr_ns;
	c->tx_res_rms_ns = st.last_rms;
	c->tx_res_max_ns = st.last_max;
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
		uint64_t hw_ntp = timebase_ntp_from_sec_ns((uint64_t)(hw / NSEC_PER_SEC),
					    (uint32_t)(hw % NSEC_PER_SEC));
		bool stamped;

		k_mutex_lock(&lock, K_FOREVER);
		for (int i = 0; i < NCLIENT; i++) {
			if (clients[i].xl_rx == key && clients[i].xl_tx == 0U) {
				clients[i].xl_tx = hw_ntp;
				break;
			}
		}
		k_mutex_unlock(&lock);
		st.tx_hw++;
		/* residual only for replies the driver hook stamped (interleaved replies carry
		 * an older transmit timestamp)
		 */
		uint64_t tx_written = 0U;

		/* the net_pkt still holds the early estimate: the hook changed only the copy in
		 * the DMA buffer, so compare with the value it wrote
		 */
		stamped = false;
		K_SPINLOCK(&late_lock) {
			for (int i = 0; i < LATE_SLOTS; i++) {
				if (patched[i].key == key) {
					stamped = true;
					tx_written = patched[i].tx;
					patched[i].key = 0U;
					break;
				}
			}
		}
		if (!stamped) {
			return;
		}
		written = timebase_ntp_to_ns(tx_written);
	}
	res = hw - written;

	K_SPINLOCK(&stlock) {
		if (llabs(res) > 1000000) {
			st.tx_res_big++; /* clock stepped in between, or a stall: count, skip */
			K_SPINLOCK_BREAK;
		}
		st.tx_res_sum2 += (double)res * res;
		st.tx_res_n++;
		if (llabs(res) > llabs(st.tx_res_max)) {
			st.tx_res_max = (int32_t)res;
		}
		/* converge fast on the first replies, then track the systematic part slowly */
		tx_corr_ns += (int32_t)(st.tx_res_n <= 16U && st.late_ts <= 16U ? res / 2 : res / 8);
	}
}

/*
 * Called by the Ethernet driver with the finished frame in the DMA buffer, right before
 * transmission starts: stamp a basic-mode reply with the PTP clock now and fix the UDP
 * checksum incrementally (RFC 1624).
 */
void eth_stm32_tx_frame_hook(const struct device *dev, uint8_t *f, size_t len);

void eth_stm32_tx_frame_hook(const struct device *dev, uint8_t *f, size_t len)
{
	size_t udp;
	uint16_t et, ck;
	uint8_t *n;
	uint64_t key, tx;
	bool match = false;

	ARG_UNUSED(dev);
	if (len < 14U + 20U + 8U + NTP_LEN) {
		return;
	}
	et = sys_get_be16(&f[12]);
	if (et == 0x0800U && (f[14] >> 4) == 4U && f[23] == 17U) {
		udp = 14U + (f[14] & 0x0FU) * 4U;
	} else if (et == 0x86DDU && f[20] == 17U) {
		udp = 14U + 40U;
	} else {
		return;
	}
	if (udp + 8U + NTP_LEN > len || sys_get_be16(&f[udp]) != NTP_PORT) {
		return;
	}
	n = &f[udp + 8U];
	key = sys_get_be64(&n[32]);
	K_SPINLOCK(&late_lock) {
		for (int i = 0; i < LATE_SLOTS; i++) {
			if (late_key[i] != 0U && late_key[i] == key) {
				match = true;
				late_key[i] = 0U;
				break;
			}
		}
	}
	if (!match) {
		return;
	}
	tx = timebase_now_ntp(tx_corr_ns);
	if (tx == key) {
		tx++;
	}
	ck = sys_get_be16(&f[udp + 6U]);
	if (ck != 0U || et == 0x86DDU) { /* IPv4 may send without checksum (0) */
		uint32_t sum = (uint16_t)~ck;

		for (int i = 0; i < 8; i += 2) {
			sum += (uint16_t)~sys_get_be16(&n[40 + i]);
		}
		sys_put_be64(tx, &n[40]);
		for (int i = 0; i < 8; i += 2) {
			sum += sys_get_be16(&n[40 + i]);
		}
		while (sum >> 16) {
			sum = (sum & 0xFFFFU) + (sum >> 16);
		}
		ck = (uint16_t)~sum;
		sys_put_be16(ck == 0U ? 0xFFFFU : ck, &f[udp + 6U]);
	} else {
		sys_put_be64(tx, &n[40]);
	}
	K_SPINLOCK(&late_lock) {
		patched[patched_next % LATE_SLOTS].key = key;
		patched[patched_next % LATE_SLOTS].tx = tx;
		patched_next++;
	}
	st.late_ts++;
}

static void handle(int sock)
{
	uint8_t req[NTP_LEN + 64], rsp[NTP_LEN];
	struct net_sockaddr_storage peer;
	uint8_t cbuf[NET_CMSG_SPACE(sizeof(struct net_ptp_time)) +
		     NET_CMSG_SPACE(sizeof(struct net_in6_pktinfo))];
	uint8_t sbuf[NET_CMSG_SPACE(sizeof(struct net_in6_pktinfo))];
	bool have_dst6 = false;
	struct net_in6_pktinfo dst6;
	struct net_iovec iov = {.iov_base = req, .iov_len = sizeof(req)};
	struct net_msghdr msg = {
		.msg_name = &peer, .msg_namelen = sizeof(peer),
		.msg_iov = &iov, .msg_iovlen = 1,
		.msg_control = cbuf, .msg_controllen = sizeof(cbuf),
	};
	struct net_cmsghdr *cm;
	uint64_t rx_ntp = 0, req_org, req_rx, req_tx, prev_tx = 0;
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
				rx_ntp = timebase_ntp_from_sec_ns(ts.second, ts.nanosecond);
				st.rx_hw++;
			}
		} else if (cm->cmsg_level == NET_IPPROTO_IPV6 &&
			   cm->cmsg_type == ZSOCK_IPV6_PKTINFO &&
			   cm->cmsg_len == NET_CMSG_LEN(sizeof(dst6))) {
			memcpy(&dst6, NET_CMSG_DATA(cm), sizeof(dst6));
			have_dst6 = true;
		}
	}
	if (rx_ntp == 0U) {
		rx_ntp = timebase_now_ntp(0);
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
	int ci = client_note((struct net_sockaddr *)&peer);

	if (ci < 0) {
		st.ratelimited++;
		return; /* over the per-client rate limit: no answer */
	}
	req_org = sys_get_be64(&req[24]);
	req_rx = sys_get_be64(&req[32]);
	req_tx = sys_get_be64(&req[40]);
	{
		uint32_t gen = timebase_steps();
		struct client *c = &clients[ci];

		k_mutex_lock(&lock, K_FOREVER);
		/* RFC 9769: interleaved if the origin is the receive timestamp of our last
		 * response to this client
		 */
		if (req_org != 0U && req_rx != req_tx && c->xl_rx == req_org) {
			if (c->xl_tx != 0U && c->xl_gen == gen) {
				prev_tx = c->xl_tx;
				il = true;
				c->xl++;
			} else {
				st.xleave_nots++;
			}
		}
		/* this response; its HW TX timestamp is filled in by tx_timestamp_cb */
		c->xl_rx = rx_ntp;
		c->xl_tx = 0U;
		c->xl_gen = gen;
		k_mutex_unlock(&lock);
	}
	memset(rsp, 0, sizeof(rsp));
	rsp[0] = (uint8_t)((ref.li << 6) | (req[0] & 0x38) | 4U); /* LI, VN, server */
	rsp[1] = ref.stratum;
	rsp[2] = req[2];                      /* poll */
	rsp[3] = (uint8_t)PRECISION_LOG2;
	/* root delay and root dispersion in 16.16 seconds */
	sys_put_be32((uint32_t)(((uint64_t)ref.delay_us << 16) / 1000000U), &rsp[4]);
	sys_put_be32((uint32_t)(((uint64_t)ref.disp_us << 16) / 1000000U + 1U), &rsp[8]);
	memcpy(&rsp[12], &ref.refid, 4);
	sys_put_be64(ref.ref_ntp, &rsp[16]);
	sys_put_be64(rx_ntp, &rsp[32]);
	if (il) {
		sys_put_be64(req_rx, &rsp[24]);
		sys_put_be64(prev_tx, &rsp[40]);
		st.xleave++;
	} else {
		/* estimate; the driver hook overwrites it with the clock read right before DMA */
		uint64_t tx = timebase_now_ntp(SW_TX_CORR_NS);

		sys_put_be64(req_tx, &rsp[24]);
		sys_put_be64(tx == rx_ntp ? tx + 1U : tx, &rsp[40]);
		K_SPINLOCK(&late_lock) {
			late_key[late_next++ % LATE_SLOTS] = rx_ntp;
		}
	}
	/* reply from the address the request went to: with several IPv6 addresses (SLAAC,
	 * ::c89) source selection may pick another one, which connected clients and the
	 * router's NAT reject
	 */
	iov.iov_base = rsp;
	iov.iov_len = sizeof(rsp);
	msg.msg_control = NULL;
	msg.msg_controllen = 0;
	if (have_dst6) {
		memset(sbuf, 0, sizeof(sbuf));
		msg.msg_control = sbuf;
		msg.msg_controllen = sizeof(sbuf);
		cm = NET_CMSG_FIRSTHDR(&msg);
		cm->cmsg_level = NET_IPPROTO_IPV6;
		cm->cmsg_type = ZSOCK_IPV6_PKTINFO;
		cm->cmsg_len = NET_CMSG_LEN(sizeof(dst6));
		memcpy(NET_CMSG_DATA(cm), &dst6, sizeof(dst6));
	} else if (peer.ss_family == NET_AF_INET6) {
		st.no_dst++;
	}
	if (zsock_sendmsg(sock, &msg, 0) == sizeof(rsp)) {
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
		if (zsock_setsockopt(s, NET_IPPROTO_IPV6, ZSOCK_IPV6_RECVPKTINFO, &one,
				     sizeof(one)) < 0) {
			printk("ntp: IPV6_RECVPKTINFO failed %d\n", errno);
		}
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
	int64_t next_stats;

	k_sleep(K_MSEC(1000)); /* let the network come up first */
	next_stats = k_uptime_get() + 60000;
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

	int64_t last_rx_ms = k_uptime_get();
	uint32_t last_rx = 0U;
	bool dead_logged = false;

	while (true) {
		int64_t now = k_uptime_get();

		/*
		 * Watchdog: this thread loops even when nothing arrives, so beat only while the
		 * network shows signs of life (a request, or an upstream reply). The Ethernet
		 * driver cannot recover from a DMA error and the stack can run out of buffers;
		 * a reset is the only way out then. Clients poll every 16-1024 s and upstream
		 * every 64 s, so 15 min of silence means it is stuck (or the cable is out: a
		 * reboot every 15 min does no harm then).
		 */
		if (st.rx != last_rx) {
			last_rx = st.rx;
			last_rx_ms = now;
		}
		if (now - last_rx_ms < NET_DEAD_MS || now - upstream_last_reply_ms() < NET_DEAD_MS) {
			health_beat(HB_NTP);
			dead_logged = false;
		} else if (!dead_logged) {
			printk("ntp: no request and no upstream reply for %d min: network stuck, "
			       "letting the watchdog reset\n", NET_DEAD_MS / 60000);
			dead_logged = true;
		}
		if (zsock_poll(fds, nfds, 1000) > 0) {
			for (int i = 0; i < nfds; i++) {
				if ((fds[i].revents & ZSOCK_POLLIN) != 0) {
					handle(fds[i].fd);
				}
			}
		}
		if (k_uptime_get() >= next_stats) {
			next_stats += 60000;
			K_SPINLOCK(&stlock) {
				st.last_rms = st.tx_res_n ?
					(float)sqrt(st.tx_res_sum2 / st.tx_res_n) : 0.0f;
				st.last_max = st.tx_res_max;
				st.tx_res_sum2 = 0.0;
				st.tx_res_n = 0U;
				st.tx_res_max = 0;
			}
			printk("ntp: rx %u tx %u (xleave %u) bad %u unsync %u limited %u | rx ts hw %u "
			       "sw %u | tx ts hw %u late %u, tx_corr %d ns, residual rms %.0f ns max %d "
			       "ns, >1 ms %u\n",
			       st.rx, st.tx, st.xleave, st.bad, st.unsync, st.ratelimited, st.rx_hw,
			       st.rx_sw, st.tx_hw, st.late_ts, tx_corr_ns, (double)st.last_rms,
			       st.last_max, st.tx_res_big);
		}
	}
}

K_THREAD_DEFINE(ntp_tid, 4096, ntp_main, NULL, NULL, NULL, 4, 0, K_TICKS_FOREVER);

void ntp_start(void)
{
	k_thread_start(ntp_tid);
}
