/* SPDX-License-Identifier: Apache-2.0 */
/*
 * Network access to the GPS module's UART (TCP 2217), for u-center, pyubx2 and firmware
 * updates without unwiring anything. Client: tools/uart_bridge.py (local pty or TCP port).
 *
 * Login: challenge-response with a 32-byte key compiled in from
 * ~/.config/ntp-nucleo/uart-bridge.key (outside the repo; without it the bridge is not built).
 *   server: "NTPN-UART 1 <nonce, 32 hex>\n"
 *   client: "AUTH <HMAC-SHA256(key, "ntp-nucleo uart-bridge v1" || nonce), 64 hex>\n"
 *   server: "OK <baud>\n" or "DENIED\n" (5 failures in a row: no logins for 60 s)
 * The key never crosses the network and a recorded login cannot be replayed. The session
 * itself is not encrypted (UBX traffic on the LAN).
 *
 * Session: raw bytes both ways, 0xFF escaped as FF FF. Commands, client to server:
 *   FF 01 <baud, 4 bytes big endian>  set the UART rate (answer FF 02 <rate set, 0 = failed>)
 * While a session runs, this firmware's own module traffic (configuration, database backup)
 * is paused; afterwards the UART goes back to 115200 and the module is configured again
 * (with a baud rate search if the session changed the module's rate).
 */
#include <errno.h>
#include <stdio.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/net/socket.h>
#include <zephyr/random/random.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/fdtable.h>
#include <psa/crypto.h>

#include "gnss.h"
#include "gnss_priv.h"

#ifdef UART_BRIDGE_KEY
#include "uart_bridge_key.h" /* generated into the build directory by CMakeLists.txt */

#define BRIDGE_PORT  2217
#define CTX          "ntp-nucleo uart-bridge v1"
#define FAIL_MAX     5
#define LOCKOUT_MS   60000
#define LOGIN_MS     5000

static int fails;
static int64_t locked_until;

static int listen_on(int family)
{
	int s = zsock_socket(family, NET_SOCK_STREAM, NET_IPPROTO_TCP);
	int one = 1, ret;

	if (s < 0) {
		return -1;
	}
	(void)zsock_setsockopt(s, ZSOCK_SOL_SOCKET, ZSOCK_SO_REUSEADDR, &one, sizeof(one));
	if (family == NET_AF_INET6) {
		struct net_sockaddr_in6 a = {.sin6_family = NET_AF_INET6,
					     .sin6_port = net_htons(BRIDGE_PORT)};

		(void)zsock_setsockopt(s, NET_IPPROTO_IPV6, ZSOCK_IPV6_V6ONLY, &one, sizeof(one));
		a.sin6_addr = net_in6addr_any;
		ret = zsock_bind(s, (struct net_sockaddr *)&a, sizeof(a));
	} else {
		struct net_sockaddr_in a = {.sin_family = NET_AF_INET,
					    .sin_port = net_htons(BRIDGE_PORT)};

		ret = zsock_bind(s, (struct net_sockaddr *)&a, sizeof(a));
	}
	(void)zsock_fcntl(s, ZVFS_F_SETFL, ZVFS_O_NONBLOCK);
	if (ret < 0 || zsock_listen(s, 1) < 0) {
		zsock_close(s);
		return -1;
	}
	return s;
}

static int send_all(int fd, const void *buf, size_t len)
{
	const uint8_t *p = buf;

	while (len > 0U) {
		ssize_t n = zsock_send(fd, p, len, 0);

		if (n <= 0) {
			return -1; /* SO_SNDTIMEO expired or the peer is gone */
		}
		p += n;
		len -= (size_t)n;
	}
	return 0;
}

static int hexval(char c)
{
	return c >= '0' && c <= '9' ? c - '0' : c >= 'a' && c <= 'f' ? c - 'a' + 10 :
	       c >= 'A' && c <= 'F' ? c - 'A' + 10 : -1;
}

/* read one line (without '\n') within the deadline */
static int read_line(int fd, char *buf, size_t max, int64_t deadline)
{
	size_t n = 0U;

	while (n < max - 1U) {
		struct zsock_pollfd p = {.fd = fd, .events = ZSOCK_POLLIN};
		int left = (int)(deadline - k_uptime_get());

		if (left <= 0 || zsock_poll(&p, 1, left) <= 0) {
			return -1;
		}
		ssize_t r = zsock_recv(fd, &buf[n], 1, ZSOCK_MSG_DONTWAIT);

		if (r <= 0) {
			return -1;
		}
		if (buf[n] == '\n') {
			buf[n] = '\0';
			return (int)n;
		}
		n++;
	}
	return -1;
}

static bool login(int fd, const char *peer)
{
	uint8_t nonce[16], mac[32], msg[sizeof(CTX) - 1 + sizeof(nonce)];
	char line[80];
	static const uint8_t key[32] = UART_BRIDGE_KEY_BYTES;
	psa_key_attributes_t at = PSA_KEY_ATTRIBUTES_INIT;
	psa_key_id_t kid;
	bool ok = false;
	int n;

	if (k_uptime_get() < locked_until) {
		(void)send_all(fd, "DENIED\n", 7);
		printk("uart bridge: %s refused (locked after %d failed logins)\n", peer, fails);
		return false;
	}
	if (sys_csrand_get(nonce, sizeof(nonce)) != 0) {
		return false;
	}
	n = snprintf(line, sizeof(line), "NTPN-UART 1 ");
	for (size_t i = 0; i < sizeof(nonce); i++) {
		n += snprintf(&line[n], sizeof(line) - n, "%02x", nonce[i]);
	}
	line[n++] = '\n';
	if (send_all(fd, line, (size_t)n) != 0) {
		return false;
	}
	n = read_line(fd, line, sizeof(line), k_uptime_get() + LOGIN_MS);
	if (n == 5 + 64 && strncmp(line, "AUTH ", 5) == 0) {
		bool hex_ok = true;

		for (int i = 0; i < 32; i++) {
			int hi = hexval(line[5 + 2 * i]), lo = hexval(line[6 + 2 * i]);

			hex_ok = hex_ok && hi >= 0 && lo >= 0;
			mac[i] = (uint8_t)((hi << 4) | lo);
		}
		memcpy(msg, CTX, sizeof(CTX) - 1);
		memcpy(&msg[sizeof(CTX) - 1], nonce, sizeof(nonce));
		psa_set_key_usage_flags(&at, PSA_KEY_USAGE_VERIFY_MESSAGE);
		psa_set_key_algorithm(&at, PSA_ALG_HMAC(PSA_ALG_SHA_256));
		psa_set_key_type(&at, PSA_KEY_TYPE_HMAC);
		if (hex_ok && psa_crypto_init() == PSA_SUCCESS &&
		    psa_import_key(&at, key, sizeof(key), &kid) == PSA_SUCCESS) {
			/* constant-time comparison inside PSA */
			ok = psa_mac_verify(kid, PSA_ALG_HMAC(PSA_ALG_SHA_256), msg, sizeof(msg),
					    mac, sizeof(mac)) == PSA_SUCCESS;
			(void)psa_destroy_key(kid);
		}
	}
	if (!ok) {
		fails++;
		if (fails >= FAIL_MAX) {
			locked_until = k_uptime_get() + LOCKOUT_MS;
		}
		(void)send_all(fd, "DENIED\n", 7);
		printk("uart bridge: login from %s FAILED (%d in a row)\n", peer, fails);
		return false;
	}
	fails = 0;
	n = snprintf(line, sizeof(line), "OK %u\n", gnss_uart_baud());
	return send_all(fd, line, (size_t)n) == 0;
}

static void reply_baud(int fd, uint32_t baud)
{
	uint8_t r[2 + 8];
	size_t n = 2U;
	uint8_t b[4];

	sys_put_be32(baud, b);
	r[0] = 0xFF;
	r[1] = 0x02;
	for (int i = 0; i < 4; i++) {
		r[n++] = b[i];
		if (b[i] == 0xFF) {
			r[n++] = 0xFF;
		}
	}
	(void)send_all(fd, r, n);
}

static void session(int fd, const struct zsock_pollfd *lfds, int nl, const char *peer)
{
	static uint8_t in[512], out[1024], tx[512];
	uint32_t rx_bytes = 0U, tx_bytes = 0U;
	int64_t t0 = k_uptime_get();
	/* escape parser: 0 data, 1 after FF, 2.. collecting the baud argument */
	int st = 0, argn = 0;
	uint8_t arg[4];
	bool arg_ff = false;

	if (!gnss_bridge_pause(true)) {
		printk("uart bridge: configuration thread did not pause, continuing anyway\n");
	}
	gnss_tap_enable(true);
	printk("uart bridge: session with %s started (%u baud)\n", peer, gnss_uart_baud());
	for (;;) {
		struct zsock_pollfd p[3] = {{.fd = fd, .events = ZSOCK_POLLIN}};
		int np = 1;

		for (int i = 0; i < nl; i++) {
			p[np++] = (struct zsock_pollfd){.fd = lfds[i].fd, .events = ZSOCK_POLLIN};
		}
		(void)zsock_poll(p, np, 5);
		for (int i = 1; i < np; i++) { /* one session at a time */
			if ((p[i].revents & ZSOCK_POLLIN) != 0) {
				int c = zsock_accept(p[i].fd, NULL, NULL);

				if (c >= 0) {
					(void)zsock_send(c, "BUSY\n", 5, ZSOCK_MSG_DONTWAIT);
					zsock_close(c);
				}
			}
		}
		/* network -> module */
		if ((p[0].revents & (ZSOCK_POLLIN | ZSOCK_POLLHUP | ZSOCK_POLLERR)) != 0) {
			ssize_t r = zsock_recv(fd, in, sizeof(in), ZSOCK_MSG_DONTWAIT);
			size_t nt = 0U;

			if (r <= 0) {
				break;
			}
			for (ssize_t i = 0; i < r; i++) {
				uint8_t c = in[i];

				if (st == 0) {
					if (c == 0xFF) {
						st = 1;
					} else {
						tx[nt++] = c;
					}
				} else if (st == 1) {
					if (c == 0xFF) {
						tx[nt++] = 0xFF;
						st = 0;
					} else if (c == 0x01) {
						st = 2;
						argn = 0;
						arg_ff = false;
					} else {
						st = 0; /* unknown command: ignored */
					}
				} else { /* baud argument, 0xFF doubled */
					if (c == 0xFF && !arg_ff) {
						arg_ff = true;
						continue;
					}
					arg_ff = false;
					arg[argn++] = c;
					if (argn == 4) {
						uint32_t b = sys_get_be32(arg);

						if (nt > 0U) { /* data before the change at the old rate */
							gnss_uart_write(tx, nt);
							tx_bytes += nt;
							nt = 0U;
						}
						k_sleep(K_MSEC(5)); /* last byte leaves the shift register */
						int e = gnss_uart_set_baud(b);

						printk("uart bridge: baud %u: %s\n", b, e ? "FAILED" : "ok");
						reply_baud(fd, e ? 0U : b);
						st = 0;
					}
				}
			}
			if (nt > 0U) {
				gnss_uart_write(tx, nt);
				tx_bytes += nt;
			}
		}
		/* module -> network */
		uint32_t n;

		while ((n = gnss_tap_get(in, sizeof(in) / 2)) > 0U) {
			size_t no = 0U;

			for (uint32_t i = 0; i < n; i++) {
				out[no++] = in[i];
				if (in[i] == 0xFF) {
					out[no++] = 0xFF;
				}
			}
			if (send_all(fd, out, no) != 0) {
				goto end;
			}
			rx_bytes += n;
		}
	}
end:
	gnss_tap_enable(false);
	if (gnss_uart_baud() != GNSS_BAUD) {
		(void)gnss_uart_set_baud(GNSS_BAUD);
	}
	(void)gnss_bridge_pause(false);
	printk("uart bridge: session with %s over after %lld s: %u bytes to the module, "
	       "%u from it, %u lost\n", peer, (k_uptime_get() - t0) / 1000, tx_bytes, rx_bytes,
	       gnss_tap_overruns());
}

static void bridge_main(void)
{
	struct zsock_pollfd lfds[2];
	int nl = 0;

	k_sleep(K_MSEC(3000));
	lfds[nl].fd = listen_on(NET_AF_INET);
	if (lfds[nl].fd >= 0) {
		lfds[nl++].events = ZSOCK_POLLIN;
	}
	lfds[nl].fd = listen_on(NET_AF_INET6);
	if (lfds[nl].fd >= 0) {
		lfds[nl++].events = ZSOCK_POLLIN;
	}
	printk("uart bridge: TCP %d (%d sockets), key login\n", BRIDGE_PORT, nl);
	while (true) {
		if (zsock_poll(lfds, nl, 1000) <= 0) {
			continue;
		}
		for (int i = 0; i < nl; i++) {
			if ((lfds[i].revents & ZSOCK_POLLIN) == 0) {
				continue;
			}
			struct net_sockaddr_storage sa;
			net_socklen_t sl = sizeof(sa);
			int c = zsock_accept(lfds[i].fd, (struct net_sockaddr *)&sa, &sl);
			char peer[NET_INET6_ADDRSTRLEN] = "?";
			struct zsock_timeval tv = {.tv_sec = 5};

			if (c < 0) {
				continue;
			}
			(void)zsock_fcntl(c, ZVFS_F_SETFL, 0);
			if (sa.ss_family == NET_AF_INET6) {
				(void)zsock_inet_ntop(NET_AF_INET6,
						      &((struct net_sockaddr_in6 *)&sa)->sin6_addr,
						      peer, sizeof(peer));
			} else {
				(void)zsock_inet_ntop(NET_AF_INET,
						      &((struct net_sockaddr_in *)&sa)->sin_addr,
						      peer, sizeof(peer));
			}
			if (zsock_setsockopt(c, ZSOCK_SOL_SOCKET, ZSOCK_SO_SNDTIMEO, &tv,
					     sizeof(tv)) == 0 && login(c, peer)) {
				session(c, lfds, nl, peer);
			}
			zsock_close(c);
		}
	}
}

K_THREAD_DEFINE(bridge_tid, 3072, bridge_main, NULL, NULL, NULL, 9, 0, K_TICKS_FOREVER);

void uart_bridge_start(void)
{
	k_thread_start(bridge_tid);
}
#else
void uart_bridge_start(void)
{
	printk("uart bridge: not built (no ~/.config/ntp-nucleo/uart-bridge.key at build time)\n");
}
#endif
