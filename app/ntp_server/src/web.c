/* SPDX-License-Identifier: Apache-2.0 */
/*
 * HTTP on port 80: dashboard (/), Prometheus metrics (/metrics), /status.json, /history.json,
 * /threads (thread dump into /log).
 * One connection at a time; Connection: close. History rings are filled by the servo.
 */
#include <zephyr/kernel.h>
#include <zephyr/net/socket.h>
#include <zephyr/sys/fdtable.h>
#include <string.h>
#include <strings.h>

#include "web.h"
#include "web_priv.h"
#include "health.h"
#include "gnss.h"

#define HTTP_PORT  80
#define CONN_MS    5000  /* whole connection, request and response */

static const uint8_t dashboard_gz[] = {
#include "dashboard.html.gz.inc"
};

static void hdr(struct wbuf *w, const char *status, const char *type, const char *extra)
{
	wpr(w, "HTTP/1.1 %s\r\nContent-Type: %s\r\nCache-Control: no-store\r\n%s"
	    "Connection: close\r\n\r\n", status, type, extra);
}

/* case-insensitive search for a header line "name: value" */
static bool has_header(const char *req, const char *line)
{
	size_t n = strlen(line);

	for (const char *p = strstr(req, "\r\n"); p != NULL; p = strstr(p + 2, "\r\n")) {
		if (strncasecmp(p + 2, line, n) == 0) {
			return true;
		}
	}
	return false;
}

static void serve(int fd)
{
	static struct wbuf w;
	char req[768];
	size_t n = 0;
	char *path, *end;
	struct zsock_timeval tv = {.tv_sec = 1};
	int64_t deadline = k_uptime_get() + CONN_MS;

	if (zsock_setsockopt(fd, ZSOCK_SOL_SOCKET, ZSOCK_SO_RCVTIMEO, &tv, sizeof(tv)) < 0 ||
	    zsock_setsockopt(fd, ZSOCK_SOL_SOCKET, ZSOCK_SO_SNDTIMEO, &tv, sizeof(tv)) < 0) {
		printk("web: socket timeouts unavailable (%d), dropping connection\n", errno);
		return;
	}
	while (n < sizeof(req) - 1 && k_uptime_get() < deadline) {
		/* wait with poll so a client that sends nothing (or whose segments were
		 * dropped) can never hold this thread past the deadline
		 */
		struct zsock_pollfd p = {.fd = fd, .events = ZSOCK_POLLIN};
		int pr = zsock_poll(&p, 1, (int)CLAMP(deadline - k_uptime_get(), 0, 1000));
		ssize_t r;

		health_beat(HB_WEB);
		if (pr == 0) {
			continue;
		}
		if (pr < 0) {
			break;
		}
		r = zsock_recv(fd, req + n, sizeof(req) - 1 - n, ZSOCK_MSG_DONTWAIT);
		if (r < 0 && errno == EAGAIN) {
			continue;
		}
		if (r <= 0) {
			break;
		}
		n += (size_t)r;
		req[n] = '\0';
		if (strstr(req, "\r\n\r\n") != NULL) {
			break;
		}
	}
	req[n] = '\0';
	w = (struct wbuf){.fd = fd, .deadline_ms = deadline};
	if (strncmp(req, "POST /survey/restart ", 21) == 0) {
		/* a custom header makes browsers ask (CORS preflight, never answered) before
		 * sending it from another site: only the dashboard itself can trigger this
		 */
		if (!has_header(req, "X-Ntp-Dashboard: 1")) {
			hdr(&w, "403 Forbidden", "text/plain", "");
			wflush(&w);
			return;
		}
		gnss_survey_restart();
		hdr(&w, "200 OK", "application/json", "");
		wpr(&w, "{\"ok\":true}");
		wflush(&w);
		return;
	}
	if (strncmp(req, "GET ", 4) != 0) {
		hdr(&w, "405 Method Not Allowed", "text/plain", "");
		wflush(&w);
		return;
	}
	path = req + 4;
	end = strpbrk(path, " ?\r\n");
	if (end != NULL) {
		*end = '\0';
	}
	if (strcmp(path, "/") == 0 || strcmp(path, "/index.html") == 0) {
		char extra[64];

		snprintk(extra, sizeof(extra), "Content-Encoding: gzip\r\nContent-Length: %u\r\n",
			 (unsigned int)sizeof(dashboard_gz));
		hdr(&w, "200 OK", "text/html; charset=utf-8", extra);
		wput(&w, dashboard_gz, sizeof(dashboard_gz));
	} else if (strcmp(path, "/metrics") == 0) {
		take_snap(&web_snap);
		hdr(&w, "200 OK", "text/plain; version=0.0.4", "");
		send_metrics(&w);
	} else if (strcmp(path, "/status.json") == 0) {
		take_snap(&web_snap);
		hdr(&w, "200 OK", "application/json", "");
		send_status(&w);
	} else if (strcmp(path, "/log") == 0) {
		hdr(&w, "200 OK", "text/plain; charset=utf-8", "");
		send_log(&w);
	} else if (strcmp(path, "/threads") == 0) {
		/* the watchdog's stall dump on demand: written to /log, then shown. At most once a
		 * minute, so requests cannot flush the post-mortem log out of the ring
		 */
		static int64_t last_dump_ms = -60000;

		if (k_uptime_get() - last_dump_ms >= 60000) {
			last_dump_ms = k_uptime_get();
			health_dump_threads();
		}
		hdr(&w, "200 OK", "text/plain; charset=utf-8", "");
		send_log(&w);
	} else if (strcmp(path, "/sky.json") == 0) {
		hdr(&w, "200 OK", "application/json", "");
		send_sky(&w);
	} else if (strcmp(path, "/history.json") == 0) {
		hdr(&w, "200 OK", "application/json", "");
		send_history(&w);
	} else {
		hdr(&w, "404 Not Found", "text/plain", "");
		wpr(&w, "not found\n");
	}
	wflush(&w);
}

static int listen_on(int family)
{
	int s = zsock_socket(family, NET_SOCK_STREAM, NET_IPPROTO_TCP);
	int one = 1;
	int ret;

	if (s < 0) {
		printk("web: socket(%d) failed %d\n", family, errno);
		return -1;
	}
	(void)zsock_setsockopt(s, ZSOCK_SOL_SOCKET, ZSOCK_SO_REUSEADDR, &one, sizeof(one));
	if (family == NET_AF_INET6) {
		struct net_sockaddr_in6 a = {.sin6_family = NET_AF_INET6,
					     .sin6_port = net_htons(HTTP_PORT)};

		(void)zsock_setsockopt(s, NET_IPPROTO_IPV6, ZSOCK_IPV6_V6ONLY, &one, sizeof(one));
		a.sin6_addr = net_in6addr_any;
		ret = zsock_bind(s, (struct net_sockaddr *)&a, sizeof(a));
	} else {
		struct net_sockaddr_in a = {.sin_family = NET_AF_INET,
					    .sin_port = net_htons(HTTP_PORT)};

		ret = zsock_bind(s, (struct net_sockaddr *)&a, sizeof(a));
	}
	(void)zsock_fcntl(s, ZVFS_F_SETFL, ZVFS_O_NONBLOCK); /* accept() after poll never waits */
	if (ret < 0 || zsock_listen(s, 2) < 0) {
		printk("web: bind/listen(%d) failed %d\n", family, errno);
		zsock_close(s);
		return -1;
	}
	return s;
}

static void web_main(void)
{
	struct zsock_pollfd fds[2];
	int nfds = 0;

	k_sleep(K_MSEC(2000)); /* let the network come up first */
	fds[nfds].fd = listen_on(NET_AF_INET);
	if (fds[nfds].fd >= 0) {
		fds[nfds++].events = ZSOCK_POLLIN;
	}
	fds[nfds].fd = listen_on(NET_AF_INET6);
	if (fds[nfds].fd >= 0) {
		fds[nfds++].events = ZSOCK_POLLIN;
	}
	printk("web: HTTP on port %d (%d sockets), dashboard %u bytes gz\n", HTTP_PORT, nfds,
	       (unsigned int)sizeof(dashboard_gz));

	while (true) {
		health_beat(HB_WEB);
		if (zsock_poll(fds, nfds, 1000) <= 0) {
			continue;
		}
		for (int i = 0; i < nfds; i++) {
			if ((fds[i].revents & ZSOCK_POLLIN) != 0) {
				int c = zsock_accept(fds[i].fd, NULL, NULL);

				if (c >= 0) {
					(void)zsock_fcntl(c, ZVFS_F_SETFL, 0);
					serve(c);
					zsock_close(c);
				}
			}
		}
	}
}

K_THREAD_DEFINE(web_tid, 6144, web_main, NULL, NULL, NULL, 8, 0, K_TICKS_FOREVER);

void web_start(void)
{
	k_thread_start(web_tid);
}
