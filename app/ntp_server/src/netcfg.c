/* SPDX-License-Identifier: Apache-2.0 */
/* Network configuration helpers: service ULA, router solicitation, DNS-SD registration. */
#include <zephyr/kernel.h>
#include <zephyr/net/net_if.h>
#include <zephyr/net/net_ip.h>
#include <zephyr/net/dns_sd.h>

#include "netcfg.h"

/* Optional service address (Kconfig NTP_SERVICE_IPV4 / NTP_SERVICE_IPV6, e.g. in local.conf):
 * the fixed IPv6 address is added only once DHCP has handed out the service IPv4, so a second
 * board on the same LAN (or the server being replaced) never claims it at the same time. */
#define SERVICE_IPV4     CONFIG_NTP_SERVICE_IPV4
#define SERVICE_ULA      CONFIG_NTP_SERVICE_IPV6

DNS_SD_REGISTER_UDP_SERVICE(ntp_sd, CONFIG_NET_HOSTNAME, "_ntp", "local", DNS_SD_EMPTY_TXT, 123);

static void service_ula_check(struct net_if *iface)
{
	static bool added;
	struct net_in_addr want4;
	struct net_in6_addr ula;
	struct net_in_addr *a4;

	if (added || iface == NULL || SERVICE_IPV4[0] == '\0' || SERVICE_ULA[0] == '\0') {
		return;
	}
	a4 = net_if_ipv4_get_global_addr(iface, NET_ADDR_PREFERRED);
	if (a4 == NULL || net_addr_pton(NET_AF_INET, SERVICE_IPV4, &want4) != 0 ||
	    a4->s_addr != want4.s_addr) {
		return;
	}
	if (net_addr_pton(NET_AF_INET6, SERVICE_ULA, &ula) == 0 &&
	    net_if_ipv6_addr_add(iface, &ula, NET_ADDR_MANUAL, 0) != NULL) {
		printk("net: holding %s, added service address %s\n", SERVICE_IPV4, SERVICE_ULA);
	}
	added = true;
}

/* Ask for a router advertisement once the link is up instead of waiting for the periodic
 * one (up to 10 min), and again if SLAAC has still produced no global address. */
static void rs_check(struct net_if *iface)
{
	static int64_t up_since;
	static int64_t last_rs;

	if (iface == NULL || !net_if_is_up(iface)) {
		up_since = 0;
		return;
	}
	if (up_since == 0) {
		up_since = k_uptime_get();
		return;
	}
	if (net_if_ipv6_get_global_addr(NET_ADDR_PREFERRED, &iface) != NULL) {
		return;
	}
	if (k_uptime_get() - up_since > 5000 && k_uptime_get() - last_rs > 60000) {
		last_rs = k_uptime_get();
		net_if_start_rs(iface);
	}
}

void netcfg_tick(void)
{
	service_ula_check(net_if_get_default());
	rs_check(net_if_get_default());
}
