/* SPDX-License-Identifier: Apache-2.0 */
/*
 * NUCLEO-H723ZG GPS-disciplined stratum-1 NTP server.
 *
 * Module map and data flow:
 *   pps.c      TIM2 input capture of the GPS PPS edge, paired with a snapshot of the ETH PTP time
 *   nmea.c     NMEA parser: UTC second labelling each PPS edge, fix/satellite counters
 *   gnss.c     u-blox UART RX + UBX decoding (TIM-TP qErr, NAV-SAT, MON-RF, SEC-SIG, TIM-SVIN)
 *   gnss_cfg.c receiver configuration, survey-in -> fixed position stored in flash
 *   servo.c    PI loop: PPS (+ qErr from gnss) -> PTP clock step / phase jump / rate (timebase.c)
 *   tempco.c   crystal temperature model, steers the rate in holdover (no PPS)
 *   upstream.c NTP fallback: steers the PTP clock when PPS and holdover are gone, monitors otherwise
 *   leap.c     leap second announcement (GNSS NAV-TIMELS, upstream vote) and execution
 *   reference.c  which reference the server announces (GPS, holdover, upstream, none)
 *   ntp.c      NTP server (HW timestamps, interleaved mode) serving the PTP clock
 *   uart_bridge.c  network access to the GPS UART (TCP 2217, key login), tools/uart_bridge.py
 *   web.c      HTTP dashboard/metrics/JSON (status.c, metrics.c, history.c, webbuf.c)
 *   health.c   watchdog + thread heartbeats, reset cause, fatal error handler
 *   fwupdate.c MCUboot image info, confirm/revert;  netcfg.c service ULA, RS, DNS-SD
 *   storage.c, netlog.c, iid_secret.c  flash records, /log console ring, IPv6 IID secret
 */
#include <zephyr/kernel.h>
#include <zephyr/net/net_if.h>
#include <zephyr/net/net_ip.h>

#include "statusled.h"
#include "health.h"
#include "fwupdate.h"
#include "netcfg.h"
#include "servo.h"
#include "gnss.h"
#include "tempco.h"

void uart_bridge_start(void);
#include "ntp.h"
#include "web.h"
#include "upstream.h"
#include "leap.h"
#include "timebase.h"

int main(void)
{
	struct net_if *iface = net_if_get_default();
	char buf[NET_IPV6_ADDR_LEN];
	uint32_t tick = 0U;

	printk("\n=== ntp_server: GPS-disciplined stratum-1 NTP on NUCLEO-H723ZG ===\n");
	health_init();
	fwupdate_init();

	servo_start();
	gnss_start();
	tempco_start();
	ntp_start();
	web_start();
	upstream_start();
	uart_bridge_start();

	while (true) {
		bool healthy;


		k_sleep(K_SECONDS(1));
		healthy = health_tick();
		fwupdate_tick(healthy);
		netcfg_tick();
		leap_tick();
		statusled_tick();

		if (++tick % 60U != 0U) {
			continue;
		}
		iface = net_if_get_default();
		struct net_in_addr *a4 = net_if_ipv4_get_global_addr(iface, NET_ADDR_PREFERRED);
		struct net_in6_addr *a6 = net_if_ipv6_get_global_addr(NET_ADDR_PREFERRED, &iface);

		printk("status: link %s, IPv4 %s", net_if_is_up(iface) ? "up" : "down",
		       a4 ? net_addr_ntop(NET_AF_INET, a4, buf, sizeof(buf)) : "-");
		struct servo_state sv;

		servo_get(&sv);
		printk(", IPv6 %s | servo stepped %d locked %u s, err %lld ns, rate %.1f ppb\n",
		       a6 ? net_addr_ntop(NET_AF_INET6, a6, buf, sizeof(buf)) : "-",
		       sv.stepped, sv.locked_n, (long long)sv.last_err_ns, timebase_rate_ppb());
	}
	return 0;
}
