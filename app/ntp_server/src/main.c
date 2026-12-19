/* NUCLEO-H723ZG GPS stratum-1 NTP server: watchdog feeder, mDNS/DNS-SD, status. */
#include <zephyr/kernel.h>
#include <zephyr/sys/reboot.h>
#include <zephyr/storage/flash_map.h>
#include <zephyr/drivers/watchdog.h>
#include <zephyr/drivers/hwinfo.h>
#include <zephyr/net/net_if.h>
#include <zephyr/net/net_ip.h>
#include <zephyr/net/dns_sd.h>

#include "timing.h"

#define WDT_TIMEOUT_MS   16000
#define HB_SERVO_MAX_MS  10000   /* servo loops at least every ~4 s */
#define HB_NTP_MAX_MS    10000   /* ntp polls every 1 s */
#define HB_UP_MAX_MS     120000
/* Service addresses: the ULA is added only once DHCP has handed out the service IPv4
 * (the old old-server still holds the ULA until the cutover). */
#define SERVICE_IPV4     "192.0.2.6"
#define SERVICE_ULA      "2001:db8:0::c89"
  /* upstream: per query <= ~1 s, sleeps in 1 s steps; DNS may stall */

DNS_SD_REGISTER_UDP_SERVICE(ntp_sd, CONFIG_NET_HOSTNAME, "_ntp", "local", DNS_SD_EMPTY_TXT, 123);

static const struct device *const wdt = DEVICE_DT_GET(DT_NODELABEL(iwdg));

struct hb {
	const char *name;
	volatile uint32_t *ctr;
	uint32_t last;
	int64_t seen_ms;
	int64_t max_ms;
};

uint32_t boot_reset_cause;

static void print_reset_cause(void)
{
	uint32_t cause = 0U;

	if (hwinfo_get_reset_cause(&cause) == 0) {
		boot_reset_cause = cause;
		printk("reset cause 0x%x%s%s%s%s\n", cause,
		       (cause & RESET_WATCHDOG) ? " WATCHDOG" : "",
		       (cause & RESET_PIN) ? " PIN" : "",
		       (cause & RESET_POR) ? " POWER-ON" : "",
		       (cause & RESET_SOFTWARE) ? " SOFTWARE" : "");
		hwinfo_clear_reset_cause();
	}
}

static void service_ula_check(struct net_if *iface)
{
	static bool added;
	struct net_in_addr want4;
	struct net_in6_addr ula;
	struct net_in_addr *a4;

	if (added || iface == NULL) {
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

/*
 * MCUboot direct-XIP with revert: a new image boots in test mode and must confirm itself,
 * else the next reset goes back to the previous image. Confirm once it has run for 2 min with
 * all threads alive and an IPv4 address (so it can be updated again); if that does not happen
 * within 10 min, reboot to revert.
 */
#include <zephyr/dfu/mcuboot.h>

char fw_image[40] = "unknown";

#define CONFIRM_AFTER_MS  120000
#define REVERT_AFTER_MS   600000

static void image_check(bool healthy)
{
	static bool done;
	struct net_if *iface = net_if_get_default();

	if (done) {
		return;
	}
	if (boot_is_img_confirmed()) {
		done = true;
		return;
	}
	if (healthy && k_uptime_get() > CONFIRM_AFTER_MS &&
	    net_if_ipv4_get_global_addr(iface, NET_ADDR_PREFERRED) != NULL) {
		int ret = boot_write_img_confirmed();

		printk("mcuboot: new image confirmed (%d)\n", ret);
		done = ret == 0;
	} else if (k_uptime_get() > REVERT_AFTER_MS) {
		printk("mcuboot: image not healthy after %d s, rebooting to revert\n",
		       REVERT_AFTER_MS / 1000);
		k_sleep(K_MSEC(200));
		sys_reboot(SYS_REBOOT_COLD);
	}
}

int main(void)
{
	struct net_if *iface = net_if_get_default();
	char buf[NET_IPV6_ADDR_LEN];
	struct wdt_timeout_cfg cfg = {
		.window = {.min = 0U, .max = WDT_TIMEOUT_MS},
		.flags = WDT_FLAG_RESET_SOC,
	};
	struct hb hbs[] = {
		{"servo", &hb_servo, 0U, 0, HB_SERVO_MAX_MS},
		{"ntp", &hb_ntp, 0U, 0, HB_NTP_MAX_MS},
		{"upstream", &hb_up, 0U, 0, HB_UP_MAX_MS},
		{"web", &hb_web, 0U, 0, 60000},
		{"gnss", &hb_gnss, 0U, 0, 60000},
	};
	int chan = -1;
	uint32_t tick = 0U;

	printk("\n=== ntp_server: GPS-disciplined stratum-1 NTP on NUCLEO-H723ZG ===\n");
	print_reset_cause();
	{
		struct mcuboot_img_header h;

		if (boot_read_bank_header(DT_PARTITION_ID(DT_CHOSEN(zephyr_code_partition)),
					  &h, sizeof(h)) == 0) {
			snprintk(fw_image, sizeof(fw_image), "%u.%u.%u+%u (slot %d)",
				 h.h.v1.sem_ver.major, h.h.v1.sem_ver.minor,
				 h.h.v1.sem_ver.revision, h.h.v1.sem_ver.build_num,
				 DT_FIXED_PARTITION_ADDR(DT_CHOSEN(zephyr_code_partition)) ==
				 DT_FIXED_PARTITION_ADDR(DT_NODELABEL(slot0_partition)) ? 0 : 1);
			printk("image: %s, %s\n", fw_image,
			       boot_is_img_confirmed() ? "confirmed" : "TEST (not confirmed yet)");
		}
	}
	if (device_is_ready(wdt)) {
		chan = wdt_install_timeout(wdt, &cfg);
		if (chan >= 0 && wdt_setup(wdt, WDT_OPT_PAUSE_HALTED_BY_DBG) == 0) {
			printk("watchdog: %d ms, feeding only while all threads are alive\n",
			       WDT_TIMEOUT_MS);
		} else {
			printk("watchdog: setup failed (%d)\n", chan);
			chan = -1;
		}
	}
	for (size_t i = 0; i < ARRAY_SIZE(hbs); i++) {
		hbs[i].seen_ms = k_uptime_get();
	}

	while (true) {
		bool healthy = true;
		int64_t now;

		k_sleep(K_SECONDS(1));
		now = k_uptime_get();
		for (size_t i = 0; i < ARRAY_SIZE(hbs); i++) {
			uint32_t v = *hbs[i].ctr;

			if (v != hbs[i].last) {
				hbs[i].last = v;
				hbs[i].seen_ms = now;
			} else if (now - hbs[i].seen_ms > hbs[i].max_ms) {
				if (healthy) {
					printk("watchdog: thread %s stalled %lld ms, not feeding\n",
					       hbs[i].name, (long long)(now - hbs[i].seen_ms));
				}
				healthy = false;
			}
		}
		if (healthy && chan >= 0) {
			wdt_feed(wdt, chan);
		}
		image_check(healthy);
		service_ula_check(net_if_get_default());
		rs_check(net_if_get_default());

		if (++tick % 60U != 0U) {
			continue;
		}
		iface = net_if_get_default();
		struct net_in_addr *a4 = net_if_ipv4_get_global_addr(iface, NET_ADDR_PREFERRED);
		struct net_in6_addr *a6 = net_if_ipv6_get_global_addr(NET_ADDR_PREFERRED, &iface);

		printk("status: link %s, IPv4 %s", net_if_is_up(iface) ? "up" : "down",
		       a4 ? net_addr_ntop(NET_AF_INET, a4, buf, sizeof(buf)) : "-");
		printk(", IPv6 %s | servo stepped %d locked %u s, err %lld ns, rate %.1f ppb\n",
		       a6 ? net_addr_ntop(NET_AF_INET6, a6, buf, sizeof(buf)) : "-",
		       servo.stepped, servo.locked_n, (long long)servo.last_err_ns,
		       servo.rate_ppb);
	}
	return 0;
}

/* Reboot right away on a fatal error instead of halting until the watchdog fires. */
#include <zephyr/fatal.h>

void k_sys_fatal_error_handler(unsigned int reason, const struct arch_esf *esf)
{
	ARG_UNUSED(esf);
	printk("fatal error %u: rebooting\n", reason);
	sys_reboot(SYS_REBOOT_COLD);
}
