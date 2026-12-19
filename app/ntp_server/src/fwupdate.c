/* MCUboot image info and the confirm/revert logic of a freshly updated image. */
#include <zephyr/kernel.h>
#include <zephyr/sys/reboot.h>
#include <zephyr/storage/flash_map.h>
#include <zephyr/net/net_if.h>
#include <zephyr/dfu/mcuboot.h>

#include "fwupdate.h"

/*
 * MCUboot direct-XIP with revert: a new image boots in test mode and must confirm itself,
 * else the next reset goes back to the previous image. Confirm once it has run for 2 min with
 * all threads alive and an IPv4 address (so it can be updated again); if that does not happen
 * within 10 min, reboot to revert.
 */
static char fw_image[40] = "unknown";

#define CONFIRM_AFTER_MS  120000
#define REVERT_AFTER_MS   600000

const char *fwupdate_image(void)
{
	return fw_image;
}

void fwupdate_init(void)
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

void fwupdate_tick(bool healthy)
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
