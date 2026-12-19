/* Persistent RFC 7217 secret: generated once from the hardware RNG, kept in flash. */
#include <errno.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/random/random.h>
#include <zephyr/storage/flash_map.h>

#define IID_MAGIC 0x49494431U /* "IID1" */

struct iid_rec {
	uint32_t magic;
	uint8_t secret[16];
	uint32_t magic_inv;
	uint8_t pad[8];
} __aligned(32);

BUILD_ASSERT(sizeof(struct iid_rec) == 32);

int net_ipv6_iid_stable_secret_get(uint8_t *secret, size_t len)
{
	const struct flash_area *fa;
	struct iid_rec rec;
	int ret;

	if (len != sizeof(rec.secret)) {
		return -EINVAL;
	}
	ret = flash_area_open(PARTITION_ID(iid_partition), &fa);
	if (ret != 0) {
		return ret;
	}
	ret = flash_area_read(fa, 0, &rec, sizeof(rec));
	if (ret == 0 && (rec.magic != IID_MAGIC || rec.magic_inv != ~IID_MAGIC)) {
		memset(&rec, 0, sizeof(rec));
		rec.magic = IID_MAGIC;
		rec.magic_inv = ~IID_MAGIC;
		ret = sys_csrand_get(rec.secret, sizeof(rec.secret));
		if (ret == 0) {
			ret = flash_area_erase(fa, 0, fa->fa_size);
		}
		if (ret == 0) {
			ret = flash_area_write(fa, 0, &rec, sizeof(rec));
		}
		printk("iid: new RFC 7217 secret stored in flash (%d)\n", ret);
	}
	flash_area_close(fa);
	if (ret == 0) {
		memcpy(secret, rec.secret, len);
	}
	memset(&rec, 0, sizeof(rec));
	return ret;
}
