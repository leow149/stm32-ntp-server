/*
 * Persistent settings in the last flash sector (128 KiB, partition "storage").
 *
 * Offset 0 holds the RFC 7217 IID secret in its original format (unchanged since the first
 * boot, so the IPv6 addresses survive). After it comes an append-only log of 32-byte records
 * (one STM32H7 flash word each, written once): the latest valid record of a type wins.
 * The sector is only erased when the log is full (about 4000 records), and then the IID
 * secret and the latest record of each type are written back first.
 */
#include <errno.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/random/random.h>
#include <zephyr/storage/flash_map.h>
#include <zephyr/sys/crc.h>

#include "storage.h"

#define IID_MAGIC 0x49494431U /* "IID1" */
#define REC_MAGIC 0x52454331U /* "REC1" */
#define REC_SIZE  32U
#define MAX_TYPES 8U

struct iid_rec {
	uint32_t magic;
	uint8_t secret[16];
	uint32_t magic_inv;
	uint8_t pad[8];
} __aligned(32);

struct rec {
	uint32_t magic;
	uint8_t type;
	uint8_t rsv[3];
	uint8_t data[STORAGE_DATA_LEN];
	uint32_t crc;
} __aligned(32);

BUILD_ASSERT(sizeof(struct iid_rec) == REC_SIZE && sizeof(struct rec) == REC_SIZE);

static K_MUTEX_DEFINE(lock);
static bool scanned;
static uint32_t next_off;                 /* first free slot */
static struct rec latest[MAX_TYPES];      /* latest valid record per type */
static bool have[MAX_TYPES];

static uint32_t rec_crc(const struct rec *r)
{
	return crc32_ieee((const uint8_t *)r, offsetof(struct rec, crc));
}

static int scan(const struct flash_area *fa)
{
	struct rec r;
	uint32_t off;

	memset(have, 0, sizeof(have));
	for (off = REC_SIZE; off + REC_SIZE <= fa->fa_size; off += REC_SIZE) {
		/* a slot whose programming was interrupted (power loss) reads back with an ECC
		 * error: skip it, the log continues after it
		 */
		if (flash_area_read(fa, off, &r, sizeof(r)) != 0) {
			printk("storage: unreadable record at 0x%x skipped\n", off);
			continue;
		}
		if (r.magic == 0xFFFFFFFFU) {
			break; /* erased: end of the log */
		}
		if (r.magic == REC_MAGIC && r.type < MAX_TYPES && r.crc == rec_crc(&r)) {
			latest[r.type] = r;
			have[r.type] = true;
		}
	}
	next_off = off;
	scanned = true;
	return 0;
}

static int open_scanned(const struct flash_area **fa)
{
	int ret = flash_area_open(PARTITION_ID(storage_partition), fa);

	if (ret == 0 && !scanned) {
		ret = scan(*fa);
		if (ret != 0) {
			flash_area_close(*fa);
		}
	}
	return ret;
}

/* Erase the sector and write back the IID secret plus the latest record of each type. */
static int compact(const struct flash_area *fa, const struct iid_rec *iid)
{
	int ret = flash_area_erase(fa, 0, fa->fa_size);

	if (ret == 0) {
		ret = flash_area_write(fa, 0, iid, sizeof(*iid));
	}
	next_off = REC_SIZE;
	for (uint8_t t = 0; ret == 0 && t < MAX_TYPES; t++) {
		if (have[t]) {
			ret = flash_area_write(fa, next_off, &latest[t], REC_SIZE);
			next_off += REC_SIZE;
		}
	}
	printk("storage: sector compacted (%d)\n", ret);
	return ret;
}

int storage_iid_get(uint8_t *secret, size_t len)
{
	const struct flash_area *fa;
	struct iid_rec rec;
	int ret;

	if (len != sizeof(rec.secret)) {
		return -EINVAL;
	}
	k_mutex_lock(&lock, K_FOREVER);
	ret = open_scanned(&fa);
	if (ret == 0) {
		/* unreadable (interrupted compaction) counts as missing: a new secret is better
		 * than none (the IPv6 interface IDs change once)
		 */
		if (flash_area_read(fa, 0, &rec, sizeof(rec)) != 0 ||
		    rec.magic != IID_MAGIC || rec.magic_inv != ~IID_MAGIC) {
			memset(&rec, 0, sizeof(rec));
			rec.magic = IID_MAGIC;
			rec.magic_inv = ~IID_MAGIC;
			ret = sys_csrand_get(rec.secret, sizeof(rec.secret));
			if (ret == 0) {
				ret = compact(fa, &rec);
			}
			printk("storage: new RFC 7217 secret stored in flash (%d)\n", ret);
		}
		flash_area_close(fa);
	}
	k_mutex_unlock(&lock);
	if (ret == 0) {
		memcpy(secret, rec.secret, len);
	}
	memset(&rec, 0, sizeof(rec));
	return ret;
}

int storage_get(uint8_t type, void *data)
{
	const struct flash_area *fa;
	int ret;

	if (type >= MAX_TYPES) {
		return -EINVAL;
	}
	k_mutex_lock(&lock, K_FOREVER);
	ret = open_scanned(&fa);
	if (ret == 0) {
		flash_area_close(fa);
		ret = have[type] ? 0 : -ENOENT;
		if (ret == 0) {
			memcpy(data, latest[type].data, STORAGE_DATA_LEN);
		}
	}
	k_mutex_unlock(&lock);
	return ret;
}

int storage_put(uint8_t type, const void *data)
{
	const struct flash_area *fa;
	struct rec r = {.magic = REC_MAGIC, .type = type};
	int ret;

	if (type >= MAX_TYPES) {
		return -EINVAL;
	}
	memcpy(r.data, data, STORAGE_DATA_LEN);
	r.crc = rec_crc(&r);
	k_mutex_lock(&lock, K_FOREVER);
	ret = open_scanned(&fa);
	if (ret == 0) {
		if (have[type] && memcmp(&latest[type], &r, sizeof(r)) == 0) {
			goto out; /* unchanged */
		}
		latest[type] = r;
		have[type] = true;
		ret = -ENOSPC;
		while (ret != 0 && next_off + REC_SIZE <= fa->fa_size) {
			ret = flash_area_write(fa, next_off, &r, sizeof(r));
			next_off += REC_SIZE; /* a failed slot is skipped too */
		}
		if (ret != 0) {
			struct iid_rec iid;

			ret = flash_area_read(fa, 0, &iid, sizeof(iid));
			if (ret == 0) {
				ret = compact(fa, &iid); /* also writes the new record */
			}
			memset(&iid, 0, sizeof(iid));
		}
out:
		flash_area_close(fa);
	}
	k_mutex_unlock(&lock);
	return ret;
}
