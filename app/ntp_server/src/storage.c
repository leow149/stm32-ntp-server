/*
 * Persistent settings in the last flash sector (128 KiB, partition "storage").
 *
 * Offset 0 holds the RFC 7217 IID secret in its original format (unchanged since the first
 * boot, so the IPv6 addresses survive). After it comes an append-only log of 32-byte records
 * (one STM32H7 flash word each, written once): the latest valid record of a type wins.
 * The records use the first 32 KiB (about 1000 records); the sector is erased when that is
 * full, and then the IID secret and the latest record of each type are written back first.
 *
 * The rest (96 KiB) is an append-only log of blobs (the GPS receiver's navigation database,
 * gnss_dbd.c): a 32-byte header, then the data padded to 32 bytes. The latest valid blob
 * wins. When the next blob does not fit, the sector is compacted as above and the new blob
 * goes to the start of the blob area: the old blobs are not kept, the new one replaces them.
 * A sector erase stalls the CPU (code runs from this flash bank) for about 1-2 s; with
 * blobs of a few KiB every 4 h that happens every few days.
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
#define REC_END   (32U * 1024U)  /* records: [REC_SIZE, REC_END), blobs: [REC_END, end) */
#define BLOB_MAGIC 0x424C4231U /* "BLB1" */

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

struct blob_hdr {
	uint32_t magic;
	uint32_t len;      /* data bytes (without the padding) */
	uint32_t seq;
	uint32_t crc;      /* CRC-32 of the data */
	uint32_t hcrc;     /* CRC-32 of the fields above */
	uint8_t pad[12];
} __aligned(32);

BUILD_ASSERT(sizeof(struct iid_rec) == REC_SIZE && sizeof(struct rec) == REC_SIZE);
BUILD_ASSERT(sizeof(struct blob_hdr) == REC_SIZE);

static K_MUTEX_DEFINE(lock);
static bool scanned;
static uint32_t next_off;                 /* first free slot */
static struct rec latest[MAX_TYPES];      /* latest valid record per type */
static bool have[MAX_TYPES];
static uint32_t blob_next;                /* first free byte of the blob area */
static uint32_t blob_off, blob_seq;       /* latest valid blob header, 0 = none */
static struct blob_hdr blob_latest;

static uint32_t rec_crc(const struct rec *r)
{
	return crc32_ieee((const uint8_t *)r, offsetof(struct rec, crc));
}

static uint32_t blob_hcrc(const struct blob_hdr *h)
{
	return crc32_ieee((const uint8_t *)h, offsetof(struct blob_hdr, hcrc));
}

static uint32_t pad32(uint32_t n)
{
	return (n + REC_SIZE - 1U) & ~(REC_SIZE - 1U);
}

static void scan_blobs(const struct flash_area *fa)
{
	struct blob_hdr h;
	uint32_t off = REC_END;

	blob_off = 0U;
	while (off + REC_SIZE <= fa->fa_size) {
		if (flash_area_read(fa, off, &h, sizeof(h)) != 0) {
			off = fa->fa_size; /* interrupted write: full, the next put compacts */
			break;
		}
		if (h.magic == 0xFFFFFFFFU) {
			break;
		}
		if (h.magic != BLOB_MAGIC || h.hcrc != blob_hcrc(&h) ||
		    h.len > fa->fa_size - off - REC_SIZE) {
			off = fa->fa_size;
			break;
		}
		blob_off = off; /* data CRC is checked when it is read */
		blob_latest = h;
		blob_seq = h.seq;
		off += REC_SIZE + pad32(h.len);
	}
	blob_next = off;
}

static int scan(const struct flash_area *fa)
{
	struct rec r;
	uint32_t off;

	memset(have, 0, sizeof(have));
	for (off = REC_SIZE; off + REC_SIZE <= REC_END; off += REC_SIZE) {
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
	scan_blobs(fa);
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
	blob_next = REC_END; /* blobs are dropped: only a blob put compacts on purpose */
	blob_off = 0U;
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
		while (ret != 0 && next_off + REC_SIZE <= REC_END) {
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

int storage_blob_get(void *buf, size_t max, size_t *len)
{
	const struct flash_area *fa;
	int ret;

	k_mutex_lock(&lock, K_FOREVER);
	ret = open_scanned(&fa);
	if (ret == 0) {
		if (blob_off == 0U) {
			ret = -ENOENT;
		} else if (blob_latest.len > max) {
			ret = -ENOMEM;
		} else {
			ret = flash_area_read(fa, blob_off + REC_SIZE, buf, blob_latest.len);
			if (ret == 0 && crc32_ieee(buf, blob_latest.len) != blob_latest.crc) {
				ret = -EIO;
			}
			if (ret == 0) {
				*len = blob_latest.len;
			}
		}
		flash_area_close(fa);
	}
	k_mutex_unlock(&lock);
	return ret;
}

int storage_blob_put(void *buf, size_t len, size_t cap)
{
	const struct flash_area *fa;
	struct blob_hdr h = {.magic = BLOB_MAGIC, .len = (uint32_t)len};
	uint32_t plen = pad32((uint32_t)len);
	int ret;

	if (len == 0U || plen > cap) {
		return -EINVAL;
	}
	memset((uint8_t *)buf + len, 0xFF, plen - len); /* flash words are 32 bytes */
	h.crc = crc32_ieee(buf, len);
	k_mutex_lock(&lock, K_FOREVER);
	ret = open_scanned(&fa);
	if (ret == 0) {
		if (REC_END + REC_SIZE + plen > fa->fa_size) {
			ret = -EFBIG;
			goto out;
		}
		if (blob_next + REC_SIZE + plen > fa->fa_size) {
			struct iid_rec iid;

			ret = flash_area_read(fa, 0, &iid, sizeof(iid));
			if (ret == 0) {
				ret = compact(fa, &iid);
			}
			memset(&iid, 0, sizeof(iid));
			if (ret != 0) {
				goto out;
			}
		}
		h.seq = blob_seq + 1U;
		h.hcrc = blob_hcrc(&h);
		ret = flash_area_write(fa, blob_next, &h, sizeof(h));
		if (ret == 0) {
			ret = flash_area_write(fa, blob_next + REC_SIZE, buf, plen);
		}
		if (ret == 0) {
			blob_off = blob_next;
			blob_latest = h;
			blob_seq = h.seq;
		}
		/* a failed write leaves a header whose data CRC fails: skip past it */
		blob_next += REC_SIZE + plen;
out:
		flash_area_close(fa);
	}
	k_mutex_unlock(&lock);
	return ret;
}
