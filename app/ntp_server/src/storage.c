/* SPDX-License-Identifier: Apache-2.0 */
/*
 * Persistent settings in the last flash sector (128 KiB, partition "storage"), plus a
 * scratch area for larger, expendable data, with power-fail safe compaction.
 *
 * Storage sector: offset 0 holds the RFC 7217 IID secret in its original format (unchanged
 * since the first boot, so the IPv6 addresses survive). After it comes an append-only log of
 * 32-byte records (one STM32H7 flash word each, written once): the latest valid record of a
 * type wins. When the log is full (about 4000 records, years at the current rates) the sector
 * is compacted: erased and rewritten with the IID secret and the latest record of each type.
 *
 * Scratch area: the last 128 KiB sector of the image slot that is NOT running (the images are
 * ~236 KiB of the 384 KiB slots), minus its last 1 KiB, which holds MCUboot's trailer for the
 * image in that slot (magic, image_ok, copy_done). It holds an append-only log of entries
 * (32-byte header, data padded to 32 bytes): the GNSS navigation database dumps
 * (gnss_dbd.c) and the compaction journal. It is written only while the running image is
 * confirmed and the other slot's image header shows the image (plus 4 KiB for its TLVs)
 * ending before the scratch sector, so MCUboot's hash over that image is never touched.
 * When the scratch log is full its sector is erased and the programmed trailer words are
 * written back at once. An update erases the slot, and with it the scratch data: that only
 * costs a database dump (the next one follows 20 min after boot).
 *
 * Power-fail safe compaction: the IID secret and the latest records are first written to the
 * scratch log as a journal with a generation number; then the storage sector is erased and
 * rewritten, the last record being a "compaction done" marker with that generation. At boot,
 * a journal whose generation has no done marker means the compaction was interrupted: the
 * sector is rewritten from the journal. Without a usable scratch area the compaction runs
 * unprotected, as before, and says so in the log.
 */
#include <errno.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/dfu/mcuboot.h>
#include <zephyr/random/random.h>
#include <zephyr/storage/flash_map.h>
#include <zephyr/sys/crc.h>

#include "storage.h"

#define IID_MAGIC 0x49494431U /* "IID1" */
#define REC_MAGIC 0x52454331U /* "REC1" */
#define SCR_MAGIC 0x53435231U /* "SCR1" */
#define REC_SIZE  32U
#define MAX_TYPES 8U
#define T_DONE    7U          /* record type: compaction done marker (generation) */

#define SLOT_SIZE  DT_REG_SIZE(DT_NODELABEL(slot0_partition))
#define SCR_SECTOR (128U * 1024U)
#define SCR_OFF    (SLOT_SIZE - SCR_SECTOR)  /* last sector of the slot */
#define TRL_KEEP   1024U                     /* MCUboot trailer at the end: never ours */
#define SCR_END    (SCR_SECTOR - TRL_KEEP)   /* usable, relative to SCR_OFF */
#define IMG_MAGIC  0x96f3b83dU
#define OLD_BLOB_AREA (32U * 1024U)          /* blobs of the old layout started here */

BUILD_ASSERT(DT_REG_SIZE(DT_NODELABEL(slot0_partition)) ==
	     DT_REG_SIZE(DT_NODELABEL(slot1_partition)));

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

struct scr_hdr {
	uint32_t magic;
	uint32_t type;     /* STORAGE_BLOB_* */
	uint32_t len;      /* data bytes (without the padding) */
	uint32_t seq;
	uint32_t crc;      /* CRC-32 of the data */
	uint32_t hcrc;     /* CRC-32 of the fields above */
	uint8_t pad[8];
} __aligned(32);

/* compaction journal (scratch entry STORAGE_BLOB_JOURNAL) */
struct journal {
	uint32_t gen;
	uint32_t n;
	uint8_t pad[24];
	struct iid_rec iid;
	struct rec recs[MAX_TYPES];
} __aligned(32);

BUILD_ASSERT(sizeof(struct iid_rec) == REC_SIZE && sizeof(struct rec) == REC_SIZE);
BUILD_ASSERT(sizeof(struct scr_hdr) == REC_SIZE);

static K_MUTEX_DEFINE(lock);
static bool scanned;
static uint32_t next_off;                 /* first free record slot */
static struct rec latest[MAX_TYPES];      /* latest valid record per type */
static bool have[MAX_TYPES];
static bool migrate_pending;              /* old layout: blobs in the storage sector */

static uint32_t scr_next;                 /* first free byte of the scratch log */
static uint32_t scr_seq;
static uint32_t scr_off[STORAGE_BLOB_TYPES]; /* latest entry per type, 0 = none */
static struct scr_hdr scr_latest[STORAGE_BLOB_TYPES];
static const char *scr_why = "not checked yet";

static uint32_t rec_crc(const struct rec *r)
{
	return crc32_ieee((const uint8_t *)r, offsetof(struct rec, crc));
}

static uint32_t hdr_crc(const struct scr_hdr *h)
{
	return crc32_ieee((const uint8_t *)h, offsetof(struct scr_hdr, hcrc));
}

static uint32_t pad32(uint32_t n)
{
	return (n + REC_SIZE - 1U) & ~(REC_SIZE - 1U);
}

/* ---- scratch area: last sector of the slot that is not running ---- */

static uint8_t other_slot_id(void)
{
	return DT_FIXED_PARTITION_ADDR(DT_CHOSEN(zephyr_code_partition)) ==
	       DT_FIXED_PARTITION_ADDR(DT_NODELABEL(slot0_partition)) ?
	       PARTITION_ID(slot1_partition) : PARTITION_ID(slot0_partition);
}

/* Open the scratch slot if writing there is safe right now (see the file comment). */
static int scr_open(const struct flash_area **fa, bool for_write)
{
	uint32_t h[4];
	int ret = flash_area_open(other_slot_id(), fa);

	if (ret != 0) {
		scr_why = "slot not available";
		return ret;
	}
	if (!for_write) {
		return 0;
	}
	/* The trailer magic is not required: it is missing during an upload, and a power cut
	 * while scr_erase() rewrites it loses it (harmless: MCUboot boots the running, newer
	 * image; only a fallback to the idle one is gone).
	 */
	if (!boot_is_img_confirmed()) {
		scr_why = "running image not confirmed yet";
	} else if (flash_area_read(*fa, 0, h, sizeof(h)) != 0 || h[0] != IMG_MAGIC ||
		   (h[2] & 0xFFFFU) + h[3] + 4096U > SCR_OFF) {
		/* header: magic, load addr, hdr_size | protect_tlv_size << 16, img_size;
		 * 4 KiB for the TLVs (hash, signature) after the image
		 */
		scr_why = "other slot is empty or its image reaches into the scratch sector";
	} else {
		scr_why = NULL;
		return 0;
	}
	flash_area_close(*fa);
	return -EACCES;
}

static void scr_scan(const struct flash_area *fa)
{
	struct scr_hdr h;
	uint32_t off = 0U;

	memset(scr_off, 0, sizeof(scr_off));
	scr_seq = 0U;
	while (off + REC_SIZE <= SCR_END) {
		if (flash_area_read(fa, SCR_OFF + off, &h, sizeof(h)) != 0) {
			off = SCR_END; /* interrupted write: full, the next put erases */
			break;
		}
		if (h.magic == 0xFFFFFFFFU) {
			break;
		}
		if (h.magic != SCR_MAGIC || h.hcrc != hdr_crc(&h) || h.len > SCR_END - off - REC_SIZE) {
			off = SCR_END; /* not ours (e.g. image data): never write over it */
			break;
		}
		if (h.type < STORAGE_BLOB_TYPES) {
			scr_off[h.type] = off + 1U; /* +1: offset 0 is valid */
			scr_latest[h.type] = h;
		}
		scr_seq = MAX(scr_seq, h.seq);
		off += REC_SIZE + pad32(h.len);
	}
	scr_next = off;
}

/* erase the scratch sector, keeping MCUboot's trailer bytes */
static int scr_erase(const struct flash_area *fa)
{
	static uint8_t trl[TRL_KEEP] __aligned(32);
	static const uint8_t ff[REC_SIZE] = {
		[0 ... REC_SIZE - 1] = 0xFF,
	};
	int ret = flash_area_read(fa, SLOT_SIZE - TRL_KEEP, trl, sizeof(trl));

	if (ret == 0) {
		ret = flash_area_erase(fa, SCR_OFF, SCR_SECTOR);
	}
	/* write back only the programmed flash words: an erased word must stay erased so that
	 * MCUboot can still program it later
	 */
	for (uint32_t o = 0; ret == 0 && o < TRL_KEEP; o += REC_SIZE) {
		if (memcmp(&trl[o], ff, REC_SIZE) != 0) {
			ret = flash_area_write(fa, SLOT_SIZE - TRL_KEEP + o, &trl[o], REC_SIZE);
		}
	}
	memset(scr_off, 0, sizeof(scr_off));
	scr_next = 0U;
	printk("storage: scratch sector erased, MCUboot trailer kept (%d)\n", ret);
	return ret;
}

/* append one entry; buf must have room for len rounded up to 32 bytes */
static int scr_put(uint32_t type, void *buf, size_t len, size_t cap)
{
	const struct flash_area *fa;
	struct scr_hdr h = {.magic = SCR_MAGIC, .type = type, .len = (uint32_t)len};
	uint32_t plen = pad32((uint32_t)len);
	int ret;

	if (type >= STORAGE_BLOB_TYPES || len == 0U || plen > cap ||
	    REC_SIZE + plen > SCR_END) {
		return -EINVAL;
	}
	ret = scr_open(&fa, true);
	if (ret != 0) {
		return ret;
	}
	scr_scan(fa); /* always: an update may have erased the slot since */
	if (scr_next + REC_SIZE + plen > SCR_END) {
		ret = scr_erase(fa);
	}
	if (ret == 0) {
		memset((uint8_t *)buf + len, 0xFF, plen - len); /* flash words are 32 bytes */
		h.crc = crc32_ieee(buf, len);
		h.seq = ++scr_seq;
		h.hcrc = hdr_crc(&h);
		ret = flash_area_write(fa, SCR_OFF + scr_next, &h, sizeof(h));
		if (ret == 0) {
			ret = flash_area_write(fa, SCR_OFF + scr_next + REC_SIZE, buf, plen);
		}
		if (ret == 0) {
			scr_off[type] = scr_next + 1U;
			scr_latest[type] = h;
		}
		/* a failed write leaves an entry whose data CRC fails: skip past it */
		scr_next += REC_SIZE + plen;
	}
	flash_area_close(fa);
	return ret;
}

static int scr_get(uint32_t type, void *buf, size_t max, size_t *len)
{
	const struct flash_area *fa;
	int ret;

	if (type >= STORAGE_BLOB_TYPES) {
		return -EINVAL;
	}
	ret = scr_open(&fa, false);
	if (ret != 0) {
		return ret;
	}
	scr_scan(fa);
	if (scr_off[type] == 0U) {
		ret = -ENOENT;
	} else if (scr_latest[type].len > max) {
		ret = -ENOMEM;
	} else {
		ret = flash_area_read(fa, SCR_OFF + scr_off[type] - 1U + REC_SIZE, buf,
				      scr_latest[type].len);
		if (ret == 0 && crc32_ieee(buf, scr_latest[type].len) != scr_latest[type].crc) {
			ret = -EIO;
		}
		if (ret == 0) {
			*len = scr_latest[type].len;
		}
	}
	flash_area_close(fa);
	return ret;
}

/* ---- storage sector ---- */

static uint32_t done_gen(void)
{
	uint32_t g = 0U;

	if (have[T_DONE]) {
		memcpy(&g, latest[T_DONE].data, sizeof(g));
	}
	return g;
}

static void set_done(uint32_t gen)
{
	struct rec *r = &latest[T_DONE];

	memset(r, 0, sizeof(*r));
	r->magic = REC_MAGIC;
	r->type = T_DONE;
	memcpy(r->data, &gen, sizeof(gen));
	r->crc = rec_crc(r);
	have[T_DONE] = true;
}

/* erase the sector and write the IID secret plus the latest record of each type (the done
 * marker last)
 */
static int rewrite(const struct flash_area *fa, const struct iid_rec *iid)
{
	int ret = flash_area_erase(fa, 0, fa->fa_size);

	if (ret == 0) {
		ret = flash_area_write(fa, 0, iid, sizeof(*iid));
	}
	next_off = REC_SIZE;
	for (uint8_t t = 0; ret == 0 && t < MAX_TYPES; t++) {
		if (have[t] && t != T_DONE) {
			ret = flash_area_write(fa, next_off, &latest[t], REC_SIZE);
			next_off += REC_SIZE;
		}
	}
	if (ret == 0 && have[T_DONE]) {
		ret = flash_area_write(fa, next_off, &latest[T_DONE], REC_SIZE);
		next_off += REC_SIZE;
	}
	return ret;
}

/* force: compact even without a journal (only when the sector is unusable anyway) */
static int compact(const struct flash_area *fa, const struct iid_rec *iid, bool force)
{
	static struct journal j;
	uint32_t gen = done_gen() + 1U;
	struct rec done_old = latest[T_DONE];
	bool had_done = have[T_DONE];
	int jr, ret;

	memset(&j, 0, sizeof(j));
	j.gen = gen;
	j.iid = *iid;
	set_done(gen);
	for (uint8_t t = 0; t < MAX_TYPES; t++) {
		if (have[t]) {
			j.recs[j.n++] = latest[t];
		}
	}
	jr = scr_put(STORAGE_BLOB_JOURNAL, &j, sizeof(j), sizeof(j));
	memset(&j, 0, sizeof(j));
	if (jr != 0 && !force) {
		/* try again later (the callers retry: saves every few hours) */
		latest[T_DONE] = done_old;
		have[T_DONE] = had_done;
		printk("storage: compaction postponed, scratch area: %s (%d)\n",
		       scr_why ? scr_why : "write failed", jr);
		return -EBUSY;
	}
	ret = rewrite(fa, iid);
	printk("storage: sector compacted, generation %u (%d), %s\n", gen, ret,
	       jr == 0 ? "journal in scratch" : "UNPROTECTED (no scratch area)");
	if (ret == 0) {
		migrate_pending = false;
	}
	return ret;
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
			break;
		}
		if (r.magic == REC_MAGIC && r.type < MAX_TYPES && r.crc == rec_crc(&r)) {
			latest[r.type] = r;
			have[r.type] = true;
		}
	}
	next_off = off;
	scanned = true;
	if (next_off < OLD_BLOB_AREA) {
		uint32_t m;

		/* unreadable counts as used, too */
		if (flash_area_read(fa, OLD_BLOB_AREA, &m, sizeof(m)) != 0 || m != 0xFFFFFFFFU) {
			migrate_pending = true;
			printk("storage: old layout (database dumps in the storage sector), "
			       "compacting once the scratch area is usable\n");
		}
	}
	return 0;
}

/* Clear the old layout's blob area with a protected compaction (before the record log
 * could run into it): only when the journal can be written, else on a later call.
 */
static void migrate(const struct flash_area *fa)
{
	struct iid_rec iid;

	if (!migrate_pending || flash_area_read(fa, 0, &iid, sizeof(iid)) != 0 ||
	    iid.magic != IID_MAGIC || iid.magic_inv != ~IID_MAGIC) {
		return;
	}
	(void)compact(fa, &iid, false);
	memset(&iid, 0, sizeof(iid));
}

/* An interrupted compaction: the journal's generation has no done marker in the sector. */
static void recover(const struct flash_area *fa)
{
	static struct journal j;
	size_t len = 0U;
	int ret = scr_get(STORAGE_BLOB_JOURNAL, &j, sizeof(j), &len);

	if (ret != 0 || len != sizeof(j) || j.n > MAX_TYPES || j.gen <= done_gen()) {
		memset(&j, 0, sizeof(j));
		return;
	}
	printk("storage: compaction %u was interrupted (sector at generation %u): restoring "
	       "from the journal\n", j.gen, done_gen());
	memset(have, 0, sizeof(have));
	for (uint32_t i = 0; i < j.n; i++) {
		const struct rec *r = &j.recs[i];

		if (r->magic == REC_MAGIC && r->type < MAX_TYPES && r->crc == rec_crc(r)) {
			latest[r->type] = *r;
			have[r->type] = true;
		}
	}
	set_done(j.gen);
	ret = rewrite(fa, &j.iid);
	printk("storage: restored %u records and the RFC 7217 secret (%d)\n", j.n, ret);
	memset(&j, 0, sizeof(j));
}

static int open_scanned(const struct flash_area **fa)
{
	int ret = flash_area_open(PARTITION_ID(storage_partition), fa);

	if (ret == 0 && !scanned) {
		ret = scan(*fa);
		if (ret == 0) {
			recover(*fa);
		} else {
			flash_area_close(*fa);
		}
	}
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
		/* unreadable and no journal to restore it from: a new secret is better than none
		 * (the IPv6 interface IDs change once)
		 */
		if (flash_area_read(fa, 0, &rec, sizeof(rec)) != 0 ||
		    rec.magic != IID_MAGIC || rec.magic_inv != ~IID_MAGIC) {
			memset(&rec, 0, sizeof(rec));
			rec.magic = IID_MAGIC;
			rec.magic_inv = ~IID_MAGIC;
			ret = sys_csrand_get(rec.secret, sizeof(rec.secret));
			if (ret == 0) {
				ret = compact(fa, &rec, true);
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

	if (type >= MAX_TYPES || type == T_DONE) {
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

	if (type >= MAX_TYPES || type == T_DONE) {
		return -EINVAL;
	}
	memcpy(r.data, data, STORAGE_DATA_LEN);
	r.crc = rec_crc(&r);
	k_mutex_lock(&lock, K_FOREVER);
	ret = open_scanned(&fa);
	if (ret == 0) {
		migrate(fa);
		if (have[type] && memcmp(&latest[type], &r, sizeof(r)) == 0) {
			goto out; /* unchanged */
		}
		latest[type] = r;
		have[type] = true;
		ret = -ENOSPC;
		while (ret != 0 && next_off + REC_SIZE <=
				   (migrate_pending ? OLD_BLOB_AREA : fa->fa_size)) {
			ret = flash_area_write(fa, next_off, &r, sizeof(r));
			next_off += REC_SIZE; /* a failed slot is skipped too */
		}
		if (ret != 0) {
			struct iid_rec iid;

			ret = flash_area_read(fa, 0, &iid, sizeof(iid));
			if (ret == 0) {
				ret = compact(fa, &iid, false); /* also writes the new record */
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
	int ret;

	k_mutex_lock(&lock, K_FOREVER);
	ret = scr_get(STORAGE_BLOB_DBD, buf, max, len);
	k_mutex_unlock(&lock);
	return ret;
}

int storage_blob_put(void *buf, size_t len, size_t cap)
{
	const struct flash_area *fa;
	int ret;

	k_mutex_lock(&lock, K_FOREVER);
	if (open_scanned(&fa) == 0) {
		migrate(fa);
		flash_area_close(fa);
	}
	ret = scr_put(STORAGE_BLOB_DBD, buf, len, cap);
	if (ret != 0 && scr_why != NULL) {
		printk("storage: scratch area not usable: %s\n", scr_why);
	}
	k_mutex_unlock(&lock);
	return ret;
}

const char *storage_scratch_state(void)
{
	const struct flash_area *fa;
	const char *s;

	k_mutex_lock(&lock, K_FOREVER);
	if (scr_open(&fa, true) == 0) {
		flash_area_close(fa);
	}
	s = scr_why ? scr_why : "ok";
	k_mutex_unlock(&lock);
	return s;
}
