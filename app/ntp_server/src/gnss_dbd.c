/* SPDX-License-Identifier: Apache-2.0 */
/*
 * Backup of the receiver's navigation database (almanac, ephemerides) in the Nucleo's flash.
 *
 * The ELT0183 board has no backup supply for the F10T, so every power cut is a cold start:
 * at a weak indoor antenna that took about 10 min (2026-12-21). While the GPS is locked the
 * database is dumped (UBX-MGA-DBD poll, ended by a UBX-MGA-ACK carrying the entry count)
 * and stored as one blob (storage.c). When the module runs without a valid time (power-up,
 * or a module restart), it gets the time from the Nucleo's clock (NTP fallback by then), the
 * surveyed position and the stored entries back (UBX-MGA-INI-TIME_UTC, -POS_XYZ, MGA-DBD),
 * each acknowledged (CFG-NAVSPG-ACKAIDING, RAM layer only: nothing is written to the
 * module's flash). Source: u-blox F10 TIM 3.01 interface description, UBX-23003447 R02,
 * 3.12; NEO-F10T integration manual 3.11.3 "Database dump".
 */
#include <string.h>
#include <time.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/byteorder.h>

#include "gnss_priv.h"
#include "health.h"
#include "reference.h"
#include "storage.h"
#include "timebase.h"

#define DBD_MAX        (16U * 1024U)
#define SAVE_FIRST_S   (20 * 60)       /* after the lock: ephemerides of the visible sky */
#define SAVE_EVERY_S   (4 * 3600)      /* ephemerides are valid about 4 h */
#define COLD_S         10              /* NAV-TIMEUTC without valid time this long */
#define RESTORE_RETRY_S 600
#define RESTORE_TRIES  3
#define K_NAVSPG_ACKAIDING 0x10110025U
#define HDR_LEN        8U              /* blob starts with the Unix time of the dump */
#define MAX_AGE_S      (7 * 86400)     /* older dumps are not restored */

static uint8_t buf[DBD_MAX] __aligned(32);
static size_t blen;
static uint32_t cap_n;
static bool cap_overflow;
static volatile enum { IDLE, DUMP, RESTORE, AID } mode;
static uint32_t dump_count;
static K_SEM_DEFINE(done_sem, 0, 1);
static K_SEM_DEFINE(mga_ack_sem, 0, 1);
static uint8_t ack_type, ack_info, ack_id, ack_start[4];
static int64_t first_entry_ms, last_entry_ms;
static uint32_t dump_acks;
static uint8_t dump_ack[8];

/* ---- called by the RX thread (gnss.c) ---- */
void gnss_dbd_on_entry(const uint8_t *p, uint16_t len)
{
	if (mode != DUMP) {
		return;
	}
	if (blen + 2U + len > DBD_MAX - 32U) { /* room for the flash padding */
		cap_overflow = true;
		return;
	}
	last_entry_ms = k_uptime_get();
	if (first_entry_ms == 0) {
		first_entry_ms = last_entry_ms;
	}
	sys_put_le16(len, &buf[blen]);
	memcpy(&buf[blen + 2U], p, len);
	blen += 2U + len;
	cap_n++;
}

void gnss_dbd_on_ack(const uint8_t *p, uint16_t len)
{
	if (len < 8U) {
		return;
	}
	if (mode == DUMP) {
		/* the interface description says the dump ends with an MGA-ACK carrying the entry
		 * count; on TIM 3.01 it did not arrive within 10 s (2026-12-21): log what comes
		 */
		dump_acks++;
		memcpy(dump_ack, p, 8);
		if (p[3] == 0x80) {
			dump_count = sys_get_le32(p + 4);
			k_sem_give(&done_sem);
		}
	} else if (mode == RESTORE || mode == AID) {
		ack_type = p[0];
		ack_info = p[2];
		ack_id = p[3];
		memcpy(ack_start, p + 4, 4);
		k_sem_give(&mga_ack_sem);
	}
}

/* ---- save ---- */
#define DUMP_QUIET_MS  3000  /* no entry for this long: the dump is over */
#define DUMP_MAX_MS    30000

static bool dump_and_save(void)
{
	int64_t t0 = k_uptime_get();
	bool ended = false;
	int s;

	sys_put_le64((uint64_t)(timebase_now_ns() / NSEC_PER_SEC), buf);
	blen = HDR_LEN;
	cap_n = 0U;
	cap_overflow = false;
	dump_count = 0U;
	dump_acks = 0U;
	first_entry_ms = last_entry_ms = 0;
	k_sem_reset(&done_sem);
	mode = DUMP;
	gnss_send_ubx(0x13, 0x80, NULL, 0);
	for (;;) {
		if (k_sem_take(&done_sem, K_MSEC(250)) == 0) {
			ended = true;
			break;
		}
		int64_t now = k_uptime_get();
		int64_t last = last_entry_ms;

		if (now - t0 > DUMP_MAX_MS || (last == 0 && now - t0 > 5000) ||
		    (last != 0 && now - last >= DUMP_QUIET_MS)) {
			break;
		}
	}
	mode = IDLE;
	printk("gnss: database dump: %u entries, %u bytes, first after %lld ms, last after %lld ms, "
	       "end marker %s (count %u), %u MGA-ACK, last %02x %02x %02x %02x %02x%02x%02x%02x\n",
	       cap_n, (unsigned)blen, first_entry_ms ? first_entry_ms - t0 : -1LL,
	       last_entry_ms ? last_entry_ms - t0 : -1LL, ended ? "yes" : "no", dump_count,
	       dump_acks, dump_ack[0], dump_ack[1], dump_ack[2], dump_ack[3], dump_ack[4],
	       dump_ack[5], dump_ack[6], dump_ack[7]);
	if (cap_overflow || cap_n == 0U || (ended && cap_n != dump_count)) {
		printk("gnss: database dump FAILED (%s)\n", cap_overflow ? "too big" :
		       cap_n == 0U ? "no entries" : "count mismatch");
		return false;
	}
	s = storage_blob_put(buf, blen, sizeof(buf));
	K_SPINLOCK(&gnss_lock) {
		if (s == 0) {
			gnss_gi.dbd_entries = cap_n;
			gnss_gi.dbd_bytes = (uint32_t)blen;
			gnss_gi.dbd_saved_ms = k_uptime_get();
		}
		gnss_gi.dbd_saves += s == 0 ? 1U : 0U;
	}
	printk("gnss: database saved: %u entries, %u bytes (%d)\n", cap_n, (unsigned)blen, s);
	return s == 0;
}

/* ---- restore ---- */
static int send_acked(const uint8_t *pl, uint16_t len, uint8_t id)
{
	k_sem_reset(&mga_ack_sem);
	gnss_send_ubx(0x13, id, pl, len);
	for (;;) {
		if (k_sem_take(&mga_ack_sem, K_MSEC(500)) != 0) {
			return -1;                      /* no ack */
		}
		if (ack_id == id && memcmp(ack_start, pl, MIN(len, 4U)) == 0) {
			return ack_type == 1U ? 0 : ack_info; /* 0 accepted, else infoCode */
		}
	}
}

/* One acknowledged MGA message outside a restore (gnss_osnma.c), from the configuration
 * thread like everything else here. 0 accepted, -1 no ack or ACKAIDING not set, else infoCode.
 */
int gnss_mga_send(const uint8_t *pl, uint16_t len, uint8_t id)
{
	const struct kv on = {K_NAVSPG_ACKAIDING, 1}, off = {K_NAVSPG_ACKAIDING, 0};

	if (mode != IDLE || gnss_valset(&on, 1) != 1) {
		return -1;
	}
	mode = AID;
	int r = send_acked(pl, len, id);

	mode = IDLE;
	(void)gnss_valset(&off, 1);
	return r;
}

static bool send_time(void)
{
	struct tm tm;
	uint8_t pl[24] = {0x10, 0x00, 0x00, 0x80}; /* TIME_UTC, on receipt, leap s unknown */
	int64_t ns = timebase_now_ns();
	time_t t = (time_t)(ns / NSEC_PER_SEC);

	gmtime_r(&t, &tm);
	sys_put_le16((uint16_t)(tm.tm_year + 1900), &pl[4]);
	pl[6] = (uint8_t)(tm.tm_mon + 1);
	pl[7] = (uint8_t)tm.tm_mday;
	pl[8] = (uint8_t)tm.tm_hour;
	pl[9] = (uint8_t)tm.tm_min;
	pl[10] = (uint8_t)tm.tm_sec;
	sys_put_le32((uint32_t)(ns % NSEC_PER_SEC), &pl[12]);
	sys_put_le16(0, &pl[16]);            /* tAccS */
	sys_put_le32(100000000U, &pl[20]);   /* tAccNs: 100 ms, NTP over DSL is a few ms */
	int r = send_acked(pl, sizeof(pl), 0x40);

	printk("gnss: assist time %04d-%02d-%02d %02d:%02d:%02d UTC: %s (%d)\n",
	       tm.tm_year + 1900, tm.tm_mon + 1, tm.tm_mday, tm.tm_hour, tm.tm_min, tm.tm_sec,
	       r == 0 ? "accepted" : "NOT accepted", r);
	return r == 0;
}

static void send_pos(void)
{
	int32_t x, y, z;
	uint32_t acc_01mm;
	uint8_t pl[20] = {0x00, 0x00};       /* POS_XYZ */

	if (!gnss_fixed_pos(&x, &y, &z, &acc_01mm)) {
		return;
	}
	sys_put_le32((uint32_t)x, &pl[4]);
	sys_put_le32((uint32_t)y, &pl[8]);
	sys_put_le32((uint32_t)z, &pl[12]);
	sys_put_le32(MAX(acc_01mm / 100U, 1000U), &pl[16]); /* cm, at least 10 m */
	int r = send_acked(pl, sizeof(pl), 0x40);

	printk("gnss: assist position (surveyed): %s (%d)\n", r == 0 ? "accepted" : "NOT accepted", r);
	memset(pl, 0, sizeof(pl));
}

static void restore(void)
{
	const struct kv on = {K_NAVSPG_ACKAIDING, 1}, off = {K_NAVSPG_ACKAIDING, 0};
	size_t len = 0U, o = HDR_LEN;
	uint32_t ok = 0U, rej = 0U, noack = 0U, n = 0U;
	uint8_t last_info = 0U;
	int ret;

	ret = storage_blob_get(buf, sizeof(buf), &len);
	if (ret == 0 && len >= HDR_LEN) {
		/* the receiver ages the entries out itself (UBX-NAV-ORB ephUsability), by the time
		 * given here: a clock that disagrees with the dump's own time is not trusted
		 */
		int64_t age = timebase_now_ns() / NSEC_PER_SEC - (int64_t)sys_get_le64(buf);

		if (age < 0 || age > MAX_AGE_S) {
			printk("gnss: stored database is %lld s old: not restored, no assistance\n",
			       (long long)age);
			return;
		}
		printk("gnss: stored database is %lld min old\n", (long long)(age / 60));
	} else {
		printk("gnss: no stored database (%d), assisting with time and position only\n", ret);
		len = 0U;
	}
	if (gnss_valset(&on, 1) != 1) {
		printk("gnss: ACKAIDING not set, assistance skipped\n");
		return;
	}
	mode = RESTORE;
	if (send_time()) {
		send_pos();
		while (ret == 0 && o + 2U <= len) {
			uint16_t l = sys_get_le16(&buf[o]);

			if (o + 2U + l > len) {
				break;
			}
			health_beat(HB_GNSS);
			int r = send_acked(&buf[o + 2U], l, 0x80);

			n++;
			if (r == 0) {
				ok++;
			} else if (r < 0) {
				noack++;
			} else {
				rej++;
				last_info = (uint8_t)r;
			}
			o += 2U + l;
			if (noack >= 5U && ok == 0U) {
				break; /* the module does not answer */
			}
		}
	}
	mode = IDLE;
	(void)gnss_valset(&off, 1);
	K_SPINLOCK(&gnss_lock) {
		gnss_gi.dbd_restores++;
		gnss_gi.dbd_restored = ok;
		gnss_gi.dbd_rejected = rej + noack;
	}
	if (len > 0U) {
		printk("gnss: database restored: %u of %u entries accepted, %u rejected (last info %u), "
		       "%u without ack\n", ok, n, rej, last_info, noack);
	}
}

/* ---- policy, once a second from the configuration thread ---- */
void gnss_dbd_tick(void)
{
	static int64_t valid_since, cold_since, last_save, last_restore;
	static int tries;
	struct gnss_info g;
	struct ref_info ref;
	int64_t now = k_uptime_get();

	K_SPINLOCK(&gnss_lock) {
		g.tacc_valid = gnss_gi.tacc_valid;
		g.tacc_ms = gnss_gi.tacc_ms;
		g.used = gnss_gi.used;
	}
	bool alive = g.tacc_ms != 0 && now - g.tacc_ms < 3000;

	if (alive && g.tacc_valid) {
		cold_since = 0;
		tries = 0;
		if (valid_since == 0) {
			valid_since = now;
		}
		if (g.used >= 1 && now - valid_since >= SAVE_FIRST_S * 1000LL &&
		    (last_save == 0 || now - last_save >= SAVE_EVERY_S * 1000LL)) {
			last_save = now;
			if (!dump_and_save()) {
				/* try again in 10 min */
				last_save = now - (SAVE_EVERY_S - 600) * 1000LL;
			}
		}
		return;
	}
	valid_since = 0;
	if (!alive) {
		cold_since = 0;
		return;
	}
	if (cold_since == 0) {
		cold_since = now;
	}
	ntp_select_ref(&ref);
	/* the Nucleo's clock must be set: NTP fallback after a power-up, or GPS holdover when
	 * only the module restarted
	 */
	if (now - cold_since < COLD_S * 1000LL || !ref.sync ||
	    tries >= RESTORE_TRIES ||
	    (last_restore != 0 && now - last_restore < RESTORE_RETRY_S * 1000LL)) {
		return;
	}
	tries++;
	last_restore = now;
	restore();
}
