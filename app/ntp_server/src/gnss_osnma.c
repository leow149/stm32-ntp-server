/* SPDX-License-Identifier: Apache-2.0 */
/*
 * Galileo OSNMA aiding for the F10T (TIM 3.02).
 *
 * The receiver ships without OSNMA keys, and the ELT0183 board has no backup supply, so
 * whatever it was given is gone after a power cut. Two things are sent from here, each
 * acknowledged (UBX-MGA-ACK), only while UBX-SEC-OSNMA reports them missing:
 *
 *  - the Merkle tree root and public key from the GSC (UBX-MGA-GAL-OSNMA_MERKLE / _PUBKEY).
 *    Public data, not secrets. The root changes rarely (a new tree is announced at least two
 *    years ahead); public key renewals arrive over the air once the root is known.
 *  - a trusted UTC time (UBX-MGA-INI-TIME_UTC, trustedSource): OSNMA's time synchronisation
 *    check (CFG-GAL-OSNMA_TIMESYNC, on by default) needs a time from outside GNSS within
 *    CFG-NAVSPG-MAX_TIMETRUSTED_ACC (9 s). It is the Nucleo's clock corrected by the
 *    median offset of the internet NTP servers (upstream.c), so a spoofed GNSS time that the
 *    Nucleo followed does not end up as the "trusted" time.
 *
 * Layouts: u-blox X20 HPG 2.11 interface description (UBXDOC-304424225-21617) 3.12.4.5,
 * 3.12.4.6, 3.12.7.3; UBX-SEC-OSNMA v3 in gnss.c. Keys: GSC OSNMA_MerkleTree and
 * OSNMA_PublicKey, applicable since 2025-12-10 10:00 UTC (PKID 2); the root was recomputed
 * from the key and tree nodes before use.
 */
#include <string.h>
#include <time.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/byteorder.h>

#include "gnss_priv.h"
#include "timebase.h"
#include "upstream.h"

#define KEYS_RETRY_S   300
#define TIME_RETRY_S   600
#define FRESH_MS       20000
#define UP_MAX_AGE_S   1800             /* the upstream estimate must be this recent */
#define TRUST_ACC_NS   1000000000U      /* claimed: 1 s; real error is milliseconds */

static const uint8_t merkle_root[32] = {
	0x83, 0x2E, 0x15, 0xED, 0xE5, 0x56, 0x55, 0xEA, 0xC6, 0xE3, 0x99, 0xA5, 0x39, 0x47, 0x7B, 0x7C,
	0x03, 0x4C, 0xCE, 0x24, 0xC3, 0xC9, 0x3F, 0xFC, 0x90, 0x4A, 0xCD, 0x9B, 0xF8, 0x42, 0xF0, 0x4E,
};
#define PUBKEY_ID   2U
#define PUBKEY_TYPE 1U                  /* ECDSA P-256 */
static const uint8_t pubkey[33] = {
	0x02, 0x21, 0x92, 0x04, 0xB5, 0xCA, 0x6C, 0x46, 0xB6, 0x23, 0xEE, 0xED, 0x6C, 0xDD, 0x2C, 0xDD,
	0xB1, 0xF7, 0xD6, 0xA7, 0x53, 0x27, 0x67, 0xE5, 0xB8, 0xDA, 0x0D, 0xE1, 0xEB, 0xD6, 0x95, 0xFC,
	0x99,
};

static void send_keys(void)
{
	uint8_t m[36] = {0x08, 0x00, 0x00, 0x00}; /* current (not future) root */
	uint8_t k[72] = {0x07, 0x00, (PUBKEY_TYPE << 4) | PUBKEY_ID, 0x00};

	memcpy(&m[4], merkle_root, sizeof(merkle_root));
	memcpy(&k[4], pubkey, sizeof(pubkey)); /* P-256 point: 33 of 67 bytes, rest zero */
	int rm = gnss_mga_send(m, sizeof(m), 0x02);
	int rk = rm == 0 ? gnss_mga_send(k, sizeof(k), 0x02) : -2;

	printk("gnss: OSNMA Merkle root %s (%d), public key %u %s (%d)\n",
	       rm == 0 ? "accepted" : "NOT accepted", rm, PUBKEY_ID,
	       rk == 0 ? "accepted" : "NOT accepted", rk);
}

static void send_trusted_time(void)
{
	struct fallback_state fb;
	struct tm tm;
	uint8_t pl[24] = {0x10, 0x00, 0x00, 0x80}; /* TIME_UTC, on receipt, leap s unknown */

	upstream_get_state(&fb);
	if (fb.nservers < 2U || fb.updated_ms == 0 ||
	    k_uptime_get() - fb.updated_ms > UP_MAX_AGE_S * 1000LL) {
		return;                          /* no independent time: send nothing */
	}
	int64_t ns = timebase_now_ns() + fb.offset_ns;
	time_t t = (time_t)(ns / NSEC_PER_SEC);

	gmtime_r(&t, &tm);
	sys_put_le16((uint16_t)(tm.tm_year + 1900), &pl[4]);
	pl[6] = (uint8_t)(tm.tm_mon + 1);
	pl[7] = (uint8_t)tm.tm_mday;
	pl[8] = (uint8_t)tm.tm_hour;
	pl[9] = (uint8_t)tm.tm_min;
	pl[10] = (uint8_t)tm.tm_sec;
	pl[11] = 0x01;                       /* trustedSource */
	sys_put_le32((uint32_t)(ns % NSEC_PER_SEC), &pl[12]);
	sys_put_le32(TRUST_ACC_NS % NSEC_PER_SEC, &pl[20]);
	sys_put_le16((uint16_t)(TRUST_ACC_NS / NSEC_PER_SEC), &pl[16]);
	int r = gnss_mga_send(pl, sizeof(pl), 0x40);

	printk("gnss: OSNMA trusted time from %u NTP servers (offset %lld us): %s (%d)\n",
	       fb.nservers, (long long)(fb.offset_ns / 1000), r == 0 ? "accepted" : "NOT accepted",
	       r);
}

/* once a second, configuration thread */
void gnss_osnma_tick(void)
{
	static int64_t last_keys, last_time;
	bool fresh, en, keys_ok, tt_fresh, tt_valid;
	int64_t now = k_uptime_get();

	K_SPINLOCK(&gnss_lock) {
		fresh = gnss_gi.osnma_ms != 0 && now - gnss_gi.osnma_ms < FRESH_MS;
		en = gnss_gi.osnma_en;
		keys_ok = gnss_gi.osnma_merkle_ok && gnss_gi.osnma_pubkey_ok;
		tt_fresh = gnss_gi.tt_ms != 0 && now - gnss_gi.tt_ms < FRESH_MS;
		tt_valid = gnss_gi.tt_valid;
	}
	if (!fresh || !en) {
		return;
	}
	if (!keys_ok && (last_keys == 0 || now - last_keys >= KEYS_RETRY_S * 1000LL)) {
		last_keys = now;
		send_keys();
	}
	if (tt_fresh && !tt_valid && (last_time == 0 || now - last_time >= TIME_RETRY_S * 1000LL)) {
		last_time = now;
		send_trusted_time();
	}
}
