/* SPDX-License-Identifier: Apache-2.0 */
/*
 * u-blox NEO-F10T on LPUART1: receive path (NMEA lines to nmea.c, UBX frames decoded here)
 * and configuration over the Nucleo TX line (D1/PB6 -> F10T RX).
 *
 * Configuration is written to the module's RAM layer only (CFG-VALSET layer 1): nothing is
 * stored in the module, a power cycle restores its own defaults, and this firmware applies
 * the config again on every boot (and when the module is seen to have restarted).
 *
 * Decoded: TIM-TP (qErr of the next PPS edge, used by the servo), NAV-SAT (sky view),
 * MON-RF (noise/AGC/jamming), SEC-SIG (jamming/spoofing), TIM-SVIN (survey-in), MON-VER.
 * Timing mode: survey-in once, then fixed position; the surveyed position is kept in the
 * Nucleo's flash (storage record STORAGE_POS) and applied as fixed position at every boot.
 */
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/sys/ring_buffer.h>
#include <zephyr/sys/byteorder.h>
#include <string.h>
#include <math.h>

#include "gnss.h"
#include "gnss_priv.h"
#include "nmea.h"
#include "history.h"
#include "health.h"

static const struct device *const gps = DEVICE_DT_GET(DT_NODELABEL(lpuart1));

/* ---- shared state ---- */
struct k_spinlock gnss_lock;
struct gnss_info gnss_gi;       /* guarded by gnss_lock */
uint32_t gnss_sky_sum[SKY_AZ * SKY_EL];
uint32_t gnss_sky_n[SKY_AZ * SKY_EL];

/* TIM-TP of the next pulse */
static struct {
	uint32_t rx_ms;
	int32_t qerr_ps;
	uint32_t tow_ms;
	uint8_t flags, ref;
	bool fresh;
} tp;

/* ---- RX: UART ISR -> ring buffer -> parser thread ---- */
RING_BUF_DECLARE(rx_rb, 2048);
static K_SEM_DEFINE(rx_sem, 0, 1);
static uint32_t rx_overrun;

/* ---- tap for the network UART bridge (uart_bridge.c) ---- */
RING_BUF_DECLARE(tap_rb, 4096);
static atomic_t tap_on;
static uint32_t tap_overrun;
static K_MUTEX_DEFINE(tx_lock);
static uint32_t cur_baud = 115200U;

void gnss_tap_enable(bool on)
{
	if (on) {
		ring_buf_reset(&tap_rb);
		tap_overrun = 0U;
	}
	atomic_set(&tap_on, on ? 1 : 0);
}

uint32_t gnss_tap_get(uint8_t *buf, uint32_t max)
{
	return ring_buf_get(&tap_rb, buf, max);
}

uint32_t gnss_tap_overruns(void)
{
	return tap_overrun;
}

void gnss_uart_write(const uint8_t *buf, size_t len)
{
	k_mutex_lock(&tx_lock, K_FOREVER);
	for (size_t i = 0; i < len; i++) {
		uart_poll_out(gps, buf[i]);
	}
	k_mutex_unlock(&tx_lock);
}

int gnss_uart_set_baud(uint32_t baud)
{
	struct uart_config cfg;
	int ret = uart_config_get(gps, &cfg);

	if (ret == 0) {
		cfg.baudrate = baud;
		k_mutex_lock(&tx_lock, K_FOREVER);
		ret = uart_configure(gps, &cfg);
		k_mutex_unlock(&tx_lock);
	}
	if (ret == 0) {
		cur_baud = baud;
		uart_irq_rx_enable(gps); /* the reconfiguration may clear it */
	}
	return ret;
}

uint32_t gnss_uart_baud(void)
{
	return cur_baud;
}

static void uart_cb(const struct device *dev, void *ud)
{
	uint8_t buf[32];
	int n;

	ARG_UNUSED(ud);
	(void)uart_irq_update(dev);
	if (uart_irq_rx_ready(dev) == 0) {
		return;
	}
	while ((n = uart_fifo_read(dev, buf, sizeof(buf))) > 0) {
		if (ring_buf_put(&rx_rb, buf, (uint32_t)n) < (uint32_t)n) {
			rx_overrun++;
		}
	}
	k_sem_give(&rx_sem);
}

/* ---- ACK / VALGET plumbing between parser and config thread ---- */
static K_SEM_DEFINE(ack_sem, 0, 1);
static volatile uint8_t ack_cls, ack_id;
static volatile int ack_res; /* 1 ACK, 0 NAK */
static K_SEM_DEFINE(valget_sem, 0, 1);
static volatile uint32_t valget_key;
static volatile uint64_t valget_val;
K_SEM_DEFINE(gnss_ver_sem, 0, 1);

void gnss_send_ubx(uint8_t cls, uint8_t id, const uint8_t *pl, uint16_t len)
{
	uint8_t h[6] = {0xB5, 0x62, cls, id, (uint8_t)len, (uint8_t)(len >> 8)};
	uint8_t a = 0, b = 0;

	for (int i = 2; i < 6; i++) {
		a += h[i];
		b += a;
	}
	for (uint16_t i = 0; i < len; i++) {
		a += pl[i];
		b += a;
	}
	k_mutex_lock(&tx_lock, K_FOREVER);
	for (int i = 0; i < 6; i++) {
		uart_poll_out(gps, h[i]);
	}
	for (uint16_t i = 0; i < len; i++) {
		uart_poll_out(gps, pl[i]);
	}
	uart_poll_out(gps, a);
	uart_poll_out(gps, b);
	k_mutex_unlock(&tx_lock);
}

static int key_size(uint32_t key)
{
	switch ((key >> 28) & 7U) {
	case 1: case 2: return 1;
	case 3: return 2;
	case 4: return 4;
	case 5: return 8;
	default: return -1;
	}
}

/* CFG-VALSET to RAM; all pairs in one message are applied atomically. 1 ACK, 0 NAK, -1 timeout */
int gnss_valset(const struct kv *kv, int n)
{
	uint8_t pl[4 + 8 * 12];
	size_t len = 4;

	pl[0] = 0; /* version */
	pl[1] = 1; /* layers: RAM only */
	pl[2] = pl[3] = 0;
	for (int i = 0; i < n; i++) {
		int sz = key_size(kv[i].key);

		if (len + 4U + (size_t)sz > sizeof(pl)) {
			return -1;
		}
		sys_put_le32(kv[i].key, &pl[len]);
		len += 4;
		for (int j = 0; j < sz; j++) {
			pl[len++] = (uint8_t)((uint64_t)kv[i].val >> (8 * j));
		}
	}
	k_sem_reset(&ack_sem);
	ack_cls = 0x06;
	ack_id = 0x8A;
	gnss_send_ubx(0x06, 0x8A, pl, (uint16_t)len);
	if (k_sem_take(&ack_sem, K_MSEC(1500)) != 0) {
		return -1;
	}
	return ack_res;
}

int gnss_valget(uint32_t key, uint64_t *val)
{
	uint8_t pl[8] = {0, 0, 0, 0};

	sys_put_le32(key, &pl[4]);
	k_sem_reset(&valget_sem);
	valget_key = key;
	gnss_send_ubx(0x06, 0x8B, pl, sizeof(pl));
	if (k_sem_take(&valget_sem, K_MSEC(1500)) != 0) {
		return -1;
	}
	*val = valget_val;
	return 0;
}

/* ---- UBX decoders (parser thread) ---- */
static void on_tim_tp(const uint8_t *p, uint16_t len)
{
	if (len < 16) {
		return;
	}
	k_spinlock_key_t k = k_spin_lock(&gnss_lock);

	tp.rx_ms = k_uptime_get_32();
	tp.tow_ms = sys_get_le32(p);
	tp.qerr_ps = (int32_t)sys_get_le32(p + 8);
	tp.flags = p[14];
	tp.ref = p[15];
	tp.fresh = true;
	gnss_gi.tim_tp++;
	gnss_gi.tp_flags = tp.flags;
	k_spin_unlock(&gnss_lock, k);
}

/* UBX-NAV-TIMELS: current GPS-UTC offset and the next leap second */
static struct {
	int64_t rx_ms;
	int32_t to_event_s;
	int8_t curr, change;
	bool valid_curr, valid_event;
} ls;

static void on_nav_timeutc(const uint8_t *p, uint16_t len)
{
	if (len < 20) {
		return;
	}
	K_SPINLOCK(&gnss_lock) {
		gnss_gi.nav_timeutc++;
		gnss_gi.tacc_ns = sys_get_le32(p + 4);
		gnss_gi.tacc_valid = (p[19] & 0x05U) == 0x05U; /* validTOW, validUTC */
		gnss_gi.tacc_ms = k_uptime_get();
	}
}

static void on_nav_timels(const uint8_t *p, uint16_t len)
{
	if (len < 24) {
		return;
	}
	K_SPINLOCK(&gnss_lock) {
		ls.rx_ms = k_uptime_get();
		ls.curr = (int8_t)p[5];
		ls.change = (int8_t)p[7];
		ls.to_event_s = (int32_t)sys_get_le32(p + 8);
		ls.valid_curr = (p[23] & 0x01U) != 0U;
		ls.valid_event = (p[23] & 0x02U) != 0U;
	}
}

bool gnss_leap(int8_t *change, int32_t *to_event_s)
{
	bool ok = false;

	K_SPINLOCK(&gnss_lock) {
		int64_t age = k_uptime_get() - ls.rx_ms;

		if (ls.rx_ms != 0 && ls.valid_event && age < 600000) {
			*change = ls.change;
			*to_event_s = ls.to_event_s - (int32_t)(age / 1000);
			ok = true;
		}
	}
	return ok;
}

static void on_nav_sat(const uint8_t *p, uint16_t len)
{
	int n, used = 0, cnosum = 0, cnomax = 0;

	if (len < 8) {
		return;
	}
	n = p[5];
	if (len < 8 + 12 * n) {
		return;
	}
	k_spinlock_key_t k = k_spin_lock(&gnss_lock);

	gnss_gi.nsv = 0;
	for (int i = 0; i < n; i++) {
		const uint8_t *s = p + 8 + 12 * i;
		uint32_t fl = sys_get_le32(s + 8);
		struct gnss_sv *v;
		int8_t el = (int8_t)s[3];
		int16_t az = (int16_t)sys_get_le16(s + 4);

		if (s[2] == 0) {
			continue; /* not tracked */
		}
		if (gnss_gi.nsv < GNSS_MAXSV) {
			v = &gnss_gi.sv[gnss_gi.nsv++];
			v->gnss = s[0];
			v->sv = s[1];
			v->cno = s[2];
			v->elev = el;
			v->azim = az;
			v->used = (fl >> 3) & 1U;
		}
		cnomax = MAX(cnomax, s[2]);
		if ((fl >> 3) & 1U) {
			used++;
			cnosum += s[2];
		}
		if (el >= 0 && el <= 90 && az >= 0 && az < 360) {
			int c = (az / (360 / SKY_AZ)) * SKY_EL + MIN(el / (90 / SKY_EL), SKY_EL - 1);

			gnss_sky_sum[c] += s[2];
			gnss_sky_n[c]++;
		}
	}
	gnss_gi.nav_sat++;
	gnss_gi.sat_ms = k_uptime_get();
	gnss_gi.used = used;
	gnss_gi.cno_mean_used = used ? (float)cnosum / used : 0.0f;
	gnss_gi.cno_max = cnomax;
	k_spin_unlock(&gnss_lock, k);
	hist_gnss(used, used ? (float)cnosum / used : 0.0f);
}

static void on_mon_rf(const uint8_t *p, uint16_t len)
{
	if (len < 4 + 24 || p[1] < 1) {
		return;
	}
	const uint8_t *b = p + 4; /* first RF block (L1) */
	k_spinlock_key_t k = k_spin_lock(&gnss_lock);

	gnss_gi.rf_jam = b[1] & 3U;
	gnss_gi.rf_ant = b[2];
	gnss_gi.rf_antpwr = b[3];
	gnss_gi.rf_noise = sys_get_le16(b + 12);
	gnss_gi.rf_agc = sys_get_le16(b + 14);
	gnss_gi.rf_cw = b[16];
	gnss_gi.have_rf = true;
	gnss_gi.mon_rf++;
	k_spin_unlock(&gnss_lock, k);
}

static void on_sec_sig(const uint8_t *p, uint16_t len)
{
	k_spinlock_key_t k = k_spin_lock(&gnss_lock);

	if (len >= 12 && p[0] == 1) {
		gnss_gi.sec_jam = (p[4] >> 1) & 3U;
		gnss_gi.sec_spf = (p[8] >> 1) & 7U;
		gnss_gi.have_sec = true;
	} else if (len >= 4 && p[0] == 2) {
		gnss_gi.sec_jam = (p[1] >> 1) & 3U;
		gnss_gi.sec_spf = (p[1] >> 4) & 7U;
		gnss_gi.have_sec = true;
	}
	gnss_gi.sec_ver = p[0];
	gnss_gi.sec_sig++;
	k_spin_unlock(&gnss_lock, k);
}

/* SEC-OSNMA (0x27 0x0A): status bitfields, LSB first */
static void on_sec_osnma(const uint8_t *p, uint16_t len)
{
	/* SEC-OSNMA v3: dsm word at 16, teslaKey at 20, generalAndSVs at 24 */
	if (len < 28 || p[0] != 3U) {
		return;
	}
	uint32_t gt = sys_get_le32(&p[24]);
	k_spinlock_key_t k = k_spin_lock(&gnss_lock);

	gnss_gi.osnma_nma_status = (p[1] >> 1) & 3U;
	gnss_gi.osnma_en = p[2] & 1U;
	gnss_gi.osnma_nsv = (p[2] >> 1) & 0x1FU;
	gnss_gi.osnma_tesla = p[20] & 7U;
	gnss_gi.osnma_auth_svs = gt & 0x3FU;
	gnss_gi.osnma_tim_result = (gt >> 12) & 3U;
	gnss_gi.osnma_merkle_ok = (gt >> 19) & 1U;
	gnss_gi.osnma_pubkey_ok = (gt >> 23) & 1U;
	gnss_gi.osnma_ms = k_uptime_get();
	k_spin_unlock(&gnss_lock, k);
}

/* NAV-TIMETRUSTED (0x01 0x64) */
static void on_nav_timetrusted(const uint8_t *p, uint16_t len)
{
	if (len < 36) {
		return;
	}
	k_spinlock_key_t k = k_spin_lock(&gnss_lock);

	gnss_gi.tt_valid = p[2] & 1U;
	gnss_gi.tt_tacc_ms = sys_get_le32(&p[24]); /* propTAcc, ms */
	gnss_gi.tt_ms = k_uptime_get();
	k_spin_unlock(&gnss_lock, k);
}

K_SEM_DEFINE(gnss_svin_done_sem, 0, 1);

static void on_tim_svin(const uint8_t *p, uint16_t len)
{
	if (len < 28) {
		return;
	}
	k_spinlock_key_t k = k_spin_lock(&gnss_lock);
	bool was_active = gnss_gi.svin_active;

	gnss_gi.svin_dur = sys_get_le32(p);
	gnss_gi.svin_x = (int32_t)sys_get_le32(p + 4);
	gnss_gi.svin_y = (int32_t)sys_get_le32(p + 8);
	gnss_gi.svin_z = (int32_t)sys_get_le32(p + 12);
	gnss_gi.svin_acc_m = sqrtf((float)sys_get_le32(p + 16)) / 1000.0f; /* meanV is mm^2 */
	gnss_gi.svin_obs = sys_get_le32(p + 20);
	gnss_gi.svin_valid = p[24] != 0;
	gnss_gi.svin_active = p[25] != 0;
	gnss_gi.tim_svin++;
	bool done = gnss_gi.tmode == 1 && gnss_gi.svin_valid && !gnss_gi.svin_active && was_active &&
		    gnss_gi.svin_dur >= SVIN_MIN_DUR_S;

	k_spin_unlock(&gnss_lock, k);
	if (done) {
		k_sem_give(&gnss_svin_done_sem);
	}
}

static void on_mon_ver(const uint8_t *p, uint16_t len)
{
	k_spinlock_key_t k = k_spin_lock(&gnss_lock);

	if (len >= 40) {
		strncpy(gnss_gi.ver, (const char *)p, MIN(sizeof(gnss_gi.ver) - 1, 30));
		for (uint16_t o = 40; o + 30 <= len; o += 30) {
			if (strncmp((const char *)p + o, "FWVER=", 6) == 0) {
				strncpy(gnss_gi.fwver, (const char *)p + o + 6, MIN(sizeof(gnss_gi.fwver) - 1, 24));
			}
		}
	}
	k_spin_unlock(&gnss_lock, k);
	k_sem_give(&gnss_ver_sem);
}

static void ubx_dispatch(uint8_t cls, uint8_t id, const uint8_t *p, uint16_t len)
{
	K_SPINLOCK(&gnss_lock) {
		gnss_gi.ubx_frames++;
	}
	switch ((cls << 8) | id) {
	case 0x0126: on_nav_timels(p, len); break;
	case 0x0121: on_nav_timeutc(p, len); break;
	case 0x0D01: on_tim_tp(p, len); break;
	case 0x0D04: on_tim_svin(p, len); break;
	case 0x0135: on_nav_sat(p, len); break;
	case 0x0A38: on_mon_rf(p, len); break;
	case 0x2709: on_sec_sig(p, len); break;
	case 0x270A: on_sec_osnma(p, len); break;
	case 0x0164: on_nav_timetrusted(p, len); break;
	case 0x0A04: on_mon_ver(p, len); break;
	case 0x1380: gnss_dbd_on_entry(p, len); break;
	case 0x1360: gnss_dbd_on_ack(p, len); break;
	case 0x0501: case 0x0500:
		if (len >= 2 && p[0] == ack_cls && p[1] == ack_id) {
			ack_res = id == 0x01;
			K_SPINLOCK(&gnss_lock) {
				if (id == 0x01) {
					gnss_gi.acks++;
				} else {
					gnss_gi.naks++;
				}
			}
			k_sem_give(&ack_sem);
		}
		break;
	case 0x068B:
		if (len >= 8 && sys_get_le32(p + 4) == valget_key) {
			int sz = key_size(valget_key);
			uint64_t v = 0;

			for (int j = 0; j < sz && 8 + j < len; j++) {
				v |= (uint64_t)p[8 + j] << (8 * j);
			}
			valget_val = v;
			k_sem_give(&valget_sem);
		}
		break;
	default:
		gnss_gi.ubx_other++;
		gnss_gi.last_other = (uint16_t)((cls << 8) | id);
		break;
	}
}

static void gnss_rx_thread(void)
{
	static uint8_t f[1024];
	static char line[100];
	size_t ln = 0, fn = 0, need = 0;
	enum { IDLE, NMEA, SYNC2, HDR, BODY } st = IDLE;
	uint8_t c, chunk[64];
	uint32_t nchunk;

	uart_irq_callback_user_data_set(gps, uart_cb, NULL);
	uart_irq_rx_enable(gps);
	while (true) {
		health_beat(HB_GNSS_RX);
		k_sem_take(&rx_sem, K_MSEC(500));
		while ((nchunk = ring_buf_get(&rx_rb, chunk, sizeof(chunk))) > 0) {
		if (atomic_get(&tap_on) != 0 &&
		    ring_buf_put(&tap_rb, chunk, nchunk) < nchunk) {
			tap_overrun++;
		}
		for (uint32_t k = 0; k < nchunk; k++) {
			c = chunk[k];
			switch (st) {
			case IDLE:
				if (c == '$') {
					line[0] = '$';
					ln = 1;
					st = NMEA;
				} else if (c == 0xB5) {
					st = SYNC2;
				}
				break;
			case NMEA:
				if (ln < sizeof(line) - 1) {
					line[ln++] = (char)c;
				}
				if (c == '\n') {
					line[ln] = '\0';
					nmea_parse(line);
					st = IDLE;
				} else if (c == 0xB5 || ln >= sizeof(line) - 1) {
					st = c == 0xB5 ? SYNC2 : IDLE;
				}
				break;
			case SYNC2:
				st = c == 0x62 ? HDR : IDLE;
				fn = 0;
				break;
			case HDR:
				f[fn++] = c;
				if (fn == 4) {
					need = 4U + sys_get_le16(&f[2]) + 2U;
					st = need <= sizeof(f) ? BODY : IDLE;
					if (st == IDLE) {
						gnss_gi.ubx_bad++;
					}
				}
				break;
			case BODY: {
				f[fn++] = c;
				if (fn < need) {
					break;
				}
				uint8_t a = 0, b = 0;

				for (size_t i = 0; i < need - 2; i++) {
					a += f[i];
					b += a;
				}
				if (a == f[need - 2] && b == f[need - 1]) {
					ubx_dispatch(f[0], f[1], &f[4], (uint16_t)(need - 6));
				} else {
					gnss_gi.ubx_bad++;
				}
				st = IDLE;
				break;
			}
			}
		}
		}
	}
}
K_THREAD_DEFINE(gnss_rx_tid, 2048, gnss_rx_thread, NULL, NULL, NULL, 5, 0, K_TICKS_FOREVER);

/* ---- API ---- */
int gnss_qerr_for(uint32_t edge_ms, int32_t *qerr_ps, uint32_t *tow_ms)
{
	int ok = 0;
	k_spinlock_key_t k = k_spin_lock(&gnss_lock);
	uint32_t age = edge_ms - tp.rx_ms;

	/* TIM-TP describes the next pulse, so it must have arrived within the second before
	 * the edge. Flag bit 4 = qErr invalid.
	 */
	if (tp.fresh && age < 1000U && (tp.flags & 0x10U) == 0U) {
		*qerr_ps = tp.qerr_ps;
		*tow_ms = tp.tow_ms;
		ok = 1;
	}
	tp.fresh = false;
	k_spin_unlock(&gnss_lock, k);
	return ok;
}

/* seconds to add to UTC to get the time scale TIM-TP's tow is in (mod 60) */
uint32_t tp_tow_offset_s(void)
{
	uint8_t flags, ref;
	uint32_t gps_utc = 18U; /* leap seconds as of 2017, until NAV-TIMELS has been seen */

	K_SPINLOCK(&gnss_lock) {
		flags = tp.flags;
		ref = tp.ref;
		if (ls.valid_curr && ls.curr > 0) {
			gps_utc = (uint32_t)ls.curr;
		}
	}
	if (flags & 1U) {
		return 0U; /* UTC */
	}
	switch (ref & 0x0FU) {
	case 0: case 3: return gps_utc;         /* GPS, Galileo */
	case 2: return gps_utc - 14U;           /* BeiDou = GPS - 14 s */
	default: return 0U;                     /* GLONASS = UTC + 3 h */
	}
}

bool gnss_time_ok(uint32_t max_tacc_ns, uint32_t *tacc_ns)
{
	bool ok = false;
	uint32_t t = UINT32_MAX;
	int64_t now = k_uptime_get();

	K_SPINLOCK(&gnss_lock) {
		if (gnss_gi.tacc_ms != 0 && now - gnss_gi.tacc_ms <= 2500 && gnss_gi.tacc_valid) {
			t = gnss_gi.tacc_ns;
			ok = t < max_tacc_ns;
		}
	}
	if (tacc_ns != NULL) {
		*tacc_ns = t;
	}
	return ok;
}

void gnss_get(struct gnss_info *out)
{
	k_spinlock_key_t k = k_spin_lock(&gnss_lock);

	*out = gnss_gi;
	out->rx_overrun = rx_overrun;
	k_spin_unlock(&gnss_lock, k);
}

void gnss_sky_get(uint8_t *cno, uint32_t *n)
{
	k_spinlock_key_t k = k_spin_lock(&gnss_lock);

	for (int i = 0; i < SKY_AZ * SKY_EL; i++) {
		cno[i] = gnss_sky_n[i] ? (uint8_t)(gnss_sky_sum[i] / gnss_sky_n[i]) : 0U;
		n[i] = gnss_sky_n[i];
	}
	k_spin_unlock(&gnss_lock, k);
}

void gnss_start(void)
{
	k_thread_start(gnss_rx_tid);
	gnss_cfg_start();
}
