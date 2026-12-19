/*
 * u-blox NEO-F10T on LPUART1: receive path (NMEA lines to servo.c, UBX frames decoded here)
 * and configuration over the Nucleo TX line (D1/PB6 -> F10T RX).
 *
 * Configuration is written to the module's RAM layer only (CFG-VALSET layer 1): nothing is
 * stored in the module, a power cycle restores its own defaults, and this firmware applies
 * the config again on every boot (and when the module is seen to have restarted).
 *
 * Decoded: TIM-TP (qErr of the next PPS edge, used by the servo), NAV-SAT (sky view),
 * MON-RF (noise/AGC/jamming), SEC-SIG (jamming/spoofing), TIM-SVIN (survey-in), MON-VER.
 * Timing mode: survey-in once, then fixed position; the surveyed position is kept in the
 * Nucleo's flash (partition "gnss-pos") and applied as fixed position at every boot.
 */
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/storage/flash_map.h>
#include <zephyr/sys/ring_buffer.h>
#include <zephyr/sys/byteorder.h>
#include <string.h>
#include <math.h>

#include "timing.h"

static const struct device *const gps = DEVICE_DT_GET(DT_NODELABEL(lpuart1));


/* ---- CFG keys (u-blox M10/F10 interface description) ---- */
#define K_MSGOUT_TIM_TP   0x2091017eU
#define K_MSGOUT_NAV_SAT  0x20910016U
#define K_MSGOUT_MON_RF   0x2091035aU
#define K_MSGOUT_SEC_SIG  0x20910635U
#define K_MSGOUT_TIM_SVIN 0x20910098U
#define K_TMODE_MODE      0x20030001U
#define K_TMODE_POS_TYPE  0x20030002U
#define K_TMODE_ECEF_X    0x40030003U
#define K_TMODE_ECEF_Y    0x40030004U
#define K_TMODE_ECEF_Z    0x40030005U
#define K_TMODE_ECEF_X_HP 0x20030006U
#define K_TMODE_ECEF_Y_HP 0x20030007U
#define K_TMODE_ECEF_Z_HP 0x20030008U
#define K_TMODE_FIXED_ACC 0x4003000fU
#define K_TMODE_SVIN_DUR  0x40030010U
#define K_TMODE_SVIN_ACC  0x40030011U

/* ---- shared state ---- */
static struct k_spinlock lock;
static struct gnss_info gi;       /* guarded by lock */
static uint32_t sky_sum[SKY_AZ * SKY_EL];
static uint32_t sky_n[SKY_AZ * SKY_EL];
static volatile bool restart_req;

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
static K_SEM_DEFINE(ver_sem, 0, 1);

static void send_ubx(uint8_t cls, uint8_t id, const uint8_t *pl, uint16_t len)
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
	for (int i = 0; i < 6; i++) {
		uart_poll_out(gps, h[i]);
	}
	for (uint16_t i = 0; i < len; i++) {
		uart_poll_out(gps, pl[i]);
	}
	uart_poll_out(gps, a);
	uart_poll_out(gps, b);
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

struct kv {
	uint32_t key;
	int64_t val;
};

/* CFG-VALSET to RAM; all pairs in one message are applied atomically. 1 ACK, 0 NAK, -1 timeout */
static int valset(const struct kv *kv, int n)
{
	uint8_t pl[4 + 8 * 12];
	size_t len = 4;

	pl[0] = 0; /* version */
	pl[1] = 1; /* layers: RAM only */
	pl[2] = pl[3] = 0;
	for (int i = 0; i < n; i++) {
		int sz = key_size(kv[i].key);

		sys_put_le32(kv[i].key, &pl[len]);
		len += 4;
		for (int j = 0; j < sz; j++) {
			pl[len++] = (uint8_t)((uint64_t)kv[i].val >> (8 * j));
		}
	}
	k_sem_reset(&ack_sem);
	ack_cls = 0x06;
	ack_id = 0x8A;
	send_ubx(0x06, 0x8A, pl, (uint16_t)len);
	if (k_sem_take(&ack_sem, K_MSEC(1500)) != 0) {
		return -1;
	}
	return ack_res;
}

static int valget(uint32_t key, uint64_t *val)
{
	uint8_t pl[8] = {0, 0, 0, 0};

	sys_put_le32(key, &pl[4]);
	k_sem_reset(&valget_sem);
	valget_key = key;
	send_ubx(0x06, 0x8B, pl, sizeof(pl));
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
	k_spinlock_key_t k = k_spin_lock(&lock);

	tp.rx_ms = k_uptime_get_32();
	tp.tow_ms = sys_get_le32(p);
	tp.qerr_ps = (int32_t)sys_get_le32(p + 8);
	tp.flags = p[14];
	tp.ref = p[15];
	tp.fresh = true;
	gi.tim_tp++;
	gi.tp_flags = tp.flags;
	k_spin_unlock(&lock, k);
}

static void on_nav_sat(const uint8_t *p, uint16_t len)
{
	int n = p[5];
	int used = 0, cnosum = 0, cnomax = 0;

	if (len < 8 || len < 8 + 12 * n) {
		return;
	}
	k_spinlock_key_t k = k_spin_lock(&lock);

	gi.nsv = 0;
	for (int i = 0; i < n; i++) {
		const uint8_t *s = p + 8 + 12 * i;
		uint32_t fl = sys_get_le32(s + 8);
		struct gnss_sv *v;
		int8_t el = (int8_t)s[3];
		int16_t az = (int16_t)sys_get_le16(s + 4);

		if (s[2] == 0) {
			continue; /* not tracked */
		}
		if (gi.nsv < GNSS_MAXSV) {
			v = &gi.sv[gi.nsv++];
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

			sky_sum[c] += s[2];
			sky_n[c]++;
		}
	}
	gi.nav_sat++;
	gi.sat_ms = k_uptime_get();
	gi.used = used;
	gi.cno_mean_used = used ? (float)cnosum / used : 0.0f;
	gi.cno_max = cnomax;
	k_spin_unlock(&lock, k);
	hist_gnss(used, used ? (float)cnosum / used : 0.0f);
}

static void on_mon_rf(const uint8_t *p, uint16_t len)
{
	if (len < 4 + 24 || p[1] < 1) {
		return;
	}
	const uint8_t *b = p + 4; /* first RF block (L1) */
	k_spinlock_key_t k = k_spin_lock(&lock);

	gi.rf_jam = b[1] & 3U;
	gi.rf_ant = b[2];
	gi.rf_antpwr = b[3];
	gi.rf_noise = sys_get_le16(b + 12);
	gi.rf_agc = sys_get_le16(b + 14);
	gi.rf_cw = b[16];
	gi.have_rf = true;
	gi.mon_rf++;
	k_spin_unlock(&lock, k);
}

static void on_sec_sig(const uint8_t *p, uint16_t len)
{
	k_spinlock_key_t k = k_spin_lock(&lock);

	if (len >= 12 && p[0] == 1) {
		gi.sec_jam = (p[4] >> 1) & 3U;
		gi.sec_spf = (p[8] >> 1) & 7U;
		gi.have_sec = true;
	} else if (len >= 4 && p[0] == 2) {
		gi.sec_jam = (p[1] >> 1) & 3U;
		gi.sec_spf = (p[1] >> 4) & 7U;
		gi.have_sec = true;
	}
	gi.sec_ver = p[0];
	gi.sec_sig++;
	k_spin_unlock(&lock, k);
}

static K_SEM_DEFINE(svin_done_sem, 0, 1);

static void on_tim_svin(const uint8_t *p, uint16_t len)
{
	if (len < 28) {
		return;
	}
	k_spinlock_key_t k = k_spin_lock(&lock);
	bool was_active = gi.svin_active;

	gi.svin_dur = sys_get_le32(p);
	gi.svin_x = (int32_t)sys_get_le32(p + 4);
	gi.svin_y = (int32_t)sys_get_le32(p + 8);
	gi.svin_z = (int32_t)sys_get_le32(p + 12);
	gi.svin_acc_m = sqrtf((float)sys_get_le32(p + 16)) / 1000.0f; /* meanV is mm^2 */
	gi.svin_obs = sys_get_le32(p + 20);
	gi.svin_valid = p[24] != 0;
	gi.svin_active = p[25] != 0;
	gi.tim_svin++;
	bool done = gi.tmode == 1 && gi.svin_valid && !gi.svin_active && was_active &&
		    gi.svin_dur >= SVIN_MIN_DUR_S;

	k_spin_unlock(&lock, k);
	if (done) {
		k_sem_give(&svin_done_sem);
	}
}

static void on_mon_ver(const uint8_t *p, uint16_t len)
{
	k_spinlock_key_t k = k_spin_lock(&lock);

	if (len >= 40) {
		strncpy(gi.ver, (const char *)p, MIN(sizeof(gi.ver) - 1, 30));
		for (uint16_t o = 40; o + 30 <= len; o += 30) {
			if (strncmp((const char *)p + o, "FWVER=", 6) == 0) {
				strncpy(gi.fwver, (const char *)p + o + 6, MIN(sizeof(gi.fwver) - 1, 24));
			}
		}
	}
	k_spin_unlock(&lock, k);
	k_sem_give(&ver_sem);
}

static void ubx_dispatch(uint8_t cls, uint8_t id, const uint8_t *p, uint16_t len)
{
	gi.ubx_frames++;
	switch ((cls << 8) | id) {
	case 0x0D01: on_tim_tp(p, len); break;
	case 0x0D04: on_tim_svin(p, len); break;
	case 0x0135: on_nav_sat(p, len); break;
	case 0x0A38: on_mon_rf(p, len); break;
	case 0x2709: on_sec_sig(p, len); break;
	case 0x0A04: on_mon_ver(p, len); break;
	case 0x0501: case 0x0500:
		if (len >= 2 && p[0] == ack_cls && p[1] == ack_id) {
			ack_res = id == 0x01;
			if (id == 0x01) {
				gi.acks++;
			} else {
				gi.naks++;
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
		gi.ubx_other++;
		gi.last_other = (uint16_t)((cls << 8) | id);
		break;
	}
}

static void gnss_rx_thread(void)
{
	static uint8_t f[1024];
	static char line[100];
	size_t ln = 0, fn = 0, need = 0;
	enum { IDLE, NMEA, SYNC2, HDR, BODY } st = IDLE;
	uint8_t c;

	uart_irq_callback_user_data_set(gps, uart_cb, NULL);
	uart_irq_rx_enable(gps);
	while (true) {
		k_sem_take(&rx_sem, K_MSEC(500));
		while (ring_buf_get(&rx_rb, &c, 1) == 1) {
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
						gi.ubx_bad++;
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
					gi.ubx_bad++;
				}
				st = IDLE;
				break;
			}
			}
		}
	}
}
K_THREAD_DEFINE(gnss_rx_tid, 2048, gnss_rx_thread, NULL, NULL, NULL, 5, 0, 0);

/* ---- surveyed position in flash ---- */
#define POS_MAGIC 0x504F5331U /* "POS1" */
struct pos_rec {
	uint32_t magic;
	int32_t x, y, z;   /* ECEF cm */
	uint32_t acc_01mm;
	uint32_t dur_s;
	uint32_t obs;
	uint32_t magic_inv;
} __aligned(32);
BUILD_ASSERT(sizeof(struct pos_rec) == 32);

static bool pos_load(struct pos_rec *r)
{
	const struct flash_area *fa;
	bool ok = false;

	if (flash_area_open(PARTITION_ID(gnss_partition), &fa) == 0) {
		ok = flash_area_read(fa, 0, r, sizeof(*r)) == 0 && r->magic == POS_MAGIC &&
		     r->magic_inv == ~POS_MAGIC;
		flash_area_close(fa);
	}
	return ok;
}

static int pos_store(const struct pos_rec *r)
{
	const struct flash_area *fa;
	int ret = flash_area_open(PARTITION_ID(gnss_partition), &fa);

	if (ret == 0) {
		ret = flash_area_erase(fa, 0, fa->fa_size);
		if (ret == 0 && r != NULL) {
			ret = flash_area_write(fa, 0, r, sizeof(*r));
		}
		flash_area_close(fa);
	}
	return ret;
}

/* ---- configuration thread ---- */
static int apply_fixed(const struct pos_rec *r)
{
	const struct kv kv[] = {
		{K_TMODE_MODE, 2}, {K_TMODE_POS_TYPE, 0},
		{K_TMODE_ECEF_X, r->x}, {K_TMODE_ECEF_Y, r->y}, {K_TMODE_ECEF_Z, r->z},
		{K_TMODE_ECEF_X_HP, 0}, {K_TMODE_ECEF_Y_HP, 0}, {K_TMODE_ECEF_Z_HP, 0},
		{K_TMODE_FIXED_ACC, r->acc_01mm},
	};
	return valset(kv, ARRAY_SIZE(kv));
}

static int start_survey(void)
{
	const struct kv off[] = {{K_TMODE_MODE, 0}};
	const struct kv kv[] = {
		{K_TMODE_SVIN_DUR, SVIN_MIN_DUR_S}, {K_TMODE_SVIN_ACC, SVIN_ACC_01MM},
		{K_TMODE_MODE, 1},
	};
	(void)valset(off, 1);
	return valset(kv, ARRAY_SIZE(kv));
}

static void set_tmode(int m, float acc_m, uint32_t dur)
{
	k_spinlock_key_t k = k_spin_lock(&lock);

	gi.tmode = m;
	gi.fixed_acc_m = acc_m;
	gi.fixed_dur_s = dur;
	k_spin_unlock(&lock, k);
}

static void configure(void)
{
	static const struct { uint32_t key; uint8_t rate; const char *name; } out[] = {
		{K_MSGOUT_TIM_TP, 1, "TIM-TP"}, {K_MSGOUT_NAV_SAT, 2, "NAV-SAT"},
		{K_MSGOUT_MON_RF, 4, "MON-RF"}, {K_MSGOUT_SEC_SIG, 4, "SEC-SIG"},
		{K_MSGOUT_TIM_SVIN, 4, "TIM-SVIN"},
	};
	struct pos_rec r;
	uint64_t mode = 0;
	int ret;

	k_sem_reset(&ver_sem);
	send_ubx(0x0A, 0x04, NULL, 0);
	if (k_sem_take(&ver_sem, K_MSEC(1500)) != 0) {
		printk("gnss: no answer to MON-VER poll: is F10T RX wired to D1?\n");
		gi.tx_ok = false;
		return;
	}
	gi.tx_ok = true;
	printk("gnss: %s / %s\n", gi.ver, gi.fwver);
	for (size_t i = 0; i < ARRAY_SIZE(out); i++) {
		const struct kv kv = {out[i].key, out[i].rate};

		ret = valset(&kv, 1);
		printk("gnss: output %s every %u epochs: %s\n", out[i].name, out[i].rate,
		       ret == 1 ? "ok" : ret == 0 ? "NAK" : "timeout");
	}
	ret = valget(K_TMODE_MODE, &mode);
	printk("gnss: time mode in module: %d (%s)\n", (int)mode, ret ? "no answer" : "ok");
	if (pos_load(&r)) {
		if (mode == 2U) {
			printk("gnss: fixed position already active\n");
			ret = 1;
		} else {
			ret = apply_fixed(&r);
		}
		printk("gnss: fixed position from flash (acc %.2f m, survey %u s): %s\n",
		       r.acc_01mm / 1e4, r.dur_s, ret == 1 ? "ok" : "FAILED");
		if (ret == 1) {
			set_tmode(2, r.acc_01mm / 1e4f, r.dur_s);
		}
	} else if (mode == 1U) {
		const struct kv lim[] = {{K_TMODE_SVIN_DUR, SVIN_MIN_DUR_S},
					 {K_TMODE_SVIN_ACC, SVIN_ACC_01MM}};
		ret = valset(lim, ARRAY_SIZE(lim));
		printk("gnss: survey-in already running in the module, limits %s\n",
		       ret == 1 ? "updated" : "NOT updated");
		set_tmode(1, 0, 0);
	} else {
		ret = start_survey();
		printk("gnss: survey-in started (min %u s, %.1f m): %s\n", SVIN_MIN_DUR_S,
		       SVIN_ACC_01MM / 1e4, ret == 1 ? "ok" : "FAILED");
		set_tmode(ret == 1 ? 1 : 0, 0, 0);
	}
}

void gnss_survey_restart(void)
{
	restart_req = true;
}

static void gnss_cfg_thread(void)
{
	uint32_t last_tp = 0;
	int64_t last_tp_change = 0;

	k_sleep(K_SECONDS(3));
	configure();
	while (true) {
		hb_gnss++;
		if (k_sem_take(&svin_done_sem, K_SECONDS(1)) == 0) {
			struct pos_rec r = {.magic = POS_MAGIC, .magic_inv = ~POS_MAGIC};
			k_spinlock_key_t k = k_spin_lock(&lock);

			r.x = gi.svin_x;
			r.y = gi.svin_y;
			r.z = gi.svin_z;
			r.acc_01mm = (uint32_t)(gi.svin_acc_m * 1e4f);
			r.dur_s = gi.svin_dur;
			r.obs = gi.svin_obs;
			k_spin_unlock(&lock, k);
			int s = pos_store(&r);
			int a = apply_fixed(&r);

			printk("gnss: survey-in done after %u s, acc %.2f m: stored (%d), fixed mode %s\n",
			       r.dur_s, r.acc_01mm / 1e4, s, a == 1 ? "ok" : "FAILED");
			if (a == 1) {
				set_tmode(2, r.acc_01mm / 1e4f, r.dur_s);
			}
		}
		if (restart_req) {
			restart_req = false;
			int s = pos_store(NULL);
			int a = start_survey();
			k_spinlock_key_t k = k_spin_lock(&lock);

			memset(sky_sum, 0, sizeof(sky_sum));
			memset(sky_n, 0, sizeof(sky_n));
			gi.svin_valid = false;
			gi.svin_dur = 0;
			k_spin_unlock(&lock, k);
			printk("gnss: antenna moved: position erased (%d), survey restarted (%s)\n", s,
			       a == 1 ? "ok" : "FAILED");
			set_tmode(a == 1 ? 1 : 0, 0, 0);
		}
		/* module restarted (power glitch) or never configured: TIM-TP stops */
		if (gi.tim_tp != last_tp) {
			last_tp = gi.tim_tp;
			last_tp_change = k_uptime_get();
		} else if (k_uptime_get() - last_tp_change > 30000) {
			printk("gnss: no TIM-TP for 30 s, configuring again\n");
			configure();
			last_tp_change = k_uptime_get();
		}
	}
}
K_THREAD_DEFINE(gnss_cfg_tid, 2048, gnss_cfg_thread, NULL, NULL, NULL, 7, 0, 0);

/* ---- API ---- */
volatile uint32_t hb_gnss;

int gnss_qerr_for(uint32_t edge_ms, int32_t *qerr_ps, uint32_t *tow_ms)
{
	int ok = 0;
	k_spinlock_key_t k = k_spin_lock(&lock);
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
	k_spin_unlock(&lock, k);
	return ok;
}

/* seconds to add to UTC to get the time scale TIM-TP's tow is in (mod 60) */
uint32_t tp_tow_offset_s(void)
{
	if (tp.flags & 1U) {
		return 0U; /* UTC */
	}
	switch (tp.ref & 0x0FU) {
	case 0: case 3: return 18U; /* GPS, Galileo (leap seconds as of 2017) */
	case 2: return 4U;          /* BeiDou = GPS - 14 s */
	default: return 0U;         /* GLONASS = UTC + 3 h */
	}
}

void gnss_get(struct gnss_info *out)
{
	k_spinlock_key_t k = k_spin_lock(&lock);

	*out = gi;
	out->rx_overrun = rx_overrun;
	k_spin_unlock(&lock, k);
}

void gnss_sky_get(uint8_t *cno, uint32_t *n)
{
	k_spinlock_key_t k = k_spin_lock(&lock);

	for (int i = 0; i < SKY_AZ * SKY_EL; i++) {
		cno[i] = sky_n[i] ? (uint8_t)(sky_sum[i] / sky_n[i]) : 0U;
		n[i] = sky_n[i];
	}
	k_spin_unlock(&lock, k);
}
