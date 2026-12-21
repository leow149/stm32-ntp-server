/* SPDX-License-Identifier: Apache-2.0 */
/* u-blox NEO-F10T configuration: message rates, survey-in / fixed position, position in flash. */
#include <zephyr/kernel.h>
#include <string.h>

#include "gnss.h"
#include "gnss_priv.h"
#include "health.h"
#include "storage.h"

static volatile bool restart_req;
static atomic_t pause_req, paused;

/* ---- surveyed position in flash (storage.c record STORAGE_POS) ---- */
struct pos_rec {
	int32_t x, y, z;   /* ECEF cm */
	uint32_t acc_01mm;
	uint32_t dur_s;    /* 0: no position (erased) */
};
BUILD_ASSERT(sizeof(struct pos_rec) == STORAGE_DATA_LEN);

static bool pos_load(struct pos_rec *r)
{
	return storage_get(STORAGE_POS, r) == 0 && r->dur_s != 0U;
}

bool gnss_fixed_pos(int32_t *x, int32_t *y, int32_t *z, uint32_t *acc_01mm)
{
	struct pos_rec r;

	if (!pos_load(&r)) {
		return false;
	}
	*x = r.x;
	*y = r.y;
	*z = r.z;
	*acc_01mm = r.acc_01mm;
	return true;
}

static int pos_store(const struct pos_rec *r)
{
	static const struct pos_rec none;

	return storage_put(STORAGE_POS, r != NULL ? r : &none);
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
	return gnss_valset(kv, ARRAY_SIZE(kv));
}

static int start_survey(void)
{
	const struct kv off[] = {{K_TMODE_MODE, 0}};
	const struct kv kv[] = {
		{K_TMODE_SVIN_DUR, SVIN_MIN_DUR_S}, {K_TMODE_SVIN_ACC, SVIN_ACC_01MM},
		{K_TMODE_MODE, 1},
	};
	(void)gnss_valset(off, 1);
	return gnss_valset(kv, ARRAY_SIZE(kv));
}

static void set_tmode(int m, float acc_m, uint32_t dur)
{
	k_spinlock_key_t k = k_spin_lock(&gnss_lock);

	gnss_gi.tmode = m;
	gnss_gi.fixed_acc_m = acc_m;
	gnss_gi.fixed_dur_s = dur;
	k_spin_unlock(&gnss_lock, k);
}

static bool poll_ver(void)
{
	k_sem_reset(&gnss_ver_sem);
	gnss_send_ubx(0x0A, 0x04, NULL, 0);
	return k_sem_take(&gnss_ver_sem, K_MSEC(1500)) == 0;
}

/* The module answers at another baud rate: factory default (38400) after a firmware update or
 * with a new module, or whatever a bridge session left. Switch it to GNSS_BAUD in RAM only.
 */
static bool find_baud(void)
{
	static const uint32_t rates[] = {38400U, 9600U, 230400U, 460800U, 921600U};
	const struct kv kv = {K_UART1_BAUDRATE, GNSS_BAUD};

	for (size_t i = 0; i < ARRAY_SIZE(rates); i++) {
		health_beat(HB_GNSS);
		if (gnss_uart_set_baud(rates[i]) != 0 || !poll_ver()) {
			continue;
		}
		(void)gnss_valset(&kv, 1); /* the ACK may already come at the new rate */
		k_sleep(K_MSEC(100));
		(void)gnss_uart_set_baud(GNSS_BAUD);
		k_sleep(K_MSEC(100));
		bool ok = poll_ver();

		printk("gnss: module answered at %u baud, switched to %u (RAM): %s\n", rates[i],
		       GNSS_BAUD, ok ? "ok" : "FAILED");
		if (ok) {
			return true;
		}
	}
	(void)gnss_uart_set_baud(GNSS_BAUD);
	return false;
}

bool gnss_bridge_pause(bool on)
{
	atomic_set(&pause_req, on ? 1 : 0);
	if (!on) {
		return true;
	}
	for (int i = 0; i < 100 && atomic_get(&paused) == 0; i++) {
		k_sleep(K_MSEC(100)); /* a configure() in progress finishes first */
	}
	return atomic_get(&paused) != 0;
}

static void configure(void)
{
	static const struct { uint32_t key; uint8_t rate; const char *name; } out[] = {
		{K_MSGOUT_TIM_TP, 1, "TIM-TP"}, {K_MSGOUT_NAV_SAT, 2, "NAV-SAT"},
		{K_MSGOUT_MON_RF, 4, "MON-RF"}, {K_MSGOUT_SEC_SIG, 4, "SEC-SIG"},
		{K_MSGOUT_TIM_SVIN, 4, "TIM-SVIN"}, {K_MSGOUT_NAV_TIMELS, 60, "NAV-TIMELS"},
		{K_MSGOUT_NAV_TIMEUTC, 1, "NAV-TIMEUTC"},
		{K_MSGOUT_SEC_OSNMA, 8, "SEC-OSNMA"}, {K_MSGOUT_NAV_TIMETRUSTED, 8, "NAV-TIMETRUSTED"},
		/* off: less UART load and parsing */
		{K_MSGOUT_NMEA_GSV, 0, "NMEA GSV"}, {K_MSGOUT_NMEA_GSA, 0, "NMEA GSA"},
		{K_MSGOUT_NMEA_GLL, 0, "NMEA GLL"}, {K_MSGOUT_NMEA_VTG, 0, "NMEA VTG"},
	};
	struct pos_rec r;
	uint64_t mode = 0;
	int ret;

	if (!poll_ver() && !find_baud()) {
		printk("gnss: no answer to MON-VER poll at any baud rate: is F10T RX wired to D1?\n");
		K_SPINLOCK(&gnss_lock) {
			gnss_gi.tx_ok = false;
		}
		return;
	}
	K_SPINLOCK(&gnss_lock) {
		gnss_gi.tx_ok = true;
	}
	printk("gnss: %s / %s\n", gnss_gi.ver, gnss_gi.fwver);
	/* Timepulse on GPS time (TIM 3.02 defaults to Galileo time: no pulse at all until
	 * Galileo time is known, 16 min after the 3.02 update) and no antenna cable (the
	 * antenna sits on the SMA). Only the time base and offset: the pin's level and
	 * polarity are untouched (TIMEPULSE is SAFEBOOT_N on this board). Also stored in the
	 * module's flash; set here too for a module with factory settings.
	 */
	{
		const struct kv tp[] = {{K_TP_TIMEGRID_TP1, 1}, {K_TP_ANT_CABLEDELAY, 0}};

		ret = gnss_valset(tp, ARRAY_SIZE(tp));
		printk("gnss: timepulse on GPS time, cable delay 0: %s\n",
		       ret == 1 ? "ok" : ret == 0 ? "NAK" : "timeout");
	}
	/* Galileo OSNMA in monitor mode (navigation does not require authenticated data);
	 * TIM 3.01 does not know the key: NAK, harmless
	 */
	{
		const struct kv os = {K_GAL_USE_OSNMA, 1};

		ret = gnss_valset(&os, 1);
		printk("gnss: Galileo OSNMA monitoring: %s\n",
		       ret == 1 ? "ok" : ret == 0 ? "NAK (not supported)" : "timeout");
	}
	for (size_t i = 0; i < ARRAY_SIZE(out); i++) {
		const struct kv kv = {out[i].key, out[i].rate};

		ret = gnss_valset(&kv, 1);
		printk("gnss: output %s every %u epochs: %s\n", out[i].name, out[i].rate,
		       ret == 1 ? "ok" : ret == 0 ? "NAK" : "timeout");
	}
	ret = gnss_valget(K_TMODE_MODE, &mode);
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
		ret = gnss_valset(lim, ARRAY_SIZE(lim));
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
		health_beat(HB_GNSS);
		if (atomic_get(&pause_req) != 0) {
			atomic_set(&paused, 1);
			k_sleep(K_MSEC(200));
			last_tp_change = k_uptime_get();
			continue;
		}
		if (atomic_get(&paused) != 0) {
			atomic_set(&paused, 0);
			printk("gnss: bridge session over, configuring the module again\n");
			configure();
			last_tp_change = k_uptime_get();
		}
		if (k_sem_take(&gnss_svin_done_sem, K_SECONDS(1)) == 0) {
			struct pos_rec r;
			k_spinlock_key_t k = k_spin_lock(&gnss_lock);

			r.x = gnss_gi.svin_x;
			r.y = gnss_gi.svin_y;
			r.z = gnss_gi.svin_z;
			r.acc_01mm = (uint32_t)(gnss_gi.svin_acc_m * 1e4f);
			r.dur_s = gnss_gi.svin_dur;
			k_spin_unlock(&gnss_lock, k);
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
			k_spinlock_key_t k = k_spin_lock(&gnss_lock);

			memset(gnss_sky_sum, 0, sizeof(gnss_sky_sum));
			memset(gnss_sky_n, 0, sizeof(gnss_sky_n));
			gnss_gi.svin_valid = false;
			gnss_gi.svin_dur = 0;
			k_spin_unlock(&gnss_lock, k);
			printk("gnss: antenna moved: position erased (%d), survey restarted (%s)\n", s,
			       a == 1 ? "ok" : "FAILED");
			set_tmode(a == 1 ? 1 : 0, 0, 0);
		}
		gnss_dbd_tick();
		gnss_osnma_tick();
		/* module restarted (power glitch) or never configured: TIM-TP stops */
		if (gnss_gi.tim_tp != last_tp) {
			last_tp = gnss_gi.tim_tp;
			last_tp_change = k_uptime_get();
		} else if (k_uptime_get() - last_tp_change > 30000) {
			printk("gnss: no TIM-TP for 30 s, configuring again\n");
			configure();
			last_tp_change = k_uptime_get();
		}
	}
}
K_THREAD_DEFINE(gnss_cfg_tid, 2048, gnss_cfg_thread, NULL, NULL, NULL, 7, 0, K_TICKS_FOREVER);

void gnss_cfg_start(void)
{
	k_thread_start(gnss_cfg_tid);
}

