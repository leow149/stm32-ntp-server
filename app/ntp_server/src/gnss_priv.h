/* SPDX-License-Identifier: Apache-2.0 */
/* Shared between gnss.c (receive, decode) and gnss_cfg.c (configuration, survey-in). */
#ifndef GNSS_PRIV_H_
#define GNSS_PRIV_H_

#include <stdint.h>
#include <zephyr/kernel.h>

#include "gnss.h"

/* ---- CFG keys (u-blox M10/F10 interface description) ---- */
#define K_MSGOUT_TIM_TP   0x2091017eU
#define K_MSGOUT_NAV_SAT  0x20910016U
#define K_MSGOUT_MON_RF   0x2091035aU
#define K_MSGOUT_SEC_SIG  0x20910635U
#define K_MSGOUT_TIM_SVIN 0x20910098U
#define K_MSGOUT_NAV_TIMELS 0x20910061U
#define K_MSGOUT_NAV_TIMEUTC 0x2091005cU
#define K_MSGOUT_SEC_OSNMA 0x209106cbU     /* TIM 3.02 */
#define K_MSGOUT_NAV_TIMETRUSTED 0x209103a9U /* TIM 3.02 */
#define K_TP_TIMEGRID_TP1  0x2005000cU     /* 0 UTC, 1 GPS, ... 4 Galileo (3.02 default) */
#define K_TP_ANT_CABLEDELAY 0x30050001U    /* ns, I2 */
#define K_GAL_USE_OSNMA    0x10350005U     /* TIM 3.02 */
/* NMEA sentences on by default that nothing here parses (only RMC and GGA are used) */
#define K_MSGOUT_NMEA_GSV 0x209100c5U
#define K_MSGOUT_NMEA_GSA 0x209100c0U
#define K_MSGOUT_NMEA_GLL 0x209100caU
#define K_MSGOUT_NMEA_VTG 0x209100b1U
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
#define K_UART1_BAUDRATE  0x40520001U
#define GNSS_BAUD         115200U

struct kv {
	uint32_t key;
	int64_t val;
};

/* state shared by the receive thread and the configuration thread */
extern struct k_spinlock gnss_lock;
extern struct gnss_info gnss_gi;       /* guarded by gnss_lock */
extern uint32_t gnss_sky_sum[SKY_AZ * SKY_EL];
extern uint32_t gnss_sky_n[SKY_AZ * SKY_EL];
extern struct k_sem gnss_svin_done_sem;
extern struct k_sem gnss_ver_sem;

void gnss_send_ubx(uint8_t cls, uint8_t id, const uint8_t *pl, uint16_t len);
int gnss_valset(const struct kv *kv, int n);   /* 1 ACK, 0 NAK, -1 timeout */
int gnss_valget(uint32_t key, uint64_t *val);
void gnss_cfg_start(void);
/* surveyed position from the Nucleo's flash (ECEF cm); false if none */
bool gnss_fixed_pos(int32_t *x, int32_t *y, int32_t *z, uint32_t *acc_01mm);
/* navigation database backup (gnss_dbd.c) */
void gnss_dbd_on_entry(const uint8_t *p, uint16_t len);
void gnss_dbd_on_ack(const uint8_t *p, uint16_t len);
void gnss_dbd_tick(void);
int gnss_mga_send(const uint8_t *pl, uint16_t len, uint8_t id);
/* Galileo OSNMA key and trusted-time aiding (gnss_osnma.c) */
void gnss_osnma_tick(void);

#endif /* GNSS_PRIV_H_ */
