/* Watchdog, thread heartbeats, reset cause and the fatal error handler. */
#ifndef HEALTH_H_
#define HEALTH_H_

#include <stdint.h>
#include <stdbool.h>

/* Threads that must call health_beat() regularly or the watchdog is no longer fed. */
enum hb_id { HB_SERVO, HB_NTP, HB_UPSTREAM, HB_WEB, HB_GNSS, HB_GNSS_RX, HB_TEMPCO, HB_COUNT };

void health_beat(enum hb_id id);
void health_init(void);            /* print + clear the reset cause, start the watchdog */
bool health_tick(void);            /* once a second: check heartbeats, feed; returns healthy */
uint32_t health_reset_cause(void); /* hwinfo reset cause bits of the last reset */

#endif /* HEALTH_H_ */
