/* SPDX-License-Identifier: Apache-2.0 */
/* NMEA parser: fix/satellite counters and the UTC epoch of the latest valid RMC. */
#ifndef NMEA_H_
#define NMEA_H_

#include <stdint.h>
#include <zephyr/kernel.h>

void nmea_parse(const char *s);   /* one complete sentence incl. "$" and line end */
void gps_get(int *fix, int *sats, uint32_t *lines, uint32_t *bad);
int nmea_fix(void);               /* GGA fix quality (0 none) */
int nmea_sats(void);              /* GGA satellites used */
int64_t nmea_rmc_epoch(void);     /* UTC seconds of the latest valid RMC */
void nmea_rmc_flush(void);        /* forget a pending RMC */
int nmea_rmc_wait(k_timeout_t t); /* wait for the next valid RMC; 0 if one arrived */

#endif /* NMEA_H_ */
