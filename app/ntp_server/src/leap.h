/* SPDX-License-Identifier: Apache-2.0 */
/* Leap seconds: announcement (GNSS, else upstream majority) and execution on the PTP clock. */
#ifndef LEAP_H_
#define LEAP_H_

#include <stdint.h>

/* NTP LI to announce now: 0 none, 1 insert, 2 delete (only during the last day before it) */
uint8_t leap_pending(void);
/* Call once a second; executes a pending leap second at the end of the UTC day. */
void leap_tick(void);

#endif /* LEAP_H_ */
