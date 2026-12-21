/* SPDX-License-Identifier: Apache-2.0 */
/* PPS capture: TIM2 input capture of the GPS TIMEPULSE edge, queued as events. */
#ifndef PPS_H_
#define PPS_H_

#include <stdint.h>
#include <zephyr/kernel.h>

struct pps_evt {
	uint32_t cap;
	uint32_t c1, c2;
	uint32_t s, ns;
	uint32_t ms;
};

int pps_init(void);                              /* configure the pin and the timer */
int pps_get(struct pps_evt *e, k_timeout_t t);   /* next edge; 0, or -EAGAIN on timeout */

#endif /* PPS_H_ */
