/* SPDX-License-Identifier: Apache-2.0 */
/* History rings (1 s PPS error, per-minute stats) and their JSON writer. */
#ifndef HISTORY_H_
#define HISTORY_H_

#include <stdint.h>
#include <stdbool.h>

/* recorders */
void hist_pps(uint64_t sec, int64_t err_ns, double rate_ppb);   /* servo, each disciplined PPS */
void hist_gnss(int used, float cno_mean);                       /* gnss, each NAV-SAT */
void hist_temp(float temp_c);                                   /* tempco, once a minute */

/* RMS and max |err| of the last complete minute; false if there is none */
bool hist_last_minute(float *rms, float *max);

#endif /* HISTORY_H_ */
