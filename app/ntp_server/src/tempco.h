/* SPDX-License-Identifier: Apache-2.0 */
/* Crystal temperature model and the holdover error estimate built on it. */
#ifndef TEMPCO_H_
#define TEMPCO_H_

#include <stdint.h>
#include <stdbool.h>

#define HOLDOVER_ERR_MAX_NS 200000LL /* stay stratum 1 in holdover up to this estimated error */

struct tempco_info {
	float temp_c, theta[3], neff, resid_ppb, sigma_ppb;
	double predict_ppb;
	bool loaded, predict_ok;
};

void tempco_add_pps(double freq_ppb, uint32_t locked_n); /* each locked PPS */
bool tempco_predict(double *freq_ppb);
void tempco_get(struct tempco_info *o);
int64_t holdover_err_ns(int64_t age_ms);
bool holdover_ok(void);
void tempco_start(void);

#endif /* TEMPCO_H_ */
