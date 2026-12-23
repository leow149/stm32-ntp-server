/* SPDX-License-Identifier: Apache-2.0 */
#ifndef STUB_PTP_TIME_H_
#define STUB_PTP_TIME_H_
#include <stdint.h>
struct net_ptp_time { uint64_t second; uint32_t nanosecond; };
#endif
