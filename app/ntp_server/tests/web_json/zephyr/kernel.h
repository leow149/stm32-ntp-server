/* SPDX-License-Identifier: Apache-2.0 */
/* Host stand-ins for the few Zephyr things the web page writers use. */
#ifndef STUB_KERNEL_H_
#define STUB_KERNEL_H_
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>
#include <sys/types.h>
#define MIN(a, b) ((a) < (b) ? (a) : (b))
#define MAX(a, b) ((a) > (b) ? (a) : (b))
#define vsnprintk vsnprintf
#define snprintk snprintf
#define printk(...) fprintf(stderr, __VA_ARGS__)
typedef struct { int64_t t; } k_timeout_t;
int64_t k_uptime_get(void);
#endif
