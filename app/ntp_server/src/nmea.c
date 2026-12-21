/* SPDX-License-Identifier: Apache-2.0 */
/* NMEA parser: fix quality, satellite count and the UTC second labelling the PPS edge. */
#include <zephyr/kernel.h>
#include <zephyr/sys/timeutil.h>
#include <string.h>
#include <stdlib.h>

#include "nmea.h"

static K_SEM_DEFINE(rmc_sem, 0, 1);
static int64_t rmc_epoch; /* UTC seconds of the latest valid RMC */
static struct k_spinlock rmc_lock; /* 64 bits: two words, no torn reads */
static volatile int gps_fix, gps_sats;
static uint32_t nmea_lines, nmea_bad;

void gps_get(int *fix, int *sats, uint32_t *lines, uint32_t *bad)
{
	*fix = gps_fix;
	*sats = gps_sats;
	*lines = nmea_lines;
	*bad = nmea_bad;
}

static bool nmea_ok(const char *s)
{
	uint8_t x = 0U;
	const char *p = s + 1;

	while (*p != '\0' && *p != '*') {
		x ^= (uint8_t)*p++;
	}
	return (*p == '*') && (strtoul(p + 1, NULL, 16) == x);
}

static const char *field(const char *s, int idx)
{
	while (idx-- > 0) {
		s = strchr(s, ',');
		if (s == NULL) {
			return "";
		}
		s++;
	}
	return s;
}

static int dd(const char *p)
{
	return (p[0] - '0') * 10 + (p[1] - '0');
}

/* the field starts with n decimal digits (fields run to the next comma) */
static bool digits(const char *p, int n)
{
	for (int i = 0; i < n; i++) {
		if (p[i] < '0' || p[i] > '9') {
			return false;
		}
	}
	return true;
}

void nmea_parse(const char *s)
{
	nmea_lines++;
	if (!nmea_ok(s)) {
		nmea_bad++;
		return;
	}
	if (strncmp(s + 3, "RMC", 3) == 0) {
		const char *t = field(s, 1), *v = field(s, 2), *d = field(s, 9);
		struct tm tm = {0};

		if (*v != 'A' || !digits(t, 6) || !digits(d, 6)) {
			return;
		}
		tm.tm_hour = dd(t);
		tm.tm_min = dd(t + 2);
		tm.tm_sec = dd(t + 4);
		tm.tm_mday = dd(d);
		tm.tm_mon = dd(d + 2) - 1;
		tm.tm_year = dd(d + 4) + 100;
		int64_t e = timeutil_timegm64(&tm);

		K_SPINLOCK(&rmc_lock) {
			rmc_epoch = e;
		}
		k_sem_give(&rmc_sem);
	} else if (strncmp(s + 3, "GGA", 3) == 0) {
		gps_fix = atoi(field(s, 6));
		gps_sats = atoi(field(s, 7));
	}
}

int nmea_fix(void)
{
	return gps_fix;
}

int nmea_sats(void)
{
	return gps_sats;
}

int64_t nmea_rmc_epoch(void)
{
	int64_t e;

	K_SPINLOCK(&rmc_lock) {
		e = rmc_epoch;
	}
	return e;
}

void nmea_rmc_flush(void)
{
	k_sem_reset(&rmc_sem);
}

int nmea_rmc_wait(k_timeout_t t)
{
	return k_sem_take(&rmc_sem, t);
}
