/* SPDX-License-Identifier: Apache-2.0 */
/*
 * Status LEDs, updated once a second from the main loop. Steady when all is well, so the
 * board does not blink in normal operation:
 *   green LD1 steady      stratum 1 from a fresh GPS PPS (normal)
 *   green LD1 blinking    still serving, but in holdover or on the NTP fallback
 *   red LD3 steady        unsynchronised (stratum 16), green off
 * The yellow LD2 stays off. (Until 2026-12-20 LD1 toggled on every PPS.)
 */
#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>

#include "reference.h"
#include "servo.h"
#include "statusled.h"

static const struct gpio_dt_spec green = GPIO_DT_SPEC_GET(DT_ALIAS(led0), gpios);
static const struct gpio_dt_spec yellow = GPIO_DT_SPEC_GET(DT_ALIAS(led1), gpios);
static const struct gpio_dt_spec red = GPIO_DT_SPEC_GET(DT_ALIAS(led2), gpios);

void statusled_tick(void)
{
	static bool init, phase;
	struct ref_info ref;
	struct servo_state sv;

	if (!init) {
		gpio_pin_configure_dt(&green, GPIO_OUTPUT_INACTIVE);
		gpio_pin_configure_dt(&yellow, GPIO_OUTPUT_INACTIVE);
		gpio_pin_configure_dt(&red, GPIO_OUTPUT_INACTIVE);
		init = true;
	}
	ntp_select_ref(&ref);
	servo_get(&sv);
	phase = !phase;

	bool gps = ref.sync && ref.stratum == 1U && sv.last_pps_ms != 0 &&
		   k_uptime_get() - sv.last_pps_ms < 3000;

	if (!ref.sync) {
		gpio_pin_set_dt(&green, 0);
		gpio_pin_set_dt(&red, 1);
	} else {
		gpio_pin_set_dt(&green, gps ? 1 : phase);
		gpio_pin_set_dt(&red, 0);
	}
}
