// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2023 Brian Starkey <stark3y@gmail.com>

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include "hardware/gpio.h"
#include "hardware/pwm.h"
#include "hardware/watchdog.h"
#include "pico/stdlib.h"
#include "pico/multicore.h"

#include "bt_hid.h"

// Servo/ESC output pins. Each pin drives both channels of its PWM slice,
// so the throttle signal is on GPIO 6 and 7, steering on GPIO 8 and 9.
#define THROTTLE_PIN 6
#define STEERING_PIN 8

// PWM timing, assuming the default 125 MHz clk_sys:
//   125 MHz / PWM_CLKDIV(200) = 625 kHz -> 1 tick = 1.6 us
//   (PWM_WRAP + 1) ticks = 9.68 ms period (~103 Hz)
#define PWM_CLKDIV 200
#define PWM_WRAP 6048
#define PWM_MID 936          // ~1.5 ms: neutral
#define PWM_1000US 620       // ~1000 us worth of ticks

// Full-scale input divisors. A divisor of 2x the input range halves the
// output, e.g. full trigger -> +-308 ticks (+-493 us).
#define THROTTLE_ABS_MAX 512 // trigger range is 0..255
#define STEERING_ABS_MAX 186 // stick range is -128..127

// Hard limit on the pulse offset from neutral sent to the ESC/servo.
// 312 ticks = ~500 us, i.e. the standard 1.0-2.0 ms servo range. Without
// it full steering lock was ~0.82-2.18 ms, which can drive a servo into
// its end stops. Raise it only if your servo needs (and tolerates) more.
#define PWM_LIMIT 312

// Steering dead zone around stick centre, in promille of the stick's
// half-range (128): 40 -> +-5 stick units
#define STEERING_DEADZONE_PROMILLE 40

// Outputs go to neutral if no controller report arrived for this long
// (out of range, controller off/flat, link stalled before the Bluetooth
// supervision timeout notices).
#define INPUT_TIMEOUT_US (250 * 1000)

// Control loop period, and how many iterations between status lines on
// the UART console (0 disables them). Each line takes ~8 ms at 115200
// baud, so printing every iteration ate ~40% of the loop.
#define LOOP_PERIOD_MS 20
#ifndef STATUS_PRINT_EVERY
#define STATUS_PRINT_EVERY 10
#endif

// Reboot if the control loop stops running for this long. A hung core 0
// would otherwise leave the PWM hardware outputting the last pulse width.
#define WATCHDOG_TIMEOUT_MS 500

// How long to wait for the Bluetooth core to come up
#define BT_INIT_TIMEOUT_US (5 * 1000 * 1000)

struct chassis {
	unsigned int throttle_slice;
	unsigned int steering_slice;
};

static unsigned int servo_pwm_init(unsigned int pin)
{
	unsigned int slice = pwm_gpio_to_slice_num(pin);

	pwm_config cfg = pwm_get_default_config();
	pwm_config_set_clkdiv_mode(&cfg, PWM_DIV_FREE_RUNNING);
	pwm_config_set_clkdiv(&cfg, PWM_CLKDIV);
	pwm_config_set_wrap(&cfg, PWM_WRAP);
	pwm_init(slice, &cfg, false);

	gpio_set_function(pin, GPIO_FUNC_PWM);
	gpio_set_function(pin + 1, GPIO_FUNC_PWM);
	pwm_set_both_levels(slice, PWM_MID, PWM_MID);
	pwm_set_enabled(slice, true);

	return slice;
}

static void chassis_init(struct chassis *chassis)
{
	chassis->throttle_slice = servo_pwm_init(THROTTLE_PIN);
	chassis->steering_slice = servo_pwm_init(STEERING_PIN);
}

static int16_t clamp_pulse(int16_t offset)
{
	if (offset > PWM_LIMIT) {
		return PWM_LIMIT;
	} else if (offset < -PWM_LIMIT) {
		return -PWM_LIMIT;
	}

	return offset;
}

// throttle/steering are offsets from neutral, in PWM ticks
static void chassis_set(struct chassis *chassis, int16_t throttle, int16_t steering)
{
	throttle = clamp_pulse(throttle);
	steering = clamp_pulse(steering);

	pwm_set_both_levels(chassis->throttle_slice, PWM_MID + throttle, PWM_MID + throttle);
	pwm_set_both_levels(chassis->steering_slice, PWM_MID + steering, PWM_MID + steering);
}

// stick: -128..127, centred on 0
static int16_t stick_deadzone(int16_t stick)
{
	const int16_t threshold = STEERING_DEADZONE_PROMILLE * 128 / 1000;

	if (stick > -threshold && stick < threshold) {
		return 0;
	}

	return stick;
}

int main(void)
{
	stdio_init_all();

	sleep_ms(1000);
	printf("Hello\n");
	if (watchdog_caused_reboot()) {
		printf("Rebooted by watchdog\n");
	}

	multicore_launch_core1(bt_main);

	uint32_t bt_status = 0;
	if (!multicore_fifo_pop_timeout_us(BT_INIT_TIMEOUT_US, &bt_status) ||
	    bt_status != BT_HID_INIT_OK) {
		// Leave the PWM pins undriven: the ESC sees no signal and stays off
		printf("Bluetooth init failed (status 0x%08lx), halting\n", (unsigned long)bt_status);
		for ( ;; ) {
			sleep_ms(1000);
		}
	}

	struct chassis chassis;
	chassis_init(&chassis);

	// Paused while a debugger halts the core
	watchdog_enable(WATCHDOG_TIMEOUT_MS, true);

	struct bt_hid_state state;
	bool armed = false;
	unsigned int iteration = 0;
	for ( ;; ) {
		watchdog_update();
		sleep_ms(LOOP_PERIOD_MS);
		bt_hid_get_latest(&state);

		// Both triggers fully pressed arms the outputs. Losing the
		// controller disarms, so it must be re-armed after reconnecting.
		bool was_armed = armed;
		if (state.timestamp_us == 0) {
			armed = false;
		} else if (state.l2 == 255 && state.r2 == 255) {
			armed = true;
		}
		if (armed != was_armed) {
			printf("%s\n", armed ? "ARMED" : "DISARMED");
		}

		int16_t throttle = -PWM_1000US * (state.r2 - state.l2) / THROTTLE_ABS_MAX;
		int16_t steering = -PWM_1000US * stick_deadzone(state.rx - 128) / STEERING_ABS_MAX;

		bool fresh = state.timestamp_us != 0 &&
			time_us_64() - state.timestamp_us < INPUT_TIMEOUT_US;

		if (!armed || !fresh) {
			throttle = 0;
			steering = 0;
		}
		chassis_set(&chassis, throttle, steering);

		if (STATUS_PRINT_EVERY == 0 || ++iteration % STATUS_PRINT_EVERY != 0) {
			continue;
		}
		printf("buttons: %04x, l: %d,%d, r: %d,%d, l2,r2: %d,%d hat: %d, |%d:%d|%s\n",
				state.buttons, state.lx, state.ly, state.rx, state.ry,
				state.l2, state.r2, state.hat, throttle, steering,
				fresh ? "" : " STALE");
	}
}
