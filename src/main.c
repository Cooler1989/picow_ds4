// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2023 Brian Starkey <stark3y@gmail.com>

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include "hardware/gpio.h"
#include "hardware/pwm.h"
#include "hardware/structs/timer.h"
#include "hardware/watchdog.h"
#include "pico/stdlib.h"
#include "pico/multicore.h"

#include "app.h"
#include "bt_hid.h"
#include "control_guard.h"
#include "flash_cores.h"
#include "ota_mode.h"
#include "ota_trigger.h"
#include "output_guard.h"
#ifdef PICOW_DS4_TEST
#include "drive_test.h"
#endif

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

// Steering limit: the faster the car, the smaller the steering range. Cross
// switches it on/off. There is no speed sensor, so the speed is only guessed
// from the throttle sent to the ESC, following it with some inertia. Spinning
// wheels or a blocked car make the guess wrong: switch it off for drifting.
#define STEER_LIMIT_REDUCTION 50   // % taken off the range at full throttle
#define STEER_LIMIT_RISE_MS 300    // time constants: getting faster, and
#define STEER_LIMIT_FALL_MS 1000   // rolling on after the trigger is released
#define THROTTLE_FULL 308          // output at a fully pressed trigger

// Control loop period, and how many iterations between status lines on
// the UART console (0 disables them). Each line takes ~8 ms at 115200
// baud, so printing every iteration ate ~40% of the loop.
#define LOOP_PERIOD_MS 20
#ifndef STATUS_PRINT_EVERY
#define STATUS_PRINT_EVERY 10
#endif

// Throttle ramp (experimental): limits how fast the throttle moves away from
// neutral, so that slamming from forward to reverse doesn't hit the ESC with
// a full-scale step. Moving towards neutral is never delayed.
// Times are neutral -> full throttle. D-pad up/down selects the next
// longer/shorter one, triangle switches the ramp on/off.
static const uint16_t ramp_times_ms[] = { 100, 200, 300, 500, 750, 1000, 1500, 2000 };
#define RAMP_TIMES_COUNT (sizeof(ramp_times_ms) / sizeof(ramp_times_ms[0]))
#define RAMP_DEFAULT_INDEX 3 // 500 ms
// The motor that did not reverse was not a matter of too fast changes, see
// ASSIST_TAP_MS, so the ramp is only an option
#define RAMP_DEFAULT_ENABLED false

// Reverse assist: after a change of direction the car's ESC takes the first
// press as a brake. It then drives only on a second press, or by itself some
// 0.5 s later, or not at all while the trigger is held. So send that first
// press ("tap") and a short neutral by ourselves. Circle switches it on/off.
// Measured with wheels up at 15..35%: 40 ms + 40 ms is enough, this has some
// margin and reverses the motor within 0.15 s.
#define ASSIST_TAP_MS 100
#define ASSIST_NEUTRAL_MS 60
// What surely counts as a press for the ESC, and what is still neutral for it
#define ASSIST_TAP_MIN 46   // 15%
#define ASSIST_PRESS_MIN 20 // 6.5%, less than that is output as neutral

// Fractional bits, so that long ramps don't round to a zero step
#define RAMP_SCALE 256

// Reboot if the control loop stops running for this long. The outputs are
// neutral long before, see output_guard.h.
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

// Both channels of a slice
static uint32_t pwm_levels(uint16_t level)
{
	return (uint32_t)level << PWM_CH0_CC_B_LSB | level;
}

// Returns false if the outputs could not be trusted to stop by themselves. They
// are off then.
static bool chassis_init(struct chassis *chassis)
{
	chassis->throttle_slice = servo_pwm_init(THROTTLE_PIN);
	chassis->steering_slice = servo_pwm_init(STEERING_PIN);

	const unsigned int slices[OUTPUT_COUNT] = { chassis->throttle_slice, chassis->steering_slice };
	if (output_guard_init(slices, pwm_levels(PWM_MID))) {
		return true;
	}
	for (unsigned int pin = 0; pin < 2; pin++) {
		gpio_deinit(THROTTLE_PIN + pin);
		gpio_deinit(STEERING_PIN + pin);
	}
	return false;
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

// throttle/steering are offsets from neutral, in PWM ticks. They last for at
// most 70 ms, then the outputs return to neutral.
static void chassis_set(int16_t throttle, int16_t steering)
{
	const uint32_t values[OUTPUT_COUNT] = {
		pwm_levels(PWM_MID + clamp_pulse(throttle)),
		pwm_levels(PWM_MID + clamp_pulse(steering)),
	};
	output_guard_set(values);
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

struct throttle_ramp {
	bool enabled;
	unsigned int time_index;
	int32_t position; // current output, in 1/RAMP_SCALE PWM ticks
	bool prev_up, prev_down, prev_toggle;
};

// Adjust the ramp settings on button presses (not while held)
static void throttle_ramp_buttons(struct throttle_ramp *ramp, const struct bt_hid_state *state)
{
	bool up = state->hat == BT_HID_HAT_UP;
	bool down = state->hat == BT_HID_HAT_DOWN;
	bool toggle = state->buttons & BT_HID_BUTTON_TRIANGLE;
	bool changed = false;

	if (up && !ramp->prev_up && ramp->time_index < RAMP_TIMES_COUNT - 1) {
		ramp->time_index++;
		changed = true;
	}
	if (down && !ramp->prev_down && ramp->time_index > 0) {
		ramp->time_index--;
		changed = true;
	}
	if (toggle && !ramp->prev_toggle) {
		ramp->enabled = !ramp->enabled;
		changed = true;
	}
	ramp->prev_up = up;
	ramp->prev_down = down;
	ramp->prev_toggle = toggle;

	if (changed) {
		printf("Throttle ramp %s, %u ms\n", ramp->enabled ? "ON" : "OFF",
				ramp_times_ms[ramp->time_index]);
	}
}

// Call once per control loop iteration. target and the returned value are
// offsets from neutral, in PWM ticks. ramp_ms = 0 means no ramp.
static int16_t throttle_ramp_update(struct throttle_ramp *ramp, int16_t target, uint16_t ramp_ms)
{
	const int32_t goal = target * RAMP_SCALE;
	const int32_t step = ramp_ms == 0 ? 0 :
		PWM_LIMIT * RAMP_SCALE * LOOP_PERIOD_MS / ramp_ms;

	if (ramp_ms == 0) {
		ramp->position = goal;
	} else if ((ramp->position > 0 && goal < 0) || (ramp->position < 0 && goal > 0)) {
		// Direction change: output neutral for one iteration (at least
		// one whole PWM period), then ramp up the other way
		ramp->position = 0;
	} else if (goal > 0 && goal > ramp->position + step) {
		ramp->position += step;
	} else if (goal < 0 && goal < ramp->position - step) {
		ramp->position -= step;
	} else {
		ramp->position = goal;
	}

	return ramp->position / RAMP_SCALE;
}

// Matches neither direction. The tap works whatever the ESC would have done.
#define ASSIST_UNSURE 2

// Follows what the ESC makes of our output, see ASSIST_TAP_MS
struct reverse_assist {
	bool enabled;
	bool prev_toggle;
	int driven;  // direction the ESC drives without a tap, 0 = nothing pressed yet
	int braked;  // direction that was pressed, but only braked
	unsigned int tap_ms, neutral_ms; // how long the output has been there
};

static void reverse_assist_buttons(struct reverse_assist *assist, const struct bt_hid_state *state)
{
	bool toggle = state->buttons & BT_HID_BUTTON_CIRCLE;

	if (toggle && !assist->prev_toggle) {
		assist->enabled = !assist->enabled;
		printf("Reverse assist %s\n", assist->enabled ? "ON" : "OFF");
	}
	assist->prev_toggle = toggle;
}

// Call once per control loop iteration. target and the result are offsets
// from neutral, in PWM ticks. tap_ms = 0 means no assist. Sets *direct while
// the output must not be slowed down by the ramp.
static int16_t reverse_assist_update(struct reverse_assist *assist, int16_t target,
		uint16_t tap_ms, uint16_t neutral_ms, bool *direct)
{
	int dir = target >= ASSIST_PRESS_MIN ? 1 : target <= -ASSIST_PRESS_MIN ? -1 : 0;

	*direct = false;
	if (assist->braked != 0 && dir != assist->braked &&
	    (dir != 0 || assist->tap_ms < tap_ms)) {
		// Changed or released in between: did the ESC count it as a press?
		assist->braked = 0;
		if (tap_ms != 0) {
			assist->driven = ASSIST_UNSURE;
		}
	}
	if (dir == 0) {
		if (assist->neutral_ms < UINT16_MAX) {
			assist->neutral_ms += LOOP_PERIOD_MS;
		}
		// Not target: the ESC may already take a slight pressure as a press,
		// and would then wait for neutral while we think it had one
		return 0;
	}

	bool released = assist->braked == dir && assist->tap_ms >= tap_ms &&
		assist->neutral_ms > 0 && assist->neutral_ms >= neutral_ms;
	if (assist->driven == 0 || dir == assist->driven || released) {
		assist->driven = dir;
		assist->braked = 0;
		assist->tap_ms = assist->neutral_ms = 0;
		return target;
	}

	// The ESC is going to brake
	if (assist->braked != dir) {
		assist->braked = dir;
		assist->tap_ms = 0;
	}
	if (tap_ms == 0 || assist->tap_ms < tap_ms) {
		if (assist->tap_ms < UINT16_MAX) {
			assist->tap_ms += LOOP_PERIOD_MS;
		}
		assist->neutral_ms = 0;
		if (tap_ms == 0) {
			return target;
		}
		*direct = true;
		if (dir > 0) {
			return target > ASSIST_TAP_MIN ? target : ASSIST_TAP_MIN;
		}
		return target < -ASSIST_TAP_MIN ? target : -ASSIST_TAP_MIN;
	}
	assist->neutral_ms += LOOP_PERIOD_MS;
	*direct = true;
	return 0;
}

struct steering_limit {
	bool enabled;
	bool prev_toggle;
	int32_t speed; // guessed, 0 .. THROTTLE_FULL * RAMP_SCALE
};

static void steering_limit_buttons(struct steering_limit *limit, const struct bt_hid_state *state)
{
	bool toggle = state->buttons & BT_HID_BUTTON_CROSS;

	if (toggle && !limit->prev_toggle) {
		limit->enabled = !limit->enabled;
		printf("Steering limit %s\n", limit->enabled ? "ON" : "OFF");
	}
	limit->prev_toggle = toggle;
}

// Call once per control loop iteration with the throttle that is sent out.
// Returns how much of the steering range to use, in percent.
static int32_t steering_limit_update(struct steering_limit *limit, int16_t throttle)
{
	int32_t goal = (throttle < 0 ? -throttle : throttle) * RAMP_SCALE;

	if (goal > THROTTLE_FULL * RAMP_SCALE) {
		goal = THROTTLE_FULL * RAMP_SCALE;
	}
	// Also while switched off, so that it is right when switched on
	limit->speed += (goal - limit->speed) * LOOP_PERIOD_MS /
		(goal > limit->speed ? STEER_LIMIT_RISE_MS : STEER_LIMIT_FALL_MS);

	if (!limit->enabled) {
		return 100;
	}
	const int32_t full = THROTTLE_FULL * RAMP_SCALE;
	return 100 - (STEER_LIMIT_REDUCTION * limit->speed + full / 2) / full;
}

int main(void)
{
	stdio_init_all();
	// By default the clock stops while a debug probe halts one of the cores, and
	// the last controller report would never get old
	timer_hw->dbgpause = 0;

	sleep_ms(1000);
	printf("Hello, version %s, slot %c\n", ota_app_version(), 'A' + ota_app_slot());
	if (watchdog_caused_reboot()) {
		printf("Rebooted by watchdog\n");
	}

	// Before anything drives the outputs: without a signal the ESC stays off
	if (ota_app_take_update_request()) {
		ota_mode_run();
	}

#ifdef PICOW_DS4_TEST
	drive_test_init();
#endif
	multicore_launch_core1(bt_main);

	uint32_t bt_status = 0;
	if (!multicore_fifo_pop_timeout_us(BT_INIT_TIMEOUT_US, &bt_status) ||
	    bt_status != BT_HID_INIT_OK) {
		// Leave the PWM pins undriven: the ESC sees no signal and stays off.
		// A new firmware on trial is restarted by the bootloader's watchdog.
		printf("Bluetooth init failed (status 0x%08lx), halting\n", (unsigned long)bt_status);
		for ( ;; ) {
			sleep_ms(1000);
		}
	}

	ota_flash_other_core_runs();
	bool on_trial = ota_app_on_trial();

	struct chassis chassis;
	if (!chassis_init(&chassis)) {
		printf("The outputs do not return to neutral, halting\n");
		for ( ;; ) {
			sleep_ms(1000);
		}
	}
#ifdef PICOW_DS4_TEST
	drive_test_start(&(struct drive_test_config){
		.sense_pin = THROTTLE_PIN,
		.cycles_per_tick = PWM_CLKDIV,
		.period_ticks = PWM_WRAP + 1,
		.mid_ticks = PWM_MID,
		.loop_period_ms = LOOP_PERIOD_MS,
	});
#endif

	// Paused while a debugger halts the core, or it could not flash. The outputs
	// are neutral then.
	watchdog_enable(WATCHDOG_TIMEOUT_MS, true);

	struct bt_hid_state state = { 0 };
	struct control_guard control = { 0 };
	struct throttle_ramp ramp = {
		.enabled = RAMP_DEFAULT_ENABLED,
		.time_index = RAMP_DEFAULT_INDEX,
	};
	struct reverse_assist assist = { .enabled = true };
	struct steering_limit steer_limit = { .enabled = true };
	struct ota_trigger ota_trigger = { 0 };
	int16_t throttle = 0;
	uint64_t max_loop_us = 0, max_input_us = 0; // since the last status line
	bool armed = false;
	unsigned int iteration = 0;
	for ( ;; ) {
		watchdog_update();
#ifdef PICOW_DS4_TEST
		drive_test_wait();
#else
		sleep_ms(LOOP_PERIOD_MS);
#endif
		bt_hid_get_latest(&state);

		if (on_trial && state.timestamp_us != 0) {
			// The controller works, so also the next update can be started
			printf("New version %s\n", ota_app_confirm() ? "confirmed" : "NOT confirmed");
			on_trial = false;
		}

		// Both triggers fully pressed arms the outputs. Losing the
		// controller disarms, so it must be re-armed after reconnecting.
		bool was_armed = armed;
		if (state.timestamp_us == 0) {
			armed = false;
		} else if (state.l2 == 255 && state.r2 == 255) {
			armed = true;
		}
#ifdef PICOW_DS4_TEST
		if (drive_test_disarm()) {
			armed = false;
		}
#endif
		if (armed != was_armed) {
			printf("%s\n", armed ? "ARMED" : "DISARMED");
		}

		const uint64_t now_us = time_us_64();
		if (control.last_us != 0 && now_us - control.last_us > max_loop_us) {
			max_loop_us = now_us - control.last_us;
		}
		if (state.timestamp_us != 0 && now_us - state.timestamp_us > max_input_us) {
			max_input_us = now_us - state.timestamp_us;
		}
		control_guard_update(&control, &state, armed, now_us);
		if (control.loss != CONTROL_OK) {
			printf("THROTTLE OFF, %s: release both triggers\n",
					control.loss == CONTROL_LOST_LOOP ? "control loop was stopped" : "no input");
		}
		const bool fresh = control.fresh;

		// throttle is still what was sent out last
		if (ota_trigger_update(&ota_trigger, &state, fresh, throttle, LOOP_PERIOD_MS)) {
			printf("Restarting into the update mode\n");
			chassis_set(0, 0);
			ota_app_request_update_mode();
		}

		throttle_ramp_buttons(&ramp, &state);
		uint16_t ramp_ms = ramp.enabled ? ramp_times_ms[ramp.time_index] : 0;
		reverse_assist_buttons(&assist, &state);
		uint16_t tap_ms = assist.enabled ? ASSIST_TAP_MS : 0;
		uint16_t neutral_ms = ASSIST_NEUTRAL_MS;
		steering_limit_buttons(&steer_limit, &state);
#ifdef PICOW_DS4_TEST
		// From here on state may hold a scripted trial's values
		drive_test_override(&state, armed, fresh, &ramp_ms, &tap_ms, &neutral_ms);
#endif

		// R2 gives the shorter pulse. On this car that is backward, as intended.
		throttle = -PWM_1000US * (state.r2 - state.l2) / THROTTLE_ABS_MAX;
		int16_t steering = -PWM_1000US * stick_deadzone(state.rx - 128) / STEERING_ABS_MAX;

		if (!armed || !fresh) {
			steering = 0;
		}
		if (!control.allowed) {
			throttle = 0;
		}

		bool direct;
		throttle = reverse_assist_update(&assist, throttle, tap_ms, neutral_ms, &direct);
		throttle = throttle_ramp_update(&ramp, throttle, direct ? 0 : ramp_ms);
		// Scale what is left after the pulse limit, or the outer part of the
		// stick would still reach the full range
		int32_t steer_percent = steering_limit_update(&steer_limit, throttle);
		steering = clamp_pulse(steering) * steer_percent / 100;
		chassis_set(throttle, steering);
#ifdef PICOW_DS4_TEST
		drive_test_output(throttle, ramp_ms != 0);
#endif

		if (STATUS_PRINT_EVERY == 0 || ++iteration % STATUS_PRINT_EVERY != 0) {
			continue;
		}
		printf("buttons: %04x, l: %d,%d, r: %d,%d, l2,r2: %d,%d hat: %d, |%d:%d| ramp: %s %u ms steer: %s %ld%% max: %lu,%lu ms%s%s\n",
				state.buttons, state.lx, state.ly, state.rx, state.ry,
				state.l2, state.r2, state.hat, throttle, steering,
				ramp.enabled ? "on" : "off", ramp_times_ms[ramp.time_index],
				steer_limit.enabled ? "on" : "off", (long)steer_percent,
				(unsigned long)max_loop_us / 1000, (unsigned long)max_input_us / 1000,
				armed && !control.allowed ? " THROTTLE OFF" : "",
				fresh ? "" : " STALE");
		max_loop_us = max_input_us = 0;
	}
}
