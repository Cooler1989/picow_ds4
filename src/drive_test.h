// SPDX-License-Identifier: BSD-3-Clause
// Bench test support, only built with -DPICOW_DS4_TEST=ON.
// See docs/drive-test.md, the laptop side is tools/drive_test.py.

#ifndef DRIVE_TEST_H
#define DRIVE_TEST_H

#include <stdbool.h>
#include <stdint.h>

#include "bt_hid.h"

struct drive_test_config {
	unsigned int sense_pin;       // throttle pin, read back while driven
	unsigned int cycles_per_tick; // PWM clock divider
	unsigned int period_ticks;
	unsigned int mid_ticks;       // neutral pulse
	unsigned int loop_period_ms;
};

// Call before starting the Bluetooth core
void drive_test_init(void);

// Call once the PWM outputs run
void drive_test_start(const struct drive_test_config *config);

// Called on the Bluetooth core for every input report. counter is the
// controller's own 6-bit report counter.
void drive_test_on_report(uint8_t l2, uint8_t r2, uint8_t rx, uint8_t counter);

// Waits for the next control loop tick, servicing the UART meanwhile
void drive_test_wait(void);

// Replaces the triggers/stick in state with the running trial's values, or
// with neutral if neither a trial nor manual driving is active.
// Returns true while a trial runs; the times are then those of the trial:
// ramp, and tap and neutral of the reverse assist (0 = off).
bool drive_test_override(struct bt_hid_state *state, bool armed, bool fresh,
		uint16_t *ramp_ms, uint16_t *tap_ms, uint16_t *neutral_ms);

// The laptop wants the car disarmed. Arming again takes L2+R2, as always.
bool drive_test_disarm(void);

// Call right after the outputs were set. throttle is the offset from
// neutral in PWM ticks.
void drive_test_output(int16_t throttle, bool ramp_on);

#endif // DRIVE_TEST_H
