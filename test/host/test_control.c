// SPDX-License-Identifier: BSD-3-Clause
// When the triggers may drive the motor

#include "../../src/control_guard.h"
#include "sim_flash.h"

#define LOOP_US 20000

static struct control_guard guard;
static struct bt_hid_state state;
static uint64_t now;

// Runs the loop for a while. reports: the controller is heard.
static void run(unsigned int ms, bool reports, bool armed, uint8_t l2, uint8_t r2)
{
	for (unsigned int i = 0; i < ms * 1000 / LOOP_US; i++) {
		now += LOOP_US;
		if (reports) {
			state.l2 = l2;
			state.r2 = r2;
			state.timestamp_us = now - 5000;
		}
		control_guard_update(&guard, &state, armed, now);
	}
}

static void start_driving(void)
{
	guard = (struct control_guard){ 0 };
	state = (struct bt_hid_state){ 0 };
	now = 5000000;
	run(100, true, false, 0, 0);
	CHECK(!guard.allowed);
	run(100, true, true, 0, 0);
	run(1000, true, true, 0, 255);
	CHECK(guard.allowed && guard.fresh && guard.loss == CONTROL_OK);
}

int main(void)
{
	// Arming needs both triggers fully pressed. The car must not jump when one is
	// released before the other.
	guard = (struct control_guard){ 0 };
	now = 5000000;
	run(100, true, true, 255, 255);
	run(200, true, true, 0, 255);
	CHECK(!guard.allowed);
	run(20, true, true, 5, 8);
	CHECK(guard.allowed);

	// The controller is lost at full throttle
	start_driving();
	uint64_t last_report = state.timestamp_us;
	while (guard.allowed) {
		run(20, false, true, 0, 0);
		CHECK(now - last_report < CONTROL_INPUT_TIMEOUT_US + LOOP_US);
	}
	CHECK(guard.loss == CONTROL_LOST_INPUT && !guard.fresh);
	run(20, false, true, 0, 0);
	CHECK(guard.loss == CONTROL_OK); // reported once

	// It comes back with the trigger still pressed: no throttle, but steering
	run(3000, true, true, 0, 255);
	CHECK(!guard.allowed && guard.fresh);
	run(20, true, true, 0, 0);
	run(20, true, true, 0, 255);
	CHECK(guard.allowed);

	// The processor stands still for a while, as when a debug probe reads memory.
	// A report arrives right after it, so the input alone looks fine.
	for (unsigned int ms = 100; ms <= 5000; ms += 100) {
		start_driving();
		now += ms * 1000;
		state.timestamp_us = now;
		control_guard_update(&guard, &state, true, now);
		CHECK(!guard.allowed && guard.loss == CONTROL_LOST_LOOP);
		run(1000, true, true, 0, 255);
		CHECK(!guard.allowed);
		run(20, true, true, 0, 0);
		CHECK(guard.allowed);
	}

	// What is normal must not interrupt: a 33 ms loop, reports 32 ms apart
	start_driving();
	for (int i = 0; i < 10000; i++) {
		now += 33000;
		state.timestamp_us = now - 32000;
		control_guard_update(&guard, &state, true, now);
		CHECK(guard.allowed);
	}

	// Disarmed: off at once, and that is not a loss of control
	start_driving();
	run(20, true, false, 0, 255);
	CHECK(!guard.allowed && guard.loss == CONTROL_OK);

	// Disconnected
	start_driving();
	state.timestamp_us = 0;
	run(20, false, false, 0, 0);
	CHECK(!guard.allowed && !guard.fresh);

	printf("control: ok\n");
	return 0;
}
