// SPDX-License-Identifier: BSD-3-Clause
// Decides whether the triggers may drive the motor

#ifndef CONTROL_GUARD_H
#define CONTROL_GUARD_H

#include <stdbool.h>
#include <stdint.h>

#include "bt_hid.h"

// No controller report for this long: the driver has no control. In 14 minutes
// of recordings the longest time between two reports was 32 ms.
#define CONTROL_INPUT_TIMEOUT_US (100 * 1000)
// The control loop did not run for this long. Normally it takes up to 33 ms.
#define CONTROL_LOOP_TIMEOUT_US (100 * 1000)
// Triggers don't always return to exactly 0
#define CONTROL_RELEASED_MAX 10

enum control_loss {
	CONTROL_OK,
	CONTROL_LOST_INPUT,
	CONTROL_LOST_LOOP,
};

struct control_guard {
	uint64_t last_us;  // previous call, 0 = none yet
	bool allowed;      // the triggers drive the motor
	bool fresh;        // state is up to date
	enum control_loss loss; // set only when it took the throttle away
};

// Call once per control loop iteration. now_us: taken after reading state.
// allowed becomes false at once when control is lost or while not armed, and true
// again only after both triggers were released: the car must not start by itself
// when the connection returns.
void control_guard_update(struct control_guard *guard, const struct bt_hid_state *state,
		bool armed, uint64_t now_us);

#endif // CONTROL_GUARD_H
