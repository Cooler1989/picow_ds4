// SPDX-License-Identifier: BSD-3-Clause

#include "control_guard.h"

void control_guard_update(struct control_guard *guard, const struct bt_hid_state *state,
		bool armed, uint64_t now_us)
{
	const bool late = guard->last_us != 0 &&
		now_us - guard->last_us >= CONTROL_LOOP_TIMEOUT_US;

	guard->last_us = now_us;
	guard->fresh = state->timestamp_us != 0 &&
		now_us - state->timestamp_us < CONTROL_INPUT_TIMEOUT_US;
	guard->loss = CONTROL_OK;

	if (late || !guard->fresh || !armed) {
		if (guard->allowed && armed) {
			guard->loss = late ? CONTROL_LOST_LOOP : CONTROL_LOST_INPUT;
		}
		guard->allowed = false;
	} else if (state->l2 <= CONTROL_RELEASED_MAX && state->r2 <= CONTROL_RELEASED_MAX) {
		guard->allowed = true;
	}
}
