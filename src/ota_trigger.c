// SPDX-License-Identifier: BSD-3-Clause

#include "ota_trigger.h"

// Triggers don't always return to exactly 0
#define TRIGGER_RELEASED_MAX 10

bool ota_trigger_update(struct ota_trigger *trigger, const struct bt_hid_state *state,
		bool fresh, int16_t throttle, uint32_t elapsed_ms)
{
	if (!fresh || throttle != 0 ||
	    state->buttons != (BT_HID_BUTTON_SHARE | BT_HID_BUTTON_OPTIONS) ||
	    state->hat != BT_HID_HAT_RELEASED ||
	    state->l2 > TRIGGER_RELEASED_MAX || state->r2 > TRIGGER_RELEASED_MAX) {
		trigger->held_ms = 0;
		return false;
	}

	trigger->held_ms += elapsed_ms;
	return trigger->held_ms >= OTA_TRIGGER_HOLD_MS;
}
