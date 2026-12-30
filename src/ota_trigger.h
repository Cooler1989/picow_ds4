// SPDX-License-Identifier: BSD-3-Clause

#ifndef OTA_TRIGGER_H
#define OTA_TRIGGER_H

#include <stdbool.h>
#include <stdint.h>

#include "bt_hid.h"

// Share and Options, and nothing else, held for this long start the update mode
#define OTA_TRIGGER_HOLD_MS 3000

struct ota_trigger {
	uint32_t held_ms;
};

// Call once per control loop iteration. fresh: state is not outdated.
// throttle: what the ESC gets, 0 is neutral.
bool ota_trigger_update(struct ota_trigger *trigger, const struct bt_hid_state *state,
		bool fresh, int16_t throttle, uint32_t elapsed_ms);

#endif // OTA_TRIGGER_H
