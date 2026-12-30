// SPDX-License-Identifier: BSD-3-Clause
// Remembers which slot to start. Every change is appended as a new record, and
// the previous one stays valid until the new one is complete: losing power at
// any moment leaves either the old or the new state.

#ifndef OTA_STATE_H
#define OTA_STATE_H

#include <stdbool.h>
#include <stdint.h>

// How often a new firmware may start without being confirmed
#define OTA_TRIAL_STARTS 3

struct ota_state {
	uint8_t slot;
	bool confirmed; // false: on trial, the other slot has the previous firmware
	uint8_t starts; // left on trial
};

// Without any record (new board): slot A, confirmed
void ota_state_load(struct ota_state *state);

// Returns false if it could not be written; the previous state then stays
bool ota_state_store(const struct ota_state *state);

// Make sure that the next few ota_state_store() don't have to erase: that takes
// up to 0.4 s, too long while the car is in use
void ota_state_make_room(void);

#endif // OTA_STATE_H
