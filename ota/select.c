// SPDX-License-Identifier: BSD-3-Clause

#include "select.h"

#include "image.h"
#include "state.h"

struct ota_choice ota_select(void)
{
	struct ota_state state;
	ota_state_load(&state);

	const unsigned int other = state.slot ^ 1;
	const bool valid = ota_image_valid(state.slot);

	if (state.confirmed) {
		// The other one is a last resort, should the flash have been damaged
		return (struct ota_choice){
			.slot = valid ? (int)state.slot : ota_image_valid(other) ? (int)other : -1,
		};
	}

	if (valid && state.starts > 0) {
		state.starts--;
		if (ota_state_store(&state)) {
			return (struct ota_choice){ .slot = state.slot, .trial = true };
		}
		// Not counted, so it could go on forever
	}

	if (ota_image_valid(other)) {
		// If this is not written, the next start gets here again
		ota_state_store(&(struct ota_state){ .slot = other, .confirmed = true });
		return (struct ota_choice){ .slot = other };
	}
	return (struct ota_choice){ .slot = valid ? (int)state.slot : -1, .trial = valid };
}
