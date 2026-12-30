// SPDX-License-Identifier: BSD-3-Clause

#include "app.h"

#include "hardware/watchdog.h"
#include "pico/stdlib.h"

#include "../image.h"
#include "../state.h"

// Watchdog scratch registers survive a reboot by the watchdog, but not a power
// cycle or the reset pin. The SDK uses 4 to 7.
#define REQUEST_MAGIC 0x4f544121u
#define request watchdog_hw->scratch

// From the linker script (ota.cmake)
extern const struct ota_image_header __ota_header;

unsigned int ota_app_slot(void)
{
	return (uintptr_t)&__ota_header == XIP_BASE + OTA_SLOT_A_OFFSET ? 0 : 1;
}

const char *ota_app_version(void)
{
	return __ota_header.version;
}

bool ota_app_on_trial(void)
{
	struct ota_state state;

	ota_state_load(&state);
	return !state.confirmed && state.slot == ota_app_slot();
}

bool ota_app_confirm(void)
{
	return !ota_app_on_trial() ||
		ota_state_store(&(struct ota_state){ .slot = ota_app_slot(), .confirmed = true });
}

void ota_app_request_update_mode(void)
{
	request[0] = REQUEST_MAGIC;
	request[1] = ~REQUEST_MAGIC;
	// Long enough for what was just printed, 32 characters in the UART's buffer
	watchdog_reboot(0, 0, 10);
	for ( ;; ) {
		tight_loop_contents();
	}
}

bool ota_app_take_update_request(void)
{
	bool requested = request[0] == REQUEST_MAGIC && request[1] == ~REQUEST_MAGIC;

	request[0] = request[1] = 0;
	return requested;
}
