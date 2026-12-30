// SPDX-License-Identifier: BSD-3-Clause
// The running firmware's side of the OTA update. Core 0 only.

#ifndef OTA_APP_H
#define OTA_APP_H

#include <stdbool.h>

unsigned int ota_app_slot(void);
const char *ota_app_version(void);

// True while this firmware is new and has not been confirmed. The watchdog is
// then running with a timeout of OTA_TRIAL_WATCHDOG_MS.
bool ota_app_on_trial(void);

// This firmware works, keep it. Does nothing if it is not on trial. Returns
// false if that could not be written: it is then still on trial.
bool ota_app_confirm(void);

// Restart into the update mode. That mode lasts for one start: any reset
// after it is a normal start again.
void ota_app_request_update_mode(void) __attribute__((noreturn));

// Has the update mode been requested? Only true once.
bool ota_app_take_update_request(void);

#endif // OTA_APP_H
