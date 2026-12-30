// SPDX-License-Identifier: BSD-3-Clause

#ifndef OTA_MODE_H
#define OTA_MODE_H

// Open a Wi-Fi access point with the update page. Ends with a restart: after an
// update, when asked to, or when nobody used it for a while. Call this instead
// of starting Bluetooth and the PWM outputs, with core 1 not started.
void ota_mode_run(void) __attribute__((noreturn));

#endif // OTA_MODE_H
