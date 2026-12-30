// SPDX-License-Identifier: BSD-3-Clause

#ifndef OTA_SUPERVISION_H
#define OTA_SUPERVISION_H

// A firmware on trial that takes longer than this to start is restarted. The
// longest the RP2040's watchdog can do is 8.3 s.
// (The emulator tests use a shorter time.)
#ifndef OTA_TRIAL_WATCHDOG_MS
#define OTA_TRIAL_WATCHDOG_MS 8000
#endif

#endif // OTA_SUPERVISION_H
