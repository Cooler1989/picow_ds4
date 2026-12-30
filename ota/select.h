// SPDX-License-Identifier: BSD-3-Clause
// The bootloader's decision

#ifndef OTA_SELECT_H
#define OTA_SELECT_H

#include <stdbool.h>

struct ota_choice {
	int slot;   // -1: nothing to start
	bool trial; // not confirmed yet, start it under supervision
};

// Call once per start: it counts the trials
struct ota_choice ota_select(void);

#endif // OTA_SELECT_H
