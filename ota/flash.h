// SPDX-License-Identifier: BSD-3-Clause
// Flash access for the OTA code. Implemented by pico/flash.c on the board and
// by a simulated flash in test/host.

#ifndef OTA_FLASH_H
#define OTA_FLASH_H

#include <stdbool.h>
#include <stdint.h>

// The flash as memory. offset counts from the start of the flash.
const uint8_t *ota_flash_at(uint32_t offset);

// offset and size in whole sectors
bool ota_flash_erase(uint32_t offset, uint32_t size);

// offset and size in whole pages, which must have been erased
bool ota_flash_program(uint32_t offset, const uint8_t *data, uint32_t size);

#endif // OTA_FLASH_H
