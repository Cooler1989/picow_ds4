// SPDX-License-Identifier: BSD-3-Clause
// A firmware image in a slot: one page of header, then the program, which
// starts with its vector table. tools/ota_image.py writes the header.

#ifndef OTA_IMAGE_H
#define OTA_IMAGE_H

#include <stdbool.h>
#include <stdint.h>

#include "layout.h"

#define OTA_IMAGE_MAGIC  0x49345344u // "DS4I"
#define OTA_IMAGE_FORMAT 1u
#define OTA_BOARD        "picow_ds4"

struct ota_image_header {
	uint32_t magic;
	uint32_t format;
	uint32_t offset;   // of the slot it was linked for
	uint32_t size;     // of the program, without this header
	uint32_t crc;      // of the program
	char board[16];    // OTA_BOARD
	char version[32];
	uint32_t header_crc; // of everything above
};

// Is there a complete, undamaged program in the slot, made for this place?
bool ota_image_valid(unsigned int slot);

// Only the header, before the program is there
bool ota_image_header_valid(const struct ota_image_header *header, unsigned int slot);

#endif // OTA_IMAGE_H
