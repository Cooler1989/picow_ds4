// SPDX-License-Identifier: BSD-3-Clause
// Writes an update file (made by tools/ota_image.py) into the slot that is not
// running, as the file arrives. The file has one image for each slot.

#ifndef OTA_WRITER_H
#define OTA_WRITER_H

#include <stdbool.h>
#include <stdint.h>

#include "layout.h"

#define OTA_FILE_MAGIC "DS4OTA1"

// The first page of an update file, the rest of it is 0xff
struct ota_file_header {
	char magic[8];
	char board[16];
	uint32_t size; // of the whole file
	struct {
		uint32_t start; // in the file, whole pages
		uint32_t size;  // image header and program
	} image[OTA_SLOT_COUNT];
	uint32_t crc; // of everything above
};

struct ota_writer {
	const char *error; // what went wrong, for people; NULL if nothing
	unsigned int slot;
	uint32_t file_size;
	uint32_t received;
	uint32_t start, size; // of our image in the file, 0 before it is known
	uint8_t page[OTA_PAGE_SIZE];   // being filled
	uint8_t header[OTA_PAGE_SIZE]; // of the image: written last
};

// All of these return false on an error. It is then final.
bool ota_writer_begin(struct ota_writer *writer, unsigned int running_slot, uint32_t file_size);
bool ota_writer_data(struct ota_writer *writer, const uint8_t *data, uint32_t size);
// After all data. Checks what is in the flash, and makes it start next.
bool ota_writer_finish(struct ota_writer *writer);

#endif // OTA_WRITER_H
