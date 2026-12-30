// SPDX-License-Identifier: BSD-3-Clause

#include "image.h"

#include <stddef.h>
#include <string.h>

#include "crc32.h"
#include "flash.h"

#define FLASH_BASE 0x10000000u
#define RAM_START  0x20000000u
#define RAM_END    0x20042000u

bool ota_image_header_valid(const struct ota_image_header *header, unsigned int slot)
{
	return header->magic == OTA_IMAGE_MAGIC &&
		header->header_crc == ota_crc32(0, header, offsetof(struct ota_image_header, header_crc)) &&
		header->format == OTA_IMAGE_FORMAT &&
		strncmp(header->board, OTA_BOARD, sizeof(header->board)) == 0 &&
		header->version[sizeof(header->version) - 1] == '\0' &&
		header->offset == ota_slot_offset(slot) &&
		header->size >= OTA_PAGE_SIZE &&
		header->size <= OTA_SLOT_SIZE - OTA_PAGE_SIZE;
}

bool ota_image_valid(unsigned int slot)
{
	const uint32_t offset = ota_slot_offset(slot);
	const uint8_t *program = ota_flash_at(offset + OTA_PAGE_SIZE);
	struct ota_image_header header;
	uint32_t stack, entry;

	memcpy(&header, ota_flash_at(offset), sizeof(header));
	if (!ota_image_header_valid(&header, slot) ||
	    ota_crc32(0, program, header.size) != header.crc) {
		return false;
	}

	const uint32_t start = FLASH_BASE + offset + OTA_PAGE_SIZE;
	memcpy(&stack, program, sizeof(stack));
	memcpy(&entry, program + 4, sizeof(entry));
	return stack > RAM_START && stack <= RAM_END &&
		(entry & 1) != 0 && entry > start && entry < start + header.size;
}
