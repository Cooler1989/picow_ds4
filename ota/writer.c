// SPDX-License-Identifier: BSD-3-Clause

#include "writer.h"

#include <stddef.h>
#include <string.h>

#include "crc32.h"
#include "flash.h"
#include "image.h"
#include "state.h"

static bool fail(struct ota_writer *writer, const char *error)
{
	if (writer->error == NULL) {
		writer->error = error;
	}
	return false;
}

bool ota_writer_begin(struct ota_writer *writer, unsigned int running_slot, uint32_t file_size)
{
	struct ota_state state;

	memset(writer, 0, sizeof(*writer));
	writer->slot = running_slot ^ 1;
	writer->file_size = file_size;

	ota_state_load(&state);
	if (!state.confirmed && state.slot == running_slot) {
		// The other slot has the only firmware that is known to work
		return fail(writer, "The running firmware is not confirmed yet");
	}
	if (file_size < OTA_PAGE_SIZE) {
		return fail(writer, "This is not an update file");
	}
	return true;
}

static bool check_file_header(struct ota_writer *writer)
{
	struct ota_file_header header;

	memcpy(&header, writer->page, sizeof(header));
	if (memcmp(header.magic, OTA_FILE_MAGIC, sizeof(header.magic)) != 0) {
		return fail(writer, "This is not an update file");
	}
	if (header.crc != ota_crc32(0, &header, offsetof(struct ota_file_header, crc))) {
		return fail(writer, "The file is damaged");
	}
	if (strncmp(header.board, OTA_BOARD, sizeof(header.board)) != 0) {
		return fail(writer, "The file is for another board");
	}
	if (header.size != writer->file_size) {
		return fail(writer, "The file is incomplete");
	}

	const uint32_t start = header.image[writer->slot].start;
	const uint32_t size = header.image[writer->slot].size;
	if (start < OTA_PAGE_SIZE || start % OTA_PAGE_SIZE != 0 || start > header.size ||
	    size < 2 * OTA_PAGE_SIZE || size > OTA_SLOT_SIZE || size > header.size - start) {
		return fail(writer, "The file is damaged");
	}
	writer->start = start;
	writer->size = size;
	return true;
}

// offset: in the image. The page is padded with 0xff at the end of the image.
static bool write_page(struct ota_writer *writer, uint32_t offset)
{
	const uint32_t slot = ota_slot_offset(writer->slot);

	if (offset == 0) {
		struct ota_image_header header;
		memcpy(&header, writer->page, sizeof(header));
		if (!ota_image_header_valid(&header, writer->slot) ||
		    header.size != writer->size - OTA_PAGE_SIZE) {
			return fail(writer, "The file is damaged");
		}
		// Without it the slot is not valid, until everything is there
		memcpy(writer->header, writer->page, sizeof(writer->header));
		return ota_flash_erase(slot, OTA_SECTOR_SIZE) || fail(writer, "Erasing the flash failed");
	}
	if (offset % OTA_SECTOR_SIZE == 0 && !ota_flash_erase(slot + offset, OTA_SECTOR_SIZE)) {
		return fail(writer, "Erasing the flash failed");
	}
	return ota_flash_program(slot + offset, writer->page, OTA_PAGE_SIZE) ||
		fail(writer, "Writing the flash failed");
}

bool ota_writer_data(struct ota_writer *writer, const uint8_t *data, uint32_t size)
{
	if (writer->error != NULL) {
		return false;
	}
	if (size > writer->file_size - writer->received) {
		return fail(writer, "More data than announced");
	}

	while (size > 0) {
		const uint32_t in_page = writer->received % OTA_PAGE_SIZE;
		const uint32_t page_start = writer->received - in_page;
		uint32_t part = OTA_PAGE_SIZE - in_page;
		if (part > size) {
			part = size;
		}
		memcpy(writer->page + in_page, data, part);
		writer->received += part;
		data += part;
		size -= part;

		if (page_start == 0) {
			if (in_page + part == OTA_PAGE_SIZE && !check_file_header(writer)) {
				return false;
			}
			continue;
		}
		// The page after the image's end belongs to the other image, or is padding
		if (page_start < writer->start || page_start - writer->start >= writer->size) {
			continue;
		}
		const uint32_t offset = page_start - writer->start;
		const uint32_t left = writer->size - offset;
		const uint32_t used = left < OTA_PAGE_SIZE ? left : OTA_PAGE_SIZE;
		if (in_page < used && in_page + part >= used) {
			memset(writer->page + used, 0xff, OTA_PAGE_SIZE - used);
			if (!write_page(writer, offset)) {
				return false;
			}
		}
	}
	return true;
}

bool ota_writer_finish(struct ota_writer *writer)
{
	if (writer->error != NULL) {
		return false;
	}
	if (writer->received != writer->file_size || writer->size == 0) {
		return fail(writer, "The file is incomplete");
	}

	if (!ota_flash_program(ota_slot_offset(writer->slot), writer->header, OTA_PAGE_SIZE)) {
		return fail(writer, "Writing the flash failed");
	}
	if (!ota_image_valid(writer->slot)) {
		return fail(writer, "The file is damaged");
	}
	return ota_state_store(&(struct ota_state){
			.slot = writer->slot,
			.starts = OTA_TRIAL_STARTS,
		}) || fail(writer, "Writing the flash failed");
}
