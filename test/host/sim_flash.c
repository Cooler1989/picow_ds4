// SPDX-License-Identifier: BSD-3-Clause

#include "sim_flash.h"

#include <stddef.h>

#include "../../ota/crc32.h"
#include "../../ota/image.h"

uint8_t sim_flash[SIM_FLASH_SIZE];
unsigned int sim_erased_sectors;
long sim_steps_left = -1;
jmp_buf sim_power_lost;
static uint32_t allowed_start, allowed_end = SIM_PAIRING;

static void step(void)
{
	if (sim_steps_left == 0) {
		sim_steps_left = -1;
		longjmp(sim_power_lost, 1);
	}
	if (sim_steps_left > 0) {
		sim_steps_left--;
	}
}

void sim_allow_writes(uint32_t start, uint32_t end)
{
	allowed_start = start;
	allowed_end = end;
}

void sim_reset(void)
{
	memset(sim_flash, 0xff, sizeof(sim_flash));
	sim_steps_left = -1;
	sim_erased_sectors = 0;
	sim_allow_writes(OTA_STATE_OFFSET, SIM_PAIRING);
}

const uint8_t *ota_flash_at(uint32_t offset)
{
	return sim_flash + offset;
}

bool ota_flash_erase(uint32_t offset, uint32_t size)
{
	CHECK(size > 0 && offset % OTA_SECTOR_SIZE == 0 && size % OTA_SECTOR_SIZE == 0);
	CHECK(offset >= allowed_start && offset + size <= allowed_end);

	for (; size > 0; size -= OTA_SECTOR_SIZE, offset += OTA_SECTOR_SIZE) {
		uint8_t *sector = sim_flash + offset;
		// A real one ends up anywhere in between: half done, or noise
		step();
		memset(sector, 0xff, OTA_SECTOR_SIZE / 2);
		step();
		for (unsigned int i = 0; i < OTA_SECTOR_SIZE; i++) {
			sector[i] |= i * 37;
		}
		step();
		memset(sector, 0xff, OTA_SECTOR_SIZE);
		sim_erased_sectors++;
	}
	return true;
}

bool ota_flash_program(uint32_t offset, const uint8_t *data, uint32_t size)
{
	CHECK(size > 0 && offset % OTA_PAGE_SIZE == 0 && size % OTA_PAGE_SIZE == 0);
	CHECK(offset >= allowed_start && offset + size <= allowed_end);

	for (uint32_t i = 0; i < size; i++) {
		if (data[i] != 0xff) {
			step();
		}
		// Programming only clears bits
		CHECK(sim_flash[offset + i] == 0xff);
		sim_flash[offset + i] &= data[i];
	}
	return true;
}

void sim_make_image(uint8_t *out, unsigned int slot, uint32_t size, unsigned int seed)
{
	struct ota_image_header header = {
		.magic = OTA_IMAGE_MAGIC,
		.format = OTA_IMAGE_FORMAT,
		.offset = ota_slot_offset(slot),
		.size = size,
		.board = OTA_BOARD,
	};
	uint8_t *program = out + OTA_PAGE_SIZE;
	uint32_t vectors[2] = { 0x20042000, 0x10000000 + header.offset + OTA_PAGE_SIZE + 0x81 };

	snprintf(header.version, sizeof(header.version), "test %u", seed);
	for (uint32_t i = 0; i < size; i++) {
		program[i] = (i * 31 + (i >> 8) * 7 + seed) & 0xff;
	}
	memcpy(program, vectors, sizeof(vectors));
	header.crc = ota_crc32(0, program, size);
	header.header_crc = ota_crc32(0, &header, offsetof(struct ota_image_header, header_crc));
	memset(out, 0xff, OTA_PAGE_SIZE);
	memcpy(out, &header, sizeof(header));
}

void sim_put_image(unsigned int slot, uint32_t size, unsigned int seed)
{
	sim_make_image(sim_flash + ota_slot_offset(slot), slot, size, seed);
}
