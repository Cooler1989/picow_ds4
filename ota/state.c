// SPDX-License-Identifier: BSD-3-Clause

#include "state.h"

#include <stddef.h>
#include <string.h>

#include "crc32.h"
#include "flash.h"
#include "layout.h"

#define SECTORS 2u
#define PAGES_PER_SECTOR (OTA_SECTOR_SIZE / OTA_PAGE_SIZE)
#define PAGES (SECTORS * PAGES_PER_SECTOR)
#define NO_PAGE PAGES

#define RECORD_MAGIC 0x53345344u // "DS4S"

// One per page
struct record {
	uint32_t magic;
	uint32_t sequence; // the highest one counts
	uint8_t slot;
	uint8_t confirmed;
	uint8_t starts;
	uint8_t reserved;
	uint32_t crc; // of everything above
};

static uint32_t page_offset(unsigned int page)
{
	return OTA_STATE_OFFSET + page * OTA_PAGE_SIZE;
}

static bool page_blank(unsigned int page)
{
	const uint8_t *data = ota_flash_at(page_offset(page));

	for (unsigned int i = 0; i < OTA_PAGE_SIZE; i++) {
		if (data[i] != 0xff) {
			return false;
		}
	}
	return true;
}

static unsigned int find_latest(struct record *latest)
{
	unsigned int found = NO_PAGE;

	for (unsigned int page = 0; page < PAGES; page++) {
		struct record record;
		memcpy(&record, ota_flash_at(page_offset(page)), sizeof(record));
		if (record.magic == RECORD_MAGIC && record.slot < OTA_SLOT_COUNT &&
		    record.crc == ota_crc32(0, &record, offsetof(struct record, crc)) &&
		    (found == NO_PAGE || record.sequence > latest->sequence)) {
			*latest = record;
			found = page;
		}
	}
	return found;
}

static bool write_record(unsigned int page, const struct record *record)
{
	uint8_t data[OTA_PAGE_SIZE];

	memset(data, 0xff, sizeof(data));
	memcpy(data, record, sizeof(*record));
	return ota_flash_program(page_offset(page), data, sizeof(data)) &&
		memcmp(ota_flash_at(page_offset(page)), data, sizeof(data)) == 0;
}

static bool write_to_new_sector(unsigned int latest_page, const struct record *record)
{
	// Never the sector with the latest record
	unsigned int sector = latest_page < PAGES_PER_SECTOR ? 1 : 0;

	return ota_flash_erase(OTA_STATE_OFFSET + sector * OTA_SECTOR_SIZE, OTA_SECTOR_SIZE) &&
		write_record(sector * PAGES_PER_SECTOR, record);
}

void ota_state_load(struct ota_state *state)
{
	struct record record;

	if (find_latest(&record) == NO_PAGE) {
		*state = (struct ota_state){ .slot = 0, .confirmed = true };
		return;
	}
	*state = (struct ota_state){
		.slot = record.slot,
		.confirmed = record.confirmed != 0,
		.starts = record.starts,
	};
}

bool ota_state_store(const struct ota_state *state)
{
	struct record latest = { 0 };
	unsigned int page = find_latest(&latest);
	struct record record = {
		.magic = RECORD_MAGIC,
		.sequence = latest.sequence + 1,
		.slot = state->slot,
		.confirmed = state->confirmed,
		.starts = state->starts,
	};
	record.crc = ota_crc32(0, &record, offsetof(struct record, crc));

	if (page != NO_PAGE) {
		// The next page is not blank if the power was lost while writing it
		for (unsigned int next = page + 1; next % PAGES_PER_SECTOR != 0; next++) {
			if (page_blank(next) && write_record(next, &record)) {
				return true;
			}
		}
	}
	return write_to_new_sector(page, &record);
}

void ota_state_make_room(void)
{
	struct record latest;
	unsigned int page = find_latest(&latest);
	unsigned int blank = 0;

	if (page == NO_PAGE) {
		return;
	}
	for (unsigned int next = page + 1; next % PAGES_PER_SECTOR != 0; next++) {
		blank += page_blank(next);
	}
	if (blank < 3) {
		latest.sequence++;
		latest.crc = ota_crc32(0, &latest, offsetof(struct record, crc));
		write_to_new_sector(page, &latest);
	}
}
