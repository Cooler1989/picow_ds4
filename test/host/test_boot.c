// SPDX-License-Identifier: BSD-3-Clause
// The bootloader's state and decision, with the power lost at every moment

#include "../../ota/crc32.h"
#include "../../ota/image.h"
#include "../../ota/select.h"
#include "../../ota/state.h"
#include "sim_flash.h"

#define IMAGE_SIZE 5000

static bool same(const struct ota_state *a, const struct ota_state *b)
{
	return a->slot == b->slot && a->confirmed == b->confirmed && a->starts == b->starts;
}

static struct ota_state load(void)
{
	struct ota_state state;
	ota_state_load(&state);
	return state;
}

static void store(unsigned int slot, bool confirmed, unsigned int starts)
{
	CHECK(ota_state_store(&(struct ota_state){ slot, confirmed, starts }));
}

static struct ota_state numbered(unsigned int i)
{
	return (struct ota_state){ .slot = i % 2, .confirmed = i % 3 == 0, .starts = i % 251 };
}

static void test_crc(void)
{
	CHECK(ota_crc32(0, "123456789", 9) == 0xCBF43926);
	CHECK(ota_crc32(ota_crc32(0, "1234", 4), "56789", 5) == 0xCBF43926);
}

static void test_state(void)
{
	sim_reset();
	struct ota_state state = load();
	CHECK(state.slot == 0 && state.confirmed);

	for (unsigned int i = 0; i < 200; i++) {
		struct ota_state next = numbered(i);
		CHECK(ota_state_store(&next));
		state = load();
		CHECK(same(&state, &next));
	}
	// 200 records, 16 fit in a sector
	CHECK(sim_erased_sectors >= 11 && sim_erased_sectors <= 14);
}

// Both sectors go through every fill level; each write is cut at each step
static void test_state_power_loss(void)
{
	static uint8_t before[OTA_SECTOR_SIZE * 2];
	uint8_t *area = sim_flash + OTA_STATE_OFFSET;
	volatile unsigned int cuts = 0;

	sim_reset();
	for (unsigned int i = 0; i < 80; i++) {
		struct ota_state old = load(), next = numbered(i);
		volatile bool finished = false;
		memcpy(before, area, sizeof(before));

		for (volatile long cut = 0; !finished; cut++) {
			memcpy(area, before, sizeof(before));
			if (setjmp(sim_power_lost) == 0) {
				sim_steps_left = cut;
				CHECK(ota_state_store(&next));
				finished = true;
			} else {
				cuts = cuts + 1;
			}
			sim_steps_left = -1;
			struct ota_state now = load();
			CHECK(same(&now, &next) || (!finished && same(&now, &old)));

			// It must still be possible to write, also several times
			struct ota_state after = numbered(i + 100);
			for (int n = 0; n < 3; n++) {
				CHECK(ota_state_store(&after));
				now = load();
				CHECK(same(&now, &after));
			}
		}
		memcpy(area, before, sizeof(before));
		CHECK(ota_state_store(&next));
	}
	CHECK(cuts > 1000);
}

static void test_make_room(void)
{
	sim_reset();
	for (unsigned int i = 0; i < 100; i++) {
		struct ota_state old = numbered(i), now;
		CHECK(ota_state_store(&old));
		ota_state_make_room();
		now = load();
		CHECK(same(&now, &old));

		unsigned int erased = sim_erased_sectors;
		uint8_t copy[OTA_SECTOR_SIZE * 2];
		memcpy(copy, sim_flash + OTA_STATE_OFFSET, sizeof(copy));
		store(0, false, 3);
		store(0, true, 0);
		CHECK(sim_erased_sectors == erased);
		memcpy(sim_flash + OTA_STATE_OFFSET, copy, sizeof(copy));
	}
}

static void expect(int slot, bool trial)
{
	struct ota_choice choice = ota_select();
	CHECK(choice.slot == slot);
	CHECK(choice.trial == trial);
}

static void test_image(void)
{
	sim_reset();
	CHECK(!ota_image_valid(0));
	sim_put_image(0, IMAGE_SIZE, 1);
	CHECK(ota_image_valid(0));

	// Any damaged byte that matters
	uint8_t *slot = sim_flash + OTA_SLOT_A_OFFSET;
	for (unsigned int i = 0; i < OTA_PAGE_SIZE + IMAGE_SIZE; i++) {
		if (i >= sizeof(struct ota_image_header) && i < OTA_PAGE_SIZE) {
			continue;
		}
		slot[i] ^= 0x10;
		CHECK(!ota_image_valid(0));
		slot[i] ^= 0x10;
	}
	CHECK(ota_image_valid(0));

	// The right image in the wrong slot
	memcpy(sim_flash + OTA_SLOT_B_OFFSET, slot, OTA_PAGE_SIZE + IMAGE_SIZE);
	CHECK(!ota_image_valid(1));

	// The largest that fits
	sim_put_image(1, OTA_SLOT_SIZE - OTA_PAGE_SIZE, 1);
	CHECK(ota_image_valid(1));
	CHECK(OTA_SLOT_B_OFFSET + OTA_SLOT_SIZE == SIM_PAIRING);
	CHECK(OTA_SLOT_A_OFFSET + OTA_SLOT_SIZE == OTA_SLOT_B_OFFSET);
}

static void test_select(void)
{
	sim_reset();
	expect(-1, false);

	// Flashed by cable
	sim_put_image(0, IMAGE_SIZE, 1);
	expect(0, false);

	// An update that is confirmed at the second start
	sim_put_image(1, IMAGE_SIZE, 2);
	store(1, false, OTA_TRIAL_STARTS);
	expect(1, true);
	expect(1, true);
	store(1, true, 0);
	for (int i = 0; i < 10; i++) {
		expect(1, false);
	}

	// The next one never works
	sim_put_image(0, IMAGE_SIZE, 3);
	store(0, false, OTA_TRIAL_STARTS);
	for (int i = 0; i < OTA_TRIAL_STARTS; i++) {
		expect(0, true);
	}
	for (int i = 0; i < 10; i++) {
		expect(1, false);
	}

	// Damaged after it was written
	store(0, false, OTA_TRIAL_STARTS);
	sim_flash[OTA_SLOT_A_OFFSET + 1000] ^= 1;
	expect(1, false);
	expect(1, false);

	// The confirmed one is damaged: rather the other than nothing
	sim_put_image(0, IMAGE_SIZE, 4);
	sim_flash[OTA_SLOT_B_OFFSET + 1000] ^= 1;
	expect(0, false);
	sim_flash[OTA_SLOT_A_OFFSET + 1000] ^= 1;
	expect(-1, false);

	// On trial, and nothing to go back to
	sim_put_image(1, IMAGE_SIZE, 5);
	store(1, false, OTA_TRIAL_STARTS);
	for (int i = 0; i < 10; i++) {
		expect(1, true);
	}
}

// Whatever happens while a new firmware is on trial: a valid one is started,
// and the old one comes back after a limited number of starts
static void test_select_power_loss(void)
{
	static uint8_t before[OTA_SECTOR_SIZE * 2];
	uint8_t *area = sim_flash + OTA_STATE_OFFSET;

	for (volatile unsigned int used = 0; used < 34; used++) {
		sim_reset();
		sim_put_image(0, IMAGE_SIZE, 1);
		sim_put_image(1, IMAGE_SIZE, 2);
		for (unsigned int i = 0; i < used; i++) {
			store(0, true, 0);
		}
		store(1, false, OTA_TRIAL_STARTS);
		memcpy(before, area, sizeof(before));

		for (volatile int start = 0; start <= OTA_TRIAL_STARTS; start++) {
			volatile bool finished = false;
			for (volatile long cut = 0; !finished; cut++) {
				memcpy(area, before, sizeof(before));
				for (int i = 0; i < start; i++) {
					expect(1, true);
				}
				if (setjmp(sim_power_lost) == 0) {
					sim_steps_left = cut;
					ota_select();
					ota_state_make_room();
					finished = true;
				}
				sim_steps_left = -1;

				int trials = 0;
				struct ota_choice choice;
				while ((choice = ota_select()).trial) {
					CHECK(choice.slot == 1);
					CHECK(++trials <= OTA_TRIAL_STARTS);
				}
				CHECK(choice.slot == 0);
				expect(0, false);
			}
		}
	}
}

int main(void)
{
	test_crc();
	test_image();
	test_state();
	test_state_power_loss();
	test_make_room();
	test_select();
	test_select_power_loss();
	printf("bootloader: ok\n");
	return 0;
}
