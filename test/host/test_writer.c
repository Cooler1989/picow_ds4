// SPDX-License-Identifier: BSD-3-Clause
// Writing an update file: good, damaged and cut ones, and losing power

#include <stddef.h>

#include "../../ota/crc32.h"
#include "../../ota/image.h"
#include "../../ota/select.h"
#include "../../ota/state.h"
#include "../../ota/writer.h"
#include "sim_flash.h"

#define SIZE_A 5000u // not whole pages
#define SIZE_B 4864u // whole pages
#define START_A 256u
#define START_B (START_A + 5376u)
#define FILE_SIZE (START_B + 256u + SIZE_B)

static uint8_t file[FILE_SIZE], expected[2][OTA_PAGE_SIZE + SIZE_A];
static const uint32_t image_size[2] = { SIZE_A, SIZE_B };
static struct ota_writer writer;

static void fix_file_crc(uint8_t *data)
{
	uint32_t crc = ota_crc32(0, data, offsetof(struct ota_file_header, crc));
	memcpy(data + offsetof(struct ota_file_header, crc), &crc, sizeof(crc));
}

static void make_file(void)
{
	struct ota_file_header header = {
		.magic = OTA_FILE_MAGIC,
		.board = OTA_BOARD,
		.size = FILE_SIZE,
		.image = { { START_A, OTA_PAGE_SIZE + SIZE_A }, { START_B, OTA_PAGE_SIZE + SIZE_B } },
	};
	memset(file, 0xff, sizeof(file));
	memcpy(file, &header, sizeof(header));
	fix_file_crc(file);
	sim_make_image(expected[0], 0, SIZE_A, 100);
	sim_make_image(expected[1], 1, SIZE_B, 100);
	memcpy(file + START_A, expected[0], OTA_PAGE_SIZE + SIZE_A);
	memcpy(file + START_B, expected[1], OTA_PAGE_SIZE + SIZE_B);
}

// The old firmware runs from this slot, the other one has an even older one
static void prepare(unsigned int running)
{
	const uint32_t target = ota_slot_offset(running ^ 1);

	sim_steps_left = -1;
	memset(sim_flash + OTA_STATE_OFFSET, 0xff, 2 * OTA_SECTOR_SIZE);
	memset(sim_flash + target, 0xff, 4 * OTA_SECTOR_SIZE);
	sim_put_image(0, 6000, 1);
	sim_put_image(1, 6000, 2);
	sim_allow_writes(OTA_STATE_OFFSET, SIM_PAIRING);
	CHECK(ota_state_store(&(struct ota_state){ .slot = running, .confirmed = true }));
	// The running one must not be touched
	sim_allow_writes(running == 0 ? OTA_SLOT_B_OFFSET : OTA_STATE_OFFSET,
			running == 0 ? SIM_PAIRING : OTA_SLOT_B_OFFSET);
}

static bool send(const uint8_t *data, uint32_t size, uint32_t announced,
		unsigned int running, uint32_t chunk)
{
	if (!ota_writer_begin(&writer, running, announced)) {
		return false;
	}
	for (uint32_t done = 0; done < size; ) {
		uint32_t part = chunk != 0 ? chunk : 1 + (uint32_t)rand() % 1460;
		if (part > size - done) {
			part = size - done;
		}
		if (!ota_writer_data(&writer, data + done, part)) {
			return false;
		}
		done += part;
	}
	// The state is outside of the range allowed for slot A running
	sim_allow_writes(OTA_STATE_OFFSET, SIM_PAIRING);
	return ota_writer_finish(&writer);
}

static bool is_expected(unsigned int slot)
{
	return memcmp(sim_flash + ota_slot_offset(slot), expected[slot],
			OTA_PAGE_SIZE + image_size[slot]) == 0;
}

static void expect_old(unsigned int running)
{
	CHECK(writer.error != NULL);
	struct ota_choice choice = ota_select();
	CHECK(choice.slot == (int)running && !choice.trial);
}

static void test_good(void)
{
	static const uint32_t chunks[] = { 1, 7, 255, 256, 257, 1460, FILE_SIZE, 0, 0, 0 };

	for (unsigned int running = 0; running < 2; running++) {
		for (unsigned int i = 0; i < sizeof(chunks) / sizeof(chunks[0]); i++) {
			prepare(running);
			CHECK(send(file, FILE_SIZE, FILE_SIZE, running, chunks[i]));
			CHECK(writer.error == NULL && is_expected(running ^ 1));
			struct ota_choice choice = ota_select();
			CHECK(choice.slot == (int)(running ^ 1) && choice.trial);
		}
	}
}

static void test_damaged(void)
{
	unsigned int accepted = 0;

	for (unsigned int running = 0; running < 2; running++) {
		for (uint32_t i = 0; i < FILE_SIZE; i++) {
			prepare(running);
			file[i] ^= 1 << i % 8;
			bool ok = send(file, FILE_SIZE, FILE_SIZE, running, 1460);
			// Everything that matters to us is covered by a checksum:
			// not the padding, and not the image for the other slot
			const uint32_t start = running == 0 ? START_B : START_A;
			const uint32_t size = OTA_PAGE_SIZE + image_size[running ^ 1];
			const bool matters = i < sizeof(struct ota_file_header) ||
				(i >= start && i < start + sizeof(struct ota_image_header)) ||
				(i >= start + OTA_PAGE_SIZE && i < start + size);
			CHECK(ok == !matters);
			if (ok) {
				CHECK(ota_image_valid(running ^ 1));
				accepted++;
			} else {
				expect_old(running);
			}
			file[i] ^= 1 << i % 8;
		}
	}
	CHECK(accepted > 0);
}

static void test_cut(void)
{
	for (uint32_t size = 0; size < FILE_SIZE; size++) {
		// The connection ends, or the file on disk was already cut
		unsigned int running = size & 1;
		prepare(running);
		CHECK(!send(file, size, FILE_SIZE, running, 1460));
		expect_old(running);
		prepare(running);
		CHECK(!send(file, size, size, running, 1460));
		expect_old(running);
	}
	prepare(0);
	CHECK(ota_writer_begin(&writer, 0, FILE_SIZE));
	CHECK(ota_writer_data(&writer, file, FILE_SIZE));
	CHECK(!ota_writer_data(&writer, file, 1));
	CHECK(!ota_writer_finish(&writer));
	expect_old(0);
}

static void expect_refused(const uint8_t *data)
{
	for (unsigned int running = 0; running < 2; running++) {
		prepare(running);
		CHECK(!send(data, FILE_SIZE, FILE_SIZE, running, 1460));
		expect_old(running);
		// Refused before anything was erased: the older firmware is still there
		CHECK(ota_image_valid(running ^ 1));
	}
}

// Headers with a correct checksum, but nonsense in them
static void test_nonsense(void)
{
	static uint8_t bad[FILE_SIZE];
	static const uint32_t values[] = {
		0, 1, 255, 256, 257, 511, OTA_SLOT_SIZE, OTA_SLOT_SIZE + 1, FILE_SIZE,
		FILE_SIZE + 256, 0x7fffff00, 0x80000000, 0xffffff00, 0xffffffff,
	};
	const size_t first = offsetof(struct ota_file_header, size);

	for (size_t field = first; field < offsetof(struct ota_file_header, crc); field += 4) {
		for (unsigned int i = 0; i < sizeof(values) / sizeof(values[0]); i++) {
			memcpy(bad, file, sizeof(bad));
			if (memcmp(bad + field, &values[i], 4) == 0) {
				continue;
			}
			memcpy(bad + field, &values[i], 4);
			fix_file_crc(bad);
			for (unsigned int running = 0; running < 2; running++) {
				prepare(running);
				if (send(bad, FILE_SIZE, FILE_SIZE, running, 1460)) {
					CHECK(is_expected(running ^ 1)); // the other image's place
				} else {
					expect_old(running);
				}
			}
		}
	}

	memcpy(bad, file, sizeof(bad));
	memcpy(bad + offsetof(struct ota_file_header, board), "pico2_w\0\0", 9);
	fix_file_crc(bad);
	expect_refused(bad);
	CHECK(strstr(writer.error, "another board") != NULL);

	// Both images swapped
	memcpy(bad, file, sizeof(bad));
	struct ota_file_header header;
	memcpy(&header, bad, sizeof(header));
	header.image[0].start = START_B;
	header.image[0].size = OTA_PAGE_SIZE + SIZE_B;
	header.image[1].start = START_A;
	header.image[1].size = OTA_PAGE_SIZE + SIZE_A;
	memcpy(bad, &header, sizeof(header));
	fix_file_crc(bad);
	expect_refused(bad);

	memset(bad, 0, sizeof(bad));
	expect_refused(bad);
}

static void test_on_trial(void)
{
	prepare(0);
	sim_allow_writes(OTA_STATE_OFFSET, SIM_PAIRING);
	CHECK(ota_state_store(&(struct ota_state){ .slot = 0, .starts = 2 }));
	CHECK(!send(file, FILE_SIZE, FILE_SIZE, 0, 1460));
	CHECK(ota_image_valid(1));
}

static void test_power_loss(void)
{
	for (volatile unsigned int running = 0; running < 2; running++) {
		volatile bool finished = false;
		for (volatile long cut = 0; !finished; cut++) {
			prepare(running);
			if (setjmp(sim_power_lost) == 0) {
				sim_steps_left = cut;
				CHECK(send(file, FILE_SIZE, FILE_SIZE, running, 1460));
				finished = true;
			}
			sim_steps_left = -1;
			sim_allow_writes(OTA_STATE_OFFSET, SIM_PAIRING);

			struct ota_choice choice = ota_select();
			if (choice.trial) {
				CHECK(choice.slot == (int)(running ^ 1) && is_expected(running ^ 1));
			} else {
				CHECK(!finished && choice.slot == (int)running);
			}
			// The next attempt works
			if (!choice.trial && cut % 16 == 0) {
				CHECK(send(file, FILE_SIZE, FILE_SIZE, running, 1460));
				CHECK(is_expected(running ^ 1));
			}
		}
	}
}

static void write_file(const char *directory, const char *name, const void *data, size_t size)
{
	char path[500];
	snprintf(path, sizeof(path), "%s/%s", directory, name);
	FILE *out = fopen(path, "wb");
	CHECK(out != NULL && fwrite(data, 1, size, out) == size && fclose(out) == 0);
}

int main(int argc, char **argv)
{
	sim_reset();
	make_file();

	// scripts/test-host.sh compares with what tools/ota_image.py makes
	if (argc == 2) {
		write_file(argv[1], "a.slot.bin", expected[0], OTA_PAGE_SIZE + SIZE_A);
		write_file(argv[1], "b.slot.bin", expected[1], OTA_PAGE_SIZE + SIZE_B);
		write_file(argv[1], "expected.ota", file, FILE_SIZE);
		return 0;
	}

	test_good();
	test_damaged();
	test_cut();
	test_nonsense();
	test_on_trial();
	test_power_loss();
	printf("writer: ok\n");
	return 0;
}
