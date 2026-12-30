// SPDX-License-Identifier: BSD-3-Clause
// Checks that the emulator models what the OTA update depends on: writing the
// flash while the other core runs from it, watchdog reboots, and scratch
// registers that survive them.

#include <stdio.h>
#include <string.h>

#include "hardware/flash.h"
#include "hardware/watchdog.h"
#include "pico/flash.h"
#include "pico/multicore.h"
#include "pico/stdlib.h"

#define TEST_OFFSET (1024 * 1024)
#define FLAG 0x4f544131u

static volatile uint32_t core1_count;
static uint8_t page[FLASH_PAGE_SIZE];

static void core1_main(void)
{
	flash_safe_execute_core_init();
	multicore_fifo_push_blocking(FLAG);
	for ( ;; ) {
		core1_count++;
	}
}

static void erase(void *param)
{
	flash_range_erase((uintptr_t)param, FLASH_SECTOR_SIZE);
}

static void program(void *param)
{
	flash_range_program((uintptr_t)param, page, sizeof(page));
}

static const uint8_t *flash(uint32_t offset)
{
	return (const uint8_t *)(XIP_NOCACHE_NOALLOC_BASE + offset);
}

static void check(const char *what, bool ok)
{
	printf("%s: %s\n", what, ok ? "ok" : "FAILED");
}

int main(void)
{
	stdio_init_all();

	if (watchdog_hw->scratch[0] == FLAG) {
		// Second start, after watchdog_reboot(). Now let the watchdog bite.
		check("flag after reboot", watchdog_caused_reboot());
		check("flash after reboot", flash(TEST_OFFSET + 256)[3] == 3);
		watchdog_hw->scratch[0] = FLAG + 1;
		watchdog_enable(100, false);
		for ( ;; ) {
			tight_loop_contents();
		}
	}
	if (watchdog_hw->scratch[0] == FLAG + 1) {
		check("watchdog timeout", watchdog_caused_reboot());
		watchdog_hw->scratch[0] = 0;
		printf("emulator check done\n");
		for ( ;; ) {
			tight_loop_contents();
		}
	}
	printf("first start\n");

	multicore_launch_core1(core1_main);
	check("core 1 runs", multicore_fifo_pop_blocking() == FLAG);

	check("erase", flash_safe_execute(erase, (void *)TEST_OFFSET, 100) == PICO_OK &&
			flash(TEST_OFFSET)[0] == 0xff && flash(TEST_OFFSET)[4095] == 0xff);
	for (unsigned int i = 0; i < sizeof(page); i++) {
		page[i] = i;
	}
	check("program", flash_safe_execute(program, (void *)(TEST_OFFSET + 256), 100) == PICO_OK &&
			memcmp(flash(TEST_OFFSET + 256), page, sizeof(page)) == 0);
	check("other pages untouched", flash(TEST_OFFSET)[255] == 0xff &&
			flash(TEST_OFFSET + 512)[0] == 0xff);

	uint32_t before = core1_count;
	sleep_ms(1);
	check("core 1 still runs", core1_count != before);

	watchdog_hw->scratch[0] = FLAG;
	watchdog_reboot(0, 0, 10);
	for ( ;; ) {
		tight_loop_contents();
	}
}
