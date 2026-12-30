// SPDX-License-Identifier: BSD-3-Clause
// Stands in for the car's firmware in the emulator. One key per action, on the
// UART.

#include <stdio.h>

#include "hardware/watchdog.h"
#include "pico/flash.h"
#include "pico/multicore.h"
#include "pico/stdlib.h"

#include "app.h"
#include "flash_cores.h"
#include "state.h"
#include "writer.h"

// The test puts an update file here
#define FILE_ADDRESS 0x20020000

static void core1_main(void)
{
	flash_safe_execute_core_init();
	multicore_fifo_push_blocking(1);
	for ( ;; ) {
		tight_loop_contents();
	}
}

static void write_update(void)
{
	static struct ota_writer writer;
	const struct ota_file_header *header = (const void *)FILE_ADDRESS;
	const uint32_t size = header->size;

	bool ok = ota_writer_begin(&writer, ota_app_slot(), size);
	for (uint32_t done = 0; ok && done < size; ) {
		// As from the network
		uint32_t part = size - done < 1460 ? size - done : 1460;
		ok = ota_writer_data(&writer, (const uint8_t *)FILE_ADDRESS + done, part);
		done += part;
		printf("received %lu\n", (unsigned long)done);
	}
	ok = ok && ota_writer_finish(&writer);
	printf("update: %s\n", ok ? "ok" : writer.error);
}

int main(void)
{
	stdio_init_all();

	bool update_mode = ota_app_take_update_request();
	printf("app: %s, slot %c%s%s\n", ota_app_version(), 'A' + ota_app_slot(),
			ota_app_on_trial() ? ", on trial" : "",
			update_mode ? ", UPDATE MODE" : "");
	if (!update_mode) {
		// As the car's firmware: core 1 runs, and must be paused for the flash
		multicore_launch_core1(core1_main);
		multicore_fifo_pop_blocking();
		ota_flash_other_core_runs();
	}
	printf("ready\n");

	for ( ;; ) {
		switch (getchar()) {
		case 'c':
			ota_app_confirm();
			printf("confirmed: %s\n", ota_app_on_trial() ? "no" : "yes");
			break;
		case 't': // what a finished update does
			printf("trial: %s\n", ota_state_store(&(struct ota_state){
				.slot = ota_app_slot() ^ 1,
				.starts = OTA_TRIAL_STARTS,
			}) ? "ok" : "failed");
			break;
		case 'w':
			write_update();
			break;
		case 'u':
			ota_app_request_update_mode();
			break;
		case 'r':
			watchdog_reboot(0, 0, 1);
			break;
		}
	}
}
