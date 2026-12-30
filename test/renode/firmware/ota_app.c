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

static void core1_main(void)
{
	flash_safe_execute_core_init();
	multicore_fifo_push_blocking(1);
	for ( ;; ) {
		tight_loop_contents();
	}
}

int main(void)
{
	stdio_init_all();

	bool update_mode = ota_app_take_update_request();
	printf("app: slot %c%s%s\n", 'A' + ota_app_slot(),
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
		case 'u':
			ota_app_request_update_mode();
			break;
		case 'r':
			watchdog_reboot(0, 0, 1);
			break;
		}
	}
}
