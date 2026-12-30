// SPDX-License-Identifier: BSD-3-Clause
// Bootloader: starts the firmware in slot A or B, see select.c

#include <stdio.h>

#include "hardware/structs/scb.h"
#include "hardware/structs/systick.h"
#include "hardware/uart.h"
#include "hardware/watchdog.h"
#include "pico/bootrom.h"
#include "pico/stdlib.h"

#include "../image.h"
#include "../select.h"
#include "../state.h"
#include "../supervision.h"

// Interrupt controller of this core
#define NVIC_DISABLE (*(io_rw_32 *)(PPB_BASE + M0PLUS_NVIC_ICER_OFFSET))
#define NVIC_CLEAR   (*(io_rw_32 *)(PPB_BASE + M0PLUS_NVIC_ICPR_OFFSET))

static void __attribute__((noreturn)) start(unsigned int slot)
{
	const uint32_t vectors = XIP_BASE + ota_slot_offset(slot) + OTA_PAGE_SIZE;
	const uint32_t *vector = (const uint32_t *)vectors;

	// Leave everything as after a reset. The firmware's startup code resets
	// the peripherals and clocks itself.
	systick_hw->csr = 0;
	NVIC_DISABLE = ~0u;
	NVIC_CLEAR = ~0u;
	scb_hw->vtor = vectors;
	__asm volatile("msr msp, %0\n"
			"bx %1\n" : : "r" (vector[0]), "r" (vector[1]));
	__builtin_unreachable();
}

int main(void)
{
	stdio_init_all();

	struct ota_choice choice = ota_select();
	if (choice.slot < 0) {
		printf("\nboot: no firmware, waiting for one on USB\n");
		uart_default_tx_wait_blocking();
		reset_usb_boot(0, 0);
	}
	ota_state_make_room();

	const struct ota_image_header *header =
		(const void *)(XIP_BASE + ota_slot_offset(choice.slot));
	printf("\nboot: slot %c, %s%s\n", 'A' + choice.slot, header->version,
			choice.trial ? ", on trial" : "");
	uart_default_tx_wait_blocking();

	if (choice.trial) {
		// Until the firmware enables its own
		watchdog_enable(OTA_TRIAL_WATCHDOG_MS, true);
	}
	start(choice.slot);
}
