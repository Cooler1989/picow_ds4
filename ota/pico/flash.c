// SPDX-License-Identifier: BSD-3-Clause

#include "../flash.h"

#include "hardware/flash.h"
#include "hardware/sync.h"

#include "flash_cores.h"
#ifndef OTA_BOOTLOADER
#include "pico/flash.h"
#endif

struct operation {
	uint32_t offset;
	const uint8_t *data; // NULL: erase
	uint32_t size;
};

static bool other_core_runs;

void ota_flash_other_core_runs(void)
{
	other_core_runs = true;
}

const uint8_t *ota_flash_at(uint32_t offset)
{
	return (const uint8_t *)(XIP_BASE + offset);
}

static void run(void *param)
{
	const struct operation *op = param;

	if (op->data == NULL) {
		flash_range_erase(op->offset, op->size);
	} else {
		flash_range_program(op->offset, op->data, op->size);
	}
}

static bool run_safely(struct operation op)
{
#ifndef OTA_BOOTLOADER
	if (other_core_runs) {
		return flash_safe_execute(run, &op, 100) == PICO_OK;
	}
#endif
	uint32_t irq = save_and_disable_interrupts();
	run(&op);
	restore_interrupts(irq);
	return true;
}

bool ota_flash_erase(uint32_t offset, uint32_t size)
{
	return run_safely((struct operation){ .offset = offset, .size = size });
}

bool ota_flash_program(uint32_t offset, const uint8_t *data, uint32_t size)
{
	return run_safely((struct operation){ .offset = offset, .data = data, .size = size });
}
