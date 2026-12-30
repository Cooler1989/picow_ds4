// SPDX-License-Identifier: BSD-3-Clause
// A simulated flash that can lose power in the middle of any operation

#ifndef SIM_FLASH_H
#define SIM_FLASH_H

#include <setjmp.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../../ota/flash.h"
#include "../../ota/layout.h"

#define SIM_FLASH_SIZE (2u * 1024 * 1024)
#define SIM_PAIRING    0x1FE000u

extern uint8_t sim_flash[SIM_FLASH_SIZE];
extern unsigned int sim_erased_sectors;

// Lose power after this many steps, a step being one byte programmed or a part
// of a sector erased. Negative: never.
extern long sim_steps_left;
extern jmp_buf sim_power_lost;

// From here on, touching anything outside of this range fails the test
void sim_allow_writes(uint32_t start, uint32_t end);

void sim_reset(void);

// Put a valid image into a slot. seed changes the contents.
void sim_put_image(unsigned int slot, uint32_t size, unsigned int seed);
void sim_make_image(uint8_t *out, unsigned int slot, uint32_t size, unsigned int seed);

#define CHECK(condition) do { \
	if (!(condition)) { \
		fprintf(stderr, "%s:%d: FAILED: %s\n", __FILE__, __LINE__, #condition); \
		exit(1); \
	} \
} while (0)

#endif // SIM_FLASH_H
