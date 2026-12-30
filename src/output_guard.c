// SPDX-License-Identifier: BSD-3-Clause

#include "output_guard.h"

#include <stdio.h>

#include "hardware/dma.h"
#include "hardware/pwm.h"
#include "hardware/sync.h"
#include "pico/stdlib.h"

// Two sets of channels take turns: the new one is started before the old one is
// stopped, so that there is no moment without one
#define SETS 2

static struct {
	int channel;
	uint32_t values[OUTPUT_HOLD_PERIODS + 1]; // the last one is neutral
} sets[SETS][OUTPUT_COUNT];

static unsigned int slice[OUTPUT_COUNT];
static unsigned int active;

void output_guard_set(const uint32_t values[OUTPUT_COUNT])
{
	const unsigned int next = active ^ 1;

	for (unsigned int i = 0; i < OUTPUT_COUNT; i++) {
		for (unsigned int n = 0; n < OUTPUT_HOLD_PERIODS; n++) {
			sets[next][i].values[n] = values[i];
		}
	}
	__compiler_memory_barrier();
	__dmb();
	for (unsigned int i = 0; i < OUTPUT_COUNT; i++) {
		dma_channel_transfer_from_buffer_now(sets[next][i].channel,
				sets[next][i].values, OUTPUT_HOLD_PERIODS + 1);
	}
	for (unsigned int i = 0; i < OUTPUT_COUNT; i++) {
		dma_channel_abort(sets[active][i].channel);
		// The channel writes at the end of a PWM period, this is sooner
		pwm_hw->slice[slice[i]].cc = values[i];
	}
	active = next;
}

static bool at_neutral(uint32_t neutral)
{
	for (unsigned int i = 0; i < OUTPUT_COUNT; i++) {
		if (pwm_hw->slice[slice[i]].cc != neutral) {
			return false;
		}
	}
	return true;
}

// Do what a stopped processor does: set something and never renew it
static bool self_test(uint32_t neutral)
{
	// One tick (1.6 us) longer on both channels, the ESC and servo don't notice
	const uint32_t values[OUTPUT_COUNT] = { neutral + 0x00010001, neutral + 0x00010001 };

	// Once with each set
	for (unsigned int i = 0; i < SETS; i++) {
		output_guard_set(values);
		const uint32_t start = time_us_32();
		if (at_neutral(neutral)) {
			return false; // the value never got there
		}
		while (!at_neutral(neutral)) {
			if (time_us_32() - start > 100 * 1000) {
				return false;
			}
		}
		printf("Output guard: neutral after %lu ms\n",
				(unsigned long)(time_us_32() - start) / 1000);
	}
	return true;
}

bool output_guard_init(const unsigned int slices[OUTPUT_COUNT], uint32_t neutral)
{
	for (unsigned int i = 0; i < OUTPUT_COUNT; i++) {
		slice[i] = slices[i];
		for (unsigned int set = 0; set < SETS; set++) {
			int channel = dma_claim_unused_channel(false);
			if (channel < 0) {
				return false;
			}
			dma_channel_config config = dma_channel_get_default_config(channel);
			channel_config_set_transfer_data_size(&config, DMA_SIZE_32);
			channel_config_set_read_increment(&config, true);
			channel_config_set_write_increment(&config, false);
			// One value per PWM period
			channel_config_set_dreq(&config, pwm_get_dreq(slices[i]));
			// Before the Bluetooth chip's transfers
			channel_config_set_high_priority(&config, true);
			dma_channel_configure(channel, &config, &pwm_hw->slice[slices[i]].cc,
					NULL, 0, false);
			sets[set][i].channel = channel;
			sets[set][i].values[OUTPUT_HOLD_PERIODS] = neutral;
		}
	}
	return self_test(neutral);
}
