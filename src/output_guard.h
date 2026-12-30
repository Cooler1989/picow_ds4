// SPDX-License-Identifier: BSD-3-Clause
// Sends the ESC and servo pulses so that they return to neutral by themselves.
//
// The PWM hardware repeats the last pulse forever, also when the processor has
// stopped: a crash, or a debug probe reading memory, would hold full throttle.
// So every new value comes with an end: a DMA channel, which needs no processor,
// writes it for the next few PWM periods and then writes neutral. The control
// loop has to renew it all the time.

#ifndef OUTPUT_GUARD_H
#define OUTPUT_GUARD_H

#include <stdbool.h>
#include <stdint.h>

#define OUTPUT_COUNT 2

// How many PWM periods of 9.7 ms a value lasts. The last pulse of it ends at most
// 70 ms after output_guard_set(). At least 39 ms must remain: the control loop
// takes up to 33 ms, when it prints the status line.
#define OUTPUT_HOLD_PERIODS 5

// slices: PWM slices, already running at neutral. neutral: their compare value.
// Tests that the outputs do return to neutral. If this returns false they don't,
// and the car must not be driven.
bool output_guard_init(const unsigned int slices[OUTPUT_COUNT], uint32_t neutral);

void output_guard_set(const uint32_t values[OUTPUT_COUNT]);

#endif // OUTPUT_GUARD_H
