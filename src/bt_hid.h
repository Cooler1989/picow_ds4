// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2023 Brian Starkey <stark3y@gmail.com>

#ifndef BT_HID_H
#define BT_HID_H

#include <stdint.h>

// Values bt_main() pushes to the inter-core FIFO once initialisation
// has finished (or failed). Wait for this before calling any other
// bt_hid_* function.
#define BT_HID_INIT_OK   0x42540001u
#define BT_HID_INIT_FAIL 0x42540000u

// Setup and run the bluetooth stack, will never return
// i.e. start this on Core 1 with multicore_launch_core1()
void bt_main(void);

// Bits in bt_hid_state.buttons
#define BT_HID_BUTTON_L1       0x0001
#define BT_HID_BUTTON_SHARE    0x0010
#define BT_HID_BUTTON_OPTIONS  0x0020
#define BT_HID_BUTTON_TRIANGLE 0x8000
#define BT_HID_BUTTON_CIRCLE   0x4000
#define BT_HID_BUTTON_CROSS    0x2000

// Values of bt_hid_state.hat (D-pad): clockwise from up, 8 when released
#define BT_HID_HAT_UP   0
#define BT_HID_HAT_DOWN 4
#define BT_HID_HAT_RELEASED 8

struct bt_hid_state {
	uint16_t buttons;
	uint8_t lx;
	uint8_t ly;
	uint8_t rx;
	uint8_t ry;
	uint8_t l2;
	uint8_t r2;
	uint8_t hat;
	uint8_t pad;
	// time_us_64() when the last input report arrived; 0 if there has
	// been none since the controller (re)connected.
	uint64_t timestamp_us;
};

// Get the latest controller state. Never waits for the Bluetooth core: if that is
// stuck, dst stays as it was, and its timestamp gets old.
void bt_hid_get_latest(struct bt_hid_state *dst);

#endif // BT_HID_H
