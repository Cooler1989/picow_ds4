// SPDX-License-Identifier: BSD-3-Clause
// When the controller starts the update mode, and when it must not

#include "../../src/ota_trigger.h"
#include "sim_flash.h"

#define PERIOD_MS 20
#define STEPS (OTA_TRIGGER_HOLD_MS / PERIOD_MS)
#define BOTH (BT_HID_BUTTON_SHARE | BT_HID_BUTTON_OPTIONS)

static struct ota_trigger trigger;
static const struct bt_hid_state held = {
	.buttons = BOTH, .hat = BT_HID_HAT_RELEASED, .lx = 128, .ly = 128, .rx = 128, .ry = 128,
};

static bool hold(struct bt_hid_state state, bool fresh, int16_t throttle, int steps)
{
	bool triggered = false;
	while (steps-- > 0) {
		triggered = ota_trigger_update(&trigger, &state, fresh, throttle, PERIOD_MS);
	}
	return triggered;
}

// The interruption must not trigger, and the time starts again after it
static void check_interrupted(struct bt_hid_state state, bool fresh, int16_t throttle)
{
	trigger = (struct ota_trigger){ 0 };
	CHECK(!hold(state, fresh, throttle, 10 * STEPS));
	CHECK(!hold(held, true, 0, STEPS - 1));
	CHECK(!hold(state, fresh, throttle, 1));
	CHECK(!hold(held, true, 0, STEPS - 1));
	CHECK(hold(held, true, 0, 1));
}

int main(void)
{
	struct bt_hid_state state;

	CHECK(!hold(held, true, 0, STEPS - 1));
	CHECK(hold(held, true, 0, 1));

	check_interrupted(held, false, 0);  // controller lost
	check_interrupted(held, true, 1);   // still braking or driving
	check_interrupted(held, true, -300);

	// Every other combination of buttons
	for (uint32_t buttons = 0; buttons <= 0xffff; buttons++) {
		if (buttons != BOTH) {
			state = held;
			state.buttons = buttons;
			trigger = (struct ota_trigger){ 0 };
			CHECK(!hold(state, true, 0, STEPS + 1));
		}
	}
	state = held; state.buttons = BT_HID_BUTTON_SHARE; check_interrupted(state, true, 0);
	state = held; state.buttons = BT_HID_BUTTON_OPTIONS; check_interrupted(state, true, 0);
	state = held; state.hat = BT_HID_HAT_UP; check_interrupted(state, true, 0);
	state = held; state.l2 = 30; check_interrupted(state, true, 0);
	state = held; state.r2 = 255; check_interrupted(state, true, 0);

	// Sticks may be anywhere, and triggers a bit worn
	state = held; state.rx = 0; state.ly = 255; state.l2 = 3;
	trigger = (struct ota_trigger){ 0 };
	CHECK(hold(state, true, 0, STEPS));

	printf("trigger: ok\n");
	return 0;
}
