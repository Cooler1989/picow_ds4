# DualShock 4 on Pico-W

This is a pretty crude project which brings up a Sony DualShock 4 (PS4)
controller on Pico-W.

It connects to one controller, selected by its Bluetooth MAC address at build
time:

```
scripts/build.sh -DDS4_MAC=A4:AE:11:8C:7B:9C
```

The value is cached in the build directory, so it only needs passing once.
Find your controller's address with e.g. `bluetoothctl devices` or
`hcitool scan`.

On first boot, make sure the controller is in "pairing" mode (hold "Share" and
the PS button, so the light is doing quick double-flashes).

Once paired, it's enough to just press the PS/Home button to reconnect.

## RC car control

The firmware drives an ESC and a steering servo with standard RC pulses
(~103 Hz, 1.5 ms neutral, clamped to 1.0-2.0 ms):

| Output   | GPIO   | Control                           |
|----------|--------|-----------------------------------|
| Throttle | 6, 7   | R2 backward, L2 forward           |
| Steering | 8, 9   | Right stick X, with a 4% dead zone|

R2 driving the car backward is intended. R2 gives the shorter pulse (down to
1.0 ms), L2 the longer one (up to 2.0 ms). While the car rolls, the trigger for
the other direction brakes first.

### Reverse assist

The car's ESC takes the first press after a change of direction as a brake. If
the trigger stays pressed, the motor reverses about 0.5 s later or not at all;
a second press works at once. The firmware does this by itself: on a change of
direction it sends 0.1 s of the new direction (the ESC brakes), 0.06 s neutral,
and then what the trigger says. **Circle** switches it on/off, it starts on.

Trigger differences below 6.5 % count as neutral.

With the assist, holding the trigger for the other direction brakes only for a
moment and then drives that way. Switch it off to brake with the trigger held.

### Throttle ramp (experimental)

Limits how fast the throttle moves away from neutral. Braking to neutral is
never delayed, and a direction change always passes through neutral. Steering
is not affected.

| Button      | Action                                                        |
|-------------|---------------------------------------------------------------|
| Triangle    | Ramp on/off                                                   |
| D-pad up    | Longer ramp (more limiting)                                   |
| D-pad down  | Shorter ramp (less limiting)                                  |

The time from neutral to full throttle is one of 100, 200, 300, 500, 750, 1000,
1500 or 2000 ms. The ramp starts off (at 500 ms) after every reset; changes are
not saved. The current setting is shown on the UART console.

### Safety behaviour

- **Arming:** outputs stay at neutral until both L2 and R2 are held fully
  down. Losing the controller disarms; re-arm after it reconnects.
- **Stale input:** if no report arrives for 250 ms, outputs go to neutral.
- **Watchdog:** the board reboots if the control loop stalls for 500 ms.
- **Startup:** if Bluetooth fails to initialise, the PWM outputs are never
  enabled.

The tuning constants (pins, gains, limits, timeouts) are at the top of
`src/main.c`. The UART console (115200 baud) prints a status line at 5 Hz.

If the motor sticks on direction changes, [docs/drive-test.md](docs/drive-test.md)
describes a bench test that tells the controller, the signal and the ESC apart.

## Building

The DS4 has a large HID descriptor, which doesn't fit in upstream BTStack's
SDP buffer, so this project submodules a fork of BTStack wich just makes that
larger.

So, clone this repository, then:

```
cd picow_ds4
git submodule update --init --recursive
PICO_SDK_PATH=/your/path/to/pico-sdk scripts/build.sh
```

`PICO_SDK_PATH` defaults to a `pico-sdk` checkout next to this repository.
`BUILD_DIR` and `BUILD_TYPE` can be set the same way. The `.uf2` file will be
`build/src/picow_ds4.uf2`.

To check that the project builds from scratch (Debug and RelWithDebInfo, with
`-Wall -Wextra -Werror` on this project's sources), run:

```
scripts/check-build.sh
```

CI runs the same check on every push (`.github/workflows/build.yml`).

CMake options (pass to `scripts/build.sh` as `-D<name>=<value>`):

| Option              | Default             | Meaning                                  |
|---------------------|---------------------|------------------------------------------|
| `DS4_MAC`           | `A4:AE:11:8C:7B:9C` | Controller Bluetooth address             |
| `PICOW_DS4_BT_LOG`  | `OFF`               | HCI dump + btstack info logs on stdio    |
| `PICOW_DS4_TEST`    | `OFF`               | Bench test firmware (`docs/drive-test.md`) |
| `PICOW_DS4_WERROR`  | `OFF`               | `-Werror` for this project's sources     |

## Flashing and debugging

With a debug probe: `./flash.sh` (programs `build/src/picow_ds4.elf`),
`./reset.sh`, and `./debug.sh` (OpenOCD + GDB). Set
`OPENOCD_INTERFACE=cmsis-dap.cfg` when using upstream OpenOCD >= 0.12.
Without a probe, hold BOOTSEL while plugging in and copy the `.uf2` file.

The manual way still works:

```
mkdir build
cd build
cmake -DPICO_BOARD=pico_w -DPICO_SDK_PATH=/your/path/to/pico-sdk ../
make
```

With CMake 4.x and pico-sdk 1.5.x, also export
`CMAKE_POLICY_VERSION_MINIMUM=3.5`: the SDK's `pioasm`/`elf2uf2` host tools
otherwise fail to configure. `scripts/build.sh` does this for you.

# Known Issues

`pico-sdk` implements its own `btstack` makefile (see
`$PICO_SDK_PATH/src/rp2_common/pico_btstack/CMakeLists.txt`), which means a
particular `pico-sdk` version is only technically compatible with a single
`btstack` version. See https://github.com/raspberrypi/pico-sdk/issues/1553 and
#1.

If you run in to build issues which look related to `btstack`, it could be
because the version this project depends on has diverged from your version
of `pico-sdk` again.

This repo is known to build OK against `pico-sdk` version
`6a7db34ff63345a7badec79ebea3aaef1712f374` (tag: 1.5.1).

There's two good ways to fix this, which maybe I'll do one day:

1. Upstream a configurable `MAX_ATTRIBUTE_VALUE_SIZE` to `btstack`, so that the
   `btstack` submodule could be removed here.
2. Change `btstack`+`pico-sdk` to put the make rules inside `btstack` instead,
   so that there's no implicit dependency between the two.
