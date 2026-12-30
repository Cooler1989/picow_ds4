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

### Controls

| Control            | Action                                              | After a restart |
|--------------------|-----------------------------------------------------|-----------------|
| PS                 | Connect the controller                              |                 |
| L2 + R2 fully      | Arm; release both before driving                    | not armed       |
| L2 / R2            | Drive forward / backward                            |                 |
| Right stick        | Steer                                               |                 |
| Cross              | [Steering limit](#steering-limit) on/off            | on              |
| Circle             | [Reverse assist](#reverse-assist) on/off            | on              |
| Triangle           | [Throttle ramp](#throttle-ramp-experimental) on/off | off             |
| D-pad up / down    | Longer / shorter throttle ramp                      | 500 ms          |
| Share + Options, 3 s | [Update over Wi-Fi](#updating-over-wi-fi), triggers released | normal mode |

The switches also work while the car is not armed. Nothing on the controller shows
their state; the UART console does.

### Steering limit

The faster the car, the smaller the steering range, so that it does not spin or
roll over from a small movement of the stick:

| Throttle, held        | 0 %   | 25 % | 50 % | 75 % | 100 % |
|-----------------------|-------|------|------|------|-------|
| Largest steering lock | 100 % | 88 % | 75 % | 63 % | 50 %  |

The whole stick movement is scaled, so steering also gets finer at speed. It works
the same in both directions.

**The car has no speed sensor.** The speed is guessed from the throttle sent to the
ESC, with some inertia: the range shrinks within about half a second of full
throttle, and returns more slowly after releasing the trigger (to about 80 % after
1 s, 93 % after 2 s), because the car rolls on. The guess is wrong when

- the wheels spin or the car slides,
- the car is blocked, or drives uphill or on carpet,
- the car coasts for longer than a few seconds.

**Press Cross to switch it off for drifting:** catching a slide takes the full
steering range while on the throttle. Press it again for fast driving. Switching at
speed takes effect at once, so better do it with the stick centred.

To tune it, change `STEER_LIMIT_REDUCTION` (percent taken off at full throttle),
`STEER_LIMIT_RISE_MS` and `STEER_LIMIT_FALL_MS` in `src/main.c`.

### Reverse assist

The car's ESC takes the first press after a change of direction as a brake. If
the trigger stays pressed, the motor reverses about 0.5 s later or not at all;
a second press works at once. The firmware does this by itself: on a change of
direction it sends 0.1 s of the new direction (the ESC brakes), 0.06 s neutral,
and then what the trigger says. **Circle** switches it on/off, it starts on.

Trigger differences below 6.5 % count as neutral.

With the assist, holding the trigger for the other direction brakes only for a
moment and then drives that way. **To stop, release the triggers.** Switch the
assist off to brake with the trigger held; the motor can then stay braked until
the trigger is released and pressed again.

[docs/drive-test.md](docs/drive-test.md#what-the-oscilloscope-showed) has the
measurements behind this.

### Throttle ramp (experimental)

Limits how fast the throttle moves away from neutral. Braking to neutral is
never delayed, and a direction change always passes through neutral. Steering
is not affected.

Triangle switches it on/off, D-pad up and down make it longer (softer) and
shorter. The time from neutral to full throttle is one of 100, 200, 300, 500,
750, 1000, 1500 or 2000 ms. The ramp starts off (at 500 ms) after every reset;
changes are not saved.

### Safety behaviour

- **Arming:** outputs stay at neutral until both L2 and R2 are held fully
  down, and then both released. Losing the controller disarms; re-arm after it
  reconnects.
- **Lost input:** if no report arrives for 100 ms, outputs go to neutral. (The
  longest time between two reports was 32 ms in 14 minutes of recordings.)
- **Stopped processor:** each pulse width is only sent for at most 70 ms, then the
  hardware returns to neutral by itself. That also works when the program has
  crashed, or a debug probe halts the processor. It is tested at every start; if
  it does not work, the outputs stay off.
- **No start by itself:** after an interruption the throttle stays off until both
  triggers are released. The console prints "THROTTLE OFF".
- **Watchdog:** the board reboots if the control loop stalls for 500 ms.
- **Startup:** if Bluetooth fails to initialise, the PWM outputs are never
  enabled.

The tuning constants (pins, gains, limits, timeouts) are at the top of
`src/main.c`. The UART console (115200 baud, GPIO 0 and 1) prints a status line at
5 Hz, and a line whenever something is switched:

```
buttons: 0000, l: 128,128, r: 255,128, l2,r2: 255,0 hat: 8, |308:-156| ramp: off 500 ms steer: on 50% max: 33,17 ms
```

`|throttle:steering|` is what goes to the ESC and servo, in steps of 1.6 us from
neutral: ±308 is full throttle, ±312 full lock. `steer` is the part of the steering
range in use. `max` is the longest control loop and the oldest controller report since
the last line. `STALE` at the end means that no controller report is arriving, `THROTTLE
OFF` that both triggers have to be released first.

If the motor sticks on direction changes, [docs/drive-test.md](docs/drive-test.md)
describes a bench test that tells the controller, the signal and the ESC apart.

## Updating over Wi-Fi

After the first flash by cable, new firmware can be installed from a phone or laptop:

1. `scripts/build.sh`
2. Hold Share + Options on the controller for 3 s, with the triggers released.
3. Run `scripts/ota.sh` on the laptop. Or on a phone: join the Wi-Fi `picow-ds4`
   (password in `ota-wifi.conf`), open http://192.168.4.1 and choose
   `build/src/picow_ds4.ota`.
4. Press PS. The new version is kept once the controller connects.

Any reset leads back to normal driving. If an update fails, or does not work, the car
keeps or gets back its previous version. Details: [docs/ota-update.md](docs/ota-update.md).
It is **not tested on the car yet**.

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
`BUILD_DIR` and `BUILD_TYPE` can be set the same way. pico-sdk needs its submodules
`lib/cyw43-driver` and `lib/lwip`. The results are in `build/src/`: `picow_ds4.uf2` and
`picow_ds4.elf` to flash by cable, `picow_ds4.ota` to install over Wi-Fi.

To check that the project builds from scratch (Debug and RelWithDebInfo, with
`-Wall -Wextra -Werror` on this project's sources), run:

```
scripts/check-build.sh
```

CI runs the same check on every push (`.github/workflows/build.yml`), and the
[tests of the update](docs/ota-update.md#tests).

CMake options (pass to `scripts/build.sh` as `-D<name>=<value>`):

| Option              | Default             | Meaning                                  |
|---------------------|---------------------|------------------------------------------|
| `DS4_MAC`           | `A4:AE:11:8C:7B:9C` | Controller Bluetooth address             |
| `PICOW_DS4_BT_LOG`  | `OFF`               | HCI dump + btstack info logs on stdio    |
| `PICOW_DS4_TEST`    | `OFF`               | Bench test firmware (`docs/drive-test.md`) |
| `PICOW_DS4_WERROR`  | `OFF`               | `-Werror` for this project's sources     |

## Flashing and debugging

**Never use a debug probe while the car can move,** not even to read memory: `egs
read`, `flash.sh` and the others stop the processor for a moment, and with it the
control. Listening to the console (UART) is fine.

With a debug probe: `./flash.sh` (programs `build/src/picow_ds4.elf`),
`./reset.sh`, and `./debug.sh` (OpenOCD + GDB). Set
`OPENOCD_INTERFACE=cmsis-dap.cfg` when using upstream OpenOCD >= 0.12.

Over Wi-Fi with an EGS probe:
`scripts/egs-flash.sh <probe address> build/src/picow_ds4.elf`. It checks what is
connected and backs up the flash first; without a file it takes the test firmware.
Lift the wheels off the ground. Wiring: [docs/drive-test.md](docs/drive-test.md).

Without a probe, hold BOOTSEL while plugging in and copy the `.uf2` file.

All of these also write the bootloader, and start with the flashed firmware whatever
was installed over Wi-Fi before.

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
