# Bench test: is it the joystick, the signal or the ESC?

**Result for this car (2026-12-30):** it is the ESC. After a change of direction
it takes the first press as a brake, see "Reverse assist" in the
[README](../README.md). Measured on one motor wire with the wheels up, at 15, 25
and 35 %: without the assist the ESC drove the other way 0.44 to 0.6 s after it
began to brake, or not within 0.8 s; with it after 0.06 to 0.4 s, depending on
the times used, in 26 of 26 changes. The controller, the radio link and the pulse
widths were fine, and the throttle ramp is not needed.

**Known on this car: extra pulses on GPIO 6.** With almost every throttle pulse the
Pico sees a second one of about 0 us on GPIO 6. GPIO 7 with the same signal, and the
steering pins, are clean, so it looks like ringing on the wire to the ESC. The ESC
drives normally despite it. But the tests count it: `input` and `stress` report
irregular pulses, and `bench` stops with "signal FAULT". As long as the only
complaint is one extra pulse per period, the signal is fine. A short wire, or a
resistor of some 100 ohms in series at the Pico, should remove it (not tried).

A separate test firmware runs scripted direction changes and reports, 50 times
per second, what the controller sent and which pulses were really measured on
the throttle pin. `tools/drive_test.py` on the laptop runs the tests and
records everything to `logs/`.

In the test firmware the triggers do **not** drive the motor, except during
`drive_test.py log`.

With an oscilloscope on the motor, `bench` does it all by itself: the laptop
sends the throttle commands over the probe's UART, and the scope shows what the
motor really does. The controller stays connected over Bluetooth as always, but
is only watched, and stops the motor.

## Connecting: EGS probe on the car

The EGS probe (`~/projects/embedded_gdb_server`) flashes the Pico W and sends
its UART over Wi-Fi, so the car can also be recorded while it drives.

| EGS probe    | Car's Pico W              |
|--------------|---------------------------|
| GND (pin 3)  | GND (pin 3)               |
| GP5 (pin 7)  | GP0 (pin 1), UART TX      |
| GP4 (pin 6)  | GP1 (pin 2), UART RX      |
| GP2 (pin 4)  | SWCLK (debug pad)         |
| GP3 (pin 5)  | SWDIO (debug pad)         |

- Leave the probe's GP6 (its reset output) unconnected. It has nothing to do
  with the car's GP6, which is the throttle signal.
- Give the probe its own supply, e.g. a small USB power bank on the car.
  Connect only GND between the two boards, no 3.3 V or 5 V.
- Leave the ESC, servo and battery wired as they are.
- Keep the wires short and away from the motor and its cables.
- **Wheels off the ground** for flashing, `stress` and `bench`.
- The throttle pulses are measured inside the Pico on GP6, no extra wire is
  needed. GP7 carries the same signal, e.g. for an oscilloscope.

The probe's radio sits next to the Pico's Bluetooth, on the same 2.4 GHz band.
Run `input` once: it would show if they disturb each other.

A wired probe works as well: a Raspberry Pi Debug Probe for flashing
(`flash.sh`, `scripts/backup-flash.sh`, with
`OPENOCD_INTERFACE=cmsis-dap.cfg` for upstream OpenOCD), and `--port
/dev/serial/by-id/...` instead of `--egs ...` below.

## Connecting: oscilloscope for `bench`

A RIGOL MSO5000 with four channels on the network
(`~/projects/mso5072`), and four probes, all switched to 10x:

| Scope | Tip                                        | Ground clip      |
|-------|--------------------------------------------|------------------|
| CH1   | motor wire 1, at the ESC's connector       | battery negative |
| CH2   | motor wire 2                               | battery negative |
| CH3   | motor wire 3                               | battery negative |
| CH4   | throttle signal wire, at the ESC's plug    | battery negative |

- **Never clip a ground to a motor wire.** All the scope's grounds are joined and
  connected to mains earth: it would short the ESC.
- Run the car from its battery, not from a mains supply or charger.
- The order of the three motor wires does not matter.
- Insulate the tips against each other and keep the leads clear of the wheels.
- Connect with the battery unplugged.

## Keeping the Bluetooth pairing

The controller remembers the Pico's Bluetooth address, which belongs to the
board, and the firmware contains the controller's address. That is all it takes:
no pairing key is stored on the Pico. (The last 8 KB of its flash are reserved
for keys, but they stay empty: the Bluetooth stack may only write there after
core 0 called `flash_safe_execute_core_init()`, which this firmware does not. Core 1
does, for the [updates over Wi-Fi](ota-update.md), but that only lets core 0 write.)
Flashing does not change any of this. To keep the connection:

- Use the same Pico W.
- Don't pair the controller with a PS4 or phone in between: it only remembers
  one host.

`scripts/egs-flash.sh` still protects the reserved area, in case a later version
does store keys: it saves the whole flash to `backups/` first, refuses an image
that would reach that area, and compares it afterwards. Its warning "no Bluetooth
pairing found in the flash" is normal. Don't share the backups (git ignores
them): with stored keys they would contain the link key.

## Steps

```
egs list --net 192.168.19.0/24            # the probe's address
PROBE=192.168.19.x

scripts/build-test.sh
scripts/egs-flash.sh $PROBE               # battery on, wheels up

tools/drive_test.py log    --egs $PROBE   # record driving, mark the problem
tools/drive_test.py input  --egs $PROBE   # check the controller
tools/drive_test.py stress --egs $PROBE   # reproduce it without the triggers

SCOPE=192.168.19.y                        # Utility > IO > LAN on the scope
tools/drive_test.py bench --egs $PROBE --scope $SCOPE --check   # connections
tools/drive_test.py bench --egs $PROBE --scope $SCOPE           # reproduce it

scripts/build.sh                          # back to the normal firmware
scripts/egs-flash.sh $PROBE build/src/picow_ds4.elf
```

**Don't use the probe while the car can move.** Every `egs` command except the UART
stops the processor, `egs read` too. On 2026-12-30 that held full throttle until the
car hit a wall. Since then the outputs return to neutral by themselves within 70 ms,
but the driver still loses control. Only the UART is safe.

**Don't use `egs info` on the Pico W:** it puts an RP2040 into its rescue state,
which stops the car's program until `egs reset --chip RP2040 --probe $PROBE`.
`egs-flash.sh` reads the chip ID instead and stops if it is another chip.

**`log`** records normal driving with the triggers. When the motor is stuck,
keep the trigger pressed and post an event:

- press **Square** on the controller, or
- type a note on the laptop and press Enter ("stuck, LED on, humming").

The reverse assist and the steering limit are on and the ramp off, as in the normal
firmware; Circle, Cross and Triangle switch them to compare. The scripted trials
below run without assist and ramp, and with the steering centred.

Record some direction changes that work, too: the report compares both. Ctrl-C ends
the recording and writes

- `logs/<time>-log.log`: everything,
- `logs/<time>-log-event<N>.txt`: 5 s before to 1.5 s after each event, sample
  by sample.

`drive_test.py analyze <log>` prints the report again, also while still
recording; `--event N` prints one event in full.

The Pico keeps the last 80 s, so what is missed while the car is out of range is
fetched afterwards. A restart of the Pico is recorded with its reason. In the
reports, + is the R2 side and - the L2 side.

**`input`** guides you through resting, holding, sweeping and rapidly
alternating the triggers. It fails on noise, dropouts, lost reports, or any
irregular pulse on the throttle pin.

**`stress`** leaves the triggers out of it. Hold L1 to let trials run;
releasing it stops the motor. Starting at 10 %, it switches direction with
nothing in between, 5 % stronger each step, up to 50 % (`--max 100` for more).
After each trial, answer on the controller:

| Button | Meaning                                 |
|--------|-----------------------------------------|
| Cross  | the last direction ran                  |
| Square | stuck                                   |
| Circle | the motor never moved (signal too weak) |

Once it sticks repeatably, it tries at that strength: a full stop first, a
second press, neutral pauses and ramps. The result lists what helped.

**`bench`** does the same as `stress`, judged by the scope. Arm the controller
(L2 and R2 fully, then release); from then on **the motor starts by itself**.
**Any button or trigger stops it** and ends the test. It also stops when the
controller disconnects (after 0.25 s) or the laptop goes silent (1 s).

It first tries each direction alone, to find out from which strength the motor
turns and to check the probes; `--check` ends there. Use `--cells 3` for a 3S
battery (default 2S). Each trial takes 3 to 8 s and is stored in
`logs/<time>-bench/`; `drive_test.py wave <file>` prints what the motor did, in
steps of 40 ms. The scope gets its settings back at the end, except for the
memory depth, which is left on automatic.

From the voltages between the three motor wires it tells:

| Shown as                           | Meaning                                   |
|------------------------------------|-------------------------------------------|
| turns + / turns -                  | the wires are switched in sequence, + and - are the two directions |
| ESC powers the phases, but the motor does not turn | voltage, but no steady sequence |
| ESC does not drive the motor       | all wires quiet; a full brake looks the same |

`bench` was only tried with a simulated motor so far, and the extra pulses described
at the top stop it on this car. The results below come from separate scripts that
used the same firmware commands and one or two scope channels.

## What the oscilloscope showed

Two motor wires, wheels off the ground, 2S battery. Recorded and viewed with
`mso record` and `mso view` of the scope project; its `docs/recording.md` explains
how, with this motor as the example.

- **Driving.** One wire is held at battery voltage, one is switched to ground 8000
  times per second, the third is not connected. At 25 % throttle each pulse lasts
  23 us, and the current has stopped again after another 20 us.
- **Finding the position.** The motor has no sensor. The ESC watches the free wire:
  about 30 degrees after it is let go, it passes half the battery voltage, and 30
  degrees later the ESC switches on. At standstill there is nothing to see, so it
  has to start blind.
- **Speed.** 137, 216 and 282 electrical turns per second at 15, 25 and 35 %. The
  motor makes 15.5 mV per Hz between two wires.
- **Braking.** The ESC shorts the wires in pulses and the motor works as a
  generator. At 35 % it slows down 3.3 times faster than coasting, less and less
  towards standstill.
- **The fault.** In one recording at 35 % without the assist, the ESC braked to
  standstill and then switched off, for the remaining 0.5 s of the command. In
  others it started by itself after a pause. Why it differs is not known.
- **Energy, estimated.** Running at 25 %, about three quarters of the battery's
  energy become motion, the rest heat. At the first moment of a start it is all
  heat. When braking from 35 %, about 40 % of the motion goes back to the supply.
  Real power needs a current probe.

## Reading the result

| Observation                                        | Points to                       |
|----------------------------------------------------|---------------------------------|
| `input` fails                                      | controller or radio link        |
| "signal FAULT" in `stress`                         | Pico output or its wiring       |
| `stress` sticks, signal ok, second press works     | ESC treats reverse as brake first |
| `stress` sticks, signal ok, only a full stop helps | ESC or motor needs to stop      |
| `bench`: ESC does not drive the motor              | ESC waits for neutral, or protects itself |
| `bench`: powers the phases, does not turn          | ESC cannot start against the turning motor |
| Only `log` sticks, input and signal ok             | speed, or how the triggers cross |
| Pico restarts, "power-on-or-supply-dip"            | its supply voltage dips         |

"Signal ok" means correct at the Pico's pin; `bench` also measures it at the
ESC's plug. Otherwise it can't see a bad cable, a level
the ESC doesn't accept, or a dip of the ESC's own supply.
