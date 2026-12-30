# Updating over the air

The car opens its own Wi-Fi and takes a new firmware from a phone or laptop. No
cable, and no other network needed.

> **Not tested on the car yet.** Everything but the radio, the controller and the
> output pins is tested on the PC and in an emulator, see [Tests](#tests). The
> open checks are in [ota-update-plan.md](ota-update-plan.md#phase-5-on-the-car).

## Once: install it by cable

A car without the bootloader needs one last flash by cable. This also makes the
password for the car's Wi-Fi, in `ota-wifi.conf`:

```
scripts/build.sh
scripts/egs-flash.sh <probe address> build/src/picow_ds4.elf
```

`./flash.sh`, or copying `build/src/picow_ds4.uf2` with BOOTSEL held, works as well.
The controller does not have to be paired again.

## Update

1. Build: `scripts/build.sh`. The update file is `build/src/picow_ds4.ota`.
2. With the controller connected and both triggers released, hold **Share and
   Options for 3 seconds**. The controller loses its connection, and the LED on the
   Pico W flashes twice per second.
3. Install the file, either way:
   - **Laptop (Linux):** `scripts/ota.sh`. It joins the car's Wi-Fi, installs, and
     goes back to your Wi-Fi. You can start it before step 2, it waits. Over SSH it
     needs `sudo`, and must not be the connection you are logged in through.
   - **Phone:** join the Wi-Fi `picow-ds4` with the password from `ota-wifi.conf`,
     and stay connected if the phone warns that there is no internet. Open
     **http://192.168.4.1**, choose the file, press Install.
4. The car restarts by itself. **Press PS:** the new version is kept once the
   controller connects.

Changed your mind? Press "Cancel" on the page, or switch the car off and on. **Any
reset leads back to normal driving**, and so do 10 minutes without use.

In the update mode the ESC and the servo get no signal, so the car cannot drive.

## If something goes wrong

| What happened                             | What the car does                             |
|-------------------------------------------|-----------------------------------------------|
| Connection or power lost while installing | Keeps its version. Start again.               |
| Damaged, incomplete or wrong file         | Refuses it, keeps its version.                |
| New version hangs or crashes at the start | Restarts it; the old one returns after 3 starts |
| Controller does not connect to the new version | Switch off and on: the old one returns after 3 starts |
| New version works, but drives badly       | Keeps it. Install the older file the same way. |

So after an update, connect the controller within the first three starts, or the
old version comes back.

- **Nothing happens on Share + Options:** no other button, D-pad or trigger may be
  pressed. The UART console prints "Restarting into the update mode".
- **The Wi-Fi password is wrong:** the car has the password of the build that is
  installed. Another clone of this repository makes another `ota-wifi.conf`; copy
  the file over. You can also change it: the next update brings it to the car.
- **No firmware starts at all:** the Pico W appears as a USB drive, as with
  BOOTSEL. Copy `picow_ds4.uf2` to it.

Anybody with the password could install a firmware, but only while you have the
update mode open. Files made by CI contain a password that is not secret, because
the build artifacts are public: build it yourself for the car.

## How it works

```
0x10000000  bootloader        32 KB
0x10008000  state              8 KB
0x1000A000  slot A          1000 KB
0x10104000  slot B          1000 KB
0x101FE000  reserved for Bluetooth pairing keys, 8 KB
```

- The firmware runs from one slot, and an update goes to the other one. The RP2040
  runs programs only from the address they are linked for, so the build makes the
  firmware twice and the `.ota` file contains both.
- **Writing:** the header of the new image is written last, after that the whole
  slot is checked (CRC-32). Only then does the state say "start the other slot, on
  trial".
- **State:** a journal of records in two flash sectors. The previous record stays
  valid until the new one is complete.
- **Bootloader:** checks the image at every start. While on trial it counts the
  starts and runs the watchdog with 8 s. Without a valid image in the chosen slot it
  starts the other one.
- **Confirming:** at the first report from the controller, before the car can be
  armed. The flash is written then, which pauses the other core for about 1 ms.
- **Update mode:** requested in a watchdog register that survives only a restart by
  software, and is cleared as soon as it is read.

**The bootloader and the layout cannot be updated over the air.** After a change of
`ota/boot`, `ota/layout.h`, `ota/state.c`, `ota/image.c` or `ota/select.c`, flash by
cable, and keep the formats compatible otherwise.

Flashing by cable always starts from slot A and forgets the state. The firmware in
slot B stays there unused until the next update.

| Where                    | What                                               |
|--------------------------|----------------------------------------------------|
| `ota/`                   | Bootloader, slots, writing an update file          |
| `ota/net/`               | Update page, web server, DHCP server               |
| `ota/ota.cmake`          | Building for both slots                            |
| `src/ota_mode.c`         | Wi-Fi access point                                 |
| `src/ota_trigger.c`      | Share + Options                                    |
| `tools/ota_image.py`     | Makes the files; `info FILE` shows what is inside  |

## Tests

| Command                  | Needs        | Tests                                          |
|--------------------------|--------------|------------------------------------------------|
| `scripts/test-host.sh`   | gcc, Python  | Bootloader decisions, state and writing with the power cut at every step; every byte of a file damaged; requests; the buttons |
| `scripts/test-net.sh`    | Docker       | The update page with the car's network code (lwIP): lost packets and connections, two uploads at once, `ota.sh` |
| `scripts/test-renode.sh` | Docker       | Bootloader, flash and watchdog in an emulated RP2040; also the car's real firmware file |

`scripts/test-renode.sh <suite>` runs a single one, e.g. `bootloader`. The first run
builds a container from a download of about 1 GB. The emulator is
[Renode](https://renode.io) with a [model of the RP2040](https://github.com/matgla/Renode_RP2040);
`test/renode/ssi-races.patch` fixes two errors in that model.
