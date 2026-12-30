# OTA update, started from the PS4 controller

**Effort:** about 1-1.5 h of my work including builds and emulator runs, plus about 1 h of yours at the car for phase 5.

## How it will work
- Hold **Share + Options for 3 s** with both triggers released. The car goes to neutral, disarms and restarts in OTA mode; the LED blinks differently.
- Join the car's own Wi-Fi (`picow-ds4`, WPA2 password set at build time), open `http://192.168.4.1` and choose the file. From the laptop, `scripts/ota.sh` does all of it.
- Any reset returns to normal mode, whatever happened to the update. OTA mode also ends after a finished update, on Cancel, or after 10 min without activity.
- In OTA mode the ESC and servo pins are not driven, as in today's Bluetooth failure case.

## Design
- **Two slots:** a small bootloader (32 KB), its state (8 KB), then slots A and B of 1000 KB each. Today's image is 341 KB. The controller pairing in the last 8 KB is never touched.
- **An upload only writes the unused slot,** so a lost connection or power cut leaves the running firmware intact. The slot becomes bootable only after its length, board ID and CRC32 are checked.
- **One update file holds two builds,** one per slot, because the RP2040 runs code from fixed addresses. The device picks the right one.
- **Trial start:** new firmware counts as good once the controller connects, which proves the next OTA can be started. After 3 starts without that, or on a hang (watchdog), the old version returns.
- **OTA request is a one-time flag** in a watchdog register, cleared as soon as it is read. That is what makes every later reset normal.
- **Not reused:** `picowota` erases the only copy of the app; `pico_fota_bootloader` needs SDK 2.2+, this project is on 1.5.1.

## Phases, each ending with tests and a commit
- **0. Emulator, ~10 min. DONE** (`scripts/test-renode.sh`). Renode 1.17.1 with the `Renode_RP2040` model, in Docker. *Test:* a small program writes flash, reboots by watchdog and reads its flag back. If this fails, boot tests move to the real board.
- **1. Bootloader and slots, ~15 min. DONE** (`ota/`, `scripts/test-host.sh`). *Test in Renode:* start A, start B, damaged slot, 3 failed trials, a hang, reset at each step of a state write.
- **2. Update file and slot writer, ~10 min. DONE** (`ota/writer.c`, `tools/ota_image.py`). *Test on the PC:* cut, corrupted, oversized and wrong-board files. *In Renode:* a full update fed over the UART, then a reset halfway.
- **3. Web page, upload handling, `scripts/ota.sh`, ~10 min. DONE** (`ota/net/`, `scripts/test-net.sh`: with the car's real network code too). *Test on the PC:* the same C code behind a local server, with a browser and `curl`, dropped connections and odd packet sizes.
- **4. Wi-Fi mode and button trigger in the firmware, ~10 min. DONE** (`src/ota_mode.c`, `src/ota_trigger.c`). *Test:* trigger logic on the PC (too short, trigger pressed, throttle not neutral, controller lost); strict builds of all variants.
- **5. Real car, wheels up, ~1 h with you. OPEN**, see the list below.
- **6. README, CI, `egs-flash.sh` for the new layout, ~10 min. DONE**, before phase 5. *Test:* CI runs the PC and Renode tests on each push.

## Limits and risks
- Renode has no Wi-Fi chip, Bluetooth or PWM: the access point, the controller and the output pins are only tested in phase 5.
- The Wi-Fi network stack is linked into the normal firmware too, so driving must be rechecked in phase 5.
- The bootloader itself cannot be updated over Wi-Fi; that needs the probe or BOOTSEL.

## Decided
- Share + Options for 3 s as the trigger.
- The car's own Wi-Fi network, which also works outdoors, rather than joining your home network.

## Phase 5, on the car
Wheels off the ground. The UART console shows most of it (`tools/drive_test.py log`).
- [x] **First, with the motor disconnected:** full throttle, then halt the processor by probe (`tools/halt_test.py`). The old firmware held full throttle, the new one goes to neutral and stays there until the triggers are released.
- [ ] The same on the scope: neutral within 70 ms.
- [x] Back up the flash, flash `picow_ds4.elf` by probe. The controller connects without pairing.
- [ ] Driving, steering limit, reverse assist and disarming on a lost controller work as before.
- [ ] Share + Options: starts the update mode after 3 s, not while armed and driving.
- [ ] Scope on the ESC and servo pins from the button press until driving again: no pulse but neutral.
- [ ] Update from a phone (Android and iPhone if possible) and with `scripts/ota.sh`. How long does it take?
- [x] New version is confirmed when the controller connects ("New version confirmed" on the console).
- [ ] Five updates in a row, ending in both slots.
- [ ] Walk away with the phone during an update; switch the car off during an update.
- [ ] A firmware built to hang at the start: the old one returns after three starts.
- [ ] Power switched off and on in the update mode: normal mode.
- [ ] Range and response of the controller are unchanged with the network code linked in.
