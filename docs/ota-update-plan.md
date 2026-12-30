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
- **5. Real car, wheels up, ~1 h with you.** One last flash by probe, after a backup. *Test:* pairing kept, driving unchanged, 5 updates in a row, Wi-Fi lost and power cut during upload, a deliberately broken firmware, output pins on the scope.
- **6. README, CI, `egs-flash.sh` for the new layout, ~10 min.** *Test:* CI runs the PC and Renode tests on each push.

## Limits and risks
- Renode has no Wi-Fi chip, Bluetooth or PWM: the access point, the controller and the output pins are only tested in phase 5.
- The Wi-Fi network stack is linked into the normal firmware too, so driving must be rechecked in phase 5.
- The bootloader itself cannot be updated over Wi-Fi; that needs the probe or BOOTSEL.

## Please confirm or change
- Share + Options for 3 s as the trigger.
- The car's own Wi-Fi network, which also works outdoors, rather than joining your home network.
