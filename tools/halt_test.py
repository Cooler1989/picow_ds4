#!/usr/bin/env python3
"""Stop the processor at full throttle, and see what the ESC gets.

  tools/halt_test.py --motor-disconnected --log CONSOLE.log PROBE

THE MOTOR MUST BE UNPLUGGED FROM THE ESC. Arm the car and hold full throttle for
20 s: the test starts by itself when the console log shows that, and runs once.
The memory read already makes the firmware switch the throttle off, so a neutral
pulse in step 2 shows that the car stays safe, not which part of it did that. The
cut-off by hardware is tested by the firmware itself at every start.
CONSOLE.log is a growing recording of the UART. EGS = the egs command.
"""

import argparse
import os
import re
import shutil
import subprocess
import sys
import time
from pathlib import Path

THROTTLE_CC = 0x40050048  # PWM slice 3, GPIO 6 and 7
NEUTRAL = 936             # PWM_MID in src/main.c, ticks of 1.6 us
STATUS = re.compile(r"buttons: .*\|(-?\d+):-?\d+\|(.*)")
EGS = os.environ.get("EGS") or shutil.which("egs") or str(
    Path.home() / "projects/embedded_gdb_server/host/target/release/egs")


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--motor-disconnected", action="store_true", required=True)
    parser.add_argument("--log", type=Path, required=True)
    parser.add_argument("--wait", type=float, default=600, help="seconds, default 600")
    parser.add_argument("probe")
    args = parser.parse_args()

    log = args.log.open(errors="replace")
    log.seek(0, os.SEEK_END)
    began = time.monotonic()
    seen = []  # (time, throttle or None, text)

    def say(text):
        print(f"{time.monotonic() - began:7.2f}  {text}", flush=True)

    def poll(seconds=0.0):
        end = time.monotonic() + seconds
        while True:
            while line := log.readline():
                match = STATUS.search(line)
                seen.append((time.monotonic(), int(match[1]) if match else None, line.strip()))
            if time.monotonic() >= end:
                return
            time.sleep(0.02)

    def egs(*command):
        started = time.monotonic()
        result = subprocess.run([EGS, *command, "--probe", args.probe, "--chip", "RP2040"],
                                capture_output=True, text=True, timeout=30)
        if result.returncode:
            raise RuntimeError(f"egs {command[0]}: {result.stderr.strip()}")
        return result.stdout, time.monotonic() - started

    def pulse():
        out, _ = egs("read", hex(THROTTLE_CC), "4", "--width", "32")
        ticks = int(re.search(r": ([0-9a-f]{8})", out)[1], 16) & 0xffff
        return f"{ticks * 1.6:.0f} us" + (" = neutral" if ticks == NEUTRAL else
                                          f" = THROTTLE {(ticks - NEUTRAL) / 3.08:+.0f} %")

    def longest_gap(since):
        times = [t for t, throttle, _ in seen if t >= since - 0.3 and throttle is not None]
        return max((b - a for a, b in zip(times, times[1:])), default=0)

    say("waiting for full throttle")
    while True:
        poll(0.05)
        last = [s for s in seen if s[1] is not None and s[0] > time.monotonic() - 1.2]
        if len(last) >= 5 and all(abs(t) >= 300 for _, t, _ in last):
            break
        if time.monotonic() - began > args.wait:
            sys.exit("nobody pressed full throttle, nothing was done")

    say("full throttle. 1. One memory read, as on 2026-12-30:")
    start = time.monotonic()
    _, took = egs("read", hex(THROTTLE_CC), "4", "--width", "32")
    poll(1)
    say(f"   the command took {took:.1f} s, longest silence of the program {longest_gap(start):.2f} s "
        "(0.21 is normal)")

    say("2. Processor stopped:")
    halted = time.monotonic()
    egs("halt")
    try:
        for _ in range(3):
            say(f"   {time.monotonic() - halted:.1f} s after the command: ESC gets {pulse()}")
    finally:
        egs("resume")
    say("3. Resumed. The console:")
    resumed = len(seen)
    poll(3)
    for _, _, text in seen[resumed:][:12]:
        say("   " + text[18:200])


if __name__ == "__main__":
    main()
