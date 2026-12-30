#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
"""Laptop side of the bench test firmware, see docs/drive-test.md.

  input    check the controller: noise, repeatability, lost reports
  stress   scripted direction changes, slowly getting stronger
  bench    the same without hands: a scope on the motor phases gives the answers
  log      record normal driving; press Square whenever the motor is stuck, or
           type a note and Enter here
  analyze  report on a recorded log
  wave     print what a scope recording of `bench` shows
"""

import argparse
import os
import queue
import select
import signal
import socket
import sys
import threading
import time
from collections import namedtuple

import scope as oscilloscope

L1, SQUARE, CROSS, CIRCLE = 0x0001, 0x1000, 0x2000, 0x4000
ARMED, FRESH, TRIAL, RAMP, MANUAL, HANDS_FREE, STOPPED = 1, 2, 4, 8, 16, 32, 64

FIELDS = ("seq ms flags l2 r2 rx buttons l2lo l2hi r2lo r2hi rxlo rxhi reports gap_us "
          "lost repeated throttle pulses pmin pmax bad_width bad_period dropped")
Sample = namedtuple("Sample", FIELDS)

NEUTRAL_US = 1497.6
TICK_US = 1.6
PERIOD_MS = 9.6784
FULL_TICKS = 308        # output at a fully pressed trigger
STALE_US = 100_000      # firmware goes to neutral after this
GAP_WARN_US = 50_000
EGS_UART_PORT = 4442
LOOP_MS = 20
MOVING_TICKS = 25       # below about 8% the ESC sees neutral
BEFORE_MS, AFTER_MS = 5000, 1500  # what belongs to an event


class Abort(Exception):
    pass


def checksum(text):
    value = 0
    for byte in text.encode("latin1"):
        value ^= byte
    return value


def parse(line):
    """Returns a list of fields, or None if it isn't an intact protocol line."""
    body, star, tail = line.strip().rpartition("*")
    try:
        if not star or len(tail) != 2 or int(tail, 16) != checksum(body):
            return None
    except ValueError:
        return None
    return body.split(",")


def to_sample(fields):
    values = [int(v, 16) if name == "buttons" else int(v)
              for name, v in zip(Sample._fields, fields[1:], strict=True)]
    return Sample(*values)


def throttle_for(l2, r2):
    value = -620 * (r2 - l2)
    return value // 512 if value >= 0 else -(-value // 512)


class SerialPort:
    def __init__(self, name):
        import serial
        self.port = serial.Serial()
        self.port.port = name
        self.port.baudrate = 115200
        self.port.timeout = 0.05
        self.port.dtr = False
        self.port.rts = False
        self.port.open()

    def read(self):
        return self.port.read(max(1, self.port.in_waiting))

    def write(self, data):
        self.port.write(data)

    def reopen(self):
        pass  # nothing to renew, just keep listening


class EgsPort:
    """The UART bridge of an EGS probe: raw bytes over TCP."""

    def __init__(self, address):
        host, _, port = address.partition(":")
        self.address = (host, int(port or EGS_UART_PORT))
        self.socket = None
        self.connect()

    def connect(self):
        self.socket = socket.create_connection(self.address, timeout=5)
        self.socket.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)

    def read(self):
        if self.socket is None:
            time.sleep(0.05)
            return b""
        try:
            if not select.select([self.socket], [], [], 0.05)[0]:
                return b""
            data = self.socket.recv(65536)
        except OSError:
            data = b""
        if not data:
            self.close()
        return data

    def write(self, data):
        if self.socket is not None:
            try:
                self.socket.sendall(data)
            except OSError:
                self.close()

    def close(self):
        if self.socket is not None:
            self.socket.close()
            self.socket = None

    def reopen(self):
        self.close()
        try:
            self.connect()
        except OSError:
            pass


class Boot:
    """Everything received since one start of the Pico."""

    def __init__(self, first):
        self.samples = {}
        self.missing = set()
        self.first = first
        self.newest = first - 1

    def in_order(self):
        return [self.samples[seq] for seq in sorted(self.samples)]


class Recording:
    """Puts samples in order; used live and for log files."""

    def __init__(self):
        self.boots = []
        self.reason = None    # why the Pico last started
        self.restarts = []    # (index of the boot, reason)
        self.events = []      # (index of the boot, ms, note)

    def add(self, fields):
        """Takes the fields of a line. Returns the sample if it is a new live one."""
        kind = fields[0]
        if kind == "I" and len(fields) > 4:
            self.reason = fields[4]
        elif kind == "G" and self.boots:
            gone = int(fields[1])
            self.boots[-1].missing = {s for s in self.boots[-1].missing if s >= gone}
        elif kind == "B" and self.boots:
            sample = to_sample(fields)
            boot = self.boots[-1]
            if sample.seq in boot.missing:
                boot.missing.discard(sample.seq)
                boot.samples[sample.seq] = sample
        elif kind == "D":
            sample = to_sample(fields)
            if not self.boots:
                self.boots.append(Boot(sample.seq))
            elif sample.seq <= self.boots[-1].newest:
                # The count started again
                self.boots.append(Boot(0))
                self.restarts.append((len(self.boots) - 1, self.reason or "unknown"))
            boot = self.boots[-1]
            boot.missing.update(range(boot.newest + 1, sample.seq))
            boot.newest = sample.seq
            boot.samples[sample.seq] = sample
            return sample
        return None

    def add_event(self, boot, ms, note):
        self.events.append((boot, ms, note))

    def load(self, path):
        with open(path, encoding="latin1") as log:
            for line in log:
                if line.startswith("# POSTED "):
                    _, _, boot, ms, note = line.rstrip("\n").split(" ", 4)
                    self.add_event(int(boot), int(ms), note)
                    continue
                fields = parse(line)
                if fields:
                    self.add(fields)


class Link:
    """Connection to the Pico; everything received also goes to a log file."""

    def __init__(self, port, log_path, patience_s=0.0):
        self.port = port
        self.patience_s = patience_s  # how long to wait for a lost connection
        os.makedirs(os.path.dirname(log_path) or ".", exist_ok=True)
        self.log_path = log_path
        # Line by line, so that `analyze` can read it while recording
        self.log = open(log_path, "x", encoding="latin1", buffering=1)
        self.recording = Recording()
        self.pending = b""
        self.backlog = []  # received while waiting for something else
        self.damaged = 0
        self.asked_at = 0.0
        self.missing_then = 0
        self.allowed_at = 0.0
        self.was_hands_free = False

    def send(self, text):
        self.port.write(f"{text}*{checksum(text):02X}\n".encode("latin1"))

    def note(self, text):
        for line in text.splitlines():
            self.log.write(f"# {line}\n")
        self.log.flush()

    def say(self, text=""):
        print(text, flush=True)
        self.note(text)

    def ask_for_missing(self):
        """Requests lost records again, one run of them at a time."""
        if not self.recording.boots:
            return
        missing = self.recording.boots[-1].missing
        now = time.monotonic()
        if len(missing) != self.missing_then:
            # Some arrived: only ask again once that stops
            progress = len(missing) < self.missing_then
            self.missing_then = len(missing)
            if progress:
                self.asked_at = now
        if missing and now - self.asked_at > 0.5:
            first = min(missing)
            count = 1
            while count < 400 and first + count in missing:
                count += 1
            self.send(f"R,{first},{count}")
            self.asked_at = now

    def poll(self):
        """Waits briefly; returns new live samples and other events."""
        self.pending += self.port.read()
        *lines, self.pending = self.pending.split(b"\n")
        result = []
        for raw in lines:
            text = raw.decode("latin1").strip()
            self.log.write(text + "\n")
            fields = parse(text)
            if fields is None:
                self.damaged += text.startswith(("D,", "B,", "S,", "E,", "N,"))
                continue
            restarts = len(self.recording.restarts)
            sample = self.recording.add(fields)
            if len(self.recording.restarts) > restarts:
                self.say(f"!! The Pico RESTARTED, reason: {self.recording.restarts[-1][1]}")
                result.append(["RESTART"])
            if sample:
                result.append(sample)
            elif fields[0] not in "DBG":
                result.append(fields)
        self.ask_for_missing()
        return result

    def samples(self, idle=False):
        """Endless stream of live samples and events, with None now and then
        if idle is set. Fails if the connection stays silent."""
        heard = tried = time.monotonic()
        lost = False
        while True:
            got, self.backlog = self.backlog, []
            got += self.poll()
            now = time.monotonic()
            if got:
                if lost:
                    self.say(f"   connection is back after {now - heard:.0f} s")
                heard = tried = now
                lost = False
            elif now - tried > 3:
                if not lost and self.patience_s:
                    self.say("   no data from the Pico, waiting for it ...")
                lost = True
                if now - heard > 3 + self.patience_s:
                    raise Abort("no data from the Pico")
                self.port.reopen()
                tried = time.monotonic()
            # What the caller does not take stays for the next one
            self.backlog = got
            while self.backlog:
                item = self.backlog.pop(0)
                if item == ["RESTART"] and not idle:
                    raise Abort("the Pico restarted during the test: check its supply")
                yield item
            if idle:
                yield None

    def between(self, first, last):
        """Samples first..last of the current boot, after fetching missing ones."""
        boot = self.recording.boots[-1]
        deadline = time.monotonic() + 8
        while any(first <= s <= last for s in boot.missing) and time.monotonic() < deadline:
            self.backlog += self.poll()
        return [boot.samples[s] for s in range(first, last + 1) if s in boot.samples]

    def identify(self):
        for _ in range(16):
            self.send("V")
            deadline = time.monotonic() + 0.5
            while time.monotonic() < deadline:
                for item in self.poll():
                    if not isinstance(item, Sample) and item[:2] == ["I", "drive_test"]:
                        if item[2] != "4":
                            raise Abort(f"unknown firmware protocol {item[2]}, "
                                        "flash the current test firmware")
                        if item[3] != "1":
                            self.say("WARNING: pulse read-back is not available")
                        self.note(f"last start of the Pico: {item[4]}")
                        return
        raise Abort("no answer. Is the test firmware flashed, are TX/RX the right way "
                    "round, is the probe's UART at 115200 baud?")

    def collect(self, ms):
        """Samples of the next ms milliseconds, by the Pico's clock."""
        first = None
        for item in self.samples():
            if isinstance(item, Sample):
                first = first or item
                if item.ms - first.ms >= ms:
                    return self.between(first.seq, item.seq)

    def wait_button(self, mask, previous=0xFFFF):
        """Waits for a press of one of the buttons in mask, that was not
        already pressed in previous."""
        for item in self.samples():
            if isinstance(item, Sample):
                pressed = item.buttons & ~previous & mask
                previous = item.buttons
                if pressed:
                    return pressed

    def allow_hands_free(self, text="H,1"):
        """Has to be repeated at least once per second."""
        if time.monotonic() - self.allowed_at > 0.3:
            self.send(text)
            self.allowed_at = time.monotonic()

    def wait_ready(self, rest_ms, hands_free=False):
        """Armed, triggers released, output neutral for rest_ms, and L1 held
        or hands-free trials allowed."""
        since = None
        told = None
        for item in self.samples():
            if not isinstance(item, Sample):
                continue
            if hands_free and item.flags & STOPPED:
                if self.was_hands_free:
                    raise Abort("stopped from the controller")
                self.allow_hands_free("H,0")  # left over from an earlier run
            if not item.flags & FRESH:
                need = "waiting for the controller (press the PS button)"
            elif not item.flags & ARMED:
                need = "arm: press L2 and R2 fully, then release both"
            elif item.l2 > 30 or item.r2 > 30:
                need = "release L2 and R2"
            elif hands_free:
                need = None
                self.was_hands_free |= bool(item.flags & HANDS_FREE)
                self.allow_hands_free()
            elif not item.buttons & L1:
                need = "hold L1"
            else:
                need = None
            if item.throttle != 0 or since is None:
                since = item.ms
            if need is None and item.ms - since >= rest_ms and (
                    not hands_free or item.flags & HANDS_FREE):
                return
            if need and need != told:
                print(f"    ... {need}", flush=True)
                told = need


# ---------------------------------------------------------------- checks

def check_link(samples):
    """Problems with the report stream, and a summary."""
    problems = []
    reports = sum(s.reports for s in samples)
    span = max(1, samples[-1].ms - samples[0].ms)
    gap = max(s.gap_us for s in samples)
    lost = sum(s.lost for s in samples)
    repeated = sum(s.repeated for s in samples)
    # The longest silence may still be going on at the end
    stale = sum(1 for s in samples if not s.flags & FRESH)

    if reports == 0:
        return ["no controller reports"], "no reports"
    if stale or gap > STALE_US:
        problems.append(f"input went stale ({stale} loops, longest gap {gap / 1000:.0f} ms)")
    elif gap > GAP_WARN_US:
        problems.append(f"gap of {gap / 1000:.0f} ms between reports")
    if repeated > reports / 2:
        counter = "controller has no usable report counter"
    else:
        counter = f"{lost} lost"
        if lost > reports / 50:
            problems.append(f"{lost} of {lost + reports} reports lost")
    return problems, (f"{reports * 1000 / span:.0f} reports/s, longest gap "
                      f"{gap / 1000:.1f} ms, {counter}")


def check_output(samples):
    """Problems with the pulses measured on the throttle pin, and a summary."""
    problems = []
    pulses = sum(s.pulses for s in samples)
    width = sum(s.bad_width for s in samples)
    period = sum(s.bad_period for s in samples)
    dropped = sum(s.dropped for s in samples)
    span = samples[-1].ms - samples[0].ms
    missing = sum(b.seq - a.seq - 1 for a, b in zip(samples, samples[1:]))

    if width:
        problems.append(f"{width} pulses with a width that was not commanded")
    if period:
        problems.append(f"{period} pulses with irregular spacing")
    if dropped:
        problems.append(f"{dropped} measurement overruns")
    if pulses == 0:
        problems.append("no pulses on the throttle pin")
    elif not missing:
        # The first sample's pulses came before its timestamp
        counted = pulses - samples[0].pulses
        expected = span / PERIOD_MS
        if abs(counted - expected) > 4:
            problems.append(f"{counted} pulses instead of {expected:.0f}")
    measured = [s for s in samples if s.pulses]
    summary = f"{pulses} pulses"
    if measured:
        summary += (f", {min(s.pmin for s in measured) / 10:.0f}.."
                    f"{max(s.pmax for s in measured) / 10:.0f} us")
    return problems, summary


def check_mapping(samples):
    """In manual driving without ramp, output must follow the triggers exactly."""
    wrong = 0
    for s in samples:
        if s.flags & TRIAL or s.flags & RAMP or not s.flags & MANUAL:
            continue
        expected = throttle_for(s.l2, s.r2) if s.flags & ARMED and s.flags & FRESH else 0
        wrong += s.throttle != expected
    return [f"{wrong} loops where the output did not match the triggers"] if wrong else []


def reversals(samples, strong=100):
    """(start, end, both_ms) of trigger direction changes, in samples order."""
    result = []
    last = None
    both = 0
    for s in samples:
        d = s.r2 - s.l2
        if s.l2 > 20 and s.r2 > 20:
            both += 20
        if abs(d) >= strong:
            if last and (last.r2 - last.l2 > 0) != (d > 0):
                result.append((last, s, both))
            last = s
            both = 0
    return result


# ---------------------------------------------------------------- input test

def input_phases():
    def released(ss):
        out = []
        for name in ("l2", "r2"):
            high = max(getattr(s, name + "hi") for s in ss)
            if high:
                out.append(f"{name.upper()} reads up to {high} while released")
        low, high = min(s.rxlo for s in ss), max(s.rxhi for s in ss)
        if low < 124 or high > 132:
            out.append(f"stick rests at {low}..{high}, leaves the 124..132 dead zone")
        return out

    def held(name, other):
        def check(ss):
            out = []
            low = min(getattr(s, name + "lo") for s in ss)
            high = max(getattr(s, other + "hi") for s in ss)
            if low < 250:
                out.append(f"{name.upper()} dropped to {low} while held")
            if high:
                out.append(f"{other.upper()} reads up to {high} while released")
            return out
        return check

    def stick(right):
        def check(ss):
            low, high = min(s.rxlo for s in ss), max(s.rxhi for s in ss)
            if (low < 250) if right else (high > 5):
                return [f"stick reads {low}..{high} while held at the end"]
            return []
        return check

    def sweep(ss):
        jump = max(max(s.r2hi - s.r2lo for s in ss),
                   max(abs(b.r2 - a.r2) for a, b in zip(ss, ss[1:])))
        out = []
        if jump > 60:
            out.append(f"R2 jumped by {jump} within 20 ms during a slow sweep")
        if max(s.r2hi for s in ss) < 250 or min(s.r2lo for s in ss) > 0:
            out.append("R2 did not cover its full range")
        return out

    def rapid(ss):
        return [] if len(reversals(ss)) >= 4 else ["fewer than 4 full direction changes seen"]

    return [
        ("rest", "put the controller down, touch nothing", 8000, released),
        ("hold R2", "press R2 fully and keep it there", 6000, held("r2", "l2")),
        ("hold L2", "press L2 fully and keep it there", 6000, held("l2", "r2")),
        ("stick left", "hold the right stick fully left", 3000, stick(False)),
        ("stick right", "hold the right stick fully right", 3000, stick(True)),
        ("sweep", "press R2 slowly all the way and release it slowly, repeat", 10000, sweep),
        ("rapid", "alternate R2/L2 the way that makes the motor stick", 12000, rapid),
    ]


def run_input(link, args):
    link.say("Controller test. The motor output stays at neutral throughout.")
    failed = 0
    for name, what, ms, check in input_phases():
        print(f"\n[{name}] {what}.\n    Press Cross; recording starts 2.5 s later.", flush=True)
        link.wait_button(CROSS)
        link.collect(2500)
        print(f"    recording {ms // 1000} s ...", flush=True)
        link.note(f"PHASE {name}")
        samples = link.collect(ms)
        problems, summary = check_link(samples)
        problems += check(samples)
        pin_problems, pin_summary = check_output(samples)
        problems += [f"throttle pin: {p}" for p in pin_problems]
        failed += bool(problems)
        link.say(f"    {'FAIL' if problems else 'PASS'}  {summary}; throttle pin {pin_summary}")
        for problem in problems:
            link.say(f"          {problem}")
        if name == "rapid":
            changes = reversals(samples)
            if changes:
                times = sorted(b.ms - a.ms for a, b, _ in changes)
                link.say(f"          {len(changes)} direction changes, taking {times[0]}.."
                         f"{times[-1]} ms; both triggers pressed for up to "
                         f"{max(c[2] for c in changes)} ms")

    link.say("\nRESULT: " + (f"{failed} phase(s) failed" if failed else
             "controller and radio link behaved consistently in this session"))
    return 1 if failed else 0


# ---------------------------------------------------------------- stress test

Trial = namedtuple("Trial", "first pct gap retap ramp single", defaults=(False,))


def trial_phases(trial, leg_ms):
    """(sign, ms) of each phase, + = R2 side."""
    way = 1 if trial.first == "F" else -1
    phases = [(way, leg_ms)]
    if not trial.single:
        phases += [(0, trial.gap), (-way, leg_ms)]
        if trial.retap:
            phases += [(0, trial.retap), (-way, leg_ms)]
    return phases


ANSWERS = {CROSS: "ok", SQUARE: "STUCK", CIRCLE: "no start"}


class Stress:
    hands_free = False

    def __init__(self, link, args):
        self.link = link
        self.args = args
        self.next_id = 1
        self.signal_faults = 0

    def run_once(self, trial):
        """Runs a trial. Returns the samples taken while it ran."""
        link, args = self.link, self.args
        amp = round(trial.pct * 255 / 100)
        phases = trial_phases(trial, args.leg_ms)
        expected = sum(-(-ms // LOOP_MS) for _, ms in phases)
        failures = 0
        while True:
            link.wait_ready(args.rest_ms, self.hands_free)
            self.before_trial(sum(ms for _, ms in phases) / 1000)
            trial_id = self.next_id
            self.next_id += 1
            link.send(f"T,{trial_id},{trial.first},{amp},{args.leg_ms},{trial.gap},"
                      f"{amp},{0 if trial.single else args.leg_ms},{trial.retap},{trial.ramp}")
            first = link.recording.boots[-1].newest + 1
            running = False
            reason = "no reaction to the command"
            sent = time.monotonic()
            for item in link.samples():
                if self.hands_free:
                    link.allow_hands_free()
                if not isinstance(item, Sample):
                    if item[0] in ("E", "N") and item[1] == str(trial_id):
                        reason = item[2]
                        if item[0] == "N":
                            break
                elif item.flags & TRIAL:
                    running = True
                elif running or time.monotonic() - sent > 2:
                    break
            last = link.recording.boots[-1].newest
            samples = [s for s in link.between(first, last) if s.flags & TRIAL]
            if len(samples) == expected:
                return samples
            if reason == "controller":
                raise Abort("stopped from the controller")
            failures += 1
            if self.hands_free and failures == 5:
                raise Abort(f"the trial does not complete: {reason}")
            print(f"    trial did not complete: {reason}, repeating it", flush=True)

    def before_trial(self, seconds):
        pass

    def signal_problems(self, trial, samples):
        """Was the signal at the pin what the trial asked for?"""
        problems, _ = check_output(samples)
        amp = round(trial.pct * 255 / 100)
        # + on the R2 side is a shorter pulse
        for way in sorted({way for way, _ in trial_phases(trial, 1) if way}):
            sign = -way
            wanted = sign * abs(throttle_for(amp, 0))
            reached = [s.throttle for s in samples if s.throttle * sign > 0]
            if not trial.ramp and set(reached) != {wanted}:
                problems.append("commanded throttle is wrong")
            for i, s in enumerate(samples):
                # The first loops of a leg still contain older pulses
                if i < 2 or any(p.throttle != wanted for p in samples[i - 2:i + 1]):
                    continue
                if s.pulses and max(abs(v / 10 - (NEUTRAL_US + TICK_US * wanted))
                                    for v in (s.pmin, s.pmax)) > 2:
                    problems.append("measured pulse width is wrong")
                    break
        return problems

    def describe(self, trial):
        names = {"F": "R2 -> L2", "R": "L2 -> R2"}
        text = f"  {trial.pct:3d}%  {names[trial.first][:2 if trial.single else None]}"
        if trial.gap:
            text += f"  neutral {trial.gap} ms"
        if trial.retap:
            text += f"  second press after {trial.retap} ms"
        if trial.ramp:
            text += f"  ramp {trial.ramp} ms"
        return text

    def ask(self, trial, label=""):
        text = self.describe(trial)
        samples = self.run_once(trial)
        problems = self.signal_problems(trial, samples)
        self.signal_faults += bool(problems)
        question = "last direction ran?" if not trial.retap else "ran on the SECOND press?"
        print(f"{text}: {question} Cross = yes, Square = stuck, "
              "Circle = motor never moved", flush=True)
        answer = ANSWERS[self.link.wait_button(CROSS | SQUARE | CIRCLE, samples[-1].buttons)]
        self.link.say(f"{text}: {answer:8s} signal "
                      f"{'FAULT: ' + '; '.join(problems) if problems else 'ok'}{label}")
        return answer

    def summary(self):
        pass

    def rate(self, trial, count):
        answers = [self.ask(trial) for _ in range(count)]
        return answers.count("STUCK"), answers.count("ok")

    def escalate(self):
        """Raises the amplitude until the motor sticks repeatably."""
        args = self.args
        firsts = "FR" if args.first == "both" else args.first
        for pct in range(args.start, args.max + 1, args.step):
            for first in firsts:
                trial = Trial(first, pct, 0, 0, 0)
                for _ in range(args.repeats):
                    if self.ask(trial) != "STUCK":
                        continue
                    self.link.say("  stuck, repeating 3 times to confirm")
                    stuck, _ = self.rate(trial, 3)
                    self.link.say(f"  => stuck {stuck + 1} of 4 times")
                    if stuck >= 2:
                        return trial
        return None

    def remedies(self, base):
        """At the amplitude that sticks: what makes it work?"""
        self.link.say(f"\nLooking for what helps at {base.pct}% "
                      f"({'R2 -> L2' if base.first == 'F' else 'L2 -> R2'})")
        plans = [("full stop first (1500 ms neutral)", base._replace(gap=1500))]
        plans += [(f"second press after {ms} ms", base._replace(retap=ms)) for ms in (200, 500)]
        plans += [(f"{ms} ms neutral", base._replace(gap=ms)) for ms in (100, 200, 400, 800)]
        plans += [(f"{ms} ms ramp", base._replace(ramp=ms)) for ms in (200, 500, 1000, 2000)]
        table = []
        for name, trial in plans:
            count = self.args.remedy_repeats
            _, ok = self.rate(trial, count)
            table.append((name, ok, count))
        return table


def conclude(table):
    works = {name for name, ok, n in table if ok == n}
    baseline = table[0][0]
    if baseline not in works:
        return ("It does not run reliably even after a full stop, so the direction change is "
                "not the (only) problem. Check the ESC, motor, battery and this amplitude.")
    retap = [n for n in works if n.startswith("second")]
    gaps = [n for n in works if n.endswith("neutral")]
    ramps = [n for n in works if n.endswith("ramp")]
    lines = []
    if retap:
        lines.append("A second press works, as with an ESC that treats the first reverse "
                     "command as a brake.")
    if gaps:
        lines.append(f"A neutral pause helps ({', '.join(n for n, *_ in table if n in gaps)}).")
    if ramps:
        lines.append(f"The ramp helps ({', '.join(n for n, *_ in table if n in ramps)}).")
    if not lines:
        lines.append("Only a full stop helped; try longer pauses or the ESC's settings.")
    return "\n".join(lines)


def run_stress(link, args):
    link.say(f"Direction changes from {args.start}% to {args.max}% throttle. The triggers are "
             "not used;\nhold L1 to let trials run, release it to stop the motor.")
    print("WHEELS OFF THE GROUND.\n", flush=True)
    link.send("M,0")
    return search(link, args, Stress(link, args))


def search(link, args, stress):
    base = stress.escalate()
    if base is None:
        link.say(f"\nRESULT: did not stick repeatably up to {args.max}%. Try a higher --max.")
    else:
        table = stress.remedies(base)
        link.say("\nRESULT: sticks at "
                 f"{base.pct}% without any joystick input, so the joystick is not needed for it.")
        for name, ok, count in table:
            link.say(f"  {name:36s} ran {ok} of {count}")
        link.say(conclude(table))
    stress.summary()
    link.say(f"Trials with a faulty signal at the throttle pin: {stress.signal_faults}")
    return 0


# ---------------------------------------------------------------- bench test

class Bench(Stress):
    """Trials without a person: allowed by the laptop, judged by the scope."""
    hands_free = True

    def __init__(self, link, args, scope):
        super().__init__(link, args)
        self.scope = scope
        self.folder = os.path.splitext(link.log_path)[0]
        os.makedirs(self.folder)
        self.lead_s = 0.15    # from arming the scope to starting the trial
        self.number = 0
        self.ways = {1: None, -1: None}  # rotation seen on the scope per throttle side
        self.reasons = {}

    def before_trial(self, seconds):
        self.scope.arm(self.lead_s + seconds + 0.4)
        self.started = time.monotonic()
        while time.monotonic() - self.started < oscilloscope.PRE_S + self.lead_s:
            self.link.allow_hands_free()
            self.link.backlog += self.link.poll()

    def capture(self):
        """Waits for the scope and reads it, None if it recorded nothing."""
        deadline = self.started + self.scope.window_s + 5
        while self.scope.status() != "STOP":
            if time.monotonic() > deadline:
                self.scope.abandon()
                return None
            self.link.backlog += self.link.poll()
        return self.scope.read()

    def record(self, trial):
        """Runs a trial until the scope caught all of it.
        Returns (capture, legs, problems with the signal)."""
        wanted = [way for way, _ in trial_phases(trial, 1) if way]
        # A long ramp ends before it reaches the full strength
        strength = min(trial.pct, 100 * self.args.leg_ms / trial.ramp) if trial.ramp else trial.pct
        for _ in range(4):
            samples = self.run_once(trial)
            capture = self.capture()
            if capture is None:
                raise Abort("the scope did not trigger: no throttle signal on CH4?")
            legs, problems = oscilloscope.throttle_legs(capture)
            end = len(capture.channels[4][0]) * capture.dt
            if legs and legs[0].start > 0.05 and legs[-1].end < end - 0.02:
                break
            self.lead_s += 0.2
            self.link.say("    the scope missed a part of the trial, repeating it")
        else:
            raise Abort("the scope keeps missing the trials: is CH4 on the throttle signal?")

        problems += self.signal_problems(trial, samples)
        if [1 if leg.percent > 0 else -1 for leg in legs] != wanted:
            problems.append("at the ESC: directions "
                            + " ".join(f"{leg.percent:+.0f}%" for leg in legs))
        elif any(abs(abs(leg.percent) - strength) > 3 for leg in legs):
            problems.append("at the ESC: strength "
                            + " ".join(f"{leg.percent:+.0f}%" for leg in legs))
        self.signal_faults += bool(problems)
        return capture, legs, problems

    def keep(self, capture, trial, result):
        self.number += 1
        capture.info = {"trial": self.describe(trial).strip(), "result": result}
        capture.save(os.path.join(self.folder, f"{self.number:03d}-{trial.pct}{trial.first}-"
                                  f"{result.split(':')[0].replace(' ', '-')}.scope.gz"))

    def ask(self, trial, label=""):
        capture, legs, problems = self.record(trial)
        if not problems and legs:
            blocks = oscilloscope.motor_blocks(capture, legs[0].start)
            verdicts = [oscilloscope.judge_leg(blocks, leg, self.ways[1 if leg.percent > 0 else -1])
                        for leg in legs]
            last = verdicts[-1]
            if last.ran:
                answer, detail = "ok", f"turns after {last.started_ms} ms"
            elif not any(v.ran for v in verdicts):
                answer, detail = "no start", last.why
            else:
                answer, detail = "STUCK", last.why
                self.reasons[last.why] = self.reasons.get(last.why, 0) + 1
        else:
            # Says nothing about the ESC
            answer, detail = "no answer", "; ".join(problems) or "no throttle change at the ESC"
        clipped = oscilloscope.clipped(capture)
        if clipped:
            detail += f" (CH{clipped[0]} is cut off, use a higher --cells)"
        self.keep(capture, trial, f"{answer}: {detail}")
        self.link.say(f"{self.describe(trial)}: {answer:8s} {detail}  [{self.number:03d}]{label}")
        return answer

    def check(self):
        """One direction at a time: is everything connected, from which
        strength does the motor turn, and which way?"""
        self.link.say("Check: each direction alone, from standstill")
        silent_before = []
        for first, way in (("F", 1), ("R", -1)):
            for pct in range(self.args.start, self.args.max + 1, 5):
                trial = Trial(first, pct, 0, 0, 0, True)
                capture, legs, problems = self.record(trial)
                if problems:
                    self.keep(capture, trial, "FAULT: " + "; ".join(problems))
                    raise Abort("signal FAULT: " + "; ".join(problems))
                blocks = oscilloscope.motor_blocks(capture, legs[0].start)
                verdict = oscilloscope.judge_leg(blocks, legs[0], None)
                result = (f"turns {verdict.why} after {verdict.started_ms} ms" if verdict.ran
                          else f"no start: {verdict.why}")
                self.keep(capture, trial, result)
                self.link.say(f"{self.describe(trial)}: {result}  [{self.number:03d}]")
                silent = oscilloscope.silent_phases(capture, legs[0])
                if silent and (verdict.ran or silent == silent_before):
                    raise Abort(f"nothing on CH{silent[0]} while the other phases switch: its probe "
                                "is off, or this motor wire has no contact")
                silent_before = silent
                if verdict.ran:
                    self.ways[way] = verdict.why
                    break
            else:
                self.link.say(f"  it does not start on the {'R2' if way > 0 else 'L2'} side "
                              f"up to {self.args.max}%")
        if self.ways[1] is None and self.ways[-1] is None:
            raise Abort("the motor never turned. Is the ESC on, are CH1-CH3 on the motor phases?")
        if self.ways[1] == self.ways[-1]:
            raise Abort("both throttle directions turn the motor the same way")
        other = {"+": "-", "-": "+"}
        for way in (1, -1):
            self.ways[way] = self.ways[way] or other[self.ways[-way]]

    def summary(self):
        if self.reasons:
            self.link.say("What the scope showed when the motor was stuck:")
            for why, count in sorted(self.reasons.items(), key=lambda item: -item[1]):
                self.link.say(f"  {count:3d} x {why}")
            most = max(self.reasons, key=self.reasons.get)
            if most == oscilloscope.WHY["off"]:
                self.link.say("  That fits an ESC that takes the first reverse command as a brake.")
            elif most == oscilloscope.WHY["driven"]:
                self.link.say("  The ESC does try, so it is not waiting for a second press. It looks "
                              "like a\n  sensorless ESC that cannot catch the motor.")
        self.link.say(f"Scope recordings: {self.folder}")


def run_bench(link, args):
    print("WHEELS OFF THE GROUND. The motor starts by itself once the controller is armed.\n"
          "Any button or trigger on the controller stops it.\n", flush=True)
    scope = oscilloscope.Scope(args.scope)
    link.say(f"Scope: {scope.model}")
    scope.save_settings()
    link.note(f"scope settings before: {scope.saved}")
    try:
        scope.setup(args.cells, args.probe)
        link.send("M,0")
        bench = Bench(link, args, scope)
        bench.check()
        if args.check:
            bench.summary()
            return 0
        link.say(f"\nDirection changes from {args.start}% to {args.max}%")
        return search(link, args, bench)
    finally:
        # The motor first, the scope can take a while
        link.send("X")
        link.send("H,0")
        try:
            for problem in scope.restore_settings():
                link.say(f"scope setting not restored: {problem}")
        except oscilloscope.ScopeError as error:
            link.say(f"scope settings not restored: {error}")


# ---------------------------------------------------------------- log / analyze

Reversal = namedtuple("Reversal", "ms neutral_ms before after lasted_ms")


def throttle_percent(ticks):
    """Positive on the R2 side."""
    return round(-ticks * 100 / FULL_TICKS)


def find_reversals(samples):
    """Direction changes of the throttle, with the neutral time in between."""
    legs = []  # [first sample, last sample, peak]
    for s in samples:
        if abs(s.throttle) < MOVING_TICKS:
            continue
        if legs and (legs[-1][0].throttle > 0) == (s.throttle > 0) and s.ms - legs[-1][1].ms <= 100:
            legs[-1][1] = s
            legs[-1][2] = max(legs[-1][2], s.throttle, key=abs)
        else:
            legs.append([s, s, s.throttle])
    return [Reversal(b[0].ms, b[0].ms - a[1].ms - LOOP_MS, throttle_percent(a[2]),
                     throttle_percent(b[2]), b[1].ms - b[0].ms + LOOP_MS)
            for a, b in zip(legs, legs[1:]) if (a[0].throttle > 0) != (b[0].throttle > 0)]


def all_events(recording):
    """Typed notes and Square presses, as (boot, ms, note)."""
    events = list(recording.events)
    for index, boot in enumerate(recording.boots):
        samples = boot.in_order()
        events += [(index, b.ms, "Square") for a, b in zip(samples, samples[1:])
                   if b.buttons & ~a.buttons & SQUARE]
    return sorted(events)


def judge(samples, event_ms):
    """What the recording says about the time before an event: from shortly
    before the last direction change, if there was one."""
    lines = []
    earlier = [r for r in find_reversals(samples) if r.ms <= event_ms]
    since = earlier[-1].ms - earlier[-1].neutral_ms - 1000 if earlier else samples[0].ms
    samples = [s for s in samples if since <= s.ms <= event_ms] or samples
    link_problems, link_summary = check_link(samples)
    pin_problems, pin_summary = check_output(samples)
    map_problems = check_mapping(samples)
    lines.append(f"controller:     {'; '.join(link_problems) or 'ok'}  ({link_summary})")
    lines.append(f"firmware:       {'; '.join(map_problems) or 'output follows the triggers'}")
    lines.append(f"throttle pin:   {'; '.join(pin_problems) or 'ok'}  ({pin_summary})")
    gone = samples[-1].seq - samples[0].seq + 1 - len(samples)
    if gone:
        lines.append(f"recording:      {gone * LOOP_MS} ms missing")
    disarmed = [s for s in samples if not s.flags & ARMED]
    if disarmed:
        lines.append("armed:          NO, the output was forced to neutral")

    if earlier:
        r = earlier[-1]
        lines.append(f"last reversal:  {r.before:+d}% -> {r.after:+d}% after {r.neutral_ms} ms neutral, "
                     f"{(event_ms - r.ms) / 1000:.1f} s before the event")
    else:
        lines.append("last reversal:  none in this window")

    if disarmed or link_problems:
        verdict = "the controller or the radio link is a suspect"
    elif map_problems or pin_problems:
        verdict = "the Pico's output is a suspect"
    elif gone:
        verdict = "incomplete recording, no conclusion"
    elif earlier:
        verdict = "the Pico sent a correct signal: look at the ESC, its supply, the wiring"
    else:
        verdict = "signal correct, but no direction change here"
    lines.append(f"=> {verdict}")
    return lines


def event_table(samples, event_ms):
    lines = ["   t[ms]   L2       R2       throttle  pulse[us]      reports  gap[ms]  notes"]
    for s in samples:
        def span(now, low, high):
            return f"{now}" if low == high == now else f"{now}({low}-{high})"
        notes = [name for flag, name in ((ARMED, "disarmed"), (FRESH, "stale")) if not s.flags & flag]
        notes += ["ramp"] if s.flags & RAMP else []
        notes += [f"{name}={value}" for name, value in (
            ("lost", s.lost), ("BAD-WIDTH", s.bad_width), ("BAD-PERIOD", s.bad_period)) if value]
        pulse = f"{s.pmin / 10:.0f}-{s.pmax / 10:.0f}" if s.pulses else "none"
        lines.append(f"{s.ms - event_ms:+8d}   {span(s.l2, s.l2lo, s.l2hi):8s} {span(s.r2, s.r2lo, s.r2hi):8s} "
                     f"{throttle_percent(s.throttle):+5d}%    {pulse:13s}  {s.reports:4d}   "
                     f"{s.gap_us / 1000:7.1f}  {' '.join(notes)}")
    return lines


def report_event(recording, number, event, table):
    boot, ms, note = event
    out = [f"EVENT {number}: {note}, {ms / 1000:.1f} s after start {boot + 1} of the Pico"]
    samples = [s for s in recording.boots[boot].in_order()
               if ms - BEFORE_MS <= s.ms <= ms + AFTER_MS] if boot < len(recording.boots) else []
    if not samples:
        return out + ["  no samples around it"]
    out += ["  " + line for line in judge(samples, ms)]
    return out + event_table(samples, ms) if table else out


def report(recording, say):
    events = all_events(recording)
    for index, reason in recording.restarts:
        say(f"The Pico restarted (start {index + 1}), reason: {reason}")
    for index, boot in enumerate(recording.boots):
        samples = boot.in_order()
        lost = len(boot.missing) * LOOP_MS / 1000
        say(f"Start {index + 1}: {(samples[-1].ms - samples[0].ms) / 1000:.0f} s recorded"
            + (f", {lost:.1f} s lost" if lost else ", complete"))
    for number, event in enumerate(events, 1):
        say("\n" + "\n".join(report_event(recording, number, event, False)))

    # What do the direction changes with an event have in common?
    say("\nAll direction changes (* = followed by an event within 5 s):")
    marked, unmarked = [], []
    for index, boot in enumerate(recording.boots):
        changes = find_reversals(boot.in_order())
        hit = set()
        for event_boot, ms, _ in events:
            earlier = [r for r in changes if event_boot == index and 0 <= ms - r.ms <= BEFORE_MS]
            hit.update(earlier[-1:])
        for r in changes:
            (marked if r in hit else unmarked).append(r)
            say(f"  {'*' if r in hit else ' '} start {index + 1} {r.ms / 1000:8.1f} s  {r.before:+4d}% -> {r.after:+4d}%"
                f"  neutral {r.neutral_ms:5d} ms  held {r.lasted_ms} ms")
    if not marked and not unmarked:
        say("  none")
    for name, group in (("with an event", marked), ("without", unmarked)):
        if group:
            to_l2 = sum(r.after < 0 for r in group)
            pauses = sorted(r.neutral_ms for r in group)
            strength = sorted(abs(r.after) for r in group)
            say(f"  {name}: {len(group)}, {to_l2} of them towards L2; neutral {pauses[0]}..{pauses[-1]} ms; "
                f"strength {strength[0]}..{strength[-1]}%")


def run_log(link, args):
    link.say("Recording. The triggers DRIVE THE MOTOR now (arm: L2+R2 fully, then release).\n"
             "When the motor is stuck, press Square, or type a note here and press Enter.\n"
             "Triangle switches the throttle ramp (it starts OFF). Ctrl-C ends the recording.")
    typed = queue.Queue()
    threading.Thread(target=lambda: [typed.put(line.strip()) for line in sys.stdin],
                     daemon=True).start()
    recording = link.recording
    asked = 0.0
    previous = None
    try:
        for item in link.samples(idle=True):
            if isinstance(item, Sample):
                # Also after a restart of the Pico
                if not item.flags & MANUAL and time.monotonic() - asked > 1:
                    link.send("M,1")
                    asked = time.monotonic()
                if previous and item.buttons & ~previous.buttons & SQUARE:
                    print(f"\a** event: Square, at {item.ms / 1000:.1f} s", flush=True)
                previous = item
            while previous and not typed.empty():
                note = typed.get() or "Enter"
                event = (len(recording.boots) - 1, previous.ms, note)
                recording.add_event(*event)
                link.note(f"POSTED {event[0]} {event[1]} {note}")
                print(f"\a** event: {note}, at {previous.ms / 1000:.1f} s", flush=True)
    except KeyboardInterrupt:
        print("\nFetching what is missing ...", flush=True)
    link.send("M,0")
    if recording.boots:
        boot = recording.boots[-1]
        link.between(boot.first, boot.newest)
        report(recording, link.say)
        for number, event in enumerate(all_events(recording), 1):
            path = f"{os.path.splitext(link.log_path)[0]}-event{number}.txt"
            with open(path, "x", encoding="utf-8") as out:
                out.write("\n".join(report_event(recording, number, event, True)) + "\n")
            print(f"Event {number}: {path}")
    return 0


def run_analyze(args):
    recording = Recording()
    recording.load(args.file)
    if not recording.boots:
        print("no samples in this file")
        return 1
    if args.event is None:
        report(recording, print)
        return 0
    events = all_events(recording)
    if not 1 <= args.event <= len(events):
        print(f"there are {len(events)} events")
        return 1
    print("\n".join(report_event(recording, args.event, events[args.event - 1], True)))
    return 0


def percent(text):
    value = int(text)
    if not 1 <= value <= 100:
        raise argparse.ArgumentTypeError("must be 1..100")
    return value


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    commands = parser.add_subparsers(dest="command", required=True)
    for name in ("input", "stress", "bench", "log"):
        sub = commands.add_parser(name)
        where = sub.add_mutually_exclusive_group(required=True)
        where.add_argument("--egs", metavar="ADDRESS",
                           help="IP address of the EGS probe (its UART is on port 4442)")
        where.add_argument("--port", help="or a serial port, best from /dev/serial/by-id/")
        sub.add_argument("--log", help="log file (default: logs/<time>-<command>.log)")
        if name == "bench":
            sub.add_argument("--scope", required=True, metavar="ADDRESS",
                             help="IP address of the scope")
            sub.add_argument("--cells", type=int, default=2,
                             help="cells of the car's battery, sets the voltage range (2)")
            sub.add_argument("--probe", type=float, default=10, help="probe ratio (10)")
            sub.add_argument("--check", action="store_true",
                             help="only check the connections and each direction alone")
        if name in ("stress", "bench"):
            sub.add_argument("--start", type=percent, default=10, help="first throttle %% (10)")
            sub.add_argument("--step", type=percent, default=5, help="increase in %% (5)")
            sub.add_argument("--max", type=percent, default=50, help="last throttle %% (50)")
            sub.add_argument("--repeats", type=int, default=2, help="trials per step (2)")
            sub.add_argument("--remedy-repeats", type=int, default=2)
            sub.add_argument("--first", choices=["F", "R", "both"], default="both",
                             help="first direction: F = R2 side, R = L2 side")
            sub.add_argument("--leg-ms", type=int, default=800 if name == "stress" else 600,
                             help="time per direction, up to 3000 (%(default)s)")
            sub.add_argument("--rest-ms", type=int, default=1500,
                             help="neutral before each trial (1500)")
    sub = commands.add_parser("analyze")
    sub.add_argument("file")
    sub.add_argument("--event", type=int, help="print every sample around this event")
    sub = commands.add_parser("wave")
    sub.add_argument("file")
    args = parser.parse_args()

    if args.command == "analyze":
        return run_analyze(args)
    if args.command == "wave":
        print("\n".join(oscilloscope.timeline(oscilloscope.Capture.load(args.file))))
        return 0
    if args.command == "stress" and not 100 <= args.leg_ms <= 3000:
        parser.error("--leg-ms must be 100..3000")
    if args.command == "bench" and not 200 <= args.leg_ms <= 3000:
        parser.error("--leg-ms must be 200..3000")

    # Stop the motor and restore the scope also when ended by another program
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    path = args.log or os.path.join(root, "logs", f"{time.strftime('%Y%m%d-%H%M%S')}-{args.command}.log")
    try:
        port = EgsPort(args.egs) if args.egs else SerialPort(args.port)
    except OSError as error:
        print(f"cannot connect: {error}")
        return 2
    # While driving, wait for the car to come back into range
    patience = {"log": float("inf")}.get(args.command, 30.0 if args.egs else 0.0)
    link = Link(port, path, patience)
    try:
        link.identify()
        link.send("H,0")  # forget an earlier stop from the controller
        return {"input": run_input, "stress": run_stress, "bench": run_bench,
                "log": run_log}[args.command](link, args)
    except (Abort, oscilloscope.ScopeError) as error:
        link.say(f"ABORTED: {error}")
        return 2
    except KeyboardInterrupt:
        link.say("Stopped")
        return 130
    finally:
        # Stop a running trial and leave the triggers disconnected
        link.send("X")
        link.send("M,0")
        link.send("H,0")
        link.note(f"damaged lines: {link.damaged}")
        link.log.close()
        print(f"Log: {link.log_path}")


if __name__ == "__main__":
    sys.exit(main())
