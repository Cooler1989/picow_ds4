# SPDX-License-Identifier: BSD-3-Clause
"""RIGOL MSO5000 scope on the three motor phases and the throttle signal.

CH1..CH3 = motor phases, CH4 = throttle signal at the ESC, all against battery
negative. Used by drive_test.py, see docs/drive-test.md.

The rules for talking to the scope come from ~/projects/mso5072: one message at
a time and always with a reply, memory reads in BYTE format and only while the
scope is stopped.
"""

import gzip
import json
import math
import socket
import time
from collections import namedtuple

PHASES, THROTTLE = (1, 2, 3), 4
DEPTH = 1_000_000
PRE_S = 0.1             # recorded before the trigger
THROTTLE_LEVEL = 1.5    # V, between low and high of the throttle signal

NEUTRAL_US, TICK_US, FULL_TICKS, PERIOD_US = 1497.6, 1.6, 308, 9678.4

WINDOW_S = 100e-6       # phase voltages are averaged over this
BLOCK_S = 0.04          # and the rotation is judged over this
VECTOR_MIN = 0.25       # V between the phases that counts as a signal
ACTIVITY_MIN = 1.5      # V peak to peak that counts as switching
MIN_STEPS = 3           # commutation steps per block that count as turning


class ScopeError(Exception):
    pass


class Capture:
    """Raw samples of all channels: bytes and (V per code, code of 0 V)."""

    def __init__(self, dt, channels, info=None):
        self.dt = dt
        self.channels = channels
        self.info = info or {}

    def save(self, path):
        head = {"dt": self.dt, "info": self.info,
                "channels": [[c, len(raw), *scale] for c, (raw, scale) in self.channels.items()]}
        with gzip.open(path, "xb", compresslevel=1) as out:
            out.write(json.dumps(head).encode() + b"\n")
            for raw, _ in self.channels.values():
                out.write(raw)

    @classmethod
    def load(cls, path):
        with gzip.open(path, "rb") as file:
            head = json.loads(file.readline())
            channels = {c: (file.read(size), (gain, zero))
                        for c, size, gain, zero in head["channels"]}
        return cls(head["dt"], channels, head["info"])


class Scope:
    CHANNEL = "PROB COUP BWL INV SCAL OFFS".split()
    OTHER = (":TIM:MODE :TIM:MAIN:SCAL :TIM:MAIN:OFFS :ACQ:TYPE :TRIG:MODE :TRIG:COUP :TRIG:SWE "
             ":TRIG:EDGE:SOUR :TRIG:EDGE:SLOP :TRIG:EDGE:LEV").split()

    def __init__(self, address):
        host, _, port = address.partition(":")
        try:
            self.socket = socket.create_connection((host, int(port or 5555)), timeout=5)
        except OSError as error:
            raise ScopeError(f"cannot connect to the scope at {address}: {error}") from error
        self.socket.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.stream = self.socket.makefile("rb")
        self.saved = None
        self.window_s = None
        idn = self.request("*IDN?").split(",")
        if len(idn) != 4 or not idn[1].startswith("MSO5"):
            raise ScopeError(f"not an MSO5000 scope: {','.join(idn)}")
        self.model = f"{idn[1]}, firmware {idn[3]}"
        while not self.request(":SYST:ERR?").startswith(("0,", "+0,")):
            pass  # left over from somebody else
        if float(self.query(":SYST:RAM?")) < 4:
            raise ScopeError("this scope has no channel 4 (4CH option)")

    def request(self, message):
        try:
            self.socket.sendall(message.encode() + b"\n")
            reply = self.stream.readline()
        except OSError as error:
            raise ScopeError(f"no reply to {message}: {error}") from error
        if not reply.endswith(b"\n"):
            raise ScopeError("the scope closed the connection")
        return reply.decode("latin1").strip()

    def query(self, message):
        reply = self.request(message + ";:SYST:ERR?")
        values, _, error = reply.rpartition(";")
        if not error.startswith(("0,", "+0,")):
            raise ScopeError(f"{message}: {error}")
        return values

    command = query

    def status(self):
        return self.query(":TRIG:STAT?")

    def save_settings(self):
        """Remembers everything setup() changes, except the memory depth."""
        channels = {}
        for c in (*PHASES, THROTTLE):
            on = self.query(f":CHAN{c}:DISP?")
            values = self.query(";".join(f":CHAN{c}:{k}?" for k in self.CHANNEL)).split(";")
            channels[c] = (on, values)
        other = []
        for key in self.OTHER:
            try:
                other.append(self.query(f"{key}?"))
            except ScopeError:
                other.append(None)  # this scope does not know it
        self.saved = (channels, other, self.status() != "STOP")

    def restore_settings(self):
        """Returns what the scope did not take back."""
        channels, other, running = self.saved
        failed = []

        def put(text):
            try:
                self.command(text)
            except ScopeError as error:
                failed.append(str(error))
        put(":RUN")
        for c, (on, values) in channels.items():
            # Ignored for a channel that is off, so switch it off last
            put(f":CHAN{c}:DISP 1")
            for key, value in zip(self.CHANNEL, values):
                put(f":CHAN{c}:{key} {value}")
            put(f":CHAN{c}:DISP {on}")
        for key, value in zip(self.OTHER, other):
            if value is not None:
                put(f"{key} {value}")
        put(":ACQ:MDEP AUTO")
        if not running:
            put(":STOP")
        return failed

    def setup(self, cells, probe):
        """Call save_settings() first."""
        self.command(":RUN")
        # 8 divisions: room for the battery voltage and switching spikes
        scale, offset = (2, -6) if cells <= 2 else (5, -10) if cells <= 4 else (10, -30)
        for c in (*PHASES, THROTTLE):
            v, o = (scale, offset) if c != THROTTLE else (1, -2)
            for part in ("DISP 1", f"PROB {probe:g}", "COUP DC", "INV 0",
                         f"BWL {'20M' if c != THROTTLE else 'OFF'}", f"SCAL {v}", f"OFFS {o}"):
                self.command(f":CHAN{c}:{part}")
            got = float(self.query(f":CHAN{c}:SCAL?"))
            if abs(got - v) > v * 0.01:
                raise ScopeError(f"CH{c} uses {got} V/div instead of {v}")
        if self.saved[1][0] is not None:
            self.command(":TIM:MODE MAIN")
        for part in (":ACQ:TYPE NORM", ":TRIG:MODE EDGE",
                     f":TRIG:EDGE:SOUR CHAN{THROTTLE}", ":TRIG:EDGE:SLOP POS", ":TRIG:COUP DC",
                     f":TRIG:EDGE:LEV {THROTTLE_LEVEL}"):
            self.command(part)

    def arm(self, seconds):
        """Starts a single recording of at least this length."""
        scale = next(s for s in (0.05, 0.1, 0.2, 0.5, 1, 2, 5) if s * 10 >= seconds + PRE_S)
        if self.window_s != scale * 10:
            self.command(":RUN")
            self.command(f":TIM:MAIN:SCAL {scale:g}")
            self.command(f":TIM:MAIN:OFFS {scale * 5 - PRE_S:g}")
            self.command(f":ACQ:MDEP {DEPTH // 1000000}M")
            if abs(float(self.query(":TIM:MAIN:SCAL?")) - scale) > scale * 0.01:
                raise ScopeError(f"the scope did not accept {scale} s/div")
            self.window_s = scale * 10
        self.command(":SING")
        deadline = time.monotonic() + 0.3
        while self.status() == "STOP" and time.monotonic() < deadline:
            time.sleep(0.02)

    def abandon(self):
        self.command(":STOP")

    def read(self):
        """The recording of a stopped scope."""
        channels = {}
        for c in (*PHASES, THROTTLE):
            source, preamble, depth = self.query(
                f":WAV:SOUR CHAN{c};:WAV:MODE RAW;:WAV:FORM BYTE;:WAV:SOUR?;:WAV:PRE?;:ACQ:MDEP?"
            ).split(";")
            fields = [float(v) for v in preamble.split(",")]
            # 1.0000E+06, or 1M according to the manual
            points = int(float(depth.replace("k", "e3").replace("M", "e6")))
            if source != f"CHAN{c}" or fields[:2] != [0, 2]:
                raise ScopeError("the scope did not switch to memory readout")
            raw = b""
            while len(raw) < points:
                start, stop = len(raw) + 1, min(points, len(raw) + 1_000_000)
                window = (f":WAV:STAR 1;:WAV:STOP {stop}" if start == 1 else
                          f":WAV:STOP {stop};:WAV:STAR {start}")
                if self.query(f"{window};:WAV:STAR?;:WAV:STOP?") != f"{start};{stop}":
                    raise ScopeError("the scope reads another part of its memory")
                raw += self.block(stop - start + 1)
            channels[c] = (raw, (fields[7], fields[8] + fields[9]))
        return Capture(fields[4], channels)

    def block(self, size):
        try:
            self.socket.sendall(b":WAV:DATA?\n")
            head = self.stream.read(2)
            if head[:1] != b"#":
                raise ScopeError("no waveform data")
            length = int(self.stream.read(int(head[1:])))
            data = self.stream.read(length)
            self.stream.readline()
        except (OSError, ValueError) as error:
            raise ScopeError(f"reading the waveform failed: {error}") from error
        if length != size or len(data) != size:
            raise ScopeError(f"{len(data)} points instead of {size}")
        return data


# ------------------------------------------------------------ throttle signal

Leg = namedtuple("Leg", "start end percent")  # s; + = R2 side


def throttle_pulses(capture):
    """(rise s, width us) of every complete pulse at the ESC's input."""
    raw, (gain, zero) = capture.channels[THROTTLE]
    code = THROTTLE_LEVEL / gain + zero
    bits = raw.translate(bytes(v > code for v in range(256)))
    pulses = []
    at = bits.find(0)
    while at >= 0:
        rise = bits.find(1, at)
        at = bits.find(0, rise) if rise >= 0 else -1
        if at >= 0:
            pulses.append((rise * capture.dt, (at - rise) * capture.dt * 1e6))
    return pulses


def throttle_legs(capture):
    """Returns (legs, problems): when the ESC was told to run which way."""
    pulses = throttle_pulses(capture)
    if len(pulses) < 10:
        return [], ["no throttle signal on CH4"]
    odd = sum(not 900 < w < 2100 for _, w in pulses)
    gaps = [b[0] - a[0] for a, b in zip(pulses, pulses[1:])]
    irregular = sum(abs(g * 1e6 - PERIOD_US) > 100 for g in gaps)
    problems = []
    if odd or irregular:
        problems.append(f"at the ESC: {odd} pulses of a wrong width, {irregular} irregular gaps")
    # Two samples of tolerance, at least 10 ticks
    tolerance = max(10 * TICK_US, 2.5 * capture.dt * 1e6)
    legs = []
    before = 0
    for at, width in pulses:
        offset = NEUTRAL_US - width
        sign = 0 if abs(offset) < tolerance else 1 if offset > 0 else -1
        percent = offset / TICK_US * 100 / FULL_TICKS
        if sign and sign == before:
            legs[-1] = Leg(legs[-1].start, at + PERIOD_US / 1e6,
                           max(legs[-1].percent, percent, key=abs))
        elif sign:
            legs.append(Leg(at, at + PERIOD_US / 1e6, percent))
        before = sign
    return legs, problems


# --------------------------------------------------------------------- motor

# state: "+" or "-" (turning, in the order CH1-CH2-CH3 or the other way),
# "driven" (voltage on the phases, but no rotation) or "off", which a full
# brake looks like, too: it connects all phases to 0 V
Block = namedtuple("Block", "start state steps_per_s vector activity high")


def motor_blocks(capture, quiet_until):
    """What the motor did, in steps of BLOCK_S. The time up to quiet_until
    serves as zero: nothing may turn in it."""
    phases = [capture.channels[c] for c in PHASES]
    size = max(1, round(WINDOW_S / capture.dt))
    count = min(len(raw) for raw, _ in phases) // size
    means = []
    for raw, (gain, zero) in phases:
        sums = [sum(raw[i * size:(i + 1) * size]) for i in range(count)]
        # Smooth over three windows
        means.append([((sums[max(0, i - 1)] + sums[i] + sums[min(count - 1, i + 1)])
                       / (3 * size) - zero) * gain for i in range(count)])

    # Only voltages between the phases matter, seen as a rotating vector
    alphas = [(2 * a - b - c) / 3 for a, b, c in zip(*means)]
    betas = [(b - c) / math.sqrt(3) for _, b, c in zip(*means)]
    quiet = max(1, min(count, int(quiet_until / capture.dt / size)))
    alpha0, beta0 = sorted(alphas[:quiet])[quiet // 2], sorted(betas[:quiet])[quiet // 2]

    per_block = round(BLOCK_S / (size * capture.dt))
    blocks = []
    sector = None
    for first in range(0, count - per_block + 1, per_block):
        steps = {1: 0, -1: 0}
        length = 0.0
        for i in range(first, first + per_block):
            alpha, beta = alphas[i] - alpha0, betas[i] - beta0
            size_now = math.hypot(alpha, beta)
            length += size_now
            if size_now < VECTOR_MIN:
                continue
            angle = math.degrees(math.atan2(beta, alpha))
            if sector is None:
                sector = round(angle / 60) % 6
            off = (angle - sector * 60 + 180) % 360 - 180
            # Hysteresis: 10 degrees beyond the border between two sectors
            if abs(off) > 40:
                moved = round(off / 60)
                sector = (sector + (moved or int(math.copysign(1, off)))) % 6
                if abs(moved) < 3:  # half a turn could be either way
                    steps[1 if off > 0 else -1] += max(1, abs(moved))
        activity = 0.0
        high = 0.0
        for raw, (gain, zero) in phases:
            ordered = sorted(raw[first * size:(first + per_block) * size:4])
            edge = len(ordered) // 200
            activity = max(activity, (ordered[-1 - edge] - ordered[edge]) * gain)
            high = max(high, (ordered[-1 - edge] - zero) * gain)
        vector = length / per_block
        way = 1 if steps[1] > steps[-1] else -1
        if steps[way] >= MIN_STEPS and steps[-way] * 4 <= steps[way]:
            state = "+" if way > 0 else "-"
        else:
            state = "driven" if vector > VECTOR_MIN or activity > ACTIVITY_MIN else "off"
        blocks.append(Block(first * size * capture.dt, state,
                            (steps[1] - steps[-1]) / BLOCK_S, vector, activity, high))
    return blocks


Verdict = namedtuple("Verdict", "ran why started_ms")
WHY = {"driven": "ESC powers the phases, but the motor does not turn",
       "off": "ESC does not drive the motor (off, or braking)",
       "wrong": "motor turns the other way"}


def judge_leg(blocks, leg, way):
    """Did the motor turn as told in the second half of a leg? way is the
    state expected for it, None accepts both."""
    inside = [b for b in blocks if b.start >= leg.start and b.start + BLOCK_S <= leg.end]
    late = [b for b in inside if b.start >= (leg.start + leg.end) / 2] or inside[-1:]
    if not late:
        return Verdict(False, "leg too short to judge", None)
    states = [b.state for b in late]
    ways = [way] if way else ["+", "-"]
    best = max(ways, key=states.count)
    if states.count(best) * 3 >= len(states) * 2:
        started = next(b.start for i, b in enumerate(inside)
                       if b.state == best and all(n.state == best for n in inside[i:i + 2]))
        return Verdict(True, best, round((started - leg.start) * 1000))
    kinds = ["wrong" if s in "+-" and s != best else s for s in states if s != best]
    return Verdict(False, WHY[max(sorted(set(kinds)), key=kinds.count)], None)


def clipped(capture):
    return [c for c in PHASES if any(v in capture.channels[c][0] for v in (0, 255))]


def silent_phases(capture, leg):
    """Channels that stay flat while others switch in this leg."""
    swings = {}
    for c in PHASES:
        raw, (gain, _) = capture.channels[c]
        part = raw[int(leg.start / capture.dt):int(leg.end / capture.dt)]
        swings[c] = (max(part) - min(part)) * gain
    most = max(swings.values())
    return [c for c, v in swings.items() if v < most / 3] if most > ACTIVITY_MIN else []


def timeline(capture):
    """The recording as text."""
    legs, problems = throttle_legs(capture)
    lines = [f"{key}: {value}" for key, value in capture.info.items()] + problems
    for leg in legs:
        lines.append(f"throttle {leg.percent:+4.0f}%  from {leg.start * 1000:5.0f} "
                     f"to {leg.end * 1000:5.0f} ms")
    lines.append("t[ms]  throttle  motor    steps/s  between phases[V]  swing[V]  highest[V]")
    for b in motor_blocks(capture, legs[0].start if legs else 0.05):
        middle = b.start + BLOCK_S / 2
        now = next((leg.percent for leg in legs if leg.start <= middle < leg.end), 0)
        lines.append(f"{b.start * 1000:5.0f}  {now:+7.0f}%  {b.state:7s} {b.steps_per_s:8.0f}"
                     f"  {b.vector:17.2f}  {b.activity:8.1f}  {b.high:10.1f}")
    return lines
