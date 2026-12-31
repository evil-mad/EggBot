#!/usr/bin/env python
# -*- encoding: utf-8 -#-

'''
test_y_moves.py

Motion tests for the Y command (Batched Binary Low-level Moves, firmware
3.2.0 and above). Run against an EBB with no motors attached:

    python3 test_y_moves.py [port] [--seed N]

port is a port name or an EBB nickname (see ST); it may be omitted when
only one EiBotBoard is connected.

Runs sequences of moves, sent as Y commands and as T3 commands. After each
command, it checks both step positions (QS) and both step accumulators
(QU,200) against a model of the EBB's motion ISR:

  1. Exact equivalents: random Y records, and the T3 command whose move is
     exactly the same (see "Converting from T3" in the Y documentation).
     The Y and T3 results must be identical, and match the model.
  2. Sample planner moves (y_sample_vectors.csv), as the original T3
     commands, and as Y records with the closest field values.
  3. Clear: Y commands with the Clear bit, for each sign case of the
     starting rate, acceleration and jerk, and their T3 equivalents
     (Clear = 3).
  4. Accumulator edges: moves that keep the accumulators at the step
     threshold while the direction reverses (each tick, or each move),
     starting from both Clear values (0 and 2^31-1), and moves whose rate
     crosses zero partway through. Checked after every move, and in
     batches of 12.
  5. Extremes: largest and smallest field values, and batches of 1 to 12.
'''

import argparse
import csv
import os
import random
import sys
import time

import serial
from serial.tools.list_ports import comports

VECTORS = os.path.join(os.path.dirname(os.path.abspath(__file__)), "y_sample_vectors.csv")

S24_MIN, S24_MAX = -(1 << 23), (1 << 23) - 1
M32 = 0xFFFFFFFF

results = []


def check(name, cond, detail=""):
    results.append((name, bool(cond)))
    print(f"  {'PASS' if cond else 'FAIL'}  {name}" + (f": {detail}" if detail else ""))


# ---------------------------------------------------------------------------
# Y command encoding (see the Y command in docs/ebb.html)

def tdiv(a, d):
    '''Integer division rounding toward zero, as in C (d > 0).'''
    q = abs(a) // d
    return q if a >= 0 else -q


def round_div(x, d):
    '''x / d rounded to nearest, ties away from zero (d > 0).'''
    q = (abs(x) + d // 2) // d
    return q if x >= 0 else -q


def y_record(intervals, axis1, axis2):
    '''20 byte record. axis = (AdjRate, AdjAccel, Jerk), each signed 24 bit.'''
    data = intervals.to_bytes(2, "little")
    for v in tuple(axis1) + tuple(axis2):
        assert S24_MIN <= v <= S24_MAX, v
        data += (v & 0xFFFFFF).to_bytes(3, "little")
    return data


def y_command(records, clear=False):
    '''Complete Y command, with the recommended leading <CR>.'''
    body = b"Y" + bytes([0x80 | (0x10 if clear else 0) | len(records)]) + b"".join(records)
    return b"\r" + body + bytes([(-sum(body)) & 0xFF]) + b"\r"


def closest_fields(rate, accel, jerk):
    '''Closest Y fields for one axis of a T3 command.'''
    r = rate - tdiv(accel, 2) + tdiv(jerk, 6)
    return round_div(r, 256), round_div(accel - jerk, 16), jerk


def equivalent_t3_axis(adj_rate, adj_accel, jerk):
    '''T3 Rate, Accel, Jerk whose pre-adjustment gives exactly these fields.'''
    accel = 16 * adj_accel + jerk
    return 256 * adj_rate + tdiv(accel, 2) - tdiv(jerk, 6), accel, jerk


# ---------------------------------------------------------------------------
# Model of the motion ISR, for moves given as Y fields
#
# For each axis the EBB starts with Rate = 256 * AdjRate, Accel =
# 16 * AdjAccel, Jerk. Each 40 us tick: Accel += Jerk; Rate += Accel;
# accumulator += Rate (32 bit unsigned); if accumulator bit 31 is set, clear
# it and take one step in the direction of the sign of Rate.

def s32(x):
    x &= M32
    return x - (1 << 32) if x & 0x80000000 else x


def negative_start(rate, accel, jerk):
    '''Clear: True if the accumulator starts at 2^31-1 instead of 0.
    rate is pre-adjusted; accel is the T3 (not pre-adjusted) Accel.'''
    for t in (s32(rate + accel), s32(accel + jerk)):
        if t != 0:
            return t < 0
    return jerk < 0


class Model:
    def __init__(self):
        self.pos = [0, 0]
        self.acc = [0, 0]

    def _axis(self, i, intervals, rate, accel, jerk, clear, t3_accel):
        if clear:
            self.acc[i] = 0x7FFFFFFF if negative_start(rate, t3_accel, jerk) else 0
        acc = self.acc[i]
        for _ in range(intervals):
            accel = s32(accel + jerk)
            rate = s32(rate + accel)
            acc = (acc + rate) & M32
            if acc & 0x80000000:
                acc &= 0x7FFFFFFF
                self.pos[i] += -1 if rate < 0 else 1
        self.acc[i] = acc

    def move(self, intervals, axes, clear=False):
        '''A Y record. axes: ((AdjRate, AdjAccel, Jerk), (...)).'''
        for i, (r, a, j) in enumerate(axes):
            self._axis(i, intervals, 256 * r, 16 * a, j, clear, 16 * a + j)

    def move_t3(self, intervals, axes, clear=False):
        '''A T3 command. axes: ((Rate, Accel, Jerk), (...)). T3 pre-adjusts
        its starting rate and acceleration.'''
        for i, (r, a, j) in enumerate(axes):
            self._axis(i, intervals, s32(r - tdiv(a, 2) + tdiv(j, 6)), s32(a - j), j, clear, a)

    def state(self):
        return tuple(self.pos), tuple(self.acc)


# ---------------------------------------------------------------------------
# EBB connection

def find_port(spec=None):
    '''The EBB's port. spec is a port name (/dev/... or COMn), or an EBB
    nickname (set with ST), matched against the USB serial number. Without
    spec, the only EBB connected; with several connected, one must be named.'''
    if spec and (spec.startswith("/") or spec.upper().startswith("COM")):
        return spec
    ebbs = [p for p in comports() if p.vid == 0x04D8 and p.pid == 0xFD92]
    if spec:
        ebbs = [p for p in ebbs if p.serial_number == spec]
    if len(ebbs) == 1:
        return ebbs[0].device
    if not ebbs:
        sys.exit("No EiBotBoard found" + (f" named {spec}" if spec else ""))
    sys.exit("Several EiBotBoards found (" +
             ", ".join(f"{p.device} [{p.serial_number}]" for p in ebbs) +
             "); give a port or nickname")


class EBB:
    def __init__(self, port):
        self.ser = serial.Serial(port, timeout=1)
        time.sleep(0.2)
        # Return to a known state (see "Resynchronizing" in the Y docs)
        self.ser.write(bytes(242) + b"\r")
        time.sleep(0.2)
        self.ser.reset_input_buffer()

    def readline(self):
        return self.ser.readline().decode("ascii", "replace").strip()

    def reply(self, data, timeout=10.0):
        '''Send data, return the response lines through OK or an error.'''
        self.ser.write(data)
        out = []
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            line = self.readline()
            if line:
                out.append(line)
                if line == "OK" or "Err" in line:
                    return out
        return out + ["<timeout>"]

    def ok(self, cmd):
        out = self.reply((cmd + "\r").encode("ascii"))
        if out[-1] != "OK":
            raise RuntimeError(f"{cmd!r} -> {out}")
        return out

    def y(self, records, clear=False):
        out = self.reply(y_command(records, clear))
        if out != ["OK"]:
            raise RuntimeError(f"Y -> {out}")

    def wait_idle(self, timeout=60.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            self.ser.write(b"QM\r")
            if self.readline() == "QM,0,0,0,0":
                return
        raise RuntimeError("motion did not finish")

    def state(self):
        '''((position1, position2), (accumulator1, accumulator2)), when idle.'''
        self.wait_idle()
        pos = tuple(int(x) for x in self.ok("QS")[0].split(","))
        acc = tuple(int(x) for x in self.ok("QU,200")[0].split(",")[1:])
        return pos, acc

    def reset_position(self):
        '''CS: positions and accumulators to 0.'''
        self.wait_idle()
        self.ok("CS")


# ---------------------------------------------------------------------------
# Tests

def random_axis(rng, scale):
    return (rng.randint(-scale[0], scale[0]), rng.randint(-scale[1], scale[1]),
            rng.randint(-scale[2], scale[2]))


def run_y_and_t3(ebb, name, batches):
    '''batches: list of (clear, [(intervals, axes), ...]) as Y fields. Runs
    them as the equivalent T3 commands, then as Y commands, checking the
    state against the model after each command. Returns (T3 ok, Y ok,
    Y and T3 identical).'''
    states = {}
    ok = {}
    for kind in ("T3", "Y"):
        ok[kind] = True
        states[kind] = []
        ebb.reset_position()
        model = Model()
        for clear, moves in batches:
            if kind == "Y":
                try:
                    ebb.y([y_record(n, *axes) for n, axes in moves], clear)
                except RuntimeError as e:
                    print(f"    {name}, Y: {e}")
                    ebb.ser.write(bytes(242) + b"\r")
                    time.sleep(0.2)
                    ebb.ser.reset_input_buffer()
                    ok[kind] = False
                    break
            for k, (n, axes) in enumerate(moves):
                first_clear = clear and k == 0
                if kind == "Y":
                    model.move(n, axes, first_clear)
                else:
                    t3_axes = [equivalent_t3_axis(*a) for a in axes]
                    ebb.ok(f"T3,{n}," + ",".join(str(v) for a in t3_axes for v in a) +
                           (",3" if first_clear else ""))
                    model.move_t3(n, t3_axes, first_clear)
            got = ebb.state()
            states[kind].append(got)
            if got != model.state():
                if ok[kind]:
                    print(f"    {name}, {kind}: EBB {got}, model {model.state()}")
                ok[kind] = False
    return ok["T3"], ok["Y"], states["Y"] == states["T3"]


def test_exact_equivalents(ebb, rng):
    for label, scale, max_n in (("slow", (20000, 400, 10), 2000),
                                ("fast", (3000000, 30000, 300), 300),
                                ("mixed signs, long", (200000, 50, 1), 5000)):
        batches = []
        for _ in range(6):
            moves = [(rng.randint(1, max_n), (random_axis(rng, scale), random_axis(rng, scale)))
                     for _ in range(rng.randint(1, 12))]
            batches.append((False, moves))
        t3_ok, y_ok, same = run_y_and_t3(ebb, label, batches)
        check(f"random moves ({label}): Y matches model", y_ok)
        check(f"random moves ({label}): T3 equivalents match model", t3_ok)
        check(f"random moves ({label}): Y and T3 identical", same)


def test_sample_vectors(ebb):
    with open(VECTORS) as f:
        rows = list(csv.DictReader(f))
    t3s = [(int(r["ticks"]), [(int(r["R" + n]), int(r["A" + n]), int(r["J" + n])) for n in "12"])
           for r in rows]
    # As T3 commands, one at a time
    ebb.reset_position()
    model = Model()
    t3_ok = True
    for n, axes in t3s:
        ebb.ok(f"T3,{n}," + ",".join(str(v) for a in axes for v in a))
        model.move_t3(n, axes)
        if ebb.state() != model.state():
            t3_ok = False
    t3_final = model.state()
    check(f"{len(t3s)} sample moves as T3: each matches model", t3_ok)
    # As Y, closest fields, batches of 10
    ebb.reset_position()
    model = Model()
    y_ok = True
    for i in range(0, len(t3s), 10):
        recs = []
        for n, axes in t3s[i:i + 10]:
            fields = [closest_fields(*a) for a in axes]
            recs.append(y_record(n, *fields))
            model.move(n, fields)
        ebb.y(recs)
        if ebb.state() != model.state():
            y_ok = False
    check(f"{len(t3s)} sample moves as Y: each command matches model", y_ok)
    print(f"    final position: T3 {t3_final[0]}, Y {model.state()[0]}")


def test_clear(ebb):
    '''Clear with each sign case of the first tick's rate (R + A + J), the
    second tick's acceleration (A + 2J) and the jerk.'''
    cases = [(r, a, j) for r in (-3, 0, 3) for a in (-2, 0, 2) for j in (-16, 0, 16)]
    # T3 Rate + Accel is 0, so the second tick decides, and T3 Accel and
    # Accel + Jerk have opposite signs (or the second is 0)
    cases += [(1, -33, 272), (-1, 33, -272), (1, -32, 256), (0, 1, -16)]
    batches = []
    for r, a, j in cases:
        # A move without Clear first, so the accumulators are not already 0
        batches.append((False, [(97, ((5000, 7, 1), (-5000, -7, -1)))]))
        # Axis 2 is the mirror image of axis 1
        axes = ((r, a, j), (-r, -a, -j))
        batches.append((True, [(50, axes), (50, ((40, 0, 0), (-40, 0, 0)))]))
    t3_ok, y_ok, same = run_y_and_t3(ebb, "clear", batches)
    check("Clear, every sign case: Y matches model", y_ok)
    check("Clear, every sign case: T3 (Clear = 3) matches model", t3_ok)
    check("Clear, every sign case: Y and T3 identical", same)


def test_accumulator_edges(ebb, rng):
    '''Accumulators at the step threshold, with reversing directions.'''
    sequences = {}
    # Ping-pong across the threshold. After CS (accumulators 0), a negative
    # move steps at its first tick (0 - 256 wraps, leaving 2^31 - 256); the
    # next positive move steps back (reaching 2^31 wraps to 0), and so on:
    # every move takes one step, in alternating directions. (Axis 2 uses
    # 512 instead of 256.)
    moves = []
    for k in range(24):
        sign = -1 if k % 2 == 0 else 1
        moves.append((1, ((sign, 0, 0), (sign * 2, 0, 0))))
    sequences["ping-pong across the threshold from 0"] = (False, moves)
    # The same from the other Clear value: a 1 tick move with Clear and a
    # negative rate starts at 2^31-1 and leaves 2^31-1 - 256; a positive
    # move of 512 then crosses the threshold, and so on
    moves = [(1, ((-1, 0, 0), (-1, 0, 0)))]
    for k in range(23):
        sign = 1 if k % 2 == 0 else -1
        moves.append((1, ((sign * 2, 0, 0), (sign * 2, 0, 0))))
    sequences["ping-pong across the threshold after Clear to 2^31-1"] = (True, moves)
    # Random walks on the threshold: tiny rates, random lengths, and signs
    # that usually head for the nearer edge of the accumulator (0 or 2^31),
    # so that the walk keeps crossing the threshold in both directions.
    # Starts from CS (0), and after Clear to 2^31-1 (a first 1 tick move
    # with a negative rate).
    for label, clear in (("from 0", False), ("from 2^31-1", True)):
        model = Model()
        moves = []
        if clear:
            moves.append((1, ((-1, 0, 0), (-1, 0, 0))))
            model.move(*moves[0], clear=True)
        while len(moves) < 36:
            axes = []
            for acc in model.acc:
                toward_edge = -1 if acc < (1 << 30) else 1
                sign = toward_edge if rng.random() < 0.75 else -toward_edge
                axes.append((sign * rng.randint(1, 3), 0, 0))
            moves.append((rng.randint(1, 4), tuple(axes)))
            model.move(*moves[-1])
        sequences[f"random walk on the threshold {label}"] = (clear, moves)
    # Large rates alternating sign, with accumulators carried, so each move
    # starts from wherever the previous one left the accumulator
    moves = []
    for k in range(24):
        sign = 1 if k % 2 == 0 else -1
        r = rng.randint(1000000, S24_MAX)
        moves.append((rng.randint(1, 40), ((sign * r, 0, 0), (-sign * (S24_MAX - r // 2), 0, 0))))
    sequences["large rates, alternating sign"] = (False, moves)
    # Rate crosses zero partway through each move: the acceleration opposes
    # the starting rate, which ends at about -1/2 of its starting value.
    # Some jerk; alternating sign from move to move.
    moves = []
    for k in range(12):
        sign = 1 if k % 2 == 0 else -1
        r = rng.randint(1000000, 6000000)                   # rate 256 * r
        n = rng.randint(400, 3000)
        a = -sign * max(1, (256 * r * 3 // 2) // (16 * n))
        moves.append((n, ((sign * r, a, sign * rng.randint(0, 2)),
                          (-sign * r, -a, -sign * rng.randint(0, 2)))))
    sequences["rate crosses zero within each move"] = (False, moves)

    for name, (clear, moves) in sequences.items():
        # One record per command (checked after every move), the first with
        # Clear if requested; then the same moves in commands of 12
        per_move = [(clear and i == 0, [m]) for i, m in enumerate(moves)]
        batched = [(clear and i == 0, moves[i:i + 12]) for i in range(0, len(moves), 12)]
        t3_ok, y_ok, same = run_y_and_t3(ebb, name, per_move)
        check(f"{name}: each move matches model (Y and T3)", y_ok and t3_ok and same)
        t3_ok, y_ok, same = run_y_and_t3(ebb, name + ", batched", batched)
        check(f"{name}: batches of 12 match model (Y and T3)", y_ok and t3_ok and same)


def test_extremes(ebb, rng):
    big = [
        (1, ((S24_MAX, S24_MAX, S24_MAX), (S24_MIN, S24_MIN, S24_MIN))),
        (2, ((S24_MIN, S24_MAX, S24_MIN), (S24_MAX, S24_MIN, S24_MAX))),
        (300, ((S24_MAX, 0, 0), (S24_MIN, 0, 0))),
        (40, ((-S24_MAX, S24_MAX // 8, -1), (S24_MAX, -(S24_MAX // 8), 1))),
        (1, ((-1, -1, -1), (1, 1, 1))),
    ]
    # Run as Y only: some of these have no T3 equivalent within 32 bits
    ebb.reset_position()
    model = Model()
    ebb.y([y_record(n, *axes) for n, axes in big])
    for n, axes in big:
        model.move(n, axes)
    got = ebb.state()
    check("extreme field values: Y matches model", got == model.state(),
          f"EBB {got}, model {model.state()}")
    # Batches of 1 to 12 records
    batches = [(rng.random() < 0.3, [(rng.randint(1, 200),
                                      (random_axis(rng, (2000000, 20000, 100)),
                                       random_axis(rng, (2000000, 20000, 100))))
                                     for _ in range(n)])
               for n in range(1, 13)]
    t3_ok, y_ok, same = run_y_and_t3(ebb, "batch sizes", batches)
    check("batches of 1 to 12 records, some with Clear: Y matches model", y_ok)
    check("batches of 1 to 12 records: Y and T3 identical", same and t3_ok)
    # One longest move (65535 intervals, 2.6 s)
    ebb.reset_position()
    model = Model()
    axes = ((3000, 1, 0), (-3000, -1, 0))
    ebb.y([y_record(65535, *axes)])
    model.move(65535, axes)
    got = ebb.state()
    check("Intervals = 65535: matches model", got == model.state(),
          f"EBB {got}, model {model.state()}")


def test_qm(ebb):
    '''QM during a Y move reports the same motors as during the
    equivalent T3: an axis counts as moving if its rate, acceleration or
    jerk is not zero (#252).'''
    cases = [("axis 1 only", (40000, 0, 0), (0, 0, 0)),
             ("axis 2 only", (0, 0, 0), (-40000, 0, 0)),
             ("both axes", (40000, 0, 0), (-40000, 0, 0)),
             ("neither (all zero)", (0, 0, 0), (0, 0, 0)),
             ("axis 1 by acceleration only", (0, 2, 0), (0, 0, 0)),
             ("axis 2 by jerk only", (0, 0, 0), (0, 0, 1))]
    bad = []
    for name, a1, a2 in cases:
        expect = f"QM,1,{int(any(a1))},{int(any(a2))},0"
        seen = []
        for kind in ("Y", "T3"):
            ebb.reset_position()
            if kind == "Y":
                ebb.y([y_record(12500, a1, a2)])          # 0.5 s
            else:
                t = [equivalent_t3_axis(*a) for a in (a1, a2)]
                ebb.ok("T3,12500," + ",".join(str(v) for axis in t for v in axis))
            time.sleep(0.2)
            ebb.ser.reset_input_buffer()
            ebb.ser.write(b"QM\r")
            seen.append(ebb.readline())
            ebb.wait_idle()
        if seen != [expect, expect]:
            bad.append((name, seen, expect))
    check("QM during a Y move matches the equivalent T3 and the moving axes", not bad, bad)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("port", nargs="?")
    ap.add_argument("--seed", type=int, default=1)
    args = ap.parse_args()
    rng = random.Random(args.seed)
    ebb = EBB(find_port(args.port))
    ebb.ser.write(b"V\r")
    print(ebb.readline())
    ebb.ok("CU,4,24")
    tests = [("Exact T3 equivalents", lambda: test_exact_equivalents(ebb, rng)),
             ("Sample planner moves", lambda: test_sample_vectors(ebb)),
             ("Clear", lambda: test_clear(ebb)),
             ("Accumulator edges", lambda: test_accumulator_edges(ebb, rng)),
             ("Extremes and batch sizes", lambda: test_extremes(ebb, rng)),
             ("QM", lambda: test_qm(ebb))]
    for name, fn in tests:
        print(name)
        try:
            fn()
        except Exception as e:      # e.g. firmware without Y
            check(f"{name}: completed", False, repr(e))
            ebb.ser.write(bytes(242) + b"\r")
            time.sleep(0.2)
            ebb.ser.reset_input_buffer()
    passed = sum(1 for _, ok in results if ok)
    print(f"\n{passed}/{len(results)} checks passed")
    sys.exit(0 if passed == len(results) else 1)


if __name__ == "__main__":
    main()
