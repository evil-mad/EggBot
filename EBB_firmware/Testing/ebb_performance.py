#!/usr/bin/env python
# -*- encoding: utf-8 -#-

'''
ebb_performance.py

Measures the shortest move duration that an EBB can sustain without gaps
for each motion command, as in the Performance section of docs/ebb.html:
a continuous stream of identical moves, with both motors stepping at about
25 kHz, sent by a host that never waits for responses.

    python3 ebb_performance.py [port] [--fifo N] [--commands SM,LM,...] [--y-records N]

port is a port name or an EBB nickname (see ST); it may be omitted when only
one EiBotBoard is connected. Run with no motors attached.

Each trial sends about one second of identical moves while a second thread
reads the responses, and times from the first byte sent until motion stops
(QM). A trial is gap-free if that time is no more than the total move time
plus a fixed allowance for starting and stopping, and a small allowance
(0.6%) for the EBB's 40 us tick running slightly slow relative to the PC's
clock. A binary search finds the
shortest gap-free move for each command.
'''

import argparse
import sys
import threading
import time

import serial
from serial.tools.list_ports import comports

RATE_MAX = 2147483647           # LM, LT, L3, T3, TD: one step per 40 us tick
TICK = 40e-6
SLACK = 0.015                   # seconds allowed for starting and stopping
CLOCK = 0.006                   # allowance for the EBB's tick running slightly
                                #   slow relative to the PC clock (about 0.4%)
TRIAL_TIME = 1.0                # seconds of moves per trial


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


def y_command(n_ticks, n_records=12):
    '''A Y command of identical records: both axes at the maximum rate.'''
    rec = n_ticks.to_bytes(2, "little")
    for v in (8388607, 0, 0, -8388607, 0, 0):
        rec += (v & 0xFFFFFF).to_bytes(3, "little")
    body = b"Y" + bytes([0x80 | n_records]) + rec * n_records
    return b"\r" + body + bytes([(-sum(body)) & 0xFF]) + b"\r"


# Each entry: (unit of the move length, function giving (bytes of one command,
# seconds of motion in one command, moves in one command) for a length n)
COMMANDS = {
    "SM": ("ms", lambda n: (f"SM,{n},{25 * n},{-25 * n}\r".encode(), n / 1000, 1)),
    "XM": ("ms", lambda n: (f"XM,{n},{25 * n},0\r".encode(), n / 1000, 1)),
    "LM": ("ticks", lambda n: (f"LM,{RATE_MAX},{n},0,{-RATE_MAX},{n},0\r".encode(), n * TICK, 1)),
    "L3": ("ticks", lambda n: (f"L3,{RATE_MAX},{n},0,0,{-RATE_MAX},{n},0,0\r".encode(), n * TICK, 1)),
    "LT": ("ticks", lambda n: (f"LT,{n},{RATE_MAX},0,{-RATE_MAX},0\r".encode(), n * TICK, 1)),
    "T3": ("ticks", lambda n: (f"T3,{n},{RATE_MAX},0,0,{-RATE_MAX},0,0\r".encode(), n * TICK, 1)),
    "TD": ("ticks", lambda n: (f"TD,{n},{RATE_MAX},{RATE_MAX},0,0,{-RATE_MAX},{-RATE_MAX},0,0\r".encode(),
                               2 * n * TICK, 2)),
    "Y": ("ticks", lambda n: (y_command(n, Y_RECORDS), Y_RECORDS * n * TICK, Y_RECORDS)),
}
Y_RECORDS = 12                  # records per Y command (--y-records)


class EBB:
    def __init__(self, port):
        self.ser = serial.Serial(port, timeout=1)
        time.sleep(0.2)
        self.ser.write(bytes(242) + b"\r")      # resynchronize
        self.ser.flush()
        time.sleep(0.3)
        self.ser.reset_input_buffer()

    def ok(self, cmd):
        self.ser.write((cmd + "\r").encode())
        self.ser.flush()
        line = self.ser.readline().strip()
        if line != b"OK":
            raise RuntimeError(f"{cmd} -> {line!r}")

    def wait_idle(self):
        while True:
            self.ser.write(b"QM\r")
            self.ser.flush()
            if self.ser.readline().lstrip(b"\r").startswith(b"QM,0,0,0,0"):
                return

    def trial(self, data, n_cmds):
        '''Stream n_cmds copies of data; return seconds until motion stops,
        or None if any response was not OK.'''
        self.wait_idle()
        replies = []

        def reader():
            while len(replies) < n_cmds:
                line = self.ser.readline().strip()
                if not line:
                    replies.append(b"<timeout>")
                    return
                replies.append(line)
        t = threading.Thread(target=reader)
        t.start()
        t0 = time.monotonic()
        for _ in range(n_cmds):
            self.ser.write(data)
        self.ser.flush()
        t.join()
        self.wait_idle()
        elapsed = time.monotonic() - t0
        if any(r != b"OK" for r in replies):
            return None
        return elapsed


def gap_free(ebb, name, n):
    unit, make = COMMANDS[name]
    data, motion, moves = make(n)
    n_cmds = max(20, round(TRIAL_TIME / motion))
    elapsed = ebb.trial(data, n_cmds)
    if elapsed is None:
        raise RuntimeError(f"{name} with length {n}: error response")
    return elapsed <= n_cmds * motion * (1 + CLOCK) + SLACK, n_cmds * moves / elapsed


def shortest(ebb, name):
    '''Binary search for the shortest gap-free move (each length tried
    twice; both must be gap-free).'''
    unit, make = COMMANDS[name]
    # Start from a command of about 40 ms of motion
    lo, hi = 1, 50 if unit == "ms" else max(1, round(0.040 / make(1)[1]))
    while not all(gap_free(ebb, name, hi)[0] for _ in range(2)):
        hi *= 2
    while lo < hi:
        mid = (lo + hi) // 2
        if all(gap_free(ebb, name, mid)[0] for _ in range(2)):
            hi = mid
        else:
            lo = mid + 1
    rate = gap_free(ebb, name, hi)[1]
    seconds = hi / 1000 if unit == "ms" else hi * TICK
    return hi, unit, seconds, rate


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("port", nargs="?")
    ap.add_argument("--fifo", type=int, default=1, help="CU,4 FIFO size (default 1, as at boot)")
    ap.add_argument("--commands", default=",".join(COMMANDS))
    ap.add_argument("--y-records", type=int, default=12, help="records per Y command (1 to 12)")
    args = ap.parse_args()
    global Y_RECORDS
    Y_RECORDS = args.y_records
    ebb = EBB(find_port(args.port))
    ebb.ser.write(b"V\r")
    print(ebb.ser.readline().decode().strip())
    ebb.ok(f"CU,4,{args.fifo}")
    print(f"FIFO size {args.fifo}; both motors at about 25 kHz; responses not waited for; "
          f"{Y_RECORDS} records per Y command")
    print(f"{'Command':8} {'Shortest gap-free move':>24} {'Moves/s':>9}")
    try:
        for name in args.commands.split(","):
            n, unit, seconds, rate = shortest(ebb, name)
            print(f"{name:8} {seconds * 1000:9.2f} ms ({n:5d} {unit:5}) {rate:9.0f}")
    finally:
        ebb.ser.write(bytes(242) + b"\r")    # resynchronize, discard responses
        ebb.ser.flush()
        time.sleep(0.3)
        ebb.ser.reset_input_buffer()
        ebb.ok("CU,4,1")
        ebb.ser.write(b"CS\r")
        ebb.ser.flush()
        time.sleep(0.3)
        ebb.ser.close()


if __name__ == "__main__":
    main()
