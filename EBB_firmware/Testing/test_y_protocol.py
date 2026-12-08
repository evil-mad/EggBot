#!/usr/bin/env python
# -*- encoding: utf-8 -#-

'''
test_y_protocol.py

Command handling tests for the Y command (Batched Binary Low-level Moves,
firmware 3.2.0 and above). Run against an EBB with no motors attached:

    python3 test_y_protocol.py [port] [--timing]

port is a port name or an EBB nickname (see ST); it may be omitted when
only one EiBotBoard is connected. --timing also measures the
firmware's cost per move for Y and T3, and the rate of short moves
(reported, not checked).

Covers the responses in both reply modes, each error case (including a
Header byte that is <CR>), skipping after an error until the resync
sequence, commands split across USB packets,
resynchronizing, Limit Switch Stop (before a command, and while a command
waits for FIFO space), ES with Y moves queued, a full FIFO during a command,
automatic motor enable, the CU,255 debug print, every byte value (including
control characters, space and NUL) as data, CU,4 range checking, and a
CR right after reboot. (test_y_moves.py tests the motion itself.)
The EBB is rebooted (RB) at the end, which restores all settings.
'''

import argparse
import sys
import time

import serial
from serial.tools.list_ports import comports

ERR6 = "!6 Err: Invalid parameter value"
RESYNC = bytes(242) + b"\r"
SHORT_RESYNC = bytes(32) + b"\r"     # enough after an error response

results = []


def check(name, cond, detail=""):
    results.append((name, bool(cond)))
    print(f"  {'PASS' if cond else 'FAIL'}  {name}" + (f": {detail}" if detail else ""))


# Y command encoding (see the Y command in docs/ebb.html)

def y_record(intervals, axis1=(0, 0, 0), axis2=(0, 0, 0)):
    '''20 byte record. axis = (AdjRate, AdjAccel, Jerk), each signed 24 bit.'''
    data = intervals.to_bytes(2, "little")
    for v in tuple(axis1) + tuple(axis2):
        data += (v & 0xFFFFFF).to_bytes(3, "little")
    return data


def y_command(records, clear=False, header=None, leading_cr=True):
    if header is None:
        header = 0x80 | (0x10 if clear else 0) | len(records)
    body = b"Y" + bytes([header]) + b"".join(records)
    return (b"\r" if leading_cr else b"") + body + bytes([(-sum(body)) & 0xFF]) + b"\r"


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
        self.port = port
        self.open()

    def open(self):
        self.ser = serial.Serial(self.port, timeout=1)
        time.sleep(0.2)
        self.resync()

    def readline(self):
        return self.ser.readline().decode("ascii", "replace").strip()

    def resync(self):
        '''Return to a known state, as the docs describe: the resync
        sequence, then V; discard everything through the V response.'''
        self.ser.write(RESYNC + b"V\r")
        t_end = time.monotonic() + 5.0
        while time.monotonic() < t_end:
            if "EBBv" in self.readline():
                return

    def reply(self, data, timeout=3.0, end="OK", stop_on_error=True):
        '''Send data, return the response lines through end (or an error,
        if stop_on_error).'''
        if data:
            self.ser.write(data)
        out = []
        t_end = time.monotonic() + timeout
        while time.monotonic() < t_end:
            line = self.readline()
            if line:
                out.append(line)
                if line == end or (stop_on_error and "Err" in line):
                    return out
        return out + ["<timeout>"]

    def ok(self, cmd):
        out = self.reply((cmd + "\r").encode("ascii"))
        if out[-1] != "OK":
            raise RuntimeError(f"{cmd!r} -> {out}")
        return out

    def values(self, cmd):
        return tuple(int(x) for x in self.ok(cmd)[0].split(",")[-2:])

    def wait_idle(self, timeout=10.0):
        t_end = time.monotonic() + timeout
        while time.monotonic() < t_end:
            self.ser.write(b"QM\r")
            if self.readline() == "QM,0,0,0,0":
                return
        raise RuntimeError("motion did not finish")


GOOD = y_command([y_record(25)])        # 1 ms, no motion


def test_replies_and_errors(ebb):
    for mode, end, pre in (("legacy", "OK", ""), ("future", "Y", "Y,")):
        if mode == "future":
            ebb.ser.write(b"CU,10,1\r")
            ebb.resync()
        out = ebb.reply(GOOD, end=end)
        check(f"{mode}: reply", out == [end], out)
        out = ebb.reply(y_command([y_record(25)] * 12, clear=True), end=end)
        check(f"{mode}: 12 records, Clear: one reply", out == [end], out)
        for header, name in ((0x01, "bit 7 clear"), (0xC1, "bit 6 set"), (0xA1, "bit 5 set"),
                             (0x80, "N = 0"), (0x8D, "N = 13")):
            out = ebb.reply(y_command([y_record(25)], header=header), end=end)
            skipped = ebb.reply(GOOD, end=end, timeout=0.3)
            after = ebb.reply(SHORT_RESYNC + GOOD, end=end)
            check(f"{mode}: header {name}: !6, input skipped until resync",
                  out == [pre + ERR6] and skipped == ["<timeout>"] and after == [end],
                  f"{out} {skipped} {after}")
        bad = GOOD[:-2] + bytes([(GOOD[-2] + 1) & 0xFF]) + b"\r"
        out = ebb.reply(bad, end=end)
        skipped = ebb.reply(GOOD, end=end, timeout=0.3)
        after = ebb.reply(SHORT_RESYNC + GOOD, end=end)
        check(f"{mode}: wrong checksum: !9 with expected value, input skipped until resync",
              out == [pre + f"!9 Err: Checksum incorrect, expected {GOOD[-2]}"]
              and skipped == ["<timeout>"] and after == [end], f"{out} {skipped} {after}")
        out = ebb.reply(GOOD[:-1] + b"V", end=end)
        check(f"{mode}: no <CR> after checksum: !6", out == [pre + ERR6], out)
        ebb.resync()
        out = ebb.reply(y_command([y_record(25), y_record(0)]), end=end)
        skipped = ebb.reply(GOOD, end=end, timeout=0.3)
        check(f"{mode}: Intervals = 0: !6, input skipped until resync",
              out == [pre + ERR6] and skipped == ["<timeout>"], f"{out} {skipped}")
        ebb.resync()
    ebb.ser.write(b"CU,10,0\r")
    ebb.resync()
    ebb.ok("CU,2,0")
    out = ebb.reply(y_command([y_record(0)]))
    check("CU,2,0: Intervals = 0 accepted", out == ["OK"], out)
    ebb.ok("CU,2,1")
    body = b"y" + y_command([y_record(25)], leading_cr=False)[1:-2]
    out = ebb.reply(b"\r" + body + bytes([(-sum(body)) & 0xFF]) + b"\r")
    check("lowercase y starts a Y command", out == ["OK"], out)
    ebb.ser.write(b"y\rV\r")
    out = [ebb.readline(), ebb.readline()]
    check("lowercase y then <CR>: !6, then the next command runs",
          out[0] == ERR6 and out[1].startswith("EBBv"), out)


def test_cu4_range(ebb):
    '''CU,4 rejects a FIFO depth of 0. (Not sent to firmware before 3.2.0,
    where it is accepted, and the next motion command then never returns.)'''
    if ebb.version < (3, 2, 0):
        check("CU,4,0: !6", False, "not sent: firmware before 3.2.0")
        return
    out = ebb.reply(b"CU,4,0\r")
    check("CU,4,0: !6", out == [ERR6], out)
    out = ebb.reply(GOOD)
    check("CU,4,0: motion commands still work", out == ["OK"], out)


def test_debug_print(ebb):
    '''CU,255,1 prints the values used for each move; they match T3's.'''
    ebb.ok("CU,256,1")       # parse, but don't queue
    ebb.ok("CU,255,1")
    rec = y_record(1000, (390383, 7779, -1001), (-195234, -2501, 7))
    y_out = ebb.reply(y_command([rec, rec], clear=True))
    t3_out = ebb.reply(b"T3,1000,99999945,123463,-1001,-49999909,-40009,7,3\r")
    t3_out2 = ebb.reply(b"T3,1000,99999945,123463,-1001,-49999909,-40009,7\r")
    ebb.ok("CU,255,0")
    ebb.ok("CU,256,0")
    check("CU,255,1: Y prints each record as its equivalent T3 does",
          len(y_out) == 3 and y_out == t3_out[:1] + t3_out2[:1] + ["OK"], f"{y_out} {t3_out}")


def tdiv(a, d):
    '''Integer division rounding toward zero, as in C (d > 0).'''
    q = abs(a) // d
    return q if a >= 0 else -q


def s24(data):
    v = int.from_bytes(data, "little")
    return v - (1 << 24) if v & 0x800000 else v


def equivalent_t3(rec):
    '''The T3 command (no Clear) whose move is exactly that of a Y record.'''
    fields = [int.from_bytes(rec[:2], "little")]
    for k in range(2, 20, 9):
        adj_rate, adj_accel, jerk = (s24(rec[k + j:k + j + 3]) for j in (0, 3, 6))
        accel = 16 * adj_accel + jerk
        fields += [256 * adj_rate + tdiv(accel, 2) - tdiv(jerk, 6), accel, jerk]
    return ("T3," + ",".join(map(str, fields)) + "\r").encode("ascii")


def test_data_bytes(ebb):
    '''Within a Y command every byte is data, including <CR>, <NL>, tab,
    backspace, NUL and space, in any record field and in the Checksum.'''
    special = (0x0D, 0x0A, 0x09, 0x08, 0x00, 0x20, 0x7F, 0x1B, 0x03, 0xFF)
    # (A record of all 0x7F has no T3 equivalent within 32 bits.)
    records = [bytes([b]) * 20 for b in special if b not in (0x00, 0x7F)]
    records.append(b"\x01" + bytes(19))           # Intervals = 1, all else 0x00
    records.append(bytes([0x0D, 0x0A, 0x0D, 0x0A, 0x09, 0x08, 0x00, 0x20, 0x0D, 0x0D,
                          0x0A, 0x0A, 0x00, 0x00, 0x08, 0x20, 0x09, 0x0D, 0x00, 0x0A]))
    records.append(bytes([0x7F, 0x1B, 0x7F, 0x03, 0x00, 0x7F, 0x1B, 0x00, 0x03, 0x7F,
                          0x00, 0x1B, 0x7F, 0x00, 0x03, 0x1B, 0x00, 0x7F, 0x7F, 0x00]))
    commands = [[r] for r in records] + [records[:12]]
    # Records whose Checksum is each special byte (the last byte is varied)
    for target in special:
        for last in range(256):
            rec = bytes([0x0D, 0x0A]) + bytes(17) + bytes([last])
            if y_command([rec], leading_cr=False)[-2] == target:
                commands.append([rec])
                break
    ebb.ok("CU,256,1")       # parse, but don't queue
    ebb.ok("CU,255,1")
    bad = []
    for recs in commands:
        y_out = ebb.reply(y_command(recs))
        t3_out = [ebb.reply(equivalent_t3(r))[0] for r in recs] + ["OK"]
        if y_out != t3_out:
            bad.append((y_command(recs).hex(), y_out, t3_out))
    ebb.ok("CU,255,0")
    check(f"control bytes, space, NUL as data ({len(commands)} commands): "
          "each record as its equivalent T3", not bad, bad[:2])
    ebb.ser.write(y_command(records) + b"V\r")
    out = [ebb.readline(), ebb.readline()]
    ebb.ok("CU,256,0")
    check("after a command full of control bytes, the next command runs",
          out[0] == "OK" and out[1].startswith("EBBv"), out)


def test_packet_splits(ebb):
    '''A 12 record command written in pieces of 1 to 64 bytes.'''
    ebb.ok("CU,256,1")
    cmd = y_command([y_record(25 + i, (i, -i, i)) for i in range(12)], clear=True)
    bad = []
    for size in range(1, 65):
        for i in range(0, len(cmd), size):
            ebb.ser.write(cmd[i:i + size])
            ebb.ser.flush()
            time.sleep(0.002)
        out = ebb.reply(b"")
        if out != ["OK"]:
            bad.append((size, out))
    ebb.ok("CU,256,0")
    check("command split into pieces of every size from 1 to 64 bytes", not bad, bad[:3])


def test_resync(ebb):
    '''Resynchronizing from within a command.'''
    cmd = y_command([y_record(25)] * 12, leading_cr=False)
    ebb.ok("CU,256,1")
    bad = []
    for cut in list(range(0, 25)) + list(range(25, len(cmd), 11)) + [len(cmd) - 1]:
        ebb.ser.write(cmd[:cut] + RESYNC)
        out = ebb.reply(GOOD, stop_on_error=False)
        expect = ([ERR6] if cut else []) + ["OK"]
        if out != expect:
            bad.append((cut, out))
    ebb.ok("CU,256,0")
    check("resynchronizing from many points within a Y command", not bad, bad[:3])
    ebb.ser.write(b"SM,10" + RESYNC)
    time.sleep(0.2)
    ebb.ser.reset_input_buffer()
    out = ebb.reply(GOOD)
    check("resynchronizing from within an ASCII command", out == ["OK"], out)


def test_limit_switch(ebb):
    ebb.wait_idle()
    ebb.ok("CS")
    ebb.ok("EM,0,0")
    ebb.ser.write(b"PI,B,0\r")
    level = int(ebb.readline().split(",")[-1])
    ebb.ok(f"CU,52,{level}")
    ebb.ok("CU,51,1")             # B0 is at this level, so it triggers now
    time.sleep(0.05)
    out = ebb.reply(y_command([y_record(2500, (1000000, 0, 0), (-1000000, 0, 0))] * 3))
    time.sleep(0.2)
    ebb.ser.write(b"QM\r")
    qm = ebb.readline()
    pos, qe = ebb.values("QS"), ebb.values("QE")
    ebb.ok("CU,51,0")
    check("Limit Switch Stop: acknowledged, no motion, no enable",
          out == ["OK"] and qm == "QM,0,0,0,0" and pos == (0, 0) and qe == (0, 0),
          f"{out} {qm} QS {pos} QE {qe}")


def test_fifo_full(ebb):
    '''With a FIFO depth of 3, a 12 record command waits for FIFO space,
    then replies once all records are queued.'''
    ebb.ok("CU,4,3")
    ebb.wait_idle()
    ebb.ok("CS")
    t0 = time.monotonic()
    out = ebb.reply(y_command([y_record(1250, (1000000, 0, 0))] * 12))   # 50 ms each
    t_reply = time.monotonic() - t0
    ebb.wait_idle()
    t_done = time.monotonic() - t0
    pos = ebb.values("QS")
    ebb.ok("CU,4,1")
    check("FIFO full: reply when the last record is queued, all moves run",
          out == ["OK"] and 0.35 < t_reply < 0.55 and 0.55 < t_done < 0.7 and pos[1] == 0,
          f"{out} reply at {t_reply:.3f} s, done at {t_done:.3f} s, QS {pos}")


def test_auto_enable(ebb):
    ebb.ok("EM,0,0")
    ebb.reply(GOOD)
    on = ebb.values("QE")
    ebb.ok("CU,50,0")
    ebb.ok("EM,0,0")
    ebb.reply(GOOD)
    off = ebb.values("QE")
    ebb.ok("CU,50,1")
    check("CU,50,1: Y enables the motors", 0 not in on, f"QE {on}")
    check("CU,50,0: Y leaves the motors disabled", off == (0, 0), f"QE {off}")


def test_header_cr(ebb):
    '''A Header byte that is <CR> ends the Y command: !6, and the next
    command runs normally (nothing further is skipped).'''
    ebb.ser.write(b"Y\rV\r")
    out = [ebb.readline(), ebb.readline()]
    check("Header byte <CR>: !6, then the next command runs",
          out[0] == ERR6 and out[1].startswith("EBBv"), out)
    out = ebb.reply(b"Y\r" + GOOD, stop_on_error=False)
    check("Header byte <CR>, then a Y command: !6, then OK", out == [ERR6, "OK"], out)


def lines_for(ebb, data, seconds=0.5):
    '''Send data; return all response lines received within seconds.'''
    ebb.ser.write(data)
    out = []
    t_end = time.monotonic() + seconds
    while time.monotonic() < t_end:
        line = ebb.readline()
        if line:
            out.append(line)
    return out


def test_error_latch(ebb):
    '''After a Y error, everything is skipped until at least 32 bytes of
    0x00 in a row and a <CR>; bytes after the error are never read as ASCII
    commands. The 0x00 bytes that fill out a command count toward the 32.'''
    out = lines_for(ebb, b"\rY\x01abc\rV\r")
    check("after a Y error, a V within the skipped bytes gets no response",
          out == [ERR6], out)
    out = lines_for(ebb, bytes(31) + b"\rV\r")
    check("31 bytes of 0x00 and <CR> do not end the skipping", out == [], out)
    out = lines_for(ebb, SHORT_RESYNC + b"V\r")
    check("32 bytes of 0x00 and <CR> end the skipping",
          len(out) == 1 and out[0].startswith("EBBv"), out)
    rec = bytes([0x01]) * 20                      # no 0x00 bytes
    cmd = y_command([rec] * 12, leading_cr=False)
    for missing, ends in ((40, True), (32, True), (31, False)):
        out = lines_for(ebb, b"\r" + cmd[:-missing] + bytes(missing) + b"\rV\r")
        expect_v = ends and len(out) == 2 and out[1].startswith("EBBv")
        check(f"command {missing} bytes short, filled with 0x00, then <CR>: "
              + ("resynchronized" if ends else "still skipping"),
              out[:1] == [ERR6] and (expect_v if ends else len(out) == 1), out)
        ebb.resync()


def test_resync_while_waiting(ebb):
    '''A resync sent while a Y command waits for FIFO space: the V
    response comes only after that command's last record is queued.'''
    ebb.ok("CU,4,1")
    ebb.wait_idle()
    t0 = time.monotonic()
    # Three 0.5 s moves; with a FIFO size of 1 the third is queued at 0.5 s
    ebb.ser.write(y_command([y_record(12500, (100000, 0, 0))] * 3) + RESYNC + b"V\r")
    lines, t_ok, t_v = [], None, None
    while time.monotonic() - t0 < 5.0 and t_v is None:
        line = ebb.readline()
        if line:
            lines.append(line)
            if line == "OK" and t_ok is None:
                t_ok = time.monotonic() - t0
            if line.startswith("EBBv"):
                t_v = time.monotonic() - t0
    ebb.wait_idle()
    check("resync while a Y command waits for FIFO space: OK, then V at about 0.5 s",
          lines[:1] == ["OK"] and t_v is not None and 0.4 < t_ok <= t_v < 0.8,
          f"{lines} OK at {t_ok}, V at {t_v}")


def test_es_with_queued_y(ebb):
    '''ES stops Y moves that are executing and queued.'''
    ebb.ok("CU,4,24")
    ebb.wait_idle()
    ebb.ok("CS")
    rec = y_record(2500, (2000000, 0, 0), (-2000000, 0, 0))   # 100 ms, 596 steps
    out = ebb.reply(y_command([rec] * 12))
    time.sleep(0.25)
    es = ebb.reply(b"ES\r")
    ebb.ser.write(b"QM\r")
    qm = ebb.readline()
    pos = ebb.values("QS")
    fifo = int(ebb.ok("QU,6")[0].split(",")[1])
    ebb.ok("CU,4,1")
    check("ES with Y moves queued: Interrupted = 1, motion stopped, FIFO empty",
          out == ["OK"] and es == ["1", "OK"] and qm == "QM,0,0,0,0" and fifo == 0
          and 0 < pos[0] < 6 * 596 and abs(pos[0] + pos[1]) <= 1,
          f"{out} {es} {qm} QS {pos} FIFO {fifo}")


def test_limit_during_blocked_y(ebb):
    '''A limit switch trip while a Y command waits for FIFO space: the
    remaining records are dropped, and the command is still acknowledged.
    The board trips itself: the pen servo output (RB1) is turned off, the
    limit switch is set to trip when RB1 is high, and a queued SC,1,2
    restarts the servo pulses once the first command's moves are done.'''
    ebb.ok("SC,1,0")                        # pen servo output off: RB1 low
    time.sleep(0.1)
    highs = 0
    for _ in range(50):
        ebb.ser.write(b"PI,B,1\r")
        highs += ebb.readline().endswith(",1")
    ebb.ok("CU,4,3")
    ebb.wait_idle()
    ebb.ok("CS")
    ebb.ok("CU,53,1")
    ebb.ok("CU,52,2")
    ebb.ok("CU,51,2")                       # trip when RB1 is high
    rec1 = y_record(2500, (2000000, 0, 0), (-2000000, 0, 0))   # 100 ms, 596 steps
    rec2 = y_record(1250, (2000000, 0, 0), (-2000000, 0, 0))   # 50 ms, 298 steps
    ebb.ser.write(y_command([rec1] * 3) + b"SC,1,2\r" + y_command([rec2] * 12))
    out = []
    t_end = time.monotonic() + 5
    while time.monotonic() < t_end and len(out) < 4:
        line = ebb.readline()
        if line:
            out.append(line)
    ebb.wait_idle()
    pos = ebb.values("QS")
    ebb.ser.write(b"QG\r")
    qg = int(ebb.readline(), 16)
    for cmd in ("CU,51,0", "CU,53,0", "CU,4,1", "R"):
        ebb.ok(cmd)
    check("limit trip during a blocked Y: acknowledged, rest dropped, reported",
          highs == 0 and out[:3] == ["OK"] * 3 and len(out) == 4
          and out[3].startswith("Limit switch triggered") and qg & 0x80
          and 3 * 596 - 3 <= pos[0] < 3 * 596 + 6 * 298 and abs(pos[0] + pos[1]) <= 1,
          f"RB1 high {highs}/50, replies {out}, QG {qg:02X}, QS {pos}")


def test_timing(ebb):
    '''Firmware cost per move, parsing only (CU,256,1), and the rate of
    1 ms moves sent in batches of 10 at FIFO depth 24.'''
    ebb.ok("CU,256,1")
    rec = y_record(1000, (390383, 7779, -1001), (-195234, -2501, 7))
    t3 = b"T3,1000,99999945,123463,-1001,-49999909,-40009,7\r"
    for name, data, replies in (("Y, batches of 10", y_command([rec] * 10) * 20, 20),
                                ("T3", t3 * 200, 200)):
        t0 = time.monotonic()
        ebb.ser.write(data)
        n = 0
        while n < replies and ebb.readline() == "OK":
            n += 1
        dt = time.monotonic() - t0
        print(f"    {name}: {dt * 1e6 / 200:.0f} us per move ({n} replies)")
    ebb.ok("CU,256,0")
    ebb.ok("CU,4,24")
    for ticks in (25, 5, 2):        # 1 ms, 200 us and 80 us moves
        batch = y_command([y_record(ticks, (8388607, 0, 0), (-8388607, 0, 0))] * 10)
        ebb.wait_idle()
        t0 = time.monotonic()
        for _ in range(100):
            ebb.reply(batch)
        ebb.wait_idle()
        dt = time.monotonic() - t0
        print(f"    1000 moves of {ticks * 40} us: {dt:.3f} s ({1000 / dt:.0f} moves/s; "
              f"motion alone {1e6 / (ticks * 40):.0f} moves/s)")
    ebb.ok("CU,4,1")


def test_reboot(ebb):
    '''After reboot, a CR and LF before the first command are ignored.'''
    # Close the port before the EBB drops off USB, and reopen the same EBB
    # (by nickname, or the only one connected) after it comes back.
    ebb.ser.write(b"RB\r")
    ebb.ser.flush()
    time.sleep(0.05)
    ebb.ser.close()
    time.sleep(3)
    t_end = time.monotonic() + 10
    while True:
        try:
            ebb.ser = serial.Serial(find_port(ebb.spec), timeout=1)
            break
        except (serial.SerialException, SystemExit):
            if time.monotonic() > t_end:
                raise
            time.sleep(0.5)
    time.sleep(0.2)
    out = ebb.reply(b"\r\n" + y_command([y_record(25)], leading_cr=False))
    check("after reboot: leading CR and LF ignored", out == ["OK"], out)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("port", nargs="?")
    ap.add_argument("--timing", action="store_true")
    args = ap.parse_args()
    ebb = EBB(find_port(args.port))
    ebb.spec = args.port
    ebb.ser.write(b"V\r")
    v = ebb.readline()
    print(v)
    try:
        ebb.version = tuple(int(x) for x in v.split()[-1].split("."))
    except ValueError:
        ebb.version = (0,)
    tests = [test_replies_and_errors, test_debug_print, test_data_bytes, test_packet_splits,
             test_resync, test_limit_switch, test_fifo_full, test_auto_enable, test_cu4_range,
             test_header_cr, test_error_latch, test_resync_while_waiting,
             test_es_with_queued_y,
             test_limit_during_blocked_y]
    if args.timing:
        tests.append(test_timing)
    tests.append(test_reboot)
    for test in tests:
        print(test.__name__)
        try:
            test(ebb)
        except Exception as e:      # e.g. firmware without Y
            check(f"{test.__name__}: completed", False, repr(e))
            ebb.resync()
            for cmd in (b"CU,10,0\r", b"CU,255,0\r", b"CU,256,0\r", b"CU,2,1\r",
                        b"CU,51,0\r", b"CU,50,1\r"):
                ebb.ser.write(cmd)
            ebb.resync()
    passed = sum(1 for _, ok in results if ok)
    print(f"\n{passed}/{len(results)} checks passed")
    sys.exit(0 if passed == len(results) else 1)


if __name__ == "__main__":
    main()
