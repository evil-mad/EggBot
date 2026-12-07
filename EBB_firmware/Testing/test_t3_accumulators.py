#!/usr/bin/env python
# -*- encoding: utf-8 -#-

'''
test_t3_accumulators.py

Tests of T3's optional accumulator values (#275):

    T3,Intervals,Rate1,Accel1,Jerk1,Rate2,Accel2,Jerk2[,Clear[,Acc1,Acc2]]

With Acc1 and Acc2, the axes selected by Clear have their step accumulators
set to those values when the move starts, instead of being cleared. Run
against an EBB with nothing attached except USB:

    python3 test_t3_accumulators.py [port] [--nickname NAME] [--transcript FILE]

Checks the values directly (QU,200 after a move with no motion), each Clear
selection, the error cases, QM during such a move, and a pause and resume: a
series of T3 moves run straight through, and again with a pause after the
second move, during which the motors move away and back; the third move then
restores the accumulators read at the pause. Both runs must end at the same
positions (QS) and accumulators (QU,200).
'''

import time

import ebb_test_util as u
from test_cmd_motion import accumulators, model_t3, qs, s32, tdiv

ERR6 = b"!6 Err: Invalid parameter value\r\n"

# A series of jerk-limited moves, each (Intervals, (Rate, Accel, Jerk) per axis)
MOVES = [
    (1500, ((40000000, 3000, 7), (-25000000, -2000, 5))),
    (800, ((47000000, -9000, 11), (-31000000, 4000, -3))),
    (1200, ((30000000, 2500, -4), (-25000000, -1500, 2))),
    (600, ((-10000000, 7000, 0), (12000000, -3000, 1))),
]


def cleared(axes):
    '''The accumulators that Clear = 3 gives a T3 with these axes: 0, or
    2^31 - 1 for an axis that starts in the negative direction.'''
    out = []
    for r, a, j in axes:
        rate = s32(r - tdiv(a, 2) + tdiv(j, 6))     # as T3 pre-adjusts it
        first = next((v for v in (s32(rate + a), s32(a + j), j) if v != 0), 0)
        out.append(0x7FFFFFFF if first < 0 else 0)
    return tuple(out)


def t3(move, extra=""):
    n, ((r1, a1, j1), (r2, a2, j2)) = move
    return f"T3,{n},{r1},{a1},{j1},{r2},{a2},{j2}{extra}"


def idle_state(ebb):
    ebb.wait_idle()
    return qs(ebb), accumulators(ebb)


def test_values(ebb, r):
    r.item = "T3 (accumulator values)"
    ebb.ok("CS")
    ebb.ok("T3,1,0,0,0,0,0,0,3,123456789,2147483647")
    pos, acc = idle_state(ebb)
    r.check("Clear 3 with values: both accumulators set, no motion",
            acc == (123456789, 2147483647) and pos == (0, 0), (pos, acc))
    ebb.ok("T3,1,0,0,0,0,0,0,1,5,6")
    r.check("Clear 1: axis 1 set, axis 2 unchanged", idle_state(ebb)[1] == (5, 2147483647))
    ebb.ok("T3,1,0,0,0,0,0,0,2,7,8")
    r.check("Clear 2: axis 2 set, axis 1 unchanged", idle_state(ebb)[1] == (5, 8))
    ebb.ok("T3,1,0,0,0,0,0,0,3,0,0")
    r.check("values of 0", idle_state(ebb)[1] == (0, 0))
    # The values replace the usual Clear, including its negative start
    ebb.ok("T3,1,-1000,0,0,-1000,0,0,3,1000,2000")
    pos, acc = idle_state(ebb)
    r.check("negative rates: the values are used, not the negative start",
            acc == (0, 1000) and pos == (0, 0), (pos, acc))
    # A move after one with values runs as usual (Steps[1] and DelayCounter,
    # which carry the values, do not leak into it)
    pos, acc = idle_state(ebb)
    ebb.ok("T3,1000,10000000,0,0,-10000000,0,0")
    pos2, acc2 = idle_state(ebb)
    expect = model_t3(1000, ((10000000, 0, 0), (-10000000, 0, 0)), acc=acc)
    r.check("the next T3 runs from the accumulators that were set",
            (tuple(p2 - p for p, p2 in zip(pos, pos2)), acc2) == expect, (pos, pos2, acc2, expect))


def test_errors(ebb, r):
    r.item = "T3 (accumulator values)"
    ebb.ok("CS")
    ebb.ok("T3,1,0,0,0,0,0,0,3,11,22")
    idle_state(ebb)
    for cmd, name in (("T3,1,0,0,0,0,0,0,0,1,2", "Clear 0 with values"),
                      ("T3,1,0,0,0,0,0,0,4,1,2", "Clear 4 with values"),
                      ("T3,1,0,0,0,0,0,0,3,2147483648,1", "Acc1 above 2147483647"),
                      ("T3,1,0,0,0,0,0,0,3,1,4294967295", "Acc2 above 2147483647"),
                      ("T3,1,0,0,0,0,0,0,3,-1,1", "a negative value")):
        resp = ebb.raw(cmd)
        r.check(f"{name}: !6, nothing changed", resp == ERR6 and idle_state(ebb)[1] == (11, 22), resp)
    resp = ebb.raw("T3,1,0,0,0,0,0,0,3,1")
    r.check("Acc1 without Acc2: an error, nothing changed",
            b"Err" in resp and idle_state(ebb)[1] == (11, 22), resp)
    resp = ebb.raw("T3,1,0,0,0,0,0,0,3,1,2,3")
    r.check("an extra parameter: an error, nothing changed",
            b"Err" in resp and idle_state(ebb)[1] == (11, 22), resp)


def test_qm(ebb, r):
    r.item = "T3 (accumulator values)"
    ebb.ok("CS")
    ebb.ok("T3,12500,85899346,0,0,0,0,0,3,1,2")     # 0.5 s, axis 1 only
    time.sleep(0.2)
    resp = ebb.raw("QM")
    r.check("QM during the move: axis 1 moving, axis 2 not", resp.startswith(b"QM,1,1,0,"), resp)
    ebb.wait_idle()
    resp = ebb.raw("QM")
    r.check("QM after the move: idle", resp.startswith(b"QM,0,0,0,0"), resp)


def test_pause_resume(ebb, r):
    r.item = "T3 (pause and resume)"
    # Straight through
    ebb.ok("CS")
    for i, m in enumerate(MOVES):
        ebb.ok(t3(m, ",3" if i == 0 else ""))
    straight = idle_state(ebb)
    pos, acc = (0, 0), (0, 0)
    for i, (n, axes) in enumerate(MOVES):
        (d1, d2), acc = model_t3(n, axes, acc=cleared(axes) if i == 0 else acc)
        pos = (pos[0] + d1, pos[1] + d2)
    r.check("straight run matches the model", straight == (pos, acc), (straight, (pos, acc)))

    def paused_run(restore):
        ebb.ok("CS")
        for i, m in enumerate(MOVES[:2]):
            ebb.ok(t3(m, ",3" if i == 0 else ""))
        at_pause = idle_state(ebb)
        # Move away and back
        ebb.ok("SM,300,137,-91")
        ebb.ok("SM,300,-137,91")
        back = idle_state(ebb)
        extra = ",3,%d,%d" % at_pause[1] if restore else ""
        ebb.ok(t3(MOVES[2], extra))
        for m in MOVES[3:]:
            ebb.ok(t3(m))
        return at_pause, back, idle_state(ebb)

    at_pause, back, end = paused_run(False)
    r.check("the move away and back returns to the same position, with different accumulators",
            back[0] == at_pause[0] and back[1] != at_pause[1], (at_pause, back))
    r.check("without restoring the accumulators, the run ends differently", end != straight,
            (end, straight))
    at_pause, back, end = paused_run(True)
    r.check("with the accumulators restored, the run ends exactly as the straight run",
            end == straight, (end, straight))


if __name__ == "__main__":
    u.run("T3 accumulator values (#275)", [test_values, test_errors, test_qm, test_pause_resume])
