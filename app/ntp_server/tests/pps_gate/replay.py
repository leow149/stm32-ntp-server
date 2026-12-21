#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Replay the 2026-12-21 power-cycle PPS sequence through the servo's step rule (servo.c),
without and with the receiver-validity gate. Input: the /log capture of that boot and the
receiver tAcc series from Prometheus (absent = not valid). Mirrors servo.c: once stepped,
|err| > SLEW_NS needs 3 consecutive seconds agreeing within 1 ms; > STEP_NS steps.
"""
import re, sys
SLEW_NS, STEP_NS, TACC_MAX = 20_000, 500_000, 100_000

log, tacc_file, t0 = sys.argv[1], sys.argv[2], int(sys.argv[3])  # t0: UTC s of uptime 0
tacc = {}
for line in open(tacc_file):
    t, v = line.split()
    tacc[int(t)] = float(v) * 1e9
def rx_ok(utc):
    # newest NAV-TIMEUTC sample at most 10 s old (Prometheus step), valid and accurate
    for d in range(0, 11):
        if utc - d in tacc:
            return tacc[utc - d] < TACC_MAX
    return False

pulses = []
for m in re.finditer(r'\[ *(\d+)\] PPS \d+: (?:outlier (-?\d+) ns|err +([+-]?\d+) ns|STEP by (-?\d+) ns)', open(log).read()):
    up = int(m.group(1))
    if m.group(2): err = int(m.group(2))
    elif m.group(3): err = int(m.group(3))
    else: continue          # the original step line, its pulse is the 3rd consistent one
    pulses.append((up, err))

def run(gate):
    pend_n, pend_err, steps = 0, 0, []
    for up, err in pulses:
        # errors as logged, i.e. against the clock as it really was (the real steps included)
        if gate and not rx_ok(t0 + up):
            pend_n = 0
            continue
        if abs(err) > SLEW_NS:
            pend_n = pend_n + 1 if pend_n and abs(err - pend_err) < 1_000_000 else 1
            pend_err = err
            if pend_n < 3:
                continue
        else:
            pend_n = 0
        if abs(err) > STEP_NS:
            steps.append((up, -err)); pend_n = 0
    return steps

for g in (False, True):
    s = run(g)
    print(("with gate   " if g else "without gate"), f"{len(s)} steps", [(u, f"{d/1e6:+.1f} ms") for u, d in s])
