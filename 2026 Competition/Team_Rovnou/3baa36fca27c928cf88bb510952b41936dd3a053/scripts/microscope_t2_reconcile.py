#!/usr/bin/env python3
"""T2 ledger reconciliation (docs/MICROSCOPE_PLAN.md §4) -- a re-runnable
instrument (parses a real [LEDGER] log line, no hardcoded transcription).

The fleet ledger's formal exit condition:
  1. completeness -- total == FORWARD + sum(loss channels) (no taxonomy hole).
  2. oracle projection -- if every agent-tick were productive FORWARD, tasks scale
     by 1/FORWARD_frac; each loss channel's task-equivalent sums to the gap.
  3. external cross-check -- compare the FORWARD-oracle multiple (1/FORWARD_frac)
     to the best team's (1/best_ratio, WEAKMAP §1). If the oracle multiple is
     SMALLER, loss-elimination alone cannot reach the best team: the residual is
     path efficiency (longer FORWARD paths per task), which a per-tick ledger does
     not capture.

Usage:
  scripts/microscope_t2_reconcile.py <run.log> <numTaskFinished> <best_ratio>
    e.g. LORR_TRACE_LEDGER=on ... --problem random ...
         scripts/microscope_t2_reconcile.py results/latest/random.log 172 0.48

CAVEAT (audit B3): the IDLE code = goal_locations empty, which on cap-limited maps
(room) conflates cap-PARKED agents with genuinely task-less ones. Resolve bundled
with the SM4 cap re-sweep before reading room's IDLE share as pure starvation.
"""
import re
import sys

CHANNELS = ["IDLE", "DLY-SELF", "EXEC-STOP", "HEADON", "DLY-AMP", "QUEUE",
            "ROT", "DEADHEAD", "WAIT-PLAN"]


def parse_ledger(path):
    line = None
    for ln in open(path):
        if "[LEDGER]" in ln:
            line = ln  # keep the last (cumulative) one
    if line is None:
        sys.exit(f"no [LEDGER] line in {path} (run with LORR_TRACE_LEDGER=on)")
    def g(key):
        m = re.search(rf"{re.escape(key)}=(-?\d+)", line)
        return int(m.group(1)) if m else 0
    total = g("total")
    fwd = g("FORWARD")
    ch = {c: g(c) for c in CHANNELS}
    return total, fwd, ch


def main():
    if len(sys.argv) < 4:
        sys.exit(__doc__)
    log, tasks, ratio = sys.argv[1], int(sys.argv[2]), float(sys.argv[3])
    total, fwd, ch = parse_ledger(log)
    loss = sum(ch.values())
    fwd_frac = fwd / total if total else 0.0

    print(f"=== {log} (tasks={tasks}, FORWARD={100*fwd_frac:.1f}%) ===")
    print(f"  (1) completeness: total={total} == FORWARD+loss={fwd+loss} -> "
          f"{'OK' if fwd + loss == total else 'HOLE'}")
    oracle = tasks / fwd_frac if fwd_frac else 0.0
    gap = oracle - tasks
    print(f"  (2) oracle(all-FORWARD)={oracle:.0f} tasks, gap={gap:.0f}. "
          "per-channel task-equivalent (sums to gap):")
    exp = 0.0
    for c in CHANNELS:
        te = ch[c] / fwd * tasks if fwd else 0.0
        exp += te
        if te >= 0.5:
            print(f"        {c:<10} {te:6.1f} tasks")
    print(f"      channels sum = {exp:.0f} (== gap {gap:.0f}: "
          f"{'OK' if abs(exp - gap) < 1.5 else 'MISMATCH'})")
    best = tasks / ratio if ratio else 0.0
    print(f"  (3) FORWARD-oracle multiple = {1/fwd_frac:.2f}x ; "
          f"best-team multiple (WEAKMAP {ratio}x) = {1/ratio:.2f}x")
    if oracle >= best:
        print(f"      -> loss-elimination REACHES the best team "
              f"({oracle:.0f} >= {best:.0f})")
    else:
        print(f"      -> loss-elimination falls SHORT by {best-oracle:.0f} tasks: "
              "a PATH-EFFICIENCY residual (longer FORWARD paths) the tick ledger "
              "cannot capture -- a co-equal front with loss reduction.")


if __name__ == "__main__":
    main()
