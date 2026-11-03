# The baseline fails its own named liveness gates, and no verifier has ever looked

## What this is

Not a P4d finding. A finding about ATLAS AS IT SHIPS TODAY, discovered because an adversarial
pre-ship review noticed that `atlas/plans/evidence/p4d_abba/verify.sh` contained **zero occurrences
of the word `no_progress`** — and the binary had been printing `GATE_no_progress=FAIL` into the very
logs that verifier was re-deriving its verdict from.

## The gates

`atlas/exec/fleet_utilization.h` defines two named bars and the bridge prints their verdict on every
run (`framework_bridge_entry.cpp`):

* `GATE_no_progress (<= 0.10)` — the share of with-errand robots stuck **300 ticks** without a motion.
* `GATE_starved (<= 0.25)` — the share of with-errand robot-ticks with an empty queue.

## The baseline (P4d OFF), from the 160 committed arm logs

| instance | no_progress (bar 0.10) | starved (bar 0.25) |
|---|---|---|
| room | 0.014 | **0.437 FAIL** |
| orz | **0.189 FAIL** | **0.405 FAIL** |
| orz_lo | 0.087 | 0.231 |
| bos | 0.038 | 0.178 |
| random_hi | 0.011 | **0.610 FAIL** |
| maze | 0.027 | 0.169 |
| maze_hi | 0.062 | **0.650 FAIL** |
| random | 0.005 | 0.213 |
| fulfill | 0.005 | **0.307 FAIL** |
| ironmini | **0.205 FAIL** | 0.227 |

**The shipped default fails `GATE_starved` on five of ten instances and `GATE_no_progress` on two.**
Split by arm across all 160 logs: `starved` fails 8/8 seeds in BOTH arms on room, orz, orz_lo,
random_hi, maze_hi and fulfill; `no_progress` fails 8/8 in BOTH arms on orz and ironmini.

These are the fleet's own bars, printed by the fleet's own telemetry, on every run this campaign has
made. **No verify.sh in this repository has ever grepped for them.**

## Why it matters, beyond the embarrassment

1. **A verdict that passes every gate it reads, while the binary shouts FAIL in the same log, is not
   a verdict.** The P4d ABBA said WIN on room while room's control arm was failing `GATE_starved`
   8/8 seeds. The win may well be real — but the harness that certified it was not looking.
2. **P4d makes one of them worse.** On orz, `no_progress` goes from 0.189 (already failing) to
   0.316-0.368. A mechanism that aggravates a pre-existing liveness defect must not ship on the
   strength of its task count alone.
3. **And it is the same shape as the campaign's other blind spots**: `order_cut` decomposed into
   buckets that did not close; three knobs that reached the banner and changed nothing; a common
   ledger validated against one class out of five. Every one of them was a gate that existed and was
   not read.

## Status

`p4d_abba/verify.sh` now fails on either gate. The baseline failures are UNEXPLAINED and are the
next node after P4d: a fleet that leaves a quarter to two thirds of its with-errand robot-ticks
starved, and on two maps leaves a fifth of the fleet motionless for 300 ticks, is not a fleet whose
throughput is limited by ranking.
