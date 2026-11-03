# P5 — R7 re-measured on the eval-identical host, after the P-slate

Host: ekusiadadus@ssh.almightty.org, Ubuntu 22.04.5, GCC 11.4.0 (the evaluation
toolchain). ONE binary for both arms; the arm is selected only by `LORR_CONTROLLER`
(A = atlas, B = the incumbent default). Identical limits (`-s 3000 -d 2`). Runner:
`atlas/tools/s7_abba.sh` shape, re-parameterised for 3000 ticks; registered delay seeds
are instance-JSON copies (`delayConfig.seed`), and the arm ORDER alternates across seeds
(s0 AB, s1 BA, s2 AB, s3 BA) so host drift cancels in the paired deltas.

Small maps: 4 seeds each — maze-example_40, room-example_150, random-example_400.
Big maps: 2 seeds each — fulfill-example_2500, orz-example_1800, iron-mini_2000.
36 runs total (18 pairs).

## R7 NAMED GATES — PASS on every atlas arm (all 18)

    busy_after_deadline = 0        all_wait_streak_max = 0        late_windows = 0
    numScheduleErrors   = 0        numPlannerErrors    = 0

Reading rule: the bridge FORCE-PRINTS its `[ATLAS:PLAN]` / `[ATLAS:LIVE]` headline on
every window that violates a gate, so a clean log is a positive statement, not an
absence of evidence. Reproduce with `python3 p5_stats.py .` in this directory (it reads
the committed logs and summary.json and re-derives both the table and the gate verdict).

## Paired ABBA vs the incumbent planner (3000 ticks)

| map | n | atlas | incumbent | mean Δ | 95% t-CI | sign p |
|---|---|---|---|---|---|---|
| random-400   | 4 | 871–1039 | 2301–2321 | −1339.8 | [−1447.8, −1231.7] | 0.125 |
| maze-40      | 4 | 98–154   | 285–303   | −179.8  | [−230.7, −128.8]   | 0.125 |
| room-150     | 4 | 59–64    | 376–437   | −340.5  | [−387.4, −293.6]   | 0.125 |
| orz-1800     | 2 | 132–134  | 1030–1047 | −905.5  | [−1000.8, −810.2]  | 0.5   |
| ironmini-2000| 2 | 95–99    | 606–670   | −541.0  | [−922.2, −159.8]   | 0.5   |
| fulfill-2500 | 2 | 391–432  | 4967–4996 | −4570.0 | [−5014.7, −4125.3] | 0.5   |

## What changed since the S-slate (the previous R7)

The S-slate closed CORRECTNESS and left a planner that was correct and inert. Its R7
measured atlas at ZERO tasks on fulfill / orz / iron-mini, and 16 vs 1163 on random.

| map | S-slate R7 | this R7 |
|---|---|---|
| random | 16 | **871–1039** |
| maze | 8 | **98–154** |
| room | 15 | **59–64** |
| fulfill | **0** | **391–432** |
| orz | **0** | **132–134** |
| iron-mini | **0** | **95–99** |

The three big maps had been zero for the entire campaign. They are not zero any more,
and every gate is clean while they are not.

## Honest verdict

Atlas is now a WORKING planner on every eval map, with the correctness and liveness
gates holding on the evaluation toolchain. It is still 2.3x–11x below the incumbent on
throughput. That gap is the next body of work, and it is a PERFORMANCE gap, not a
functional one — the sign test at n=4 cannot fall below p=0.125, but the confidence
intervals exclude zero decisively and no run of either arm produced a single schedule or
planner error.

Raw output JSONs stay on the remote under `results/p5_abba/`; their sha256 are pinned in
`summary.json` (they are tens of MB of actualPaths each). Everything needed to re-derive
the table and the gate verdict is committed here.
