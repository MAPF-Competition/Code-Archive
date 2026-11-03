# Phase-1 World observe-only tracker — test results

Date: 2026-07-16 · Branch: `main` (untracked: `solution/src/bridge/world.{cpp,hpp}` +
diffs in `CMakeLists.txt`, `executor_dispatch.cpp`, `config.{cpp,hpp}`, `motion_metrics.cpp`).

## Exact command
```
./scripts/run_remote.sh --scenario dense --env-sweep LORR_WORLD_OBSERVE=0,1 \
    --parallel 16 --threads 1 --steps 10000 --build-jobs 32
```
`dense` = simple(8)+tunnel(13)+maze(13)+room(12)+rand(4) = **50 scenarios**; env-sweep →
**100 cells** (cell `00`=OFF/observe=0 flagship baseline, `01`=ON/observe=1). Flagship
kDefaults (PEPIBTX_LNS/STEP, TOPK_HUNGARIAN_GREEDY/BACKGROUND, PRIORITY_TPG, guidance
ENABLE), real delay, `LORR_STATS` ON (so `metrics.world.events` SoA is populated).

## 1. Build / run health — CLEAN
- Build: **rc=0**, 31.5 s (configure 1.8 s + build 29.7 s, jobs=32). World bridge compiled cleanly.
- Sim: remote `benchmark.py rc=0`; **all 100 out.json produced, all CSV exit codes = 0, no crashes, no missing cell.**
- 501 total schedule "errors" + the large numPlannerErrors are the standard flagship per-tick
  predict-miss metrics (identical channel on both arms, exit 0) — not failures.

## 2. Observe-only / byte-identity (MAIN check) — HOLDS

Call-site is gated `if (env && config.world.observe)` (executor_dispatch.cpp:4646) →
**OFF path never calls the observer = byte-identical flagship.** The observer (world.cpp)
only *reads* `env.system_states` + `TaskDataCache` under mutex and writes its own metrics;
it never mutates env / staged_actions / schedule / task_pool. Its only side channel is
**wall-clock CPU** (an O(N)/tick scan + event pushes), which under the wall-clock plan budget
shifts planner solve-iteration counts → run-to-run trajectory drift (not state mutation).

### Group totals (numTaskFinished, OFF vs ON)
| map    | OFF     | ON      | Δ    | Δ%      |
|--------|---------|---------|------|---------|
| simple | 1544    | 1556    | +12  | +0.777% |
| tunnel | 7190    | 7130    | −60  | −0.834% |
| maze   | 12002   | 12122   | +120 | +1.000% |
| room   | 18494   | 18802   | +308 | +1.665% |
| rand   | 79299   | 79282   | −17  | **−0.021%** |
| **TOTAL** | **118529** | **118892** | **+363** | **+0.306%** |

- Large-count / low-noise scenarios (the statistically reliable ones) are all within noise:
  rand-A −0.146%, rand-B −0.580%, rand-C −0.084%, rand-D +0.553%; room-600 −1.0%, room-300 −1.2%.
- Small-count / bimodal cells swing hard: **max |Δ%| = 40.1% at maze-120** (1446→866), maze-50
  +19.3%, maze-160 +21.0%, maze-600 +22.9%, tunnel-22 −9.3%, tunnel-24 +13.7%, simple-8 +13.4%.
  Signs are **mixed and ON is often HIGHER** (maze/room/simple groups all +) → this is the
  documented run-to-run nondeterminism + maze bimodality (`project_sim_nondeterministic`,
  "maze бимодален"), NOT a systematic observer bias (overhead could only *reduce* planner
  time, yet ON gains as often as it loses). Aggregate rand −0.02% / TOTAL +0.31% = no perturbation.

**Verdict: observe-only holds.** State guarantee is exact (OFF path untouched; observer
provably non-mutating). ON-vs-OFF per-scenario spread is timing/bimodality noise, confirmed
benign by the near-zero aggregate and the mixed-sign scatter. *Caveat:* this single OFF-vs-ON
run cannot fully separate observer wall-clock overhead from pure noise; a control OFF-vs-OFF
run would show the same spread — recommended if strict byte-identity proof (beyond the code-level
gate) is ever required.

## 3. metrics.world presence (ON cells) — 50/50 PRESENT
Every ON cell emits `metrics.world` with `observed_ticks` ∈ [9987, 9999] (=10000 real ticks
minus the seed tick; heavy room cells stop a few short), and `hard_commit_total`, `done_total`,
`agents_in_delay_ticks`, `max_delay_bracket`, `max_delay_age`, plus the `events` SoA sub-object.
OFF cells: `metrics.world` **ABSENT** (correct — gated on `observed_ticks>0`).

## 4. Ground-truth aggregate (done_total vs numTaskFinished) — MATCH
- `hard_commit_total ≥ done_total` for **all 50** cells (excess = tasks committed but in-flight
  at sim end; e.g. rand-A 21142 ≥ 19760).
- residual (numTaskFinished − done_total): **mean 0.017%, max 0.402%, min −0.131%** — mostly
  exactly 0. rand cells: rand-A 9 (0.046%), rand-B 3, rand-C 1 (0.003%), rand-D 7 — all the
  expected ≤30-tick assignment-cache staleness.
- 4 cells show a benign **−1** residual (World done > numTF by 1: tunnel-14/16/20, maze-160) =
  a single completion detected at the sim boundary that the harness tallies at tick+1 (beyond sim).

| ON cell | observed_ticks | hard_commit | done_total | numTaskFinished | residual% |
|---------|----------------|-------------|------------|-----------------|-----------|
| rand-A  | 9999 | 21142 | 19760 | 19769 | 0.046% |
| rand-C  | 9999 | 35735 | 34406 | 34407 | 0.003% |
| room-A  | 9999 | 2051  | 1856  | 1856  | 0.000% |
| tunnel-2| 9999 | 250   | 248   | 249   | 0.402% |
| maze-40 | 9999 | 1303  | 1280  | 1280  | 0.000% |

## 5. Event-level join (metrics.world.events ⋈ harness `events`, key = (task_id, seq)) — MATCH
Harness `events` = `[timestep, agent, task_id, seq_id]` per waypoint reached
(TaskManager::check_finished_tasks); World emits hard_commit @ seq=1 (kind 1) and done @
seq=wpc (kind 2). Task waypoint count = `len(tasks[i][2])//2` (to_json emits row+col per waypoint).

| ON cell | world ev | matched | match-rate | FP | FN_done | FP_done | agent_mismatch |
|---------|----------|---------|-----------|----|---------|---------|----------------|
| simple-1| 204   | 204   | 100.0000% | 0 | 0 | 0 | 0  | (3-waypoint tasks)
| tunnel-2| 498   | 498   | 100.0000% | 0 | 1 | 0 | 0  |
| maze-1  | 40    | 40    | 100.0000% | 0 | 0 | 0 | 0  |
| room-1  | 20    | 20    | 100.0000% | 0 | 0 | 0 | 0  |
| rand-A  | 40902 | 40902 | 100.0000% | 0 | 9 | 0 | 0  |
| rand-C  | 70141 | 70136 | 99.9929%  | 5 | 1 | 0 | 20 |

- **Match-rate 99.99–100%, FP≈0, FP_done=0 everywhere.** The only 5 FP (rand-C) are hard_commit
  events at ticks 9984–9993 (last ~15 ticks) — a sim-boundary artifact, 0.007%.
- **FN_done ≤ the staleness residual** in every cell (0–9), exactly as expected from the 30-tick
  assignment-cache lag.
- `agent_mismatch` (≤20 in rand-C, 0 elsewhere among inspected) = a matched (task_id,seq) whose
  World agent label differs from harness — the cache-staleness reassignment signature; harmless
  because the join keys on (task_id, seq), not agent.
- Tick offset (world−harness) is mostly 0 (maze-1/room-1 exactly 0; tunnel-2 dominant bin {0:436})
  with a small negative tail — a labeling/phase artifact, not a detection error (join is seq-based).

## Verdict
- **Observe-only holds** (OFF byte-identical by gate; observer non-mutating; aggregate drift ≈0,
  per-scenario swings = documented maze/small-map nondeterminism).
- **Detection matches ground truth**: done_total ≈ numTaskFinished (mean 0.017% residual),
  hard_commit ≥ done everywhere, event-join match-rate ~100% with FP≈0 and FN bounded by the
  known 30-tick cache staleness.
- **No anomaly** attributable to the tracker. Boundary ±1 residuals and rand-C's 5 last-tick FP
  are benign edge effects.

## Raw data / archival paths
- Summary CSV: `logs/benchmark_results.csv` (100 rows; OFF/ON = `planner type`
  `CONFIG[world_observe=0|1]`, `test id` 0/1) + per-scenario `logs/benchmark_results_<scn>.csv`.
- Per-cell dumps: `logs/out/out_<scn>_{00,01}_CONFIG_CONFIG_CONFIG_CONFIG_world_observe={0,1}.json` (100 files, ~2.5 GB).
- Run log: `solution/loop_ideas/world/phase1_run.log`. Analysis script (keeper):
  `solution/loop_ideas/world/analyze_phase1.py` (reruns all of §1–5).
- Remote resource sample: `logs/remote_resources_20260716T075550Z_33349.csv`
  (cpu avg 51%/peak 94%, mem peak 15.5/128 GB — comfortable).
