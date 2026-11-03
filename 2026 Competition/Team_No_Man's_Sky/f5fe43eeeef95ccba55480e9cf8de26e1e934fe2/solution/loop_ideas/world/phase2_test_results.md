# Phase-2 `LORR_SCHEDULER_CONTINUOUS_HARD_COMMIT` — test results

Date: 2026-07-16 · Branch: `combined-1/world-per-tick-substrate`.
Flag: `scheduler.continuous_hard_commit` (default **false** = flagship, config.hpp:3941).
When ON, config.cpp:726-728 auto-forces `world.observe=true` (Phase-2 consumer reads World);
when OFF the block is never entered → byte-identical flagship, no `metrics.world`.

Context: Phase-2's committed-schedule correction is expected to be a **no-op** — the harness
force-pins idx>0 agents (`validate_task_assignment`), so the existing guard
`idx_next_loc>0 → is_taken` already prevents committed reassignment. This A/B measures only a
second-order worker-solve-efficiency residual. **KEEP threshold: a CONSISTENT ≥~2% fulfill
throughput gain (ON over OFF).** Expectation: within fulfill noise (~1-3% 1-run).

## Exact commands
```
# COMMAND 1 (primary — warehouse)
./scripts/run_remote.sh --scenarios fulfill-A fulfill-B \
    --env-sweep LORR_SCHEDULER_CONTINUOUS_HARD_COMMIT=0,1 \
    --parallel 2 --threads 16 --steps 10000 --build-jobs 32

# COMMAND 2 (regression — small maps), run AFTER command 1 fully finished
./scripts/run_remote.sh --scenario dense \
    --env-sweep LORR_SCHEDULER_CONTINUOUS_HARD_COMMIT=0,1 \
    --parallel 16 --threads 1 --steps 10000 --build-jobs 32
```
Serial: command 1 ran to full completion (build+run+pull, `benchmark.py rc=0`) before command
2 launched (shared remote build dir; never overlapped). No planner/scheduler overrides →
kDefaults flagship (PEPIBTX_LNS/STEP, TOPK_HUNGARIAN_GREEDY/BACKGROUND, PRIORITY_TPG, guidance
ENABLE). Real delay. Cells tagged `_00_...=0` (OFF) / `_01_...=1` (ON).

## 1. Build / run health — CLEAN
- **Command 1:** build **rc=0** (27.2 s, jobs=32); remote `benchmark.py rc=0`; phase-2 sim
  2189 s (sum wall 4254 s, parallelism ≈1.9×). All **4/4** out.json produced (fulfill-A/B ×
  {OFF,ON}), no crash, no missing cell. fulfill-A wall ≈1088–1096 s/cell (5000 ms budget),
  fulfill-B ≈1030–1039 s/cell (900 ms budget).
- **Command 2:** build **rc=0** (2.0 s incremental — no code change); remote `benchmark.py
  rc=0`; phase-2 sim 2128 s (parallelism ≈12.2×). All **100/100** out.json produced (50 dense
  scenarios × {OFF,ON}), no crash, no missing cell. rand cells wall ≈935–969 s (heaviest);
  simple ≈80 s.

## 2. fulfill A/B (PRIMARY) — WITHIN NOISE

`finished tasks` = `numTaskFinished` (main metric), from `logs/benchmark_results.csv`.

| scenario  | OFF    | ON     | Δ    | Δ%       | throughput OFF→ON |
|-----------|--------|--------|------|----------|-------------------|
| fulfill-A | 22412  | 22527  | +115 | **+0.513%** | 2.2412 → 2.2527 |
| fulfill-B | 36612  | 36561  | −51  | **−0.139%** | 3.6612 → 3.6561 |

- Both deltas are **well inside fulfill 1-run noise (~1-3%)**, magnitudes < 0.6%, and **signs are
  mixed** (A slightly +, B slightly −). Neither approaches the ≥2% KEEP threshold.
- **Verdict for §2: WITHIN NOISE.** ON is not ≥ OFF by ≥2% — the expected null result.

## 3. Redundancy confirmation

Scheduler reassign counters (`metrics.scheduler.reassign.*`, present on BOTH cells — flagship
metric, independent of world.observe). Derived `switch_after_open` = committed − before_open −
after_gone.

| cell         | committed | before_open | after_gone | **switch_after_open** | ever_thrashed | obs_ticks |
|--------------|-----------|-------------|------------|-----------------------|---------------|-----------|
| fulfill-A OFF| 87433     | 27847       | 22364      | **37222**             | 9851          | 354       |
| fulfill-A ON | 84946     | 25745       | 22478      | **36723**             | 9834          | 354       |
| fulfill-B OFF| 127968    | 37176       | 36594      | **54198**             | 4993          | 1569      |
| fulfill-B ON | 126458    | 36213       | 36541      | **53704**             | 4986          | 1557      |

**The derived `switch_after_open` is NOT ≈0 (it is 37k / 54k).** This contradicts the naive
expectation, and the reason is a counter-semantics subtlety I verified in code
(`scheduler_dispatch.cpp:364-391`): `committed_switch_total` increments on **every** committed-task
change including **fresh (prev = −1 → assigned)** commitments, but `switch_before_open` /
`switch_after_gone` only sub-classify the `prev ≥ 0` cases. So
`committed − before_open − after_gone` = **fresh reassignments** (idle→assigned through the
1-tick post-completion gap) **+** the genuine opened-task switches. In warehouse the fresh term
dominates (note `after_gone ≈ numTaskFinished` — one legit turnover per completion). There is **no
dedicated counter** for the pure "reassignment of an already-opened (idx>0) live task."

What the data DOES show for redundancy:
- **OFF ≈ ON on every counter** (ON marginally lower: committed −2.8%/−1.2%, before_open
  −7.5%/−2.6%, switch_after_open −1.3%/−0.9% for A/B). The flag barely perturbs reassignment and
  produces **no throughput payoff** → consistent with the correction being redundant with the
  harness's idx>0 pinning (a near-no-op), exactly as predicted.
- Config sanity (ON cells): `enable_reassign=1`, `reassign_cap=3000`, `bg_reassign_guard=6` — so
  the flag's precondition (reassign active) is satisfied; the null effect is not because reassign
  was off.

World commit sanity (`metrics.world`, ON cells only):

| ON cell   | hard_commit_total | done_total | numTaskFinished | OFF has metrics.world? |
|-----------|-------------------|------------|-----------------|------------------------|
| fulfill-A | 31999             | 22523      | 22527           | **NO** (absent)        |
| fulfill-B | 41210             | 36559      | 36561           | **NO** (absent)        |

- `hard_commit_total > 0` on both ON cells → **World detected commits** (sanity holds).
- `hard_commit_total > done_total` (excess = tasks committed-but-in-flight at sim end);
  `done_total ≈ numTaskFinished` → World detection matches ground truth.
- **OFF cells emit no `metrics.world`** (confirmed: no `hard_commit_total`, no `world` block) —
  correct, OFF never enables observe.

## 4. dense regression (OFF vs ON) — WITHIN NOISE, NO REGRESSION

`finished tasks` summed per map-group, `logs/benchmark_results.csv` (50 scenarios × 2 cells).

| group     | cells | OFF     | ON      | Δ      | Δ%        |
|-----------|-------|---------|---------|--------|-----------|
| simple    | 8     | 1576    | 1561    | −15    | −0.952%   |
| tunnel    | 13    | 5995    | 7185    | +1190  | +19.850%  |
| maze      | 13    | 12524   | 12537   | +13    | **+0.104%** |
| room      | 12    | 18407   | 18199   | −208   | −1.130%   |
| rand      | 4     | 79360   | 79265   | −95    | **−0.120%** |
| **TOTAL** |       | **117862** | **118747** | **+885** | **+0.751%** |

- The **statistically reliable large-count groups are all within noise**: rand (79k tasks)
  −0.120%, room (18k) −1.130%, maze (12.5k) +0.104%, simple (1.5k) −0.952%. Mixed signs, all
  < 1.2%.
- The **tunnel +19.85% is entirely two bimodal outlier cells** — tunnel-22 (OFF=79 → ON=639,
  +709%) and tunnel-14 (OFF=196 → ON=812, +314%). These are tiny-count cells that flip
  deadlock↔clear run-to-run (documented `project_sim_nondeterministic`, tunnel/maze bimodality;
  same signature as Phase-1's benign maze +40% swings). Hard-commit has no tunnel-specific
  mechanism, and the other 11 tunnel cells are flat.
- **Excluding the 2 bimodal outliers:** tunnel = **+0.245%**, and the whole-dense TOTAL =
  **−0.247%** (OFF 117587 → ON 117296). So the clean aggregate is flat/slightly negative.
- **Verdict for §4: WITHIN NOISE, no regression** (the +0.75% raw total is a 2-cell bimodal
  artifact, not a systematic effect) — exactly as expected (null committed effect; dense has
  few multi-waypoint tasks).

## 5. Verdict — WALL (leave default-off)

**WALL.** The worker-efficiency residual does NOT produce an out-of-noise fulfill gain:
- Primary fulfill A/B: **+0.513% (A) / −0.139% (B)** — mixed sign, both < 0.6%, far below the
  **≥2% KEEP threshold**, inside fulfill 1-run noise (~1-3%).
- Dense regression: clean aggregate **−0.247%** (raw +0.751% is a 2-cell tunnel bimodal
  artifact) — within noise, no regression.
- Redundancy confirmed: the flag barely perturbs scheduler reassign counters (OFF≈ON) and
  yields no throughput payoff — consistent with the committed-schedule correction being a
  no-op redundant with the harness's idx>0 pinning, as predicted. World commit detection is
  sane (hard_commit_total > 0 on ON; done_total ≈ numTaskFinished; OFF has no metrics.world).

This is the **expected, valid null outcome.** Keep `continuous_hard_commit` **default-off**.
The single-run-per-cell A/B cannot fully separate a sub-1% residual from noise; if a strict
proof were ever needed, an OFF-vs-OFF control would show the same per-cell spread — but there
is no signal worth chasing here.

## Raw data / archival paths
- Archive dir: `bench_results/phase2_hardcommit/` —
  `fulfill_benchmark_results.csv` (+ per-scenario A/B) + `fulfill_extract.txt`,
  `dense_benchmark_results.csv` (100 rows) + `dense_extract.txt`, both run logs.
- Live (transient) `logs/benchmark_results.csv` now holds the **dense** run (cmd2 overwrote the
  fulfill CSV, hence the archive above). Dense per-cell dumps:
  `logs/out/out_<scn>_{00,01}_..._scheduler_continuous_hard_commit={0,1}.json` (100 files).
- Fulfill per-cell dumps were wiped by cmd2's rsync --delete (~1.3 GB); the fulfill scalars
  (numTaskFinished, reassign.*, world.hard_commit_total) are preserved in `fulfill_extract.txt`.
- Run logs: `solution/loop_ideas/world/phase2_run_cmd1.log`, `phase2_run_cmd2.log`.
- Analyzer (keeper): `solution/loop_ideas/world/analyze_phase2.py` (`fulfill` / `dense` modes).
