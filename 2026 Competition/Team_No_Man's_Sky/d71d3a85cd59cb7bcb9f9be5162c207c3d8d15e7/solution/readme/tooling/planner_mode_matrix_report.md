# Planner-mode matrix — benchmark run report

Durable summary of the one-off planner-mode-matrix benchmark campaign (ingested
from the pruned root `TESTING_REPORT.md`). The campaign swept flagship planners
and the full EPIBT series across the four planner modes on simple/tunnel/maze-A/B+room-A/B+rand-A/B/C/D.

**The full score tables** (36 algorithms × {DEFAULT, STEP, SYNC_STEP, TICK}, per
family, absolute and relative) live in the maintained wiki page
[`../../../wiki/experiments/planner_mode_matrix.md`](../../../wiki/experiments/planner_mode_matrix.md)
and were ingested there at wiki refresh. This page keeps the durable,
tooling-relevant parts: methodology, the test-harness coverage-gap bug it
uncovered, the heatmap-infra correctness check, and the artifact index. It is a
run log, not an active config recommendation — `solution/src/utils/config.hpp` is
the source of truth for the current default (currently `EPIBTX + STEP`).

## Methodology

- Metric everywhere: **Σ finished tasks** (throughput = the eval score driver).
- All runs through `scripts/run_remote.sh` (rsync → build → run → pull) on the
  bench server.
- Schedulers `GREEDY`, guidances `ENABLE` (GG on), executors `PRIORITY_TPG`,
  `--combined-mode`, `--delay enable`.
- `--steps 10000`; EPIBT horizon depth = 3 (`(3)`). Threading
  `--parallel 32 --threads 1`.
- Budget: simple/tunnel `--plan-budget-ms 1000`; maze-A/B+room-A/B+rand-A/B/C/D used per-scenario table
  budgets (NOT overridden).
- Map families: **simple** (simple-1..8), **tunnel**
  (tunnel-2,4,8,10,12,14,16,18,20,22,24), **maze-A/B+room-A/B+rand-A/B/C/D** (maze-A/B, room-A/B,
  rand-A/B/C/D).
- Modes (`LORR_PLANNER_MODE`): **DEFAULT** (full multi-step plan, executor
  PRIORITY_TPG), **STEP** (async worker on boundary), **SYNC_STEP** (synchronous
  solver on boundary), **TICK** (per-tick replan).

### Commands (through run_remote.sh)

```bash
# Per family (maze-A/B+room-A/B+rand-A/B/C/D omits --plan-budget-ms):
run_remote.sh bench --scenarios <family> --planners "EPIBTX(3)" "MSEPIBTX(3)" \
  --schedulers GREEDY --guidances ENABLE --executors PRIORITY_TPG --combined-mode \
  --delay enable --steps 10000 [--plan-budget-ms 1000] \
  --env-sweep LORR_PLANNER_MODE=DEFAULT,STEP,SYNC_STEP,TICK --heatmaps png --parallel 32 --threads 1

# EPIBT series sweep: --planners EPIBT(3) EPIBT2(3) EPIBT5(3) ... EPIBT37(3),
#                     --env-sweep LORR_PLANNER_MODE=DEFAULT,STEP,SYNC_STEP (no TICK)
```

## Champions (Σ finished tasks)

Best per family after the SYNC_STEP fix below (full tables in the wiki page):

| Family | Champion | Σ finished |
|---|---|--:|
| simple-1..8 | `EPIBTX TICK` | 1017 |
| tunnel-2..24 | `EPIBTX SYNC_STEP` | 4378 |
| maze-A/B+room-A/B+rand-A/B/C/D maze/room/rand | `EPIBT27 SYNC_STEP` | 37960 |

Durable takeaways from the matrix:
- **STEP** is the most reliable mode — nonzero for every version, ≥0.83 of the
  family best on tunnel/maze-A/B+room-A/B+rand-A/B/C/D for almost all.
- **SYNC_STEP** is best on tunnel (EPIBTX) and on maze-A/B+room-A/B+rand-A/B/C/D (EPIBT27), near-top on
  simple; working across the whole series after the fix.
- **TICK** (only run for EPIBTX/MSEPIBTX) tops only EPIBTX-simple; dead for
  MSEPIBTX.
- **DEFAULT** is consistently weakest on tunnel/maze-A/B+room-A/B+rand-A/B/C/D. No "higher version =
  better" trend.

## Test-harness coverage-gap bug: SYNC_STEP zero on EPIBT18–33 (durable lesson)

**Symptom:** EPIBT18–33 in SYNC_STEP gave Σ≈0 (simple=5, tunnel=0, maze-A/B+room-A/B+rand-A/B/C/D=0) in
every family. EPIBT≤17 and EPIBT≥34 worked.

**Diagnosis (counter-experiment, budget 8000ms):** `finished=0, entryTimeouts=0,
plannerErr=0, exit=0`, wall ~0.4s → **NOT a timeout and NOT a crash** — the
planner answered correctly but emitted an empty plan → agents stood still.

**Root cause:** the route
`SYNC_STEP` → `next_command_sync_step_planner` → `next_command_micro_planner` →
**`run_micro_solver`** (`solution/src/executor/executor_dispatch.cpp`) had a
`switch(pt)` covering only 18 versions (EPIBT, EPIBT2, EPIBT5–17, EPIBT34–37),
**with no `default` and no EPIBT18–33 cases**, and those headers were not
`#include`d. An uncovered planner type → empty `horizon` → `W` (wait) for all
agents → 0 tasks. The bridge switch for DEFAULT/STEP covered all 34, which is why
those modes worked; TICK went through the same broken path.

**Fix:** added 16 `#include planner/epibt18..33/*.hpp` and 16 `case`s for
EPIBT18–33 in `run_micro_solver` (pattern
`solver(robots,end_time,epibt_seed); solve(); take_horizon()`, as in the bridge).

**Verification (simple SYNC_STEP, before→after):** EPIBT18 5→829, EPIBT20 5→742,
EPIBT26 5→877, EPIBT30 5→648, EPIBT33 5→815 — all 16 landed at 618–877 (neighbour
range). Build rc=0.

**Unexpected payoff:** the fix surfaced the best maze-A/B+room-A/B+rand-A/B/C/D config the bug had been
hiding behind a zero — **EPIBT27 SYNC_STEP = 37960** (new absolute maze-A/B+room-A/B+rand-A/B/C/D
champion, +9% over the prior EPIBT20 STEP 34764); EPIBT26 SYNC_STEP 34320 was
also hidden.

**Durable lesson:** a `switch` over planner types with no `default` silently
mis-scores (zeros) any type added later but not wired into every dispatch route.
A coverage assert / `default`-branch fail-fast would have turned a silent zero
into a loud error. See also the project rule on unified planner dispatch across
all modes (memory `feedback_unified_planner_dispatch`).

## Heatmap infrastructure (correctness check)

- C++ `src/heatmap.cpp` + hook in `src/driver.cpp` (gated `LORR_HEATMAP`, set by
  `benchmark.py` on `--heatmaps png`): reconstructs trajectories from
  `start[]` + `actualPaths` (MAPF_T model) → per-cell `visit/wait/forward/rotate`
  + `walls` → written to `out.json["heatmap"]`.
- `scripts/benchmark.py::render_heatmap_pngs_from_field` renders PNGs from that
  field (percentile palette, walls black).
- Correctness invariant held exactly: `Σ visit == makespan × agents` (simple-1
  10000×1; rand-A 10000×1500 = 15,000,000).

## Artifact index (log folders from the campaign)

| folder | contents |
|---|---|
| `logs_modematrix_{simple,tunnel,dense}/` | Test 1: out.json + heatmap PNG + CSV (EPIBTX/MSEPIBTX × 4 modes) |
| `logs_epibtseries_{simple,tunnel,dense}/` | Test 2: CSV (34 EPIBT × 3 modes) |
| `logs_epibtseries_dense_winners_heatmaps/` | 96 heatmap PNGs of top dense versions (EPIBT20/24/12 STEP) |
| `logs_epibt1833_syncfix/{simple,tunnel,dense}_syncstep_fixed.csv` | SYNC_STEP rerun of EPIBT18–33 after the fix |

Companion (pruned) docs from the same campaign: `MODE_MATRIX_HEATMAP_RESULTS.md`
(Test 1 + heatmap), `EPIBT_SERIES_SWEEP.md` (Test 2),
`ALL_ALGOS_RESULTS.md` / `ALL_ALGOS_RELATIVE.md` (summaries).

## Related

- [`../../../wiki/experiments/planner_mode_matrix.md`](../../../wiki/experiments/planner_mode_matrix.md) — full score tables (durable ingest).
- [`run_remote.md`](run_remote.md) — the runner used for all these benchmarks.
- [`../planners/planner_modes.md`](../planners/planner_modes.md) — planner-mode semantics.
