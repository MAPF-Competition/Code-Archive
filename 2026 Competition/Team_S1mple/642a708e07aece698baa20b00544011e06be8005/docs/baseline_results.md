# Baseline Results

This file records reproducible local baselines that we use to compare later
CUDA and scheduling changes against the original starter-kit behavior.

## Original Starter-Kit Baseline

- Source commit: `917b6e7` (`Initial commit`)
- Capture date: `2026-04-02`
- Capture branch/worktree: baseline was run from a separate worktree rooted at
  `/tmp/LORR26_baseline_917b6e7`
- Current branch storing the baseline: `track-combined`

### Scenario

- Input: `example_problems/random.domain/random_32_32_20_100.json`
- Simulation time: `1000`
- Team size: `100`
- Delay config: taken directly from the input JSON

### Environment

- Runner: containerized run
- Container image: `nvidia/cuda:12.4.1-base-ubuntu22.04`
- Rationale: the host machine crashes in Boost.Log global initialization when
  launching `lifelong`, so the baseline was captured in a clean container
  instead of directly on the host

### Command

```bash
./build/lifelong \
  --inputFile ./example_problems/random.domain/random_32_32_20_100.json \
  --output ./local/output/baseline_random_32_32_20_100_s1000.json \
  --prettyPrintJson true \
  --outputScreen 3 \
  --fileStoragePath ./local/preprocessed \
  --simulationTime 1000
```

### Result

- Output JSON snapshot:
  [baselines/original_starterkit/random_32_32_20_100_s1000.json](/data1/yangjs/LORR26_BomBooooo/baselines/original_starterkit/random_32_32_20_100_s1000.json)
- `numTaskFinished`: `86`
- `makespan`: `1000`
- `numPlannerErrors`: `0`
- `numScheduleErrors`: `0`
- `numEntryTimeouts`: `0`
- Approximate wall-clock runtime: `97.9s`

### Timing Notes

The wall-clock estimate is derived from the log timestamps:

- first log line: `2026-04-02 15:18:09.922`
- last log line before process exit: `2026-04-02 15:19:47.822`

That delta is about `97.9s`.

### Notes

- This is a local comparison baseline, not an online leaderboard score.
- The baseline is intentionally preserved from the original starter-kit logic so
  that later `track-combined` improvements can be compared on the same input and
  horizon.

## Official Start-Kit v3.1.0 Default 5000-Tick Baseline

- Capture date: `2026-04-15`
- Upstream repository: `https://github.com/MAPF-Competition/Start-Kit`
- Upstream version: `v3.1.0`
- Upstream commit: `9bc75d9dd9883de049294ab2981bf325bbe19d49`
- Official clone used for the run:
  `/data1/yangjs/LORR26_official_startkit_v3.1.0`
- Preserved baseline artifact:
  `baselines/official_startkit_v310_default_5000_20260415`
- Original run output root:
  `/data1/yangjs/LORR26_official_startkit_v3.1.0/local/benchmarks/official_startkit_v310_5000_baseline_20260415`

This is the primary comparison baseline for later optimization work on the
official public default Start-Kit scenarios. It was run from the upstream
official source, not from the modified development workspace.

### Scope

The public upstream Start-Kit contains seven default example inputs. Hidden or
split names such as `fulfill-A/B/C`, `maze-A/B`, and `room-A/B` were not present
in the public upstream repository and are therefore not part of this local
baseline.

### Run Parameters

- Simulation time: `5000`
- Output screen: `2`, so task/event data is present for stage accounting
- Stage buckets:
  `0-1665`,
  `1666-3332`,
  and
  `3333-5000`

### Total Summary

| Case | Sim Time | numTaskFinished | Wall (s) | MaxRSS KB | Entry Timeouts | Planner Errors | Schedule Errors |
|---|---:|---:|---:|---:|---:|---:|---:|
| `bos` | `5000` | `2131` | `465.20` | `9255424` | `0` | `0` | `0` |
| `fulfill` | `5000` | `7406` | `465.83` | `11575296` | `0` | `0` | `0` |
| `iron` | `5000` | `960` | `351.42` | `1231988` | `0` | `0` | `0` |
| `maze` | `5000` | `275` | `440.59` | `18944` | `0` | `0` | `0` |
| `orz` | `5000` | `1255` | `493.53` | `1722368` | `0` | `0` | `0` |
| `rand` | `5000` | `3345` | `446.47` | `592384` | `0` | `0` | `0` |
| `room` | `5000` | `408` | `443.19` | `154624` | `0` | `0` | `0` |

### Stage Summary

| Case | Total | Early | Mid | Late | Early/100 | Mid/100 | Late/100 |
|---|---:|---:|---:|---:|---:|---:|---:|
| `bos` | `2131` | `628` | `750` | `753` | `37.695` | `44.991` | `45.144` |
| `fulfill` | `7406` | `1519` | `2695` | `3192` | `91.176` | `161.668` | `191.367` |
| `iron` | `960` | `424` | `80` | `456` | `25.450` | `4.799` | `27.338` |
| `maze` | `275` | `146` | `75` | `54` | `8.764` | `4.499` | `3.237` |
| `orz` | `1255` | `516` | `507` | `232` | `30.972` | `30.414` | `13.909` |
| `rand` | `3345` | `1138` | `1105` | `1102` | `68.307` | `66.287` | `66.067` |
| `room` | `408` | `222` | `117` | `69` | `13.325` | `7.019` | `4.137` |

### Comparison Policy

Future optimization experiments on these official default scenarios should
compare against `stage_summary.csv` first, then use `summary.csv` for total
throughput, wall-clock, memory, and error checks. A change should not be treated
as a net improvement if it only improves total throughput while causing a large
early/mid/late regression on the same scenario.

For exploratory algorithm testing, apply the checkpoint policy before spending
the full 5000 ticks. Run checkpoints every `500` ticks by default, or every
`1000` ticks for broad sweeps, and stop a case after the first few checkpoints
if it has not beaten the baseline by a significant task-finished margin. The
repo rule and runner are documented in
`docs/benchmark_checkpoint_policy.md`; the runner is
`scripts/run_checkpoint_benchmark.py`.

## Historical Host Fallback Before Allowed-Layer Fix

- Capture date: `2026-04-04`
- Branch/worktree: current `track-combined` workspace
- Runner: host fallback run on local GPU `2`
- Output root:
  `local/benchmarks/public_benchmarks_gpu2_hostfallback`
- Cases file:
  `scripts/benchmark_public_cases.tsv`

### Why This Was A Host Fallback

The intended workflow was the container benchmark path described in
`docs/container_benchmark_workflow.md`, but the current host Docker setup could
not launch GPU containers:

- `docker run --gpus ...` failed with:
  `could not select device driver "" with capabilities: [[gpu]]`
- `docker run --runtime=nvidia ...` failed with:
  `exec: "nvidia-container-runtime": executable file not found in $PATH`

So the suite was executed directly on the host with the same benchmark scripts
and fixed case list.

### Summary

| Case | Sim Time | Status | numTaskFinished | Wall (s) | Timeout | Notes |
|---|---:|---|---:|---:|---|---|
| `random_32_32_20_100_s1000` | `1000` | `ok` | `85` | `98.690` | `false` | close to the preserved starter-kit random baseline (`86`) |
| `paris_1_256_250_s1000` | `1000` | `failed` | `n/a` | `3.220` | `false` | planner timed out at timestep `0`, then process dumped core |
| `brc202d_500_s1000` | `1000` | `ok` | `10` | `101.330` | `false` | high RSS, but completed |
| `warehouse_small_200_s1000` | `1000` | `ok` | `415` | `98.510` | `false` | strongest result in this suite |
| `sortation_large_2000_s500` | `500` | `failed` | `n/a` | `3.080` | `false` | planner timed out at timestep `0`, then process dumped core |

### Planner Timing Field

The benchmark harness records planner timing fields from output JSON when
available. For this host fallback run, the generated output files contained an
empty `plannerTimes` list for all successful cases, so:

- `plannerEpisodes = 0`
- `plannerTimeTotalSec = 0`
- `plannerTimeMeanSec = 0`
- `plannerTimeMaxSec = 0`

This appears to be a property of the current branch/runtime output rather than a
benchmark harness parsing bug.

### Failure Pattern On Large Public Cases

The two failing public cases showed the same pattern in their stdout logs:

- many tasks revealed at timestep `0`
- `[timestep=0] planner timeout`
- `[timestep=0] planner cannot run because the previous run is still running`
- `timeout: the monitored command dumped core`

This section is preserved as historical context only. It should not be used as
the current host reference baseline because the allowed-layer executor fix and
benchmark timing recovery landed afterwards.

## Track-Combined Public Suite Host Baseline

- Capture date: `2026-04-05`
- Branch/worktree: current `track-combined` workspace using only allowed
  modifications in the combined layer and benchmark scripts
- Runner: direct host run on local GPU `2`
- Output root:
  `local/benchmarks/public_benchmarks_gpu2_host_allowed_only`
- Cases file:
  `scripts/benchmark_public_cases.tsv`

### Summary

| Case | Sim Time | Status | numTaskFinished | Planner Episodes | Planner Total (s) | Planner Mean (s) | Planner Max (s) | Wall (s) | Entry Timeouts |
|---|---:|---|---:|---:|---:|---:|---:|---:|---:|
| `random_32_32_20_100_s1000` | `1000` | `ok` | `86` | `100` | `98.020` | `0.980` | `0.981` | `98.630` | `0` |
| `paris_1_256_250_s1000` | `1000` | `ok` | `26` | `71` | `94.052` | `1.325` | `1.705` | `96.370` | `290` |
| `brc202d_500_s1000` | `1000` | `ok` | `7` | `22` | `99.785` | `4.536` | `9.080` | `101.280` | `789` |
| `warehouse_small_200_s1000` | `1000` | `ok` | `407` | `100` | `97.924` | `0.979` | `0.980` | `98.550` | `0` |
| `sortation_large_2000_s500` | `500` | `ok` | `7` | `11` | `47.592` | `4.327` | `13.787` | `51.630` | `390` |

### Interpretation

- This is the fixed local host reference for development on GPU `2`.
- It is now stable on all five public cases, so later host-side tuning should
  compare against this table instead of the older fallback run.
- The host baseline is consistently below the evaluation-like container on some
  larger maps, especially `paris` and `warehouse_small`.

## Track-Combined Public Suite Baseline In Evaluation-Like Container

- Capture date: `2026-04-05`
- Branch/worktree: current `track-combined` workspace using only allowed
  modifications in the combined layer and benchmark scripts
- Runner: Docker container on host GPU `2`, exposed inside the container as GPU `0`
- Base image: `pytorch/pytorch:2.5.1-cuda11.8-cudnn9-devel`
- Output root:
  `local/benchmarks/public_benchmarks_gpu2_container_allowed_only`
- Cases file:
  `scripts/benchmark_public_cases.tsv`

### Summary

| Case | Sim Time | Status | numTaskFinished | Planner Episodes | Planner Total (s) | Planner Mean (s) | Planner Max (s) | Wall (s) | Entry Timeouts |
|---|---:|---|---:|---:|---:|---:|---:|---:|---:|
| `random_32_32_20_100_s1000` | `1000` | `ok` | `86` | `100` | `98.034` | `0.980` | `0.981` | `98.660` | `0` |
| `paris_1_256_250_s1000` | `1000` | `ok` | `30` | `71` | `94.033` | `1.324` | `1.691` | `96.350` | `290` |
| `brc202d_500_s1000` | `1000` | `ok` | `7` | `22` | `99.385` | `4.518` | `9.092` | `100.690` | `784` |
| `warehouse_small_200_s1000` | `1000` | `ok` | `427` | `100` | `97.911` | `0.979` | `0.980` | `98.380` | `0` |
| `sortation_large_2000_s500` | `500` | `ok` | `8` | `11` | `47.330` | `4.303` | `13.547` | `51.430` | `390` |

### Allowed-Layer Fix

The earlier container baseline attempt exposed a crash when the initial planner
timed out before the first valid staged plan existed. The executor-side fix now
lives entirely in the editable combined layer, so protected starter-kit system
files remain untouched.

To keep local benchmark reporting useful without editing protected files:

- `Entry.cpp` emits `[LORR_ENTRY_TIMING]` markers during benchmark runs
- the benchmark harness parses those markers into planner timing statistics
- `numEntryTimeouts` in benchmark summaries is derived from counted
  `planner timeout` log lines

### Current Interpretation

- `paris_1_256_250_s1000` and `sortation_large_2000_s500` are now stable enough
  to benchmark locally in the evaluation-like container
- `brc202d_500_s1000` remains the slowest and most timeout-heavy successful case
- `warehouse_small_200_s1000` remains the strongest throughput case in this
  fixed public suite

## Host Versus Container Reference Table

Use this table to keep local development and evaluation-like runs separate.
Positive deltas mean the host did better; negative deltas mean the container did
better.

| Case | Host numTaskFinished | Container numTaskFinished | Delta (Host - Container) | Host Wall (s) | Container Wall (s) |
|---|---:|---:|---:|---:|---:|
| `random_32_32_20_100_s1000` | `86` | `86` | `0` | `98.630` | `98.660` |
| `paris_1_256_250_s1000` | `26` | `30` | `-4` | `96.370` | `96.350` |
| `brc202d_500_s1000` | `7` | `7` | `0` | `101.280` | `100.690` |
| `warehouse_small_200_s1000` | `407` | `427` | `-20` | `98.550` | `98.380` |
| `sortation_large_2000_s500` | `7` | `8` | `-1` | `51.630` | `51.430` |

### Comparison Notes

- Host and container wall-clock times are close, so the main difference is
  throughput rather than gross runtime budget.
- The largest current environment gap is `warehouse_small_200_s1000`, followed
  by `paris_1_256_250_s1000`.
- Future algorithm work should compare host experiments against the host table
  first, then promote promising changes to the container table before treating
  them as evaluation-relevant gains.

## Replay-Driven Guidance Asset Trial

- Capture date: `2026-04-05`
- Branch/worktree: current `track-combined` workspace
- Asset generator:
  `scripts/optimize_guidance_from_replays.py`
- Replay sources:
  `local/benchmarks/public_benchmarks_gpu2_host_allowed_only`
  and
  `local/benchmarks/public_benchmarks_gpu2_container_allowed_only`
- Final selected output root:
  `local/benchmarks/public_benchmarks_gpu2_host_replay_guidance_selected_v1`

### Selected Asset Policy

The first replay-driven pass was not uniformly positive across all public maps.
After repeated host and container validation, the current checked-in asset set
keeps replay-driven guidance only where it survived the stricter repeat-based
gate:

- kept as replay-guided:
  `assets/guidance/game.domain/brc202d.map.json`
  using the original `32`-edge replay asset rather than the later capped
  `16`-edge or `8`-edge trial variants
- reverted to topology-only:
  `assets/guidance/city.domain/Paris_1_256.map.json`
- reverted to topology-only:
  `assets/guidance/random.domain/random-32-32-20.map.json`
- reverted to topology-only:
  `assets/guidance/warehouse.domain/warehouse_small.map.json`
- reverted to topology-only:
  `assets/guidance/warehouse.domain/sortation_large.map.json`

### Host Validation Summary

| Case | Host Baseline | Replay-Asset Trial | Delta |
|---|---:|---:|---:|
| `random_32_32_20_100_s1000` | `86` | `91` | `+5` |
| `paris_1_256_250_s1000` | `26` | `27` | `+1` |
| `brc202d_500_s1000` | `7` | `7` | `0` |
| `warehouse_small_200_s1000` | `407` | `411` | `+4` |
| `sortation_large_2000_s500` | `7` | `6` | `-1` |

### Interpretation

- The replay-driven directional-bias script is promising, but host results are
  still noisy enough that single-run gains should be treated as provisional.
- `Paris` looked promising in early one-shot tests, but later repeated
  host/container validation did not confirm that replay guidance was a net win.
- `sortation_large_2000_s500` remains the clearest negative case and is still
  best left on topology-only guidance for now.

## Repeated Replay Validation For Paris And brc202d

- Capture date: `2026-04-05`
- Branch/worktree: current `track-combined` workspace
- Driver:
  `scripts/run_repeated_case_matrix.sh`
- Aggregate summarizer:
  `scripts/summarize_repeated_benchmarks.py`
- Run root:
  `local/benchmarks/paris_brc_repeats_v1`
- Default matrix:
  `3x host` on GPU `2`
  plus
  `3x container` on host GPU `2` exposed inside the container as GPU `0`

### Per-Run Results

| Env | Repeat | Paris | brc202d |
|---|---:|---:|---:|
| `host` | `1` | `27` | `9` |
| `host` | `2` | `23` | `8` |
| `host` | `3` | `28` | `8` |
| `container` | `1` | `31` | `10` |
| `container` | `2` | `29` | `7` |
| `container` | `3` | `24` | `6` |

### Aggregate Summary

| Env | Case | Repeats | numTaskFinished mean±std | Range | Wall mean±std (s) | Planner Total mean±std (s) |
|---|---|---:|---|---|---|---|
| `host` | `paris_1_256_250_s1000` | `3` | `26.000 +- 2.160` | `23..28` | `96.600 +- 0.355` | `94.804 +- 0.133` |
| `host` | `brc202d_500_s1000` | `3` | `8.333 +- 0.471` | `8..9` | `101.073 +- 0.345` | `97.067 +- 1.589` |
| `container` | `paris_1_256_250_s1000` | `3` | `28.000 +- 2.944` | `24..31` | `96.283 +- 0.155` | `94.555 +- 0.437` |
| `container` | `brc202d_500_s1000` | `3` | `7.667 +- 1.700` | `6..10` | `101.203 +- 0.090` | `96.801 +- 0.947` |

### Interpretation

- This confirms why replay-asset work must use repeated host validation rather
  than single-run anecdotes: `paris` varied from `23` to `28` across three
  host repeats.
- The same warning now also applies in the evaluation-like container: `Paris`
  ranged from `24` to `31` across three container repeats.
- Even with that variance, the host mean for `paris` landed exactly on the
  fixed host baseline (`26`), and the container mean landed below the earlier
  one-shot container baseline (`30`), so the current replay-guided `Paris`
  asset should be treated as "not yet proven better".
- `brc202d` looks modestly stronger than the fixed host baseline (`7`) across
  all three host repeats, but its container variance is still wide enough that
  it also needs more confirmation before being treated as a stable win.
- The current container means are:
  `Paris=28.0` versus the earlier container baseline `30`,
  and
  `brc202d=7.67` versus the earlier container baseline `7`.

## Paris Replay Rollback Validation

- Capture date: `2026-04-05`
- Change under test:
  `assets/guidance/city.domain/Paris_1_256.map.json`
  reverted from replay-guided back to
  `topology-only-v0`
- Run root:
  `local/benchmarks/paris_topology_repeats_v1`
- Matrix:
  `3x host` on GPU `2`
  plus
  `3x container` on host GPU `2` exposed inside the container as GPU `0`

### Topology Rollback Results

| Env | Repeat | Paris | brc202d |
|---|---:|---:|---:|
| `host` | `1` | `31` | `7` |
| `host` | `2` | `28` | `8` |
| `host` | `3` | `30` | `8` |
| `container` | `1` | `30` | `8` |
| `container` | `2` | `28` | `5` |
| `container` | `3` | `27` | `8` |

### Aggregate Comparison: Replay Paris vs Topology Paris

| Env | Case | Replay Mean±Std | Topology Mean±Std | Delta |
|---|---|---|---|---:|
| `host` | `paris_1_256_250_s1000` | `26.000 +- 2.160` | `29.667 +- 1.247` | `+3.667` |
| `container` | `paris_1_256_250_s1000` | `28.000 +- 2.944` | `28.333 +- 1.247` | `+0.333` |
| `host` | `brc202d_500_s1000` | `8.333 +- 0.471` | `7.667 +- 0.471` | `-0.667` |
| `container` | `brc202d_500_s1000` | `7.667 +- 1.700` | `7.000 +- 1.414` | `-0.667` |

### Interpretation

- Rolling Paris back to topology-only is clearly better on host:
  the mean rises from `26.0` to `29.67`, and the standard deviation drops from
  `2.16` to `1.25`.
- In the evaluation-like container, the mean also improves slightly from
  `28.0` to `28.33`, while the standard deviation drops sharply from `2.94` to
  `1.25`.
- This is enough evidence to keep `Paris` on topology-only guidance for now.
- `brc202d` moved around by less than one finished task on average between the
  two matrices, which is small enough to treat as noise rather than a true
  side-effect from the Paris rollback.

## brc202d Smaller-Step Replay Validation

- Capture date: `2026-04-06`
- Map under test:
  `assets/guidance/game.domain/brc202d.map.json`
- Goal:
  keep `Paris` on topology-only while testing whether a more conservative
  replay-guided `brc202d` asset could improve container stability without
  giving up host throughput
- Candidate progression:
  original replay-guided asset with `32` changed edges
  ->
  capped `16`-edge directional asset
  ->
  capped `8`-edge directional asset

### Smoke Screening

| Variant | Host Result | Container Result | Run Root |
|---|---:|---:|---|
| original replay (`32` edges) | repeated matrix only | repeated matrix only | `local/benchmarks/paris_brc_repeats_v1` |
| capped replay (`16` edges) | `9` | `6` | `local/benchmarks/brc_cap16_smoke` |
| capped replay (`8` edges) | `7` | `9` | `local/benchmarks/brc_cap8_smoke` |

The `16`-edge smoke looked better on host but clearly worse in the container,
while the one-shot `8`-edge smoke swung the other way. That was enough to
justify a full repeat run for the `8`-edge candidate, but not enough to adopt
either capped asset on its own.

### Full Repeat Comparison: Original Replay vs Capped `8`-Edge Replay

| Env | Metric | Original Replay Mean+-Std | Capped 8-Edge Mean+-Std | Delta |
|---|---|---|---|---:|
| `host` | `numTaskFinished` | `8.333 +- 0.471` | `7.000 +- 0.816` | `-1.333` |
| `container` | `numTaskFinished` | `7.667 +- 1.700` | `6.333 +- 0.471` | `-1.333` |
| `host` | `plannerTimeTotalSec` | `97.067 +- 1.589` | `96.785 +- 0.690` | `-0.282` |
| `container` | `plannerTimeTotalSec` | `96.801 +- 0.947` | `98.828 +- 0.317` | `+2.027` |

- Original replay root:
  `local/benchmarks/paris_brc_repeats_v1`
- Capped `8`-edge repeat root:
  `local/benchmarks/brc_cap8_repeats_v1`

### Interpretation

- The smaller-step `8`-edge variant did reduce variance in the container, but
  it did so by losing throughput rather than by preserving the original replay
  gains more reliably.
- Host throughput also regressed from `8.33` to `7.0`, so the capped variant
  is not a good local-iteration trade.
- Because the capped `8`-edge repeat is worse than the original `32`-edge
  replay asset in both environments, the checked-in `brc202d` guidance should
  stay on the original replay-guided file for now.
- The `16`-edge variant is also rejected for now; its single smoke run
  (`host=9`, `container=6`) showed an even less balanced trade-off.

## brc202d Corridor-Group Replay Validation

- Capture date: `2026-04-06`
- Goal:
  test a more structured offline optimizer for `brc202d` by switching from
  single-edge selection to straight corridor-run grouping over a larger replay
  set
- Replay source set:
  the original fixed host/container baselines plus all repeated
  `paris_brc_repeats_v1` host/container runs
- Generator update:
  `scripts/optimize_guidance_from_replays.py`
  now supports
  `--corridor-min-run-length`
  and
  `--max-corridor-groups`
  so directional replay edges can be regularized into a small number of
  straight corridor groups

### Selected Corridor Candidate

- Candidate root:
  `local/benchmarks/brc_corridor_a_repeats_v1`
- Asset shape:
  `117` changed edges across `4` kept corridor runs
- Key generator settings:
  `pair_percentile=0.95`
  `min_pair_threshold=10`
  `reverse_flow_multiplier=3.0`
  `reverse_flow_floor=10`
  `corridor_min_run_length=4`
  `max_corridor_groups=4`

### Repeat Comparison: Original Replay vs Corridor Grouping

| Env | Metric | Original Replay Mean+-Std | Corridor Group Mean+-Std | Delta |
|---|---|---|---|---:|
| `host` | `numTaskFinished` | `8.333 +- 0.471` | `6.667 +- 0.471` | `-1.667` |
| `container` | `numTaskFinished` | `7.667 +- 1.700` | `7.333 +- 0.943` | `-0.333` |
| `host` | `plannerTimeTotalSec` | `97.067 +- 1.589` | `97.003 +- 0.531` | `-0.064` |
| `container` | `plannerTimeTotalSec` | `96.801 +- 0.947` | `95.547 +- 0.451` | `-1.254` |

### Interpretation

- The corridor-group asset did what it was designed to do structurally: it
  collapsed hundreds of raw directional candidates into four long straight
  runs, and it also reduced container variance.
- That structural regularization still did not translate into better finished
  task counts. Host throughput dropped sharply, and the container mean also
  landed slightly below the original replay-guided asset.
- Because the corridor-group candidate loses more host throughput than it gains
  in stability, it should not replace the checked-in `32`-edge replay asset.
- The script support is still worth keeping. The next stronger experiment is to
  keep the corridor grouping machinery but change the replay source set rather
  than the grouping thresholds.
