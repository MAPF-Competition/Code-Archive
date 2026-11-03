# Container Benchmark Workflow

This document describes the local container benchmark workflow for the current
`track-combined` branch.

## Goals

- rerun a fixed public benchmark suite in a clean Docker environment
- record `numTaskFinished`, `plannerTimes`, wall time, and timeout status
- keep local development on host GPU `2` by default
- keep the runtime inside the container on visible GPU `0`

The host-to-container GPU mapping is:

- host local development default: GPU `2`
- container-visible default: GPU `0`

This means the container only sees one GPU and treats it as device `0`, which
matches the common single-GPU evaluation assumption.

## Reference Baselines

Keep host and container benchmark results separate.

- fixed host baseline on local GPU `2`:
  `local/benchmarks/public_benchmarks_gpu2_host_allowed_only`
- fixed evaluation-like container baseline:
  `local/benchmarks/public_benchmarks_gpu2_container_allowed_only`
- selected replay-guidance host trial:
  `local/benchmarks/public_benchmarks_gpu2_host_replay_guidance_selected_v1`

Current reference throughput:

| Case | Host GPU 2 | Container GPU 0 |
|---|---:|---:|
| `random_32_32_20_100_s1000` | `86` | `86` |
| `paris_1_256_250_s1000` | `26` | `30` |
| `brc202d_500_s1000` | `7` | `7` |
| `warehouse_small_200_s1000` | `407` | `427` |
| `sortation_large_2000_s500` | `7` | `8` |

Do not mix these two environments when evaluating small algorithm changes. Host
results are the fast local iteration gate; container results are the
evaluation-like confirmation gate.

Replay-driven guidance asset rebuilding is handled by:

- `scripts/optimize_guidance_from_replays.py`

That script consumes completed benchmark output JSON files, derives
direction-biased edge penalties from `actualPaths`, and rewrites map assets
under `assets/guidance/*`. The current checked-in asset set keeps the
replay-driven version only on maps that survived repeated host and container
validation; `Paris` has since been rolled back to topology-only. For
`brc202d`, smaller capped replay variants (`16` edges and `8` edges) were also
tested, but the full repeat run at
`local/benchmarks/brc_cap8_repeats_v1`
regressed relative to the original repeat matrix at
`local/benchmarks/paris_brc_repeats_v1`,
so the checked-in `brc202d` asset remains the original `32`-edge
replay-guided file. A later corridor-group experiment at
`local/benchmarks/brc_corridor_a_repeats_v1`
also regularized the asset successfully but still lost throughput, so that
candidate was rejected as well.

## Files

- benchmark case list:
  [benchmark_public_cases.tsv](/mnt/sda/home/yangjs/LORR26_BomBooooo/scripts/benchmark_public_cases.tsv)
- single benchmark runner:
  [run_benchmark_case.sh](/mnt/sda/home/yangjs/LORR26_BomBooooo/scripts/run_benchmark_case.sh)
- suite runner:
  [run_benchmark_suite.sh](/mnt/sda/home/yangjs/LORR26_BomBooooo/scripts/run_benchmark_suite.sh)
- repeated matrix runner:
  [run_repeated_case_matrix.sh](/mnt/sda/home/yangjs/LORR26_BomBooooo/scripts/run_repeated_case_matrix.sh)
- container entrypoint:
  [run_container_benchmarks.sh](/mnt/sda/home/yangjs/LORR26_BomBooooo/scripts/run_container_benchmarks.sh)
- summarizer:
  [summarize_benchmarks.py](/mnt/sda/home/yangjs/LORR26_BomBooooo/scripts/summarize_benchmarks.py)
- repeated-run summarizer:
  [summarize_repeated_benchmarks.py](/mnt/sda/home/yangjs/LORR26_BomBooooo/scripts/summarize_repeated_benchmarks.py)
- Docker build recipe:
  [Benchmark.Dockerfile](/mnt/sda/home/yangjs/LORR26_BomBooooo/docker/Benchmark.Dockerfile)

## Default Public Suite

The default suite fixes five public cases:

- `random_32_32_20_100_s1000`
- `paris_1_256_250_s1000`
- `brc202d_500_s1000`
- `warehouse_small_200_s1000`
- `sortation_large_2000_s500`

The last case is trimmed to `500` ticks for faster local iteration.

## Run Locally Without Docker

For a quick smoke run on the local machine:

```bash
CUDA_VISIBLE_DEVICES=2 \
./scripts/run_benchmark_case.sh \
  random_32_32_20_100_s1000 \
  ./example_problems/random.domain/random_32_32_20_100.json \
  1000 \
  ./local/benchmarks/manual_random
```

To run the whole fixed suite locally:

```bash
./scripts/run_benchmark_suite.sh
```

If `CUDA_VISIBLE_DEVICES` is unset, the suite defaults to host GPU `2`.

## Run In Docker

The container workflow defaults to:

- host GPU: `2`
- container-visible GPU: `0`

Run:

```bash
./scripts/run_container_benchmarks.sh
```

Useful overrides:

```bash
LORR_LOCAL_GPU_ID=2 \
LORR_CONTAINER_VISIBLE_GPU_ID=0 \
LORR_BENCH_WALL_TIMEOUT_SEC=1800 \
./scripts/run_container_benchmarks.sh
```

If you pass a custom cases file outside the repository, the helper will
bind-mount that file's parent directory into the container automatically, so
temporary smoke suites such as `/tmp/my_cases.tsv` work as expected.

If Docker build-time GPU detection is unavailable on your machine, the script
compiles inside the running container after the GPU is attached, so `compile.sh`
can auto-detect the correct architecture from the visible device.

If you want to pin the CUDA architecture explicitly:

```bash
LORR_CONTAINER_CUDA_ARCH=75 ./scripts/run_container_benchmarks.sh
```

If Docker group membership exists but is not active in the current shell, the
container helper may still fail at `docker info`. In that case, rerun through a
group-switched subshell:

```bash
sg docker -c './scripts/run_container_benchmarks.sh'
```

## Repeated Replay Validation

For repeated replay-guidance validation on a small whitelist of maps, use:

```bash
./scripts/run_repeated_case_matrix.sh \
  ./scripts/benchmark_public_cases.tsv \
  paris_brc_repeats_v1
```

Default behavior:

- selected cases:
  `paris_1_256_250_s1000`
  and
  `brc202d_500_s1000`
- host repeats: `3`
- container repeats: configurable, current recorded run root uses `3`
- host GPU default: `2`
- container-visible GPU default: `0`

Useful overrides:

```bash
LORR_HOST_REPEATS=5 \
LORR_CONTAINER_REPEATS=2 \
./scripts/run_repeated_case_matrix.sh \
  ./scripts/benchmark_public_cases.tsv \
  my_repeat_tag \
  paris_1_256_250_s1000 \
  brc202d_500_s1000
```

This writes:

- `local/benchmarks/<run_tag>/host_rNN/`
- `local/benchmarks/<run_tag>/container_rNN/`
- `local/benchmarks/<run_tag>/repeats.csv`
- `local/benchmarks/<run_tag>/aggregate.csv`
- `local/benchmarks/<run_tag>/aggregate.md`

Current repeated replay-validation root:

- `local/benchmarks/paris_brc_repeats_v1`

Current aggregate snapshot:

| Env | Case | Repeats | numTaskFinished mean±std | Range |
|---|---|---:|---|---|
| `host` | `paris_1_256_250_s1000` | `3` | `29.667 +- 1.247` | `28..31` |
| `host` | `brc202d_500_s1000` | `3` | `7.667 +- 0.471` | `7..8` |
| `container` | `paris_1_256_250_s1000` | `3` | `28.333 +- 1.247` | `27..30` |
| `container` | `brc202d_500_s1000` | `3` | `7.000 +- 1.414` | `5..8` |

This is the current reference workflow for replay-asset validation on
`Paris` and `brc202d`. Do not treat a single host run or a single container run
as conclusive.

## Outputs

Each benchmark suite writes under:

`local/benchmarks/<run_tag>/`

Important artifacts:

- `json/<case>.json`: raw planner output
- `logs/<case>.stdout.log`: stdout / stderr log
- `meta/<case>.meta.json`: extracted run summary
- `summary.csv`: machine-readable table
- `summary.md`: human-readable result table

The container helper also `chown`s the final `local/benchmarks/<run_tag>/`
directory back to the current host user so repeated reruns can clean old
artifacts without manual `sudo` or `docker` cleanup.

The summary table includes:

- `status`
- `numTaskFinished`
- `plannerEpisodes`
- `plannerTimeTotalSec`
- `plannerTimeMeanSec`
- `plannerTimeMaxSec`
- `wall_sec`
- `timed_out`
- `numEntryTimeouts`
- `numPlannerErrors`
- `numScheduleErrors`

## Timing Metrics Without Touching Protected Files

The official starter-kit stores `plannerTimes` and `numEntryTimeouts` inside
protected system files, so this repo does not modify that path.

Instead, the local benchmark workflow derives equivalent metrics from allowed
layers only:

- [Entry.cpp](/mnt/sda/home/yangjs/LORR26_BomBooooo/src/Entry.cpp) emits
  `[LORR_ENTRY_TIMING]` lines when `LORR_ENTRY_TIMING_STDOUT=1`
- [run_benchmark_case.sh](/mnt/sda/home/yangjs/LORR26_BomBooooo/scripts/run_benchmark_case.sh)
  parses those log lines into `plannerEpisodes`, `plannerTimeTotalSec`,
  `plannerTimeMeanSec`, and `plannerTimeMaxSec`
- the same benchmark script counts `planner timeout` log lines to recover a
  local `numEntryTimeouts` field in the benchmark summary, even though the raw
  output JSON from protected starter-kit code still reports `0`

This keeps the submission path compliant while preserving the benchmark data
needed for local iteration.

## Current Environment Note

On this remote host, Docker login may succeed while the current Linux user still
lacks Docker daemon access. If `docker info` reports:

`permission denied while trying to connect to the Docker daemon socket`

then the shell session still needs Docker group access, typically by opening a
new login shell after an admin adds the user to the `docker` group.

If `getent group docker` already lists the current user but `id` still does not
show the `docker` group in the current shell, `sg docker -c '...'` is the
fastest local workaround.

Earlier in setup, an additional GPU-container blocker was observed after Docker
daemon access was fixed:

- `docker run --gpus ...` failed with:
  `could not select device driver "" with capabilities: [[gpu]]`
- `docker run --runtime=nvidia ...` failed with:
  `exec: "nvidia-container-runtime": executable file not found in $PATH`

That issue was resolved by installing the NVIDIA container runtime, and the
current host can now execute GPU-backed benchmark containers successfully.
