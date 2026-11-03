# Current State

As of `2026-06-08`, HEAD `f8a697f`.

## Code Truth

The current default planner in `solution/src/utils/config.hpp` is:

- `PlannerType::EPIBTX`
- `PlannerMode::STEP`
- EPIBT depth `3`
- scheduler `TOPK_HUNGARIAN_GREEDY`
- `op_weight_lambda = 0`
- `tflow_guide = false`

This supersedes older research notes that describe the active flagship as
`PMSEPIBTX_LNS(3) + TOPK_HUNGARIAN_GREEDY + GG=ENABLE + PRIORITY_TPG`.
Those notes remain valuable as historical evidence for the May roadmap, but
must not be treated as current config without rechecking code.

## Active Handoff

The pruned `prompt_next_session.md` handoff said the recent focus was EPIBTX
per-tick reservation:

- `EPIBTX_TICK` standalone showed roughly `+12%..+16%` in saved runs.
- `EPIBTX_TICK_MICRO` regressed against `EPIBTX_MICRO` in submission micro mode.
- The next technical thread is improving how per-tick reservation interacts
  with micro/inheritance, or finding a useful standalone deployment.

Status: current technical handoff, but stale on current default config. The
handoff says `EPIBTX_MICRO` is default; current `config.hpp` says `EPIBTX +
STEP`.

## Maintained Pages

- [planner/epibtx.md](planner/epibtx.md) - current
  planner config, mode matrix, and EPIBTX_TICK status.
- [planner/traffic_flow.md](planner/traffic_flow.md) - TFLOW state and
  methodology.
- [scheduler/assignment.md](scheduler/assignment.md) - scheduler default and
  historical assignment backlog.
- [executor/dispatch.md](executor/dispatch.md) - executor dispatch constraints
  and backlog.
- [maps/warehouse.md](maps/warehouse.md) - fulfill family status.
- [maps/dense.md](maps/dense.md) - maze/room/rand status.
- [experiments/planner_mode_matrix.md](experiments/planner_mode_matrix.md) -
  mode matrix summary.
- [experiments/tflow_fulfill_20260604.md](experiments/tflow_fulfill_20260604.md)
  - noisy TFLOW screen.
- [coverage.md](coverage.md) - ingest coverage for existing files.
- [archive/README.md](archive/README.md) - archived May deep-dive ingest.
- [docs/solution_readme.md](docs/solution_readme.md) - older solution docs
  ingest.
- [experiments/loop_ideas_history.md](experiments/loop_ideas_history.md) -
  iterative improvement history ingest.

## Research Memory Shape

The wiki preserves three generations of memory:

- May synthesis that used to live under `solution/research/`.
- Iterative improvement logs under `loop_ideas/` (raw files pruned
  `2026-06-07`, recoverable from git; synthesis kept in
  [experiments/loop_ideas_history.md](experiments/loop_ideas_history.md)).
- June TFLOW and EPIBTX_TICK notes from pruned root-level handoff docs.

After `origin/main` commit `2a9b8ea`, many raw research files are no longer in
the working tree. The wiki keeps maintained summaries and marks those raw
artifact IDs as historical/pruned instead of linking to missing files.

## Testing Rule

Per `solution/CLAUDE.md`, local builds and local `lifelong` runs are prohibited
for this project. Benchmark/build verification goes through
`./scripts/run_remote.sh` with explicit user confirmation unless an already
approved automation cycle is running.
