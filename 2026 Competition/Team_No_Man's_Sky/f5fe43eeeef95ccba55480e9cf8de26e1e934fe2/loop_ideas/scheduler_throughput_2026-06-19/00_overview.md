# Scheduler-throughput improvement loop — campaign 2026-06-19

Driver: full prompt in [`loop_ideas/scheduler_throughput_loop_PROMPT.md`](../scheduler_throughput_loop_PROMPT.md).
Mission: maximize `numTaskFinished` of the task **SCHEDULER** only, on **dense** (Σ8) and
**fulfill-A**, under one frozen flagship config. Iterate idea→review→implement→bench→evaluate→commit.

## Frozen config (everything but scheduler)
| Axis | Value | Flag |
|---|---|---|
| planner | EPIBTX | `--planners EPIBTX` |
| guidance | GraphGuidance ENABLE | `--guidances ENABLE` |
| executor | PRIORITY_TPG | `--executors PRIORITY_TPG` |
| scheduler | under improvement (baseline TOPK_HUNGARIAN_GREEDY) | `--schedulers …` |
| ticks | 10000 | `--steps 10000` |
| delay | real pDelay | (no `--delay`) |
| scheduler mode | BACKGROUND (compiled default) | `LORR_SCHEDULER_MODE` to A/B |

## Canonical run commands (verified against benchmark.py argparse)
`--scenarios`/`--scenario` are aliases; `--schedulers nargs="+"`; `dense` = maze-A/B + room-A/B +
rand-A/B/C/D; `fulfill-A` valid key (`warehouse.domain/fulfill-A.json`). PRIORITY_TPG/EPIBTX/ENABLE
all valid choices.

**dense** (16-way parallel, single-thread cells):
```
./scripts/run_remote.sh --scenarios dense \
  --planners EPIBTX --guidances ENABLE --executors PRIORITY_TPG \
  --schedulers TOPK_HUNGARIAN_GREEDY --steps 10000 --parallel 16 --threads 1
```
**fulfill-A** (1 large map, 16 threads, serial cells) — SEPARATE invocation:
```
./scripts/run_remote.sh --scenarios fulfill-A \
  --planners EPIBTX --guidances ENABLE --executors PRIORITY_TPG \
  --schedulers TOPK_HUNGARIAN_GREEDY --steps 10000 --parallel 1 --threads 16
```
Knob A/B: add `--env-sweep LORR_*=v1,v2,…` (repeatable) on dense first, promote survivors to fulfill-A.

## Acceptance & noise
- dense rand: ~0.5% within-run / ~2.5% between-run. fulfill-A: ~1–3% single-run (claims <3% → 3-run median).
- Accept iff: no regression on either map beyond its noise band AND improves ≥1 beyond noise; one global config.
- dense first (cheap), promote survivors to fulfill-A. Else park default-off with measured deltas + reason.

## Known dead-ends (do NOT re-litigate — see PROMPT §7)
persist_dp (scaffolded, default-off, rejected fulfill-A −0.35%), step_stretch (harmful), lookahead-in-BG
(harmful), one-step consider/score gate (kills tunnels), warm-start between plannings (forbidden),
hybrid backend by map-type (forbidden — only `*_RANDOM_ONLY` effect gating). BG+reassign+guard=6 ≈ +18%
is the ADOPTED baseline, not an idea.

## Log
- **Iter 0 (in progress):** fresh frozen-config baselines. dense + fulfill-A with `--schedulers
  TOPK_HUNGARIAN_GREEDY LNS` (TOPK = baseline, LNS = reference to decide if flagship type should change).
  Combined into one invocation per map (extra scheduler axis, same threading — sanctioned by PROMPT §4.3).
