# Planner: EPIBTX Family

## Current Config

- Status: current
- As of: `2026-06-08`, HEAD `f8a697f`
- Evidence: [solution/src/utils/config.hpp](../../solution/src/utils/config.hpp)

`kDefaults` currently sets:

- planner type: `PlannerType::EPIBTX`
- planner mode: `PlannerMode::STEP`
- EPIBT depth: `3`
- `op_weight_lambda`: `0`

This is code truth. Older research that calls `PMSEPIBTX_LNS` or
`EPIBTX_MICRO` the current flagship is historical unless revalidated against
`config.hpp`.

## Mode Matrix

- Status: current evidence, not necessarily final default
- Evidence: [planner_mode_matrix_report.md](../../solution/readme/tooling/planner_mode_matrix_report.md)
  (consolidates pruned root `TESTING_REPORT.md` + `ALL_ALGOS_RESULTS.md`)

Important results with `GG ENABLE`, depth `3`, delay enabled, `10000` ticks:

| Family | Best Result |
|---|---:|
| simple-1..8 | `EPIBTX TICK = 1017` |
| tunnel-2..24 | `EPIBTX SYNC_STEP = 4378` |
| dense maze/room/rand | `EPIBT27 SYNC_STEP = 37960` |

Key reading: `EPIBTX STEP` is a pragmatic default, but raw mode-matrix results
do not say "STEP dominates every map". The best mode varies by family.

## EPIBTX_TICK

- Status: promising but not default
- Evidence: `prompt_next_session.md` pruned handoff,
  `solution/readme/planners/epibtx/epibtx_tick.md`,
  [experiments/epibtx_tick.md](../experiments/epibtx_tick.md)

Reported handoff results at commit `7ad2a95`:

- `EPIBTX_TICK` standalone vs `EPIBTX`: `+12.67% / +15.90%`.
- Micro per-tick: `+2.62% / -1.44%`, within variance.
- `EPIBTX_TICK_MICRO` vs `EPIBTX_MICRO`: `-3.13%`.

Interpretation: per-tick reservation improves standalone train-following on
rand maps, but inheritance/micro mode did not transfer cleanly. Do not promote
TICK to default without fresh paired runs.

## STEP LNS Evidence

- Status: source-backed historical experiment
- Evidence:
  [experiments/epibtx_lns_adaptive_fix.md](../experiments/epibtx_lns_adaptive_fix.md)

The adaptive STEP LNS fix report claims dense `+12.3%`, simple `+18.1%`, and
tunnel `+20.9%` for LNS-on vs plain STEP in that setup. This should be treated
as benchmark evidence, not proof that the current default path already uses the
same setting.

## Known Stale Point

Pruned source `prompt_next_session.md` says current submission
default is `EPIBTX_MICRO`; `config.hpp` says `EPIBTX + STEP`. Code wins.

## Next Checks

- Re-run the mode matrix if `kDefaults` changed after `f8a697f`.
- Validate `EPIBTX_TICK` on paired runs before any default switch.
- If using the pruned `prompt_next_session.md` synthesis, first separate
  implementation facts from stale config facts.
