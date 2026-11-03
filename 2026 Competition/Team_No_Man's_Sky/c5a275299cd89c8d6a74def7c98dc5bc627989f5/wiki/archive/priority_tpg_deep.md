# Archive Synthesis: PRIORITY_TPG Deep Dive

## Raw Source

- `priority_tpg_deep.md`

## Status

Historical executor deep dive. Useful for executor invariants and sweep surface.

## Key Claims

- `PRIORITY_TPG` rebuilds per-tick reservations in priority order rather than
  relying on a persistent TPG queue.
- Priority combines distance, staged-plan length, blocked age, delay, and
  optional chain behavior.
- `random_tie_break`, `chain_bonus`, and weight ratios were important candidate
  sweep surfaces.
- Predictive collision finalization can reduce errors but may over-stop traffic
  in some cases.

## Current Caveats

The exact current executor default and config values must be read from current
`config.hpp` and executor code.

## Maintained Links

- [executor/dispatch.md](../executor/dispatch.md)
- [archive/review_sched_exec.md](review_sched_exec.md)

## Next Check

Before changing executor defaults, make a paired sweep page with per-family
regression thresholds.
