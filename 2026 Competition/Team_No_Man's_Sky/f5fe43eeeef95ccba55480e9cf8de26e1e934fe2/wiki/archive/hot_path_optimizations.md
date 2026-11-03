# Archive Synthesis: Hot-Path Optimizations

## Raw Source

- `hot_path_optimizations.md`

## Status

Historical optimization idea bank for MSEPIBTX. Treat effect sizes as
hypotheses unless backed by measured profiles.

## Key Claims

- Shared smart-distance initialization across portfolio workers was proposed as
  a major time saver.
- Several smaller hot-path reductions were listed around robot desires,
  task-done checks, and stationary goal fast paths.
- The later performance review noted that some claimed millisecond savings were
  estimates, not profile measurements.

## Current Caveats

Current default is not the old PMSEPIBTX flagship. MSEPIBTX hot-path work may
not affect the active path unless that planner is re-enabled.

## Maintained Links

- [archive/review_perf_arch.md](review_perf_arch.md)
- [planner/epibtx.md](../planner/epibtx.md)

## Next Check

Capture a current profile before implementing any hot-path optimization.
