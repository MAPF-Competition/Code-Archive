# Archive Synthesis: Performance Architecture Review

## Raw Source

- `REVIEW_perf_arch.md`

## Status

Historical roadmap review. Useful for sequencing risk, less reliable for current
score estimates.

## Key Claims

- iron-fix was ranked above broader hot-path or per-tick work for the reviewed
  submission context.
- Per-tick MSEPIBTX was judged realistic but higher-risk than initial plans
  suggested.
- Shared smart-distance / hot-path optimization needed profiling evidence
  before being trusted.
- Per-tick reservation and hot-path optimization overlap and should not be
  double-counted.
- CI/smoke coverage was called out as a practical blocker for risky changes.

## Current Caveats

The score gap and flagship context are stale. Use the review for risk framing,
not current prioritization without fresh data.

## Maintained Links

- [planner/epibtx.md](../planner/epibtx.md)
- [archive/per_tick_msepibtx_plan.md](per_tick_msepibtx_plan.md)
- [archive/hot_path_optimizations.md](hot_path_optimizations.md)

## Next Check

If reviving hot-path work, add measured profile evidence rather than relying on
estimated millisecond savings.
