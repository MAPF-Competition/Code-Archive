# Autoresearch iter1 — broad bug sweep on recently-changed code

Lens: correctness sweep over commits `c7ac2bd..0f802bc` (dijkstra HM, scheduler-DHM,
op_inherit/EPIBTX, async_step_planner, executor_dispatch zero-predict) + uncommitted
`executor_dispatch.cpp`.

## Verified-CORRECT (false-alarm candidates, ruled out by reading code)
- `dynamic_heuristic_matrix.cpp:82` `if (dists[start_node] != 0u)` vs reference
  HM `== kInvalidDist` (heuristic_matrix.cpp:924). Different predicate but
  EQUIVALENT: `dists` is freshly `assign(_, kUnreachable=UINT32_MAX)`, so
  `!= 0u` is true for unseeded nodes and the post-set dedup (`==0 → skip`) matches
  the reference. Not a bug.
- `gait_tiebreak` int64 math (epibtx.cpp:1075): `dist*ops*32` with ops~64, dist~500
  ≈ 1M, no overflow. Default-off anyway.
- op_inherit + LNS path: the bias IS removed in the LNS branch
  (epibtx_lns.cpp:160-161) AND the non-LNS branch (async_step_planner.cpp:471).
  No bias-leak. `init_smart_dist_dp` fully recomputes the memo (epibtx.cpp:2457,2462),
  so `recompute_objective_unbiased()` is sound.
- Flag wiring config.cpp↔config.hpp for all new fields (gait_tiebreak, op_inherit,
  inherit_bonus, dhm_*) — present and matching. No default mismatch.
- op_inherit subtracting `inherit_bonus*prefix_match` from `dist` BEFORE the
  `dist*ops_count` multiply is INTENTIONAL (config.hpp:627 "HM-единицы 50..200,
  диапазон 1..8") — soft inertia that can override up to `inherit_bonus*depth` HM
  units. By design, not a bug.

## Findings (see StructuredOutput for full detail)
1. **[doc bug, low risk]** config.hpp:619 comment claims `solve_passes` default = 1
   ("single-pass"), but kDefaults line 1385 = `.solve_passes = 2`. Stale comment.
   No behavioral impact (op_inherit forces >=2 anyway), but violates source-of-truth.
2. **[idea]** scheduler-DHM `recompute_every>1` skips `recompute()` entirely when
   amortizing → stale-target rows are never evicted between rebuilds (memory creep)
   AND `congestion_active` can be true off rows whose targets no longer match current
   candidate tasks (per-query HM-fallback masks correctness, but it's silent). Default
   `recompute_every=1` makes this a no-op today; only bites if tuned. Flag-gated already.
3. **[idea, LOW confidence — likely non-issue at flagship period]** op_inherit
   `action_completed` is inferred purely from `prev_loc/prev_ori != curr`
   (epibtx.cpp:3166). At default `boundary_period = action_cost` exactly ONE
   primitive runs per boundary, so loc/ori-unchanged reliably means "primitive
   not completed" (delay/W/reject) → inference is SOUND. Only breaks if
   `LORR_STEP_PERIOD > action_cost` (multi-primitive period): an agent that does
   FW then is pushed back, or rotate-then-counter-rotate, lands at the same loc/ori
   → falsely read as "not completed" → seed one primitive stale. Not the flagship.
   Mentioned only for completeness; counter-delta shift would be the robust form.

All recently-shipped on-by-default code (dijkstra REPLACE, op_inherit warm-start) read
as correct. No regression-class bug found on the leader path.
