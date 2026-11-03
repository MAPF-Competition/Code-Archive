# Autoresearch iter1 — scheduler + congestion lens

Code-anchored findings. Source of truth = StructuredOutput; this is the iteration-history copy.

## Context verified by code

- Flagship scheduler = `TopkHungarianGreedyScheduler`, `mode=BACKGROUND`, `enable_reassign=true`,
  `sw=5 k=100 threshold=2000`, lookahead OFF (`lookahead_k=0`), `stability_bonus=0`,
  congestion-DHM OFF (`dhm_lambda=0`, `dhm_random_only=true`). (config.hpp:1428-1558)
- On large maps the matcher degrades to a **static** greedy heap: `solve()` gates Hungarian behind
  `n < threshold` with `threshold=2000` (topk:873). bos (n=2000) is NOT `<2000` → greedy heap; orz
  (4000), fulfill-A/C (10000), fulfill-B (5000), iron (10000) → greedy heap. Hungarian runs only on
  5 small maps. (todo.md:41-47, verified)
- `solve_greedy_heap` (topk:812) pops `(dist,r,idx)` from a heap built from `dp[r]` and assigns the
  first still-free task. Costs are **frozen** in `dp` (rebuild_dp, topk:420) — there is NO within-solve
  re-pricing after an assignment. So if 200 robots' cheapest task funnels through one orz chokepoint,
  all 200 get pulled there; the scheduler never sees the load it is itself creating.
- Contrast: `CongestionGreedyScheduler::solve` (congestion_greedy:453) re-stamps `zone_load` after
  each `add` and lazily re-prices heap entries (`get_congestion_penalty`, :151) — a real dispersion
  term. This class is implemented but never shipped / never S-track-tested.
- `get_dist` (topk:108) = `sw·dyn_or_hm(robot→wp0) + task_metric[t]`; `task_metric` = Σ chain
  (update, topk:575-587). When `congestion_active=false` both are byte-identical to `get_hm()` →
  congestion-blind. (todo.md:48-51 verified)
- scheduler-DHM **was measured** (loop_ideas/scheduler_dhm/iter0_results.md): rand-C +6.45%, net flat
  on rand/warehouse, overhead 40→70ms (rand-A solve_ms 15.9→59.1). Default-off. The todo.md note
  "РЕАЛИЗОВАНО ... НЕ ЗАМЕРЕНО" (todo.md:219) is STALE and should be corrected.
- Data grounding (logs/benchmark_results_rand-*.csv): `motion.congestion_share_of_wait ≈ 0.88` on
  RANDOM at the leader config → most waiting is congestion → assignment-time dispersion has headroom.
  `scheduler.reassignment_rate ≈ 0.30`, `idle_agent_share ≈ 0.015-0.036`.

## Findings (ranked)

1. **within-solve-load-dispersion** (idea, conf 6) — port the dynamic zone-load re-pricing from
   CONGESTION_GREEDY into the flagship greedy-heap path, behind a flag (default-off). This is the
   one lever that targets the verified orz/fulfill gap and is NOT a measured dead-end (scheduler-DHM
   addressed *static* heatmap congestion, not self-induced same-tick funneling).
2. **dhm-amortize-and-tune** (idea, conf 5) — scheduler-DHM is overhead-bound, not idea-bound. Cut
   recompute cost (`dhm_recompute_every>1`, `dhm_max_targets` cap) so the proven rand-C +6.45% can be
   kept without the 40-70ms tax; 3-run median + λ-sweep. Explicitly flagged "next steps" in iter0.
3. **bos-threshold-off-by-one** (bug-ish, conf 7) — `n < threshold` with both =2000 silently drops
   bos into greedy heap; `<=` or threshold=2001 puts it on the (proven-better-on-small-N) Hungarian
   path. Cheap, flag/const-gated A/B.
4. **stale-todo-note** (doc bug, conf 9) — todo.md:219 claims scheduler-DHM unmeasured; it was
   measured (iter0_results.md). Correct to avoid a wasted re-measurement loop.
5. **importance-weight-uncapped** (idea, conf 4) — DHM importance = raw duplicate count of a target
   across tasks (dynamic_heuristic_matrix:176); on warehouse a few hot dropoffs dominate the build
   budget and starve coverage. Capping/√-damping importance could improve coverage→signal at fixed
   budget. Low confidence, secondary.
