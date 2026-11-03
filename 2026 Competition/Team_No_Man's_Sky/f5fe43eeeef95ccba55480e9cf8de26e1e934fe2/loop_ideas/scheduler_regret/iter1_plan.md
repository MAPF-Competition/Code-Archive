# scheduler iter1 — regret-ordered greedy heap matching on fulfill (planning→scheduling pivot)

**Date:** 2026-06-27. Branch `scheduling-14/topk-greedy-regret-order` (off planning-10 = WAIT flagship).
**Context:** DHM-fulfill exhausted at env (iter1-9) + code (iter10) levels — only WAIT shipped. To keep
improving fulfill throughput, pivoted subsystem via 3 grounded read-only scouts (planner / scheduler /
completeness-critic). Planner-internal levers all exhausted/negative (snapshot-proxy trap) except a
high-risk bitset-reservation speed refactor. Completeness critic: combined-flagship fulfill near-exhausted;
top remaining EV = GG-highway (high-effort) and S-track CONGESTION_GREEDY. Scheduler scout found ONE clean,
low-risk, never-tested lever → this iteration.

## The lever — regret-ordered greedy heap (verified by code)
`TopkHungarianGreedyScheduler::solve()` (topk_hungarian_greedy_scheduler.cpp:893-900): `free_robots < threshold`
(2000) → sparse Hungarian; else → **`solve_greedy_heap`**. On fulfill (10000/5000 agents, reassign_cap=3000
frees up to 3000) the **greedy path is taken**. `solve_greedy_heap` (:664-712, verified) seeds a min-heap with
each robot's NEAREST task `dp[r][0].first` and pops globally-cheapest — **pure nearest-first, NO regret term**.
A robot whose top choices are taken silently slides to its next-nearest; a high-regret robot (one good option,
rest terrible) loses its good task to a low-regret robot who had many equivalent choices.

**Hypothesis:** prioritize by REGRET (gap to the robot's next option) instead of nearest-distance — assign the
robot with the most-to-lose first (RMCA-style, the GRAND-2024-winner's greedy fix). Better total assignment →
robots travel less → finish faster → higher throughput. Assignment quality compounds at 10k agents (reassign
alone = +56% fulfill-A, results.md), so refining the greedy it feeds is plausibly a real win.

**Why grounded / not a known-negative (scout-verified):** distinct from scheduler-DHM congestion-cost (NEUTRAL),
LNS-refine (neutral, touches Hungarian output not greedy ordering), source_weight/lookahead/stability (noise/neg).
"regret" appears only as a future-idea in scheduler_strack notes — zero A/B data, never run. Originating
"station-spread" premise was FALSIFIED by the scout against the real fulfill map (35k distinct endpoints, not a
small station set — congestion is distributed corridor, consistent with the DHM negative). So the scheduler lever
is assignment QUALITY (regret), not spatial spread.

## Implementation (default-off, reversible, byte-identical when off)
- `config.hpp`: field `greedy_regret_order` (uint32, =0u default) in `TopkHungarianGreedyConfig` + flagship default.
- `config.cpp`: env `LORR_TOPK_HUNGARIAN_GREEDY_REGRET_ORDER`.
- `topk_hungarian_greedy_scheduler.cpp` solve_greedy_heap: `heap_key(r,index)` lambda — `=0` → `dp[r][index].first`
  (nearest-first, byte-identical); `>0` → `kRegretKeyMax − (dp[r][index+1].first − dp[r][index].first)` (higher
  gap = smaller key = popped first), single-option (index last) → key 0 (highest priority). O(1) per robot (dp
  pre-sorted). ASSERT updated to `key == heap_key(r,index)`. get_config() once per solve.

## Gating note
Lever is THRESHOLD-gated by construction: small maps (simple/tunel/dense, free_robots < 2000) take the Hungarian
path → regret flag INERT there (byte-identical regardless). So only fulfill-class maps are affected → no small-map
regression risk; no map-type dispatch needed.

## Test — one build, regret={0,1} same-run A/B
```
PULL_JSON=0 ./scripts/run_remote.sh --scenarios fulfill-A fulfill-B --planners 'EPIBTX(3)' \
  --schedulers TOPK_HUNGARIAN_GREEDY --guidances ENABLE --steps 10000 \
  --parallel 4 --threads 16 --build-jobs 64 \
  --env-sweep 'LORR_TOPK_HUNGARIAN_GREEDY_REGRET_ORDER=0,1'
```
Same config as the DHM campaign (EPIBTX d3 STEP, BACKGROUND scheduler + reassign, GG ENABLE, 10k, p4×t16).
regret=0 cell = same-run baseline. Acceptance: delta must clear fulfill 1-run noise (~1-3%, BACKGROUND non-det)
to claim a win; if within noise → 2nd run for spread. If win → validate on flagship EPIBTX_LNS + confirm dense
inertness before ship.
