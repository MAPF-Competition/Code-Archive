# EPIBTX solver throughput — autoresearch iter1 (lens: get_smart_dist / solve / objective)

Code read end-to-end: `solution/src/planner/epibtx/epibtx.cpp` (get_smart_dist_IMPL
578-1107, build_impl 1454-1782, build 1784-1988, solve 2651-3112, recompute_order_and_power
1990-2064), `epibtx_lns.cpp`, `operations.cpp`, `config.hpp` kDefaults 1129-1397.

Baseline data (logs/benchmark_results_*.csv, these ARE the full flagship: dijkstra λ6 +
stuck λ3 + log1p-compress(random) + power³ + op_inherit, all kDefaults-on):
- rand-A finished 1.179, rand-C 1.778, room-A 0.140, maze-A 0.0404.
- **`planner.epibtx.planned_wait_share` = 0.24 (rand-A) / 0.28 (rand-C) / 0.28 (room-A)** —
  the planner *commits* a quarter of agents to WAIT every boundary. This is the ceiling.
- **`motion.rotation_overhead` = 0.83 (rand-A/C), 0.82 (room-A)** — rotation cost dominates
  even with the full flagship. `f_reject_rate` 0.016 (rand-A) … 0.071 (room-A).
- `motion.congestion_share_of_wait` ≈ 0.88 (rand) — waits are congestion, not no-task.

## Findings (concrete, flag-gateable, dense/rand-focused)

1. **gait-tiebreak is inert on dense because it only resolves EXACT compressed-dist ties,
   not the rotation problem** (epibtx.cpp:1041-1078). Verdict was "+1.2% dense (noise)". On
   RANDOM dist = `12*log1p(dyn+depth)` (compressed) so genuine ties exist, but the tie-break
   reorders `robot_desires` sort only; the leading-F op it promotes is usually
   reservation-rejected (cell occupied) so build_impl falls through to a rotate op anyway.
   Idea: a *small bounded* gait/rotation penalty that survives into NON-tie scoring (added
   AFTER the dist*ops multiply, magnitude < ops_count so still can't invert HM ranks but DOES
   bias between near-equal compressed buckets) — penalize net-zero rotation tails. Flag-gate
   `LORR_EPIBTX_ROT_PENALTY`. Confidence 5 (gait knobs already tried once, marginal).

2. **Cross-tick congestion / stuck / dijkstra signals all land BEFORE log1p-compression on
   RANDOM and get crushed for distant agents** — acknowledged in code (config.hpp:553-555,
   epibtx.cpp:647-661). dijkstra apply_mode=1 (ADDITIVE_EXCESS post-compress) exists with
   `dijkstra_excess_lambda` but ships at 0. Worth a clean A/B of apply_mode=2 (STACKED:
   REPLACE base + post-compress excess) on rand — it adds the un-crushed route-aware signal on
   loose-budget rand-B/D where the REPLACE signal is flattened. Already flag-gateable
   (default-safe). Confidence 5.

3. **build_impl is first-accept greedy, not best-of-feasible** (epibtx.cpp:1486-1506): returns
   on the first op whose path fits. The smart_dist sort makes the first-fit usually-good, but
   when the top op needs a chain-push that later fails, the agent can settle for a worse op
   than a cheaper directly-feasible one later in the list. Backlog agent-1 flagged best-of-K
   (+2-5% dense). High risk (budget), flag-gate `LORR_EPIBTX_BEST_OF_K`. Confidence 4.

See StructuredOutput for the authoritative list.
