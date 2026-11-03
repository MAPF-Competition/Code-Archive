# Short-Horizon Subset Primary Planner Plan

This document turns the Phase 1 + Phase 6 target into a minimal implementation
plan for the current `track-combined` codebase.

Scope:

- map families:
  - `city_strict`
  - `warehouse_strict`
  - `random` via `open_relaxed`
- goal:
  - stop treating these families as all-or-nothing facade episodes
  - keep a cheap short-horizon base window for most agents
  - replan only the risky subset before falling back to the protected planner

Non-goals for this first implementation:

- no new weighted guidance assets
- no new GPU path primitive
- no sparse-open branch revival
- no arena changes
- no full destroy/repair loop over repeated repair rounds

## Current Code Constraints

The existing planner chain is already close to the desired shape:

1. `try_plan_external_facade(...)`
2. `try_plan_windowed_subset_repair(...)`
3. `try_plan_local_cluster_terminal_controller(...)`
4. protected `DefaultPlanner::plan(...)`

The main structural gaps are:

- `city_strict` and `warehouse_strict` return `reason=disabled` before a base
  short-horizon window is built.
- `random` builds a base window, but repair only starts after the whole
  proposal is rejected.
- repair currently replaces the whole episode decision instead of preserving a
  cheap base window for the non-risky majority.

The minimal implementation should therefore reuse the current chain rather than
replace it.

## Minimal Architecture

### 1. Split Base Window Construction From Policy Commit

Refactor the current `try_plan_external_facade(...)` into two logical stages.

Suggested functions:

- `build_external_base_window(...)`
- `evaluate_external_base_window(...)`

`build_external_base_window(...)` should:

- run the existing guided-path horizon loop
- produce base actions for all active agents
- collect step-0 and step-1 structure snapshots
- stay available even when the policy would currently be marked `enabled=false`

`evaluate_external_base_window(...)` should:

- preserve the current facade accept/reject logic
- preserve current behavior for open, sparse-open, and arena profiles
- continue returning `reason=disabled` for strict profiles if no subset-primary
  path is attempted

This split is the key enabling refactor. Without it, strict profiles never
reach subset selection because they exit before any base window exists.

### 2. Add A Shared Subset-Primary Dispatcher

Insert a new stage between base-window construction and the current fallback
chain.

Suggested function:

- `try_plan_short_horizon_subset_primary(...)`

Suggested call order inside `plan(...)`:

1. build base window
2. if base window is directly committable, commit it
3. otherwise try subset-primary
4. then keep the current:
   - `windowed_subset`
   - `local_cluster`
   - protected planner

Input to the dispatcher:

- selected policy
- base window proposal
- `min_plan_steps`
- structure snapshots from step 0 and step 1

Output:

- merged proposal that preserves base actions for non-subset agents
- or `false` with an explainable rejection reason

### 3. Reuse Existing Structural Analyses

The first version should not introduce a new graph analysis pipeline.

It should reuse:

- `build_local_focus_clusters(...)`
- `summarize_local_focus_clusters(...)`
- `WindowedSubsetFocusStats`
- current blocked-forward / actionful / terminal-wait counts
- current guided next-hop batches from
  `CombinedTrackCuda::batch_plan_guided_paths(...)`

Required new context object:

- `ShortHorizonSubsetContext`

Minimal fields:

- `frontier_size`
- `horizon`
- step-0 and step-1 `WindowedSubsetFocusStats`
- step-0 and step-1 `LocalFocusClusterSummary`
- step-0 unresolved-forward agent ids
- step-0 contested-next-hop agent ids
- step-0 near-goal agent ids
- step-0 local clusters
- base proposal quality counters:
  - `actionful_slots`
  - `requested_forward`
  - `accepted_forward`
  - `blocked_forward`
  - `rejection_reason`

This keeps selector logic and diagnostics explicit without forcing a second
independent simulation pass.

### 4. Family-Specific Subset Selectors

The dispatcher should call one selector per family and produce:

- a bounded subset of agent ids
- a selector reason
- a target horizon
- a max subset budget

#### 4.1 `city_strict`

Use the existing strict gate diagnostics as the first selector prior.

Admission target:

- near-goal paired or very small local contention
- not broad fragmented frontier churn

Initial selector rules:

- only use step-0 clusters
- require `near_goal_agents > 0`
- require `max_cluster_size <= 2`
- require `cluster_count` in a narrow band
- require subset size `<= 24`
- require subset size to be materially smaller than the frontier
- start with horizon `2`

Subset composition:

- union of admitted local clusters
- plus directly contested next-hop partners when they are one edge away from
  the cluster

Reason this should stay narrow:

- Paris diagnostics already show the admitted bucket is a small
  `near_goal + cluster_size=2` shape, not a general congestion bucket.

#### 4.2 `warehouse_strict`

Treat warehouse/sortation as local-island strict maps, not near-goal pair maps.

Admission target:

- small conflict island inside a much larger frontier
- subset must stay bounded even when the full frontier is large

Initial selector rules:

- use step-0 unresolved-forward and contested-forward agents
- require at least one multi-agent local cluster
- require subset size `<= 32`
- require subset/frontier ratio `<= 0.35`
- require `frontier_size <= 96` for the first implementation
- start with horizon `2`

Subset composition:

- union of non-singleton local clusters
- plus blocked-forward agents immediately adjacent to those clusters

Reason this is stricter than city:

- sortation throughput collapses when a large frontier is accidentally routed
  into strict local planning.

#### 4.3 `random` via `open_relaxed`

Treat random as a live-control family rather than a disabled family.

Admission target:

- episodes where the base window exists but is rejected by
  `blocked_forward_ratio` or `low_actionful_ratio`
- focus on the unresolved-forward slice instead of replanning the full window

Initial selector rules:

- only trigger on rejection reasons:
  - `blocked_forward_ratio`
  - `raw_blocked_forward_ratio`
  - `low_actionful_ratio`
  - `frontier_collapse_low_actionful`
- require unresolved-forward mass above a minimum threshold
- require subset size `<= 24`
- require subset/frontier ratio `<= 0.30`
- allow horizon `2` by default and `3` only as an ablation

Subset composition:

- blocked-forward agents
- contested-next-hop agents
- immediate blockers of those agents from step 0

Reason this differs from the existing `windowed_subset` path:

- the goal is to preserve the base actions for the non-risky majority and only
  replan the blocked slice, not to treat the whole episode as a rejected plan.

### 5. Shared Subset Executor

The first executor should be intentionally simple.

Suggested function:

- `execute_short_horizon_subset_primary(...)`

Execution model:

1. start from the base proposal actions
2. freeze non-subset agents to their base actions
3. resimulate only the selected subset for horizon `2` or `3`
4. use current local-cluster joint-step logic for subset clusters
5. leave unresolved subset agents on their base action or wait action
6. merge subset actions back into the base proposal

The first version should reuse existing logic from:

- `solve_local_cluster_joint_step(...)`
- `rollout_next_state_simple(...)`
- `try_resolve_action_for_next_location(...)`

What it should not do yet:

- repeated repair rounds
- destroy/repair neighborhood expansion
- dedicated parking controller
- custom weighted cost fields

### 6. Commit Gate

Subset-primary should have its own commit gate. It should not inherit the
current whole-frontier facade thresholds unchanged.

Initial commit requirements:

- subset repair attempted on a non-empty bounded subset
- merged plan does not increase blocked-forward count versus the base window
- merged plan improves one of:
  - accepted-forward count
  - actionful count within the subset
  - terminal progress count for admitted near-goal agents
- final subset actionful ratio is not trivially degenerate

Family-specific bias:

- `city_strict`: allow neutral throughput if terminal progress improves
- `warehouse_strict`: require no frontier-wide regression signal
- `random`: require blocked-forward reduction or actionful improvement

Fallback rule:

- if subset selection fails or subset execution does not clear the commit gate,
  return control to the existing fallback chain unchanged

This makes the first implementation low-risk. A bad selector should fail closed
into the current planner behavior.

## Implementation Breakdown

### Step A: No-Behavior-Change Refactor

Files:

- `src/combined_track_planner.cpp`
- `inc/combined_track_planner.h`

Work:

- extract base-window builder and evaluator from
  `try_plan_external_facade(...)`
- define `ShortHorizonSubsetContext`
- keep output behavior identical for all existing policies

Acceptance:

- no benchmark deltas
- existing tests stay green

### Step B: City Strict Minimal Path

Work:

- enable subset-primary only for `city_strict`
- selector limited to the current narrow admitted bucket
- merged subset executor at horizon `2`

Acceptance:

- Paris no longer depends only on `disabled`
- subset attempts are visible in diagnostics
- no broad regression versus the current gated strict baseline

### Step C: Warehouse Strict Minimal Path

Work:

- add bounded local-island selector
- hard-cap subset size and frontier size
- keep sortation fail-closed behavior

Acceptance:

- warehouse subset attempts happen only on bounded islands
- `sortation_large_2000_s500` does not re-enter the previous full strict
  regression mode

### Step D: Random Minimal Path

Work:

- reuse the same dispatcher for `open_relaxed`
- only trigger on blocked/low-actionful rejections
- keep current `windowed_subset` path as the next fallback, not the primary
  mechanism

Acceptance:

- subset-primary attempts show up before `windowed_subset`
- random improves or stays neutral on throughput with lower fallback pressure

## Diagnostics To Add

The first implementation should expose a separate diagnostic family rather than
hide inside current `windowed_subset` counters.

Suggested fields:

- `short_horizon_subset_primary_attempts`
- `short_horizon_subset_primary_commits`
- `short_horizon_subset_primary_profile`
- `short_horizon_subset_primary_reason`
- `short_horizon_subset_primary_frontier_size`
- `short_horizon_subset_primary_subset_size`
- `short_horizon_subset_primary_horizon`
- `short_horizon_subset_primary_base_blocked_forward`
- `short_horizon_subset_primary_final_blocked_forward`
- `short_horizon_subset_primary_base_actionful_slots`
- `short_horizon_subset_primary_final_actionful_slots`
- `short_horizon_subset_primary_cluster_count`
- `short_horizon_subset_primary_max_cluster_size`
- `short_horizon_subset_primary_near_goal_agents`
- `short_horizon_subset_primary_contested_agents`

These should be emitted into the existing benchmark meta and summary pipeline.

## Minimal Ablation Flags

The first version only needs a small number of runtime controls.

Suggested environment flags:

- `LORR_SHORT_HORIZON_SUBSET_PRIMARY_ENABLE=1`
- `LORR_SHORT_HORIZON_SUBSET_PRIMARY_FAMILIES=city,warehouse,random`
- `LORR_SHORT_HORIZON_SUBSET_PRIMARY_HORIZON=2`
- `LORR_SHORT_HORIZON_SUBSET_PRIMARY_MAX_SUBSET=24`
- `LORR_SHORT_HORIZON_SUBSET_PRIMARY_STRICT_FRONTIER_CAP=96`

If a selector needs more tuning than this, the design is too large for the
first implementation.

## Current Opt-In Decision: Open Structured Shadow Repair

Capture date: `2026-04-14`

The random/open structured shadow repair lane must remain opt-in for now:

```bash
LORR_OPEN_STRUCTURED_SHADOW_REPAIR_ENABLE=1
```

The code default remains disabled. `LORR_OPEN_STRUCTURED_ROLLOUT_ADMISSION_ENABLE`
may default to enabled, but it is inert unless the shadow repair lane itself is
explicitly enabled.

Reason:

- local random evidence is positive and repeat-backed
- local city and warehouse guards do not show direct lane interference
- the local workspace does not include public `paris_1_256_250` or
  `warehouse_small_200` input files, so the current guard is not enough to make
  this a default-on submission path
- warehouse local `fulfill-example_2500` has zero active slots in the short host
  guard and is only useful as a "does not trigger" sentinel

Latest host guard matrix:

| Case | Accepted Delta | Blocked Delta | Actionful Delta | Open Structured Commit |
| --- | ---: | ---: | ---: | ---: |
| `random_example_400_s100` | `+63` | `-69` | `-28` | `1` |
| `maze_example_40_s100` r1 | `-17` | `+19` | `-20` | `0` |
| `maze_example_40_s100` r2 | `+18` | `-20` | `+18` | `0` |
| `maze_example_40_s100` r3 | `+3` | `-4` | `-3` | `0` |
| `bos_example_600_s100` | `0` | `0` | `0` | `0` |
| `warehouse_fulfill_2500_s100` | `0` | `0` | `0` | `0` |

The maze rows had no open structured traces or commits, so the observed spread
is treated as benchmark/runtime noise rather than a direct regression from this
lane.

Promotion rule:

- keep opt-in unless the public `paris` and `warehouse_small` guards are
  available and neutral
- if enabling by default is revisited, enable only for the random/open profile
  first
- require `8-10` random/open repeated runs plus public city/warehouse guards
  before any default-on submission candidate

## First Benchmark Matrix

Validation should stay host-first and repeat-based.

### Matrix A: Smoke

Purpose:

- prove the new dispatcher is reachable
- confirm diagnostics and fail-closed behavior

Runs:

| Case | Map Family | Repeats | Expected Signal |
| --- | --- | ---: | --- |
| `paris_1_256_250_s1000` | city | 1x host | subset attempts visible; no `disabled`-only behavior |
| `warehouse_small_200_s1000` | warehouse | 1x host | bounded subset attempts or clean skip |
| `sortation_large_2000_s500` | warehouse | 1x host | fail closed when frontier is too wide |
| `random_32_32_20_100_s1000` | random | 1x host | attempts only after blocked/low-actionful rejection |

### Matrix B: First Repeated Gate

Purpose:

- decide whether each family is worth further iteration

Runs:

| Case | Baseline | Candidate | Repeats | Promotion Requirement |
| --- | --- | --- | ---: | --- |
| `paris_1_256_250_s1000` | current gated strict branch | city subset-primary | 2x host | no throughput loss larger than noise; subset commits are real |
| `warehouse_small_200_s1000` | current gated strict branch | warehouse subset-primary | 2x host | throughput neutral or better; no wide-frontier regression |
| `sortation_large_2000_s500` | current gated strict branch | warehouse subset-primary | 2x host | no collapse versus baseline |
| `random_32_32_20_100_s1000` | current branch | random subset-primary | 2x host | throughput neutral or better with fewer hard fallbacks |

### Matrix C: Family Ablations

Purpose:

- isolate which selector is responsible for gains or regressions

Variants:

| Variant | Enabled Families | Horizon | Notes |
| --- | --- | ---: | --- |
| `subset_primary_city_v1` | `city` | 2 | Paris only focus |
| `subset_primary_warehouse_v1` | `warehouse` | 2 | Warehouse and sortation focus |
| `subset_primary_random_v1` | `random` | 2 | Random control focus |
| `subset_primary_all_v1` | `city,warehouse,random` | 2 | integration candidate |
| `subset_primary_random_h3_v1` | `random` | 3 | ablation only if horizon 2 is promising |

### Matrix D: Promotion To Container

Do not run this until a host candidate clears Matrix B.

Cases:

- `paris_1_256_250_s1000`
- `warehouse_small_200_s1000`
- `random_32_32_20_100_s1000`

`sortation_large_2000_s500` only moves to container if the host candidate is
already neutral or better.

## Success Criteria For The First Iteration

This first implementation counts as successful if it achieves all of:

- strict profiles no longer rely only on `reason=disabled`
- subset-primary attempts and commits are benchmark-visible
- Paris can exercise the new path without broad regression
- Warehouse does not lose the current recovered throughput
- Sortation fails closed instead of routing wide frontiers into strict local
  planning
- Random shows a path to reduce blocked/low-actionful fallback pressure without
  replacing the entire `open_relaxed` policy

If the new path only adds more threshold tuning pressure, it should be rejected
and replaced with a stronger subset selector before any Phase 2 destroy/repair
work starts.
