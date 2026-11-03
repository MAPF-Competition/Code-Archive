# Operation-Level Planner + Imitation Learning — 2x Root Plan

Date: 2026-03-29
Baseline: E1 + planner OFF, commit c87b52b
Competition: ~3 days remaining

## 1. Root Cause

### The fundamental mismatch
The planner spends ~987ms optimizing multi-step guide paths via FW.
The executor stages exactly 1 action per cycle (window=1).
**3/4 of planner computation is objective mismatch.**

After E1, the remaining 3 plan steps don't even enter executor's
predicted_states or TPG — they only exist inside the planner's
internal rollout (custom_planner.cpp:2410-2425). This means the
planner's multi-step PIBT is self-referential: it optimizes steps
that affect nothing outside itself.

### What needs to change
The planner must be redesigned to optimize **first-action quality**
in an **operation-level** vocabulary, not cell-level multi-step paths.

### What does NOT need to change
- Executor: E1 (window=1) is frozen. No more executor interventions.
- Scheduler: current greedy + reallocation is strong, low leverage.
- TPG: inviolable protocol, do not touch.

## 2. Stable Baseline

| Config | Commit | 1000t wh | 5000t wh |
|--------|--------|----------|----------|
| E1 + planner OFF | c87b52b | ~573 | 1560 |

All experiments below build on this baseline.
Cross-domain validation pending (all 5 maps).

## 3. Planner Telemetry Spec

### Purpose
Measure first-action quality to identify what the planner gets wrong.

### Guard
`#if ENABLE_PLANNER_TELEMETRY` (research build only, not competition).

### Metrics per planning cycle (Entry.cpp or custom_planner.cpp)

```
[FirstAction] ts=T
  fw_toward=N fw_away=N rotation=N wait=N
  corridor_entry=N corridor_exit=N
  avg_goal_progress=V rotation_fraction=R
  replan_churn=C  // how many agents changed first-action vs last cycle
```

### Tests
```
tests/first_action_telemetry_test.cpp:
  FAT1: FW toward goal classified correctly
  FAT2: rotation counted
  FAT3: replan_churn = agents whose action[0] changed
```

## 4. Operation-Level State/Action Design

### Why operations, not cells
Current PIBT evaluates 5 successors per agent: 4 neighbor cells + wait.
Each is a single FW/CR/CCR/W action taking 10 ticks.

But the meaningful decisions in warehouse MAPF are:
- Enter this corridor (commit to traversal: 20-50 ticks)
- Wait outside corridor (hold at junction)
- Traverse corridor (chain of FW actions)
- Rotate to face new direction (CR+FW = 20 ticks)
- Exit corridor to goal side

These are **operations** — multi-tick sequences with semantic meaning.
The planner should evaluate operations and commit the first action.

### Operation vocabulary

```
ENTER_CORRIDOR(corridor_id, direction)
  → first action: FW into corridor body
  → commitment: will traverse until exit (planner should plan for this)

WAIT_AT_MOUTH(corridor_id)
  → first action: W
  → meaning: corridor is congested, hold position

TRAVERSE_BODY()
  → first action: FW along corridor
  → automatic: agent is already in corridor body

ROTATE_AND_ENTER(corridor_id)
  → first action: CR or CCR (to face corridor)
  → next: FW into corridor
  → total: 20 ticks

EXIT_TO_GOAL()
  → first action: FW toward goal (not entering corridor)
  → meaning: agent is near goal, go directly

WAIT_GENERAL()
  → first action: W
  → fallback: no good operation available
```

### How this maps to PIBT
PIBT's successor sort already evaluates cells. Operations add a
**pre-filter** that classifies each successor by its operation type,
then scores operations before falling through to PIBT's existing
collision avoidance.

This does NOT replace PIBT — it guides PIBT's first-action choice.

## 5. Heuristic Planner P0

### What P0 is
A minimal operation-aware first-action planner that:
1. Classifies each agent's successor cells by operation type
2. Scores operations using simple heuristics
3. Reranks PIBT's successor list by operation score
4. PIBT handles collision avoidance as before

### P0 is NOT
- A new PIBT implementation
- A multi-step planner
- An RL policy

### P0 scoring (heuristic, no learning)
```
score(ENTER_CORRIDOR) = -corridor_load * w_load + goal_progress * w_progress
score(WAIT_AT_MOUTH)  = -corridor_load * w_wait  // wait when busy
score(TRAVERSE_BODY)  = goal_progress * w_traverse
score(ROTATE_AND_ENTER) = -rotation_cost + goal_progress * w_rotate
score(EXIT_TO_GOAL)   = goal_progress * w_exit + goal_proximity_bonus
score(WAIT_GENERAL)   = 0  // baseline
```

### Integration
P0 runs INSIDE forkedPIBT's successor sort, as a pre-sort scoring
layer. This is the same safe intervention point used by macro_scorer
(which gave the only positive planner result: Exp 7 = 472).

### WARNING: P0 is high-risk
Previous planner successor modifications:
- Exp 5 (preference features): -19% (rotation explosion)
- Exp 6/7 (macro scoring): +4 to neutral on E1
- Exp 10 (joint solver): -25%

P0 must be tested extremely carefully. Macro scoring is the ONLY
positive precedent. P0 should start as "macro scoring + operation
classification" not "new scoring system."

### Tests
```
tests/operation_planner_test.cpp:
  OP1: Agent at corridor mouth → ENTER or WAIT classified
  OP2: Agent in corridor body → TRAVERSE classified
  OP3: Agent near goal → EXIT_TO_GOAL classified
  OP4: Scoring: EXIT > ENTER when near goal
  OP5: Scoring: WAIT_AT_MOUTH > ENTER when corridor full
  OP6: Integration: operation score modifies successor sort
```

### Gate (strict)
ALL 5 maps at 1000t: no regression on ANY map.
warehouse 1000t: tasks > 573.
goal_hits: no decrease. path_stretch: no increase. go_rot: no increase.

## 6. Oracle Dataset Design (post-competition)

### Purpose
Build a training dataset for imitation learning.

### Oracle definition
NOT independent per-agent 4-action evaluation (breaks PIBT coupling).
Instead: **PIBT successor reranking oracle**.

For each agent at each planning cycle:
1. Run PIBT with default successor order → get actions
2. Run PIBT with each permutation of top-3 successors → get actions
3. Simulate 50 ticks with each variant
4. Label the permutation that achieves best goal_hits as oracle

This preserves PIBT's coupling while exploring first-action alternatives.

### Data format
```
features: (agent_loc, orient, goal, local_11x11_patch,
           corridor_state, queue_depth_at_neighbors)
label: best_permutation_index or best_first_action
```

### Scale
50-100 benchmark runs × 25 planning cycles × 200 agents = ~500K samples.

## 7. Imitation Learning P1 (post-competition)

### Model
Small MLP (3 layers, 128 hidden):
- Input: features from §6
- Output: successor reranking weights (not direct action)
- Training: supervised on oracle labels

### Integration
In forkedPIBT, multiply successor heuristic by model's weight:
```
adjusted_h[i] = base_h[i] * model_weight[i]
```

This is the safest integration: PIBT still handles collision avoidance,
model only influences preference order.

## 8. Learned Residual P2 (post-competition)

### Target
NOT task close time (too coarse).
Per-edge traversal time residual:
```
residual = actual_traversal_ticks - optimistic_ticks
```

### Teacher data requirement (NOT yet available)
Need per-agent per-FW-action:
- when FW started (tick)
- when agent arrived at next cell (tick)
- corridor_id if in corridor
- queue_depth at target cell

This requires new telemetry that tracks individual FW completion.
NOT available from current TaskTelemetry.

### Implementation order
1. Build FW-completion telemetry (track per-agent FW start/end)
2. Collect data from 50+ benchmark runs
3. Train GBDT on (features → residual)
4. Inject residual into custom_astar edge cost

## 9. Cross-Domain Validation

### Required before any planner change
All 5 maps × 1000t (or 2000t for medium suite):
- random_32_32_20_100
- warehouse_small_200
- paris_1_256_250
- brc202d_500
- sortation_large_2000 (if available in local benchmark)

### Metrics per map
tasks, go_fw, stop_tpg, goal_hits, productive_fw/goal_hit, go_rot

### Acceptance
E1 baseline must not regress on ANY map by > 5%.

## 10. Kill Criteria

| Phase | Kill signal | Action |
|-------|------------|--------|
| P0 | tasks < 560 on any map | Revert, P0 scoring is harmful |
| P0 | go_rot > 20% | Rotation explosion (Exp 5 pattern) |
| P0 | productive_fw/goal_hit > 200 | Route coherence lost |
| P1 (IL) | validation loss plateaus, no tasks improvement | Model too weak |
| P2 (LG) | residual prediction error > 50% | Features insufficient |
| Any | regression on 2+ maps | Map-specific issue |

## 11. Competition deadline reality

With ~3 days remaining:
- P0 heuristic planner: MAYBE achievable if very minimal
- P1/P2 learning: NOT achievable before deadline
- Cross-domain validation + submission: MUST DO TODAY

The honest plan for the competition:
1. Submit E1 baseline (today)
2. Try P0 if time allows (day 2)
3. Final submission with best validated config (day 3)

Everything in §6-8 is post-competition scope.
