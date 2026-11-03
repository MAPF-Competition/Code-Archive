# Hotspot-Local Joint Completion Solver — Plan v5

Date: 2026-03-28
Baseline: Exp 7 (A + macro scoring fixed), tasks=472
Target: ≥475 (this phase). 2x is stretch; this is the last planner-only candidate.

## 0. Experiment history

| Exp | Approach | tasks | Verdict |
|-----|----------|-------|---------|
| A only | Adaptive guide cost | 468 | baseline |
| 1-4 | External state injection (3 variants) | 324-449 | DEAD |
| 5 | PIBT preference features (global) | 379 | DEAD (rotation) |
| 6 | Macro scoring (bug: CR+FW→W) | 465 | bug |
| **7** | **Macro scoring (fixed)** | **472** | **current best** |
| 8 | + exec-aware blocking penalty | 457 | worse |
| 9 | + ETA tie-break | 452 | worse |

## 1. Why Exp 8/9 failed

Both tried to improve Exp 7 by adding execution-aware signals to PIBT's
successor evaluation. Both made things worse.

Root cause: **decomposing joint hotspot interactions into per-agent
independent penalties/tie-breaks loses the essential information**.

At a hotspot corridor, 4-8 agents are coupled: agent A's choice affects
agent B's available actions, which affects C, etc. Scoring each candidate
independently (even with execution-aware data) misses this coupling.

## 2. Phase 3: Hotspot-Local Joint Completion Solver

### What it does

For the top-1 hotspot corridor, collect 4-8 agents in the neighborhood.
Enumerate small joint assignments. Score each assignment by corridor
crossing throughput. Feed the best assignment's per-agent preferences
into forkedPIBT's successor ordering.

### Why this is different from Exp 3/4/8/9

| Dead approaches | This |
|----------------|------|
| Override PIBT's output | Guide PIBT's successor ordering |
| Inject into decision/next_states | PIBT sets all state itself |
| Per-agent independent penalty | Joint evaluation of coupled agents |
| Global application | Top-1 hotspot only |

### Algorithm

```
Once per planning cycle, before PIBT loop:

1. Identify top-1 hotspot corridor from metrics
2. Collect agents in 1-hop neighborhood (body + hubs + adjacent)
   Limit to 8 agents max (for combinatorial feasibility)
3. For each agent: candidate actions = {FW, CR, CCR, W}
   (same as PIBT successors, using macro end-locations)
4. If N agents, enumerate up to N^2 joint assignments
   (greedy sequential, not full N^4 — too expensive)
   Method: priority-ordered greedy with conflict detection
5. Score each joint assignment:
   - crossings: how many agents move through corridor in majority dir
   - opposite_clear: how many contra-body agents vacate
   - rotation_count: penalize joint rotation
   - wait_count: penalize joint waiting
   score = w_cross * crossings - w_rot * rotations - w_wait * waits
           + w_clear * opposite_clear
6. Record best action per agent from best joint assignment
7. Store as preferred_successor[agent] → location

In forkedPIBT, for root-level calls of hotspot agents:
  If preferred_successor[agent] is set:
    Move that successor to front of sorted list (before sort)
    PIBT still processes normally — it just tries the joint-preferred
    cell first. If it fails (occupied/blocked), PIBT backtracks to
    next successor as usual.
```

### Why this preserves causal ordering

- PIBT still sets decision[], next_states[], occupied[]
- The solver only suggests which successor to try FIRST
- If the suggestion fails, PIBT's normal backtracking takes over
- No external state injection, no action override
- Equivalent to "more informed tie-breaking" but from joint evaluation

### Complexity

8 agents × 4 candidates = 32 options. Greedy sequential assignment:
O(N × K) = O(8 × 4) = 32 per evaluation. With conflict checking:
O(N² × K) = O(256). Total: <0.1ms. Well within budget.

### Integration point

In `run_multistep_pibt_once()`, before the PIBT loop over agents:
```cpp
if (USE_JOINT_SOLVER) {
    joint_preferred = solve_hotspot_joint(hotspot_corridor, agents,
                                          corridor_metrics, env);
}
```

In forkedPIBT successor generation (after sort):
```cpp
if (joint_preferred.count(curr_id) && higher_id == -1) {
    int pref_loc = joint_preferred[curr_id];
    // Move preferred successor to front
    for (int j = 0; j < successors.size(); j++) {
        if (successors[j].location == pref_loc) {
            std::swap(successors[0], successors[j]);
            break;
        }
    }
}
```

This is a 3-line change to forkedPIBT. No new parameters needed
beyond a global map `joint_preferred`.

## 3. Tests

```
tests/hotspot_joint_solver_test.cpp:
  JS1: No hotspot → no joint preferences
  JS2: Single agent → preferred = macro best
  JS3: Two agents, no conflict → both get preferred
  JS4: Two agents, same target → higher priority gets it, other redirected
  JS5: Crossing score: agents moving through corridor in majority dir
  JS6: Opposite clear: contra-body agent vacating gives bonus
  JS7: Rotation penalty in joint score
  JS8: Wait penalty in joint score
  JS9: 8 agents, <0.5ms
  JS10: Greedy assignment doesn't create cell conflicts
  JS11: Preferred successor at front of PIBT list (integration sim)
  JS12: PIBT backtrack when preferred fails (integration sim)
```

## 4. Files

```
New:
  window_planner/joint_solver.h    ← joint assignment solver
  tests/hotspot_joint_solver_test.cpp

Modified:
  window_planner/forked_pibt.cpp   ← 3-line preferred successor promotion
  custom_planner/custom_planner.cpp ← joint solver call before PIBT loop
  default_planner/const.h          ← USE_JOINT_SOLVER flag
```

## 5. Gate

```
tasks >= 475, go_rot <= 20%, go_fw >= 43%, stop_tpg <= 35.5%
```

If tasks < 470 → joint solver is harmful, revert.
If tasks 470-475 → near-miss, tune weights.
If tasks >= 475 → first gate cleared, proceed to multi-map eval.

## 6. Kill criteria

If joint solver fails, planner-only 2x is effectively exhausted.
Remaining options would be:
- Scheduler-side improvements (GRAND-style, +5-10%)
- Task release / station dispatch optimization
- Zone rebalancing
- Competition-specific map tuning
