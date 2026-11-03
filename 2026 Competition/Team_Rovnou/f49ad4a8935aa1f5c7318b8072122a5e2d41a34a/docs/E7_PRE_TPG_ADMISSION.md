# E7a: Opposite-Mouth Corridor Entry Filter

Date: 2026-03-29
Baseline: E1 + planner OFF + telemetry reduced = ~573 (1000t), 1560 (5000t)
Commit: ef3275b

## 0. What this is and is not

**This is**: a small, safe, testable metering heuristic on top of E1.
It prevents same-cycle head-on corridor entries in process_new_plan().

**This is not**: a root fix, a 2x plan, or a replacement for E1.
E1 (bounded commitment) is the root improvement. E7a is incremental.

**Expected impact**: +5-15% at best. Possibly neutral.
The opposite-mouth collision metric from existing HeadOnMetrics
(src/Executor.cpp:49-99) shows ~3-10 opposite entries per 50 cycles.
This is a real but small contributor to STOP_TPG.

## 1. Design

### Location
src/Executor.cpp, process_new_plan(), between plan copy (line 46)
and TPG construction loop (line 117). Modify the plan copy only.

### Rule (single rule, no others)
If two agents both plan FW at t=0 into the same corridor from
opposite mouths → the agent further from its goal gets FW → W.

```
For each corridor entry pair at t=0:
  if agent A enters from hub_a AND agent B enters from hub_b:
    dist_A = manhattan(A.location, A.goal)
    dist_B = manhattan(B.location, B.goal)
    if dist_A > dist_B:
      plan[A][0] = W
    else:
      plan[B][0] = W
```

### Data sources (all already in Executor)
- `g_corridor_registry.check_entering(loc, next)` — O(1), already used
- `g_corridor_registry.entry_direction(loc, next)` — O(1), already used
- `env->goal_locations[i]` — available

### Tie-break (explicit)
- dist_A > dist_B → A gets W (further agent waits)
- dist_A == dist_B → higher agent_id gets W (deterministic, no randomness)

### Invariant: window_size == 1
This filter MUST NOT run when window_size != 1.
`if (window_size != 1) skip entire filter block.`
This is not a tunable guard — it is an invariant.
Reason: with window > 1, the filter would need to reason about multi-step
plan interactions, which is outside E7a's scope and risks the same
ghost/ordering issues that killed E2-E6.

### What it does NOT do
- Does NOT touch TPG entries (only modifies plan copy before construction)
- Does NOT touch predicted_states or previous_locations
- Does NOT apply to non-FW actions
- Does NOT use cross-module data (no ObservedCongestion, no scheduler data)
- Does NOT use tpg queue depth as a proxy

### Why Rules 2 and 3 from v1 are removed
- Rule 2 (corridor body full) requires ObservedCongestion from scheduler →
  cross-module dependency, breaks "executor-only" scope.
- Rule 3 (tpg queue depth) has no telemetry showing it's a residual
  bottleneck. tpg depth mixes anchor/future entries. Proxy quality is weak.
- Both were speculative additions without evidence. E7a is evidence-backed
  (HeadOnMetrics shows opposite entries occur ~3-10 per 50 cycles).

## 2. Tests

```
tests/pre_tpg_filter_test.cpp:

  PF1: No corridors → no filtering (non-warehouse safe)
  PF2: Opposite-mouth: A enters hub_a→body, B enters hub_b→body
       → further-from-goal agent gets W
  PF3: Tie-break: if equal distance, higher agent_id gets W (deterministic)
  PF4: Same-direction entries: both enter from hub_a → no filtering
  PF5: Non-FW actions: CR/CCR/W → never filtered
  PF6: Only applies when window_size == 1 (guard test)
  PF7: Multiple corridors: independent filtering per corridor
  PF8: Single agent entering corridor: no filtering (no conflict)
```

## 3. File plan

```
Modified:
  src/Executor.cpp    ← E7a filter before TPG loop (< 30 lines)

New:
  tests/pre_tpg_filter_test.cpp

Unchanged (explicitly):
  inc/Executor.h      ← no structural changes
  src/Entry.cpp       ← no changes
  src/TaskScheduler.cpp ← frozen
  default_planner/const.h ← planner OFF, frozen
```

## 4. Gate

```
1000t: tasks > 573 (no regression from filter)
```

If tasks improve: good. If neutral: filter is harmless, keep for robustness.
If tasks < 560: revert.

5000t run only if 1000t shows clear improvement (>590).

## 5. Kill criteria

| Condition | Action |
|-----------|--------|
| tasks < 560 | Revert |
| stop_idle increases > 2pp | Filter too aggressive |
| productive_fw/goal_hit > 190 | Route coherence degraded |
