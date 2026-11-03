# Evaluator V2: Learning-Ready Template Policy

## Date: 2026-03-27
## Status: Schema fixed (review v3)

## Direction

V2 evaluator は heuristic scorer の最終形ではなく、
**learned template policy + value model + safety shield の土台**。

学習順序: offline imitation → success model → gain model → search wrapper → RL fine-tune

## Implementation Order

```
1. Dataset schema 固定           ← DONE (this file)
2. Logging 基盤実装              ← NEXT
3. Offline dataset 収集 (数万件)
4. Phase 1: heuristic template instantiation + global ranking + abstain
5. Phase 2: learned success model
6. Phase 3: learned gain model
7. Phase 4: search-assisted inference
```

## Dataset Schema

### Per-Candidate Record (毎 cycle, 全候補 template)

Format: **1行 TSV** (tab-separated, 1 candidate = 1 line)
Prefix: `EVLOG\t` (grep/filter 用)

```
context:
  context_id:        int     # planning cycle ID (monotonic)
  timestep:          int     # env->curr_timestep

blocker:
  blocker_id:        int
  blocker_loc:       int     # cell ID
  blocker_goal:      int     # original goal cell
  blocker_degree:    int
  blocker_stall:     int     # consecutive stuck cycles
  at_intersection:   bool    # degree >= 3
  corridor_id:       int     # -1 if not in corridor
  is_mouth:          bool    # adjacent to corridor entry

local_state:
  n_free_neighbors:  int
  n_stalled_1hop:    int
  n_stalled_2hop:    int
  n_moving_1hop:     int
  local_flow_sum:    float
  # NOTE: priority_rank は logging 時点では未確定。
  # PIBT order は run_multistep_pibt_once() 内で ids sort 後に確定。
  # → priority_rank は Phase 1 以降で PIBT 後の post-hoc feature として追加。
  # 現段階では schema に含めない。

candidate:
  template:          enum    # SIDESTEP / BACKSTEP / POCKET / MOUTH_CLEAR / ABSTAIN
  target_cell:       int     # -1 for ABSTAIN
  target_degree:     int
  target_corridor:   int     # -1 if not in corridor
  is_safe:           bool
  heuristic_score:   float   # V1 scorer output
  # NOTE: h_blocker_to_target は候補生成時点では guide path 未 recompute。
  # → static_manhattan_to_target (確定的) と gp_h_to_target (apply 後のみ) を分離。
  static_h_to_target: int    # Manhattan distance (always available)
  race_risk:         int

decision:
  applied:           bool
  reason_skip:       string  # "budget" / "low_score" / "unsafe" / "reserved" / "abstain" / ""
  # NOTE: "reserved" = global ranking 後に target_cell が先行 candidate と衝突

outcome (multi-horizon, filled incrementally):
  # Multi-horizon outcome queue: check at 5, 20, 50 cycles after intervention.
  # Requires planner-side ring buffer (not current 500-cap + single check).
  moved_at_5:        bool    # blocker left original cell
  moved_at_20:       bool
  improved_at_5:     bool    # local_stuck_delta < 0
  improved_at_20:    bool
  release_gain_at_20: int    # decrease in 2-hop stalled count at 20 cycles
  refuge_occupied_at_5: bool # target occupied at check time

  # abstain_better: EXCLUDED from online log.
  # Counterfactual label requires offline replay (not observable online).
  # Will be computed in offline dataset post-processing.
```

### Multi-Horizon Outcome Queue

Current implementation: OUTCOME_CHECK_DELAY=5, single check, 500-record cap.

V2 requirement: check at 5, 20, 50 cycles.

**Design**: planner-side ring buffer of pending outcome checks.

```cpp
struct PendingOutcome {
    int context_id;
    int blocker;
    int blocker_loc;  // original location
    int target_cell;  // refuge
    int apply_cycle;  // when intervention was applied
    bool checked_5;   // has 5-cycle check been done?
    bool checked_20;
    // Results
    bool moved_at_5, moved_at_20;
    bool improved_at_5, improved_at_20;
    int release_gain_at_20;
    bool refuge_occupied_at_5;
};

// Ring buffer: max 2000 entries (enough for 100 cycles × 20 candidates)
static std::deque<PendingOutcome> outcome_queue;

// Each planning cycle: check all pending entries whose delay has elapsed.
// Output EVOUT line when all horizons are checked.
```

### Labels for Learning

| Task | Feature | Label | Online? |
|------|---------|-------|---------|
| Success prediction | context + blocker + candidate | improved_at_20 | Yes |
| Gain regression | context + blocker + candidate | release_gain_at_20 | Yes |
| Template ranking | all candidates for same blocker | rank by improved_at_20 | Yes |
| Abstain detection | all candidates for same blocker | abstain_better | **No (offline only)** |

## Template Instantiation Rules (Deterministic)

### SIDESTEP

```
For blocker at cell B:
  For each neighbor N of B:
    if N is free (prev_decision[N] == -1 or == blocker):
      if deg(N) >= 3:  // intersection or aisle
        if N is not in the same corridor as B (avoid staying in corridor):
          yield (SIDESTEP, N)
```

### BACKSTEP

```
For blocker at cell B:
  retreat_target = nearest_intersection(B)  // BFS, existing function
  if retreat_target != B:
    yield (BACKSTEP, retreat_target)
```

### POCKET

```
For blocker at cell B (only if deg(B) >= 3 = intersection):
  For each neighbor N of B:
    if N is free:
      if deg(N) >= 2:  // not a dead end
        if cell_to_corridor[N] < 0:  // not inside a corridor (side pocket)
          yield (POCKET, N)
```

### MOUTH_CLEAR

```
For blocker at cell B:
  if cell_to_corridor[B] >= 0:  // blocker is in corridor
    corridor = corridors[cell_to_corridor[B]]
    for hub in [corridor.hub_a, corridor.hub_b]:
      if hub >= 0 and hub is free:
        yield (MOUTH_CLEAR, hub)
```

### ABSTAIN

```
Always: yield (ABSTAIN, -1)
```

## Global Ranking with Reserved Conflict Resolution

After all (blocker, template, cell) triples are scored:

```
1. Sort all candidates by heuristic_score DESC
2. Initialize: used_blockers = {}, used_cells = {}, applied = 0
3. For each candidate in sorted order:
     if applied >= MAX_INTERVENTIONS: break
     if candidate.blocker in used_blockers: skip (reason="blocker_used")
     if candidate.target_cell in used_cells: skip (reason="reserved")
     if candidate.template == ABSTAIN: skip (reason="abstain"), don't consume budget
     if candidate.heuristic_score <= 0: break (reason="low_score")
     if !is_safe(candidate.target_cell): skip (reason="unsafe")
     APPLY:
       lns.tasks[blocker] = target_cell
       require_guide_path[blocker] = true
       used_blockers.add(blocker)
       used_cells.add(target_cell)
       applied++
```

**reason_skip vocabulary**: budget, blocker_used, reserved, low_score, unsafe, abstain

## Existing State Cleanup

During V2 development:
- `g_refuge_memory` (Phase 6): kept as **feature** only. Not used for scoring.
- `shadow bandit` (Phase L2): **frozen** (shadow only, no weight changes).
  Replaced by bucket model in Phase 2.
- Both coexist with V2 logging but don't interfere.

## Success Criteria

| Phase | Metric | Target |
|-------|--------|--------|
| Schema | All online fields populated | 100% |
| Logging | Records per 1000t run | > 50K |
| Phase 1 | warehouse 3-run mean | >= current baseline mean (~457) |
| Phase 1 | miss rate | < 25% |
| Phase 1 | abstain rate | 10-20% |
| Later | learned success model AUC | > 0.7 |

## Files

| Phase | File | Change |
|-------|------|--------|
| Schema | docs/EVALUATOR_V2_PLAN.md | This file |
| Logging | custom_planner/custom_planner.cpp | EVLOG/EVOUT lines + outcome queue |
| Phase 1 | custom_planner/intervention_evaluator.h | Template enum, Candidate, instantiate |
| Phase 1 | custom_planner/intervention_evaluator.cpp | instantiate, score, global_rank |
| Phase 1 | custom_planner/custom_planner.cpp | V2 integration |

## Not In Scope

- Scheduler D5 (stays OFF)
- Executor/TPG changes
- PIBT modification
- priority_rank feature (deferred to Phase 1 post-hoc)
- abstain_better label (offline replay only)
- End-to-end RL / GPU inference
