# TPG Suspect Entry Mitigation — Test-Driven Incremental Plan (v3.1)

**Date**: 2026-03-27
**Revision**: v3.1 — partial-action (counter-frozen) state fully addressed
**Problem**: stop_tpg grows 30%→39% over time. Agents stuck 300+ ticks at degree-4 cells.
**Hypothesis**: predicted_states (location + orientation + counter) diverges from system_states,
creating suspect TPG entries that accumulate. **Status: structurally plausible, not directly measured.**
**Scope**: Incremental mitigation. NOT "root cause elimination" — other-agent plan spillover and
orientation/counter drift are inherent to the append-only TPG + open-loop predicted_states design.

---

## Execution Model Recap (from States.h, ActionModel.cpp, Executor.cpp)

```
State = { location, orientation, counter(count/maxCount), moveType, delay }

predicted_states (Executor.cpp:121-124):
  FW → location changes IMMEDIATELY, counter not modeled
  CR → orientation changes IMMEDIATELY
  → predicted_states is an INSTANT approximation of the plan

system_states (ActionModel.cpp:447-489):
  FW → counter.tick() per tick. location changes only when count == maxCount (10 ticks)
       During transit: location = OLD cell, moveType = Transition
  CR → same: orientation changes only after 10 ticks

Gap: After 1 CR action:
  predicted: orientation = new_ori (instant)
  system:    orientation = old_ori (until counter completes in 10 ticks)
  → next FW in predicted goes to wrong cell (wrong orientation)
  → TPG entry at wrong location
```

**This means orientation-only drift creates ghost entries even when location matches.**

### Partial-Action States (Critical for correct mid-action detection)

```
An agent is "mid-action" when it has started but not completed an action.
The system has THREE distinct mid-action representations:

1. moveType == Transition, counter > 0: FW in progress, location = old cell
2. moveType == Rotation,   counter > 0: CR/CCR in progress, orientation = old
3. moveType == None,       counter > 0: COUNTER-FROZEN state
   Occurs after W action or delay interrupts a partial action.
   The counter retains its progress but moveType resets to None.
   (ActionModel.cpp: W action does not call counter.tick())

The counter-frozen state is dangerous because:
- is_mid_action() must check counter.count > 0, NOT just moveType
- An agent with counter=5, moveType=None is NOT idle — it will resume
  the interrupted action when GO is issued next
- If we treat it as "settled" and reanchor/flag as suspect, we break
  the agent's in-progress action

CORRECT mid-action detection:
  bool is_mid_action = (system.counter.count > 0);
  // This catches ALL three states above.
  // moveType alone misses counter-frozen (state 3).
```

---

## Modifiable Files

| File | Role |
|------|------|
| src/Executor.cpp, inc/Executor.h | TPG, MCP, metrics |
| src/MAPFPlanner.cpp, inc/MAPFPlanner.h | Planning |
| src/TaskScheduler.cpp, inc/TaskScheduler.h | Task assignment |
| src/Entry.cpp, inc/Entry.h | Initialization |
| default_planner/const.h | Constants |
| New files (tests/, guided_planner/) | Free to add |
| Simulator.cpp/h, CompetitionSystem.cpp/h, default_planner/*.cpp | **UNMODIFIABLE** |

---

## Stage 1: Observation — Suspect-Front & Drift Metrics

**Goal**: Measure whether suspect fronts exist and cause stop_tpg growth.
**Method**: TDD. Write tests first that define what "suspect" means precisely, then implement
metrics that match the test definitions.
**Risk**: Zero. Read-only metrics.

### Step 1-A: Test — Define Drift Detection (tests/tpg_drift_test.cpp)

Write FIRST. This test defines the drift model used by all subsequent metrics.

```
// Build: g++ -std=c++17 -O2 -o /tmp/tpg_drift tests/tpg_drift_test.cpp && /tmp/tpg_drift

Test D1: Location drift — basic case
  predicted: loc=102, ori=0
  system:    loc=100, ori=0
  → drift.location_dist = 2, drift.ori_match = true, drift.full_match = false

Test D2: Orientation-only drift (Finding 1)
  predicted: loc=100, ori=1 (South)
  system:    loc=100, ori=0 (East)
  → drift.location_dist = 0, drift.ori_match = false, drift.full_match = false
  → CRITICAL: next FW from predicted goes to loc+cols (South)
     but system agent faces East → next FW goes to loc+1
     TPG entry at loc+cols is ghost even though location matches

Test D3: No drift — full match
  predicted: loc=100, ori=0
  system:    loc=100, ori=0
  → drift.full_match = true

Test D4: Counter mid-transit (Finding 1)
  Agent executing FW action, counter=5 (halfway through 10-tick action)
  predicted: loc=101 (already advanced past this action)
  system:    loc=100 (still at old cell, counter=5, moveType=Transition)
  → drift.location_dist = 1, drift.in_transit = true
  → NOT a ghost: agent IS heading to 101, just hasn't arrived yet
  → suspect detection must exclude in-transit agents

Test D5: Mid-rotation counter drift
  Agent executing CR action, counter=3 (3/10 through rotation)
  predicted: ori=1 (already rotated)
  system:    ori=0 (still old orientation, moveType=Rotation, counter=3)
  → drift.ori_match = false, drift.is_mid_action = true
  → NOT a ghost: agent IS rotating, just hasn't finished
  → suspect detection must exclude mid-action agents

Test D6: Counter-frozen state (W/delay interrupted partial action)
  Agent was executing FW, got delayed at counter=5. Now moveType=None, counter=5.
  predicted: loc=101 (already advanced past this action)
  system:    loc=100, moveType=None, counter=5
  → drift.location_dist = 1, drift.is_mid_action = true (counter > 0)
  → NOT a ghost: agent has partial progress, will resume
  → moveType == None but counter > 0 → STILL mid-action
  → This is the counter-frozen state. Must NOT be flagged as suspect or reanchored.

Test D7: Truly idle agent (counter=0, moveType=None) IS drifted
  Agent completed last action. counter=0, moveType=None.
  predicted: loc=102, ori=0. system: loc=100, ori=0.
  → drift.location_dist = 2, drift.is_mid_action = false
  → IS drifted (no partial action in progress, location genuinely diverged)
```

**Drift struct**:
```cpp
struct DriftInfo {
    int location_dist;    // manhattan(predicted.loc, system.loc)
    bool ori_match;       // predicted.ori == system.ori
    bool is_mid_action;   // system.counter.count > 0 (ANY partial action, including frozen)
    bool full_match;      // location + orientation both match AND not mid-action

    // A state is "drifted" if it's not full_match AND not mid-action
    // mid-action includes: Transition (FW), Rotation (CR/CCR), AND counter-frozen (W/delay)
    bool is_drifted() const {
        return !full_match && !is_mid_action;
    }
};
```

**Why `counter.count > 0` instead of moveType**:
- `moveType == Transition`: FW in progress → counter > 0 ✓
- `moveType == Rotation`: CR in progress → counter > 0 ✓
- `moveType == None, counter > 0`: counter-frozen (W/delay interrupted) → counter > 0 ✓
- `moveType == None, counter == 0`: truly idle → counter == 0, NOT mid-action ✓

`counter.count > 0` is the single correct predicate for all mid-action states.

### Step 1-B: Test — Define Suspect-Front Detection (tests/tpg_drift_test.cpp continued)

```
Test S1: Suspect front — blocker far away, not approaching, not mid-action
  tpg[target].front() = blocker_B
  B physical: loc=200 (far from target), ori=2, moveType=None, counter=0
  B staged prefix (5 actions): does not approach target
  head_age = 80 ticks
  expected_travel = manhattan(200, target) * 10 + 20 = much less than 80
  → suspect = true

Test S2: NOT suspect — blocker mid-action toward target
  tpg[target].front() = blocker_B
  B physical: loc=target-1, counter=5 (FW in progress toward target)
  head_age = 5 ticks
  → NOT suspect (is_mid_action = true, counter > 0)

Test S7: NOT suspect — blocker in counter-frozen state
  tpg[target].front() = blocker_B
  B physical: loc=target-2, moveType=None, counter=7 (was FW, got delayed)
  head_age = 30 ticks
  → NOT suspect (is_mid_action = true, counter > 0)
  → B has partial progress toward target, will resume when undelayed

Test S3: NOT suspect — blocker far but head_age within expected travel
  tpg[target].front() = B
  B physical: loc=150 (manhattan=8 from target)
  head_age = 60 ticks, expected = 8*10+20 = 100
  → head_age < expected → NOT suspect

Test S4: NOT suspect — blocker's staged prefix approaches target (false positive guard)
  tpg[target].front() = B
  B far from target, head_age >> expected
  BUT B's staged = [CR, FW, FW, FW, FW] which moves B toward target
  → approaching = true → NOT suspect

Test S5: FALSE POSITIVE case — blocker needs 6+ actions to approach (Finding 3)
  tpg[target].front() = B
  B far, head_age >> expected
  B's staged = [FW, FW, FW, FW, FW, CR, FW] — approaches target at action 7
  Prefix check (5 actions) misses the approach
  → suspect = true (FALSE POSITIVE)
  → Document: this is a KNOWN limitation. 5-action window does not catch all legitimate paths.
     Increasing window has diminishing returns (obstacle detours make any fixed window insufficient).
     Accept and measure false_positive_rate separately.

Test S6: Orientation-only ghost at front (Finding 1 + Finding 6)
  Agent A: predicted loc=100, ori=1 (South). system loc=100, ori=0 (East).
  A planned FW from predicted → next_loc = 100+cols = 157.
  tpg[157].push_back(A).
  But system A faces East → A will actually go to 101, never 157.
  tpg[157] has ghost entry for A.
  Another agent checks tpg[157].front() == A.
  A is at loc=100. manhattan(100, 157) = |100/57 - 157/57| + |100%57 - 157%57| = 1+0 = 1.
  Manhattan = 1 → would NOT be detected by location-only check!
  But orientation drift: A faces East, target is South → A is NOT heading toward 157.
  → staged prefix for A: next FW goes to 101, not 157 → not approaching → suspect = true
  → ONLY caught if criterion 2 (staged prefix) is checked. Location alone misses it.
```

### Step 1-C: Implement Metrics in Executor.cpp

**After all tests in 1-A and 1-B pass**, implement metrics matching the tested definitions:

1. Add `DriftInfo compute_drift(int agent_id)` helper to Executor
2. Add `tpg_front_tracker` member (pair<int,int> per cell: front_id, tick)
3. In `next_command()` metrics block (every 500 ticks):

```
[SuspectFront] suspect=N (X%) live=M max_head_age=T max_overshoot=T fp_window_limit=K
[PredSysDrift] drifted=N/total loc_only=A ori_only=B both=C mid_action=D counter_frozen=E avg_loc_dist=F max=G
[QueueAge] stale>30=N >100=M >300=K max=T
[TPGDepth] total=N delta=+D per_agent=F max_q=M q>5=A q>10=B deg2=X deg3=Y deg4=Z
[CausalCheck] stop_at_suspect=N stop_at_live=M suspect_pct=P%
```

**New compared to v2**:
- `ori_only` count: agents where location matches but orientation doesn't
- `mid_action` count: agents excluded from drift (counter.count > 0, any moveType)
- `counter_frozen` count: subset of mid_action where moveType == None but counter > 0
  (the dangerous state from W/delay interruption — v3 Finding 1)
- `fp_window_limit`: count of fronts that pass criterion 1 (age) but whose staged prefix
  is only 5 actions — indicates potential false positives
- `delta` for TPGDepth is per-snapshot trend, not absolute threshold

### Step 1-D: Verify Locally

```bash
make quick  # warehouse_small 1000t
# Check stderr at tick 500 and tick 1000:
# - Are suspect_front counts > 0?
# - Is drifted count growing?
# - Is total_tpg_entries delta positive?
# - Does stop_at_suspect account for > 5% of STOP_TPG?
# - Is ori_only > 0? (Finding 1 confirmation)
```

### Stage 1 Gate Conditions

| Gate | Required Evidence | What it proves |
|------|-------------------|----------------|
| **1→2** | suspect_front > 0 AND stop_at_suspect > 5% of STOP_TPG AND suspect count grows 500→1000 | Suspects cause real blocking and worsen |
| **1→3** | drifted count > 0 (any type: loc, ori, or both) AND correlates with long-stuck agents AND top blocker agents overlap with drifted agents | Drift is real and concentrated at bottleneck agents |
| **Fallback** | All suspect/drift counts zero or flat | Problem is live blocker chains only → Stage 4 |

**Note on Gate B (Finding 5)**: The gate does NOT require `drifted > 30%`. A few high-impact
drifted agents at bottleneck positions can dominate stop_tpg. The gate checks for **overlap
between drifted agents and top blockers** (existing [TPG_Chain] top_blockers output), not
a raw percentage threshold.

---

## Stage 2: Suspect-Front Queue Rotation (Experimental, Feature-Flagged)

**Classification**: Experimental heuristic. NOT full SES. 1-cell rotation only. Downstream
queue order inversion is a known limitation.
**Prerequisite**: Stage 1 gate passed.

### Step 2-A: Test — Rotation Correctness (tests/tpg_rotation_test.cpp)

Write FIRST. All tests use the harness from tpg_invariant_test.cpp (standalone, no framework).

```
Test R1: Suspect front rotated to back
  tpg[X] = [A, B], A is suspect (far, old, not approaching)
  → rotate → tpg[X] = [B, A]

Test R2: Live front NOT rotated
  tpg[X] = [A, B], A adjacent to X, in transit toward X
  → unchanged

Test R3: Young front NOT rotated (head_age < expected travel)
  tpg[X] = [A, B], A far but head_age = 10, expected = 100
  → unchanged

Test R4: Single-element queue NOT rotated
  tpg[X] = [A], A is suspect
  → unchanged (need ≥ 2 to swap)

Test R5: previous_locations guard
  previous_locations[A] = X, tpg[X] = [A, B], A passes suspect criteria
  → unchanged (MUST NOT rotate at agent's physical cell)

Test R6: Multiple suspects in same queue (2 calls)
  tpg[X] = [Suspect_A, Suspect_B, Live_C]
  Call 1: → [Suspect_B, Live_C, Suspect_A]
  Call 2: → [Live_C, Suspect_A, Suspect_B]

Test R7: Legitimate future front NOT misclassified (Finding 3)
  tpg[X] = [A, B], A is 8 cells from X
  head_age = 60, expected = 8*10+20 = 100 → head_age < expected
  → unchanged (criterion 1 not met)

Test R8: Downstream order inversion documented (Finding 4 / known limitation)
  tpg[X] = [Suspect_A, B], tpg[Y] = [A, B]  (A planned X→Y)
  Rotate at X → tpg[X] = [B, A]
  B passes X. B arrives at Y: tpg[Y].front() == A → STOP.
  Verify: B made partial progress (X unblocked). No crash. No collision.
  Verify: B is now blocked at Y (order inversion persists downstream).
  → This is the KNOWN LIMITATION. Document, do not hide.

Test R9: Mid-action agent NOT rotated (counter > 0)
  tpg[X] = [A, B], A at X-1 with counter=5 (FW in progress toward X)
  → NOT suspect (is_mid_action, counter > 0) → unchanged

Test R10: Counter-frozen agent NOT rotated
  tpg[X] = [A, B], A at X-2 with moveType=None, counter=7 (W interrupted FW)
  → NOT suspect (is_mid_action, counter > 0) → unchanged

Test R11: Orientation-only suspect IS rotated
  tpg[X] = [A, B], A at cell near X but facing wrong direction
  A's staged prefix goes away from X (wrong orientation)
  head_age > expected → suspect
  → rotated
```

### Step 2-B: Implement Under Feature Flag

```cpp
// const.h
#ifndef ENABLE_TPG_ROTATION_EXPERIMENT
#define ENABLE_TPG_ROTATION_EXPERIMENT 0
#endif
```

Implementation in Executor.cpp: `rotate_suspect_fronts()` called from `next_command()` before
MCP loop, gated by `#if ENABLE_TPG_ROTATION_EXPERIMENT`.

Uses `compute_drift()` from Stage 1 + `tpg_front_tracker` + staged prefix check.

### Step 2-C: Promotion Gate (Finding 4 — expanded metrics)

Stage 2 stays under flag until ALL of:
- stop_tpg reduction > 2pp in A/B
- avg_chain (from [TPG_Chain]) decreases or stable
- stale_fronts_100 and stale_fronts_300 decrease
- max_front_age decreases
- rotation count per tick is stable (not oscillating)
- no new planner errors

**If stop_tpg improves but avg_chain or stale_fronts worsen**, the rotation is just pushing
the block 1 cell downstream. Do NOT promote.

---

## Stage 3: Selective Reanchoring for Next Cycle (Limited Self-Healing)

**Classification**: High-risk coupled-system modification. Limited to diverged-agent self-healing.
Does NOT fix other-agent plan spillover from stale world model (Finding 2). Honest scope:
"next-cycle self-healing for severely drifted agents."
**Prerequisite**: Stage 1 gate passed + dedicated safety tests pass.

### Limitations (explicit, from reviewer)

1. **Other-agent spillover (Finding 2)**: When agent A is reanchored, agents B and C that
   were planned in the same cycle using A's wrong predicted position still have stale TPG
   entries and staged actions. Reanchor only cleans A's entries, not B/C's.
   **This is an accepted but unquantified risk.** B/C's paths were planned around stale A's
   predicted position, so their ordering at shared cells may be wrong. The impact could be
   significant if stale A was at a bottleneck position. Full fix requires replanning all
   agents, which is outside Executor scope.

2. **Current cycle not fixed**: The plan was already computed with stale states. Reanchored
   agent idles for 1 cycle. Fresh plan comes in cycle N+1.

3. **Orientation/counter drift below threshold**: Agents with orientation-only drift (no
   location drift) are NOT reanchored unless their predicted next-FW cell differs from
   system next-FW cell (see Step 3-A Test T7).

### Step 3-A: Test — Reanchor Safety (tests/tpg_reanchor_test.cpp)

Write FIRST. **Must all pass before any implementation.**

```
Test T1: Diverged agent reanchored (basic)
  predicted: loc=200, ori=0. system: loc=100, ori=0. dist=100/57 rows... manhattan > threshold.
  tpg[201] has entry for agent 0 (ghost from predicted FW East from 200).
  previous_locations[0] = 100 (physical position).
  → reanchor: predicted[0] = system[0], staged[0] cleared, tpg[201] entry removed
  → tpg[100] entry preserved (previous_locations guard)

Test T2: Non-diverged agent untouched
  predicted: loc=101, ori=0. system: loc=100, ori=0. dist=1 < threshold.
  → no change

Test T3: previous_locations entry preserved (assert safety)
  previous_locations[0] = 100, tpg[100] = {0, 3, 5}
  Agent 0 diverged (predicted far away)
  → reanchor cleans ghosts at other cells
  → tpg[100] still has 0 at front → assert safe

Test T4: Other agents unblocked after ghost removal
  tpg[X] = {Ghost_0, 1, 2}. Agent 0 diverged.
  → reanchor removes 0 from tpg[X]
  → tpg[X] = {1, 2}. Agent 1 becomes front → can GO

Test T5: Multiple diverged agents
  Agents 0, 2, 4 diverged. Agents 1, 3 not.
  → exactly 3 reanchored. 1 and 3 untouched.

Test T6: Empty staged / no TPG entries — no crash
  Agent with empty staged, diverged. No ghost entries in TPG (first cycle).
  → reanchor: predicted reset, staged stays empty, no TPG changes. No crash.

Test T7: Orientation-only drift causes wrong TPG target (Finding 1)
  predicted: loc=100, ori=1 (South). system: loc=100, ori=0 (East).
  NOT in rotation (moveType=None, counter=0).
  → predicted next FW: loc + cols = 157 (South)
  → system next FW: loc + 1 = 101 (East)
  → tpg[157] has ghost entry for this agent
  → Location dist = 0, but next-FW-cell differs → should be reanchored
  → REANCHOR CRITERION: check predicted next-FW cell vs system next-FW cell.
     If they differ AND agent is not mid-action → drift is real.

Test T8: Mid-rotation agent NOT reanchored
  predicted: loc=100, ori=1. system: loc=100, ori=0, moveType=Rotation, counter=3.
  → Agent is mid-action (counter > 0). Will reach ori=1 in 7 more ticks.
  → NOT reanchored (is_mid_action = true)

Test T13: Counter-frozen agent NOT reanchored
  predicted: loc=101, ori=0. system: loc=100, ori=0, moveType=None, counter=5.
  → Agent had FW interrupted by W/delay. counter=5 means partial progress.
  → NOT reanchored (counter > 0 → is_mid_action = true)
  → This is the counter-frozen state. Reanchoring would discard partial progress.

Test T14: Truly idle diverged agent IS reanchored
  predicted: loc=105, ori=0. system: loc=100, ori=0, moveType=None, counter=0.
  → Agent completed last action. No partial progress. Genuinely idle.
  → manhattan = 5 >= threshold → IS reanchored
  → counter == 0 confirms no mid-action state

Test T9: Ghost entries from current plan removed
  process_new_plan processes plan → adds tpg entries at predicted (wrong) cells
  → reanchor_diverged_agents runs at end
  → ghost entries just added by current plan for diverged agent are removed
  → Other agents' entries from current plan are PRESERVED

Test T10: Reanchor + next cycle integration (2-cycle test)
  Cycle 1: Agent 0 gets plan [FW,FW], executes partially, gets stuck.
           predicted advances to loc+2, system stays at loc.
           End of cycle 1: reanchor triggers. predicted[0] = system[0]. staged cleared.
  sync_shared_env: env->curr_states[0] = corrected predicted.
  Cycle 2: Plan computed from correct position.
           process_new_plan adds TPG at correct cells.
           Agent 0 starts moving again.
  → Verify: no ghost entries from cycle 2 for agent 0.

Test T11: Adjacent queue cleanup consistency (Finding from v2 reviewer)
  Agent 0 planned: A→B→C. Ghost entries at tpg[B] and tpg[C].
  Agent 1 planned: D→B→E. Live entries at tpg[B].
  Reanchor agent 0: removes 0 from tpg[B] and tpg[C].
  tpg[B] now has only agent 1's entry. tpg[C] cleaned.
  Agent 1 can proceed through B. No ordering conflict.

Test T12: Reanchor is no-op when all agents match
  All agents: predicted == system.
  → reanchor count = 0. No changes.
```

### Step 3-B: Reanchor Criteria (revised for partial-action states)

An agent is reanchored if ANY of the following, AND `system.counter.count == 0` (not mid-action):

1. **Location drift**: `manhattan(predicted.loc, system.loc) >= REANCHOR_DIST_THRESHOLD`
2. **Orientation drift causing wrong next-FW cell**: `predicted.loc == system.loc` AND
   `predicted.ori != system.ori` AND `predicted_next_fw_cell != system_next_fw_cell`

**The single mid-action guard `counter.count == 0` covers all partial-action states**:
- FW in transit (moveType=Transition, counter>0) → excluded ✓
- CR in progress (moveType=Rotation, counter>0) → excluded ✓
- Counter-frozen (moveType=None, counter>0, W/delay interrupted) → excluded ✓

Criterion 2 catches the ghost class from Test T7: same cell, different orientation,
different TPG target.

### Step 3-C: Implementation Location

End of `Executor::process_new_plan()`, before `return predicted_states`:

```
process_new_plan() {
    // ... existing plan processing (lines 101-128) ...

    // Reanchor diverged agents for next cycle
    reanchor_diverged_agents(staged_actions);

    return predicted_states;
    // → sync_shared_env copies corrected predicted to env->curr_states
    // → next planner sees corrected states
}
```

### Step 3-D: Staged Rollout

```
Phase 3a: REANCHOR_DIST_THRESHOLD = 999, ori check OFF
  → Build + run. Verify zero reanchors, no regression.

Phase 3b: REANCHOR_DIST_THRESHOLD = 10, ori check OFF
  → Only severe location drift. Measure reanchor count + suspect reduction.

Phase 3c: REANCHOR_DIST_THRESHOLD = 5, ori check ON
  → Add orientation drift detection. Compare A/B.

Phase 3d: REANCHOR_DIST_THRESHOLD = 3, ori check ON
  → Most aggressive. Monitor for thrashing.
```

---

## Stage 4: TaskScheduler Hot-Region Avoidance (GRAND-inspired)

**Classification**: Low-risk. Scheduler-only, no TPG interaction. Can start in parallel with
Stage 1.
**Direction**: Confirmed sound by reviewer. GRAND (arXiv 2512.03194) provides theory.

### Step 4-A: Test — Hot Region Detection

```
Test H1: Cells with high cell_stop_tpg_count identified as hot
Test H2: Tasks routed through hot cells get penalty
Test H3: Agent assigned to non-hot alternative when available
Test H4: No regression when no hot cells exist
```

### Step 4-B: Implementation

Use `cell_stop_tpg_count` from existing metrics (Executor.cpp:190-203) as input.
TaskScheduler reads heatmap and penalizes assignments through hot cells.

---

## Execution Order

```
Stage 1 Tests (1-A, 1-B)
  ↓ tests pass
Stage 1 Metrics Implementation (1-C)
  ↓ build + run
Stage 1 Local Verification (1-D)
  ↓ gate conditions checked
  │
  ├─[gate met]─→ Stage 2 Tests (2-A)
  │                ↓ tests pass
  │              Stage 2 Implementation (2-B, under flag)
  │                ↓ A/B benchmark
  │              Stage 2 Promotion Gate (2-C)
  │
  ├─[gate met]─→ Stage 3 Tests (3-A)   ← ALL MUST PASS before any implementation
  │                ↓ all 14 tests pass
  │              Stage 3 Implementation (3-B, 3-C)
  │                ↓ staged rollout (3-D)
  │
  └─[parallel]──→ Stage 4 Tests (4-A)
                   ↓ tests pass
                 Stage 4 Implementation (4-B)
```

---

## Test File Summary

| File | Stage | Tests | Purpose |
|------|-------|-------|---------|
| tests/tpg_drift_test.cpp | 1 | D1-D7, S1-S7 | Define drift model (incl. counter-frozen) + suspect detection |
| tests/tpg_rotation_test.cpp | 2 | R1-R11 | Rotation correctness + counter-frozen exclusion + known limitations |
| tests/tpg_reanchor_test.cpp | 3 | T1-T14 | Reanchor safety including ori/counter drift + counter-frozen exclusion |

All tests are standalone (no test framework). Build pattern:
```bash
g++ -std=c++17 -O2 -I inc -o /tmp/tpg_drift tests/tpg_drift_test.cpp && /tmp/tpg_drift
```

---

## Known Limitations (honest, permanent)

| Limitation | Where | Why it stays |
|-----------|-------|-------------|
| Other-agent plan spillover | Stage 3 | Planner computed entire cycle from stale world. Reanchor only cleans diverged agent's entries. Impact unquantified. |
| False positives in suspect detection | Stage 1/2 | 5-action staged prefix window misses legitimate 6+ action paths. Obstacle detours not captured by manhattan + slack. |
| Downstream order inversion | Stage 2 | 1-cell rotation does not fix ordering at downstream cells. Known gap vs full SES. |
| Orientation/counter drift below threshold | Stage 3 | Only caught when next-FW cell differs. Identical next-FW (e.g., both face same wall) is missed. |
| Append-only TPG design | All | Fundamental architecture. Stages 2-3 are patches. True fix requires ADG/SES-level redesign. |

---

## References

| Paper | Relevance |
|-------|-----------|
| SES (ICAPS 2024) | Stage 2 is a 1-cell approximation, not full SES |
| PIE (ICAPS 2024) | Planning boundary reanchor informed by PIE closed-loop |
| FICO (arXiv 2026-01-06) | Receding horizon validates periodic correction |
| ADG/SMART (arXiv 2026-03-17) | predicted != system is fundamental |
| GRAND (arXiv 2026-03-04) | Stage 4 theory |

---

## Summary

| Stage | What | Risk | Honest Assessment |
|-------|------|------|-------------------|
| 1 | Read-only metrics (drift + suspect + causal) | **Zero** | Mandatory first step. Includes orientation/counter drift (Finding 1). |
| 2 | Suspect-front rotation (feature flag) | **Medium** | 1-cell heuristic. Downstream inversion unresolved. Experimental only. |
| 3 | Selective reanchor (next-cycle cleanup) | **High** | Self-healing for diverged agents only. Other-agent spillover remains. |
| 4 | TaskScheduler hot-region avoidance | **Low** | Scheduler-only. GRAND-backed. Safest improvement. |
