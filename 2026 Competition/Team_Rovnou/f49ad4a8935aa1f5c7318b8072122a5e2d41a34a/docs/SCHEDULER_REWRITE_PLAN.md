# Throughput-Aware Sparse Matching Scheduler — Plan v4

Date: 2026-03-28
Baseline: Exp 7 = 472 tasks (planner macro + adaptive guide)

## 0. Evidence summary

```
Telemetry: assign_dist 5→23, close_time 132→695, completions/window 31→13
S2: long_dist(>20) tasks take 2-3x longer. Additive penalty failed (-18 to -24).
Problem is NOT missing penalty terms. Problem is greedy sort cannot optimize
for global completion throughput.
```

## 1. Phase 1: Online Delay Model

Learn **delay residual** per (agent_zone, pickup_zone) pair.

```
optimistic_ticks = map_distance(agent, pickup) × 10
  // 10 ticks per FW action. LandmarkOracle or BFS.

delay_factor = (close_time - optimistic_ticks) / max(10, optimistic_ticks)

// Per zone-pair exponential moving average:
zone_pair_delay[az][pz] = alpha × delay_factor + (1-alpha) × zone_pair_delay[az][pz]
alpha = 0.1

// Fallback: zone_pair (≥3 samples) → pickup_zone (≥5) → global
```

**Estimated close time**:
```
eta(agent, task) = optimistic_ticks × (1 + delay_factor(az, pz))
```

Default global_delay = 1.0 → eta = 2 × optimistic. Units: ticks.

### t_proposed vs t_effective

close_time must be measured from t_effective (when TaskManager confirms
assignment), not t_proposed (when Entry.compute proposes). The planner
runs for ~1s, during which simulator advances. This communication latency
would corrupt the delay model if not accounted for.

**Solution**: `t_effective = t_proposed + comm_ticks`.
`comm_ticks = env->curr_timestep - env->system_timestep` at Entry.compute
start (this is the predict-system gap, reflecting how far the planner
lookahead extends beyond real time). If unavailable or zero, fallback:
`comm_ticks = min_comm_time / action_time` (from config, typically 4×10=40).
This is approximate but consistent and removes the systematic bias.

## 2. Phase 2: Sparse Candidate Generator

Current scheduler already has top-K=8 per agent for large candidate sets.
New: **scoring by ETA instead of cost**, ETA cap pruning.

Changes to existing pipeline:
- `estimate_close_time()` replaces `compute_task_cost()` as candidate sort key
- ETA cap: `eta > remaining_ticks × 0.8` → skip
- Keep K=8

## 3. Phase 3: Rebidding Sparse Assignment

**NOT greedy sort + pick. NOT Bertsekas auction (no price/epsilon).**

Rebidding conflict resolution:
```
Round 0: Each agent selects lowest-ETA unassigned task → tentative
Round 1: Tasks with multiple claimants: lowest-ETA agent wins, losers re-bid
Round 2: Repeat on new conflicts
Round 3 (max): Priority tie-break (existing p[i])
Fallback: Unassigned agents get best remaining
```

**Why this differs from current greedy**: all agents bid simultaneously.
Conflicts resolved by task-specific ETA, not processing order.

### Dynamic congestion feedback per round

Current scheduler commits 3 operations after each assignment:
1. `update_density(task_locs, goal_density, cols)` — goal density + density keys
2. `obs_congestion.commit_assignment(az, pz, dz, wopt)` — zone_committed + segment_committed
3. `corridor_tracker.commit(cor)` — per-corridor committed flow

(Note: goal_density is updated INSIDE update_density. agent_density_map
is built once before the loop and NOT updated per assignment.)

In rebidding: commit **per-winner** (not per-round). Each resolved winner
is immediately committed with the 3 operations before the next winner
in the same round is processed. This matches the current per-assignment
granularity exactly. Round boundaries only affect re-bid triggering,
not commit timing.

## 4. Phase 4: Local Repair

Reuse existing `try_reallocation()` with ETA-based criteria:

**Swap**: `swap_gain = (eta(A,taskA) + eta(B,taskB)) - (eta(A,taskB) + eta(B,taskA))`
If gain > SWAP_THRESHOLD → swap (shorter total ETA).

**Steal**: `steal_gain = eta(victim, task) - eta(free_agent, task)`
If gain > STEAL_THRESHOLD → free agent takes task, victim becomes free.
Victim then tries to find another task (re-steal chain, depth 1).

Both criteria are direct ETA replacements of the current cost-based
gain computation. Structure of swap/steal/re-steal is unchanged.

## 5. Telemetry snapshot extension

Current AgentTaskSnapshot:
```
last_task_id, t_proposed, assignment_distance, pickup_loc, delivery_loc, num_errands
```

**Add**:
```
int agent_zone;
int pickup_zone;
float eta_at_assignment;
int optimistic_ticks;
int t_effective;       // t_proposed + estimated_comm_ticks
```

CompletedTaskRecord (ALL fields logged on completion):
```
close_time (= t_completed - t_effective),
assignment_distance, agent_zone, pickup_zone,
eta_at_assignment, optimistic_ticks,
num_errands, pickup_delivery_dist
```

## 6. Implementation order

```
Step 1: inc/SchedulerETA.h + tests (ETA1-ETA8)
Step 2: Extend AgentTaskSnapshot: agent_zone, pickup_zone,
        eta_at_assignment, optimistic_ticks, t_effective.
        Wire ETA model update from completed task records.
Step 3: estimate_close_time() function in TaskScheduler.cpp
Step 4: ABLATION Exp S0: ETA key replaces compute_task_cost in
        ALL paths: candidate selection, greedy pick, AND fallback greedy.
        try_reallocation() DISABLED (uses old cost, would mix objectives).
        Measures ETA key impact in isolation with uniform objective.
Step 5: Rebidding solver (tests RB1-RB9)
Step 6: Wire rebidding into TaskScheduler.cpp.
        Re-enable reallocation with ETA-based swap/steal.
        Exp S1: ETA + rebidding + repair.
Step 7: Tune delay model, K, ETA cap.
```

## 7. File plan

```
New:
  inc/SchedulerETA.h                   ← Phase 1: online delay model
  tests/scheduler_eta_test.cpp
  tests/scheduler_rebid_test.cpp       ← Phase 3
  tests/scheduler_integration_test.cpp

Modified:
  src/TaskScheduler.cpp    ← Steps 3-6
  src/Entry.cpp            ← Step 2: snapshot extension
  inc/TaskScheduler.h      ← USE_THROUGHPUT_SCHEDULER flag
  Makefile
```

## 8. Complete test list

```
tests/scheduler_eta_test.cpp:
  ETA1: Init → global_delay = 1.0
  ETA2: Update: close=300, optimistic=100 → delay_factor=2.0
  ETA3: Update: close=110, optimistic=100 → delay_factor=0.1
  ETA4: Zone-pair lookup with ≥3 samples
  ETA5: Fallback to pickup_zone when zone-pair <3 samples
  ETA6: Fallback to global when zone <5 samples
  ETA7: Estimate: optimistic=100, delay_factor=0.5 → eta=150
  ETA8: EMA convergence over 10 updates

tests/scheduler_rebid_test.cpp:
  RB1: No conflicts → all agents get first choice
  RB2: Two agents bid on same task → lower-ETA wins
  RB3: Chain: A→T1, B→T1, B→T2, C→T2 → resolved in 2 rounds
  RB4: Max 3 rounds then priority fallback
  RB5: After round 0 commit, round 1 sees updated congestion
  RB6: All 3 commit operations preserved per assignment
  RB7: Fallback: unassigned agent gets remaining task
  RB8: 200×8×3 → <5ms
  RB9: No double assignment

tests/scheduler_integration_test.cpp:
  SI1: Greedy vs rebidding on same graph → rebidding ≤ sum(ETA)
  SI2: Prediction error computation from CompletedTaskRecord
  SI3: p95 segment_committed ≤ Exp7 baseline (pile-on check)
  SI4: Step 4 ablation: reallocation disabled, ETA key only
```

## 9. Gate

```
Exp S0 (ablation): tasks >= 465 (no regression from ETA key alone)
Exp S1 (full):     tasks >= 480, avg_assign_dist <= 18, avg_close <= 500
```

## 10. Kill criteria

| Condition | Action |
|-----------|--------|
| Exp S0 tasks < 460 | ETA model harmful, recalibrate or revert |
| Exp S1 tasks < 465 | Rebidding harmful, revert to greedy + ETA key |
| avg_assign_dist increases | Model overfitting, reduce alpha or simplify |
| prediction_error > 200t avg | Model too noisy, increase smoothing |
| Scheduler time > 200ms | Reduce K or rebidding rounds |
| Fallback > 20% | ETA cap too aggressive, relax |
| Pile-on: p95 segment_committed worse than Exp 7 baseline | Dynamic feedback broken |

## 11. Hypotheses

| # | Hypothesis | Kill signal |
|---|-----------|-------------|
| H-ETA | delay_residual predicts close_time within 100t avg | error > 200t |
| H-REBID | Rebidding resolves conflicts better than greedy | tasks decrease |
| H-DYNAMIC | Per-round congestion commit prevents pile-on | segment 5+ |
| H-REPAIR | ETA-based swap/steal adds 2-5% | no improvement |
