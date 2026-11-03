# Planner Rewrite + Learning Roadmap

Date: 2026-03-29
Competition deadline: ~3 days
Baseline: E1 + planner OFF = ~573 (1000t), 1560 (5000t), commit c87b52b

## 0. Time-critical priorities

### Immediate (today)
1. Cross-domain validation: run E1 on ALL 5 maps at 1000t
2. Submit E1 baseline to competition server
3. Compare against previous submission (13756 tasks total)

### Short-term (1-2 days)
4. If cross-domain shows E1 helps large maps: submit and iterate
5. If E1 hurts some maps: investigate PIBT_RUNTIME interaction
6. First-action quality telemetry on warehouse

### Medium-term (if time allows before deadline)
7. Operation-level first-action planner (P1)
8. Learned guidance residual (simple, fast to implement)

### Post-competition
9. Imitation learning for first-action decisions
10. Full operation-level planner redesign

## 1. Root problem: planner-executor objective mismatch

Current planner produces 4-step plans. E1 executor stages 1 step.
3 of 4 planned steps are wasted computation every cycle.

### What the planner should optimize
- **First action quality**: the one action that actually gets staged
- **Path coherence**: consistent direction across replans
- **Rotation efficiency**: minimize rotation overhead (10 ticks each)
- **Corridor entry decisions**: avoid entering congested corridors

### What it currently optimizes
- **Multi-step path to goal**: FW cost shaping over 4-step horizon
- **Guide path quality**: custom_frank_wolfe over ~987ms
- **PIBT successor order**: heuristic + forward tie-break

### The mismatch
987ms spent on FW optimization that produces guide paths.
Guide paths inform PIBT's successor sort.
PIBT outputs 4 actions. Only action[0] is staged.
The remaining 3 actions inform predicted_states (useful for TPG)
but are never executed (window=1 truncates them).

## 2. Telemetry spec: first-action quality

### Location
src/Entry.cpp or custom_planner/custom_planner.cpp

### Metrics per planning cycle

```
[FirstActionQuality] ts=T
  // For each agent, what did the first action achieve?
  fw_toward_goal=N    // FW that reduces manhattan to goal
  fw_away_from_goal=N // FW that increases manhattan
  rotation_count=N    // CR/CCR (10 ticks each, could have been FW)
  wait_count=N        // W (no progress)
  corridor_entry=N    // FW into corridor body
  corridor_exit=N     // FW out of corridor body

  // Quality proxies
  avg_action_value=V  // mean(goal_progress_per_action) across agents
  rotation_fraction=R // rotation_count / total_actions
```

### Implementation
In Entry.cpp compute(), after planner returns plan but before
process_new_plan:
```cpp
for (int i = 0; i < na; i++) {
    Action first = plan.actions[i][0];
    // classify first action...
}
```

### Tests
```
tests/first_action_quality_test.cpp:
  FAQ1: FW toward goal → fw_toward_goal++
  FAQ2: FW away from goal → fw_away_from_goal++
  FAQ3: CR/CCR → rotation_count++
  FAQ4: W → wait_count++
  FAQ5: avg_action_value computation
```

## 3. P1: Operation-level first-action planner

### Hypothesis
H-P1: If we spend the same FW time budget optimizing ONLY the
first action's quality (instead of 4-step paths), throughput improves.

### Design (minimal, testable)
Replace the 4-step PIBT with a 1-step enhanced PIBT that:
1. Uses the same guide path (FW output) for heuristic
2. Evaluates successors with completion-aware scoring (macro scorer)
3. But runs PIBT only 1 step (num_steps = 1)
4. Uses remaining time for additional FW iterations

### Implementation
In MAPFPlanner.cpp or custom_planner.cpp:
```cpp
if (USE_SINGLE_STEP_PLANNER) {
    num_steps = 1;  // only compute 1 action per agent
    // Allocate saved PIBT time to additional FW iterations
    pibt_time_saved = (original_num_steps - 1) * pibt_time_per_step;
    flow_budget += pibt_time_saved;
}
```

This is the **simplest possible** planner change:
- Same FW optimization (more iterations now)
- Same PIBT algorithm (same successor sort)
- Just fewer PIBT steps

### Why this might help
- More FW iterations → better guide paths
- 1-step PIBT matches window=1 executor → no wasted computation
- predicted_states after 1 step has less drift than after 4 steps

### Why this might NOT help
- 4-step PIBT provides predicted_states for TPG
  With 1 step, TPG has only 1 future entry per agent
  → may reduce TPG's collision avoidance effectiveness
- FW improvement might be marginal (already 987ms)

### Tests
```
tests/single_step_planner_test.cpp:
  SSP1: num_steps=1 produces valid plan with 1 action per agent
  SSP2: flow_budget increases when pibt_time saved
  SSP3: predicted_states has 1-step lookahead only
```

### Gate
1000t warehouse: tasks > 573 (no regression)

## 4. Learned guidance residual (LG1)

### Hypothesis
H-LG1: A lightweight learned model can predict which edges have
higher-than-expected delay, improving guide path quality.

### Design
Train a small model (GBDT or 2-layer MLP) on completed task data:
- Features: corridor load, zone agent count, agent orientation,
  manhattan distance, queue depth at cell
- Target: actual traversal time - optimistic traversal time (residual)
- Output: per-edge cost adjustment for custom_astar

### Data collection
From existing TaskTelemetry + SchedulerOracle + CorridorMetrics:
- Per completed task: assignment_distance, close_time, agent_zone, pickup_zone
- Per corridor: segment_load, segment_dir_flow, crossing count

### Implementation timeline
- Preprocessing: build training data from benchmark logs
- Training: GBDT with LightGBM (fast, no GPU needed)
- Inference: load model in initialize(), predict per-edge cost in custom_astar
- Budget: <1ms per planning cycle (pre-computed edge costs)

### Gate
1000t warehouse: tasks > 573

## 5. Imitation learning for first action (IL1)

### Hypothesis
H-IL1: A neural network trained to imitate an oracle first-action
policy can outperform PIBT's heuristic sort in the window=1 regime.

### Oracle
Local rollout oracle: for each agent, evaluate all possible first
actions (FW/CR/CCR/W) by simulating 10 ticks forward and measuring
goal progress. Choose the action with best progress/cost ratio.

### Model
Small MLP or CNN:
- Input: local 11x11 grid patch centered on agent, encoded as
  channels (obstacle, agent, goal, corridor, orientation)
- Output: 4 action probabilities (FW/CR/CCR/W)
- Training: supervised on oracle decisions from 50-100 benchmark runs

### Integration
Replace PIBT's successor sort with model's action preference.
Still use PIBT for collision avoidance (model suggests, PIBT enforces).

### Timeline
This is post-competition scope. Requires:
- Oracle computation (expensive, offline)
- Data collection pipeline
- Model training
- Integration + validation

## 6. What NOT to do

- End-to-end RL on full system (too many hard constraints)
- Executor RL (TPG protocol is fragile)
- Complex scheduler learning (low leverage)
- Multi-agent RL (reward attribution is intractable at 200 agents)
- Replace PIBT entirely (collision avoidance is proven)

## 7. Competition deadline plan

```
Day 1 (today):
  Morning:  Cross-domain validation (all 5 maps, 1000t)
  Afternoon: Submit E1 to competition server
  Evening:  Analyze competition results

Day 2:
  If E1 helps: first-action telemetry + P1 (num_steps=1)
  If E1 hurts some maps: investigate, possibly map-specific config

Day 3:
  Final submission with best validated config
  If P1 works: submit P1
  If not: submit E1 baseline
```

## 8. Experiment order (strict)

```
Step 0: Cross-domain validation (all maps, 1000t)        [today]
Step 1: Submit E1 baseline to competition                  [today]
Step 2: First-action quality telemetry                     [today]
Step 3: P1 (num_steps=1, save PIBT time for FW)           [day 2]
Step 4: If P1 works: submit P1                             [day 2]
Step 5: LG1 (learned guidance) if time allows              [day 2-3]
Step 6: Final submission                                    [day 3]
```

Post-competition: IL1, full planner redesign.
