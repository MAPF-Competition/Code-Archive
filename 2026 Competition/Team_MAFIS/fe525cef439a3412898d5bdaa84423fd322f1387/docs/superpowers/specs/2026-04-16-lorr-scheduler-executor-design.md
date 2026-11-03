# LORR 2026 — Scheduler + Executor Design (May 15 tracks)

**Date**: 2026-04-16
**Status**: Approved for implementation
**Tracks**: Task Scheduling, Execution (both due 2026-05-15 AOE); feeds Combined (due 2026-06-15 AOE)
**Author**: Solo hackathon team
**Context**: Fresh restart after clean wipe of prior custom code; upstream Start-Kit v3.1.0 synced; branch `restart-2026-04-16`

---

## 1. Goals and scope

### 1.1 Primary goals

1. Ship competitive scheduler to the Scheduler track by 2026-05-15.
2. Ship competitive executor to the Execution track by 2026-05-15.
3. Build shared infrastructure (preprocessing, benchmarking, chaos testing) reusable for the Combined track (2026-06-15).

### 1.2 Non-goals

- Combined-track planner design (separate brainstorm after May 15).
- ML components (SILLM, GRAND, Online GGO). Deferred to Phase 5 only if classical scores exceed 0.85.
- Rewriting the default planner or executor frameworks. We implement the extension points only.

### 1.3 Success criteria (B + D tiered)

| Tier | Maps | May 15 target | Jun 15 target |
|---|---|---|---|
| Small | maze-32-32-2, room-64-64-16, random-64-64-10 | ≥10% above re-baselined v3.1.0 default + survives `pDelay` 2× sweep | 0.85 / instance |
| Medium | Boston_0_256, Fulfilment | Beats re-baselined default | 0.85 / instance |
| Large | orz900d, Iron Harvest | Within 5% of default (survival) | Beats default |

Never-regress invariants: `numScheduleErrors == 0`, `numPlannerErrors == 0` (we don't touch planner in these tracks), `numEntryTimeouts < 5` per instance.

---

## 2. Constraints

### 2.1 Framework constraints

- **Protected files**: may modify only `Entry.*`, `MAPFPlanner.*`, `TaskScheduler.*`, `Executor.*`, `Plan.h`. All other `src/` and `inc/` files are overwritten at eval time. `default_planner/` is also protected.
- Scheduler track: may modify `TaskScheduler` only.
- Execution track: may modify `Executor` only.
- Combined track: may modify all four extension points.

### 2.2 Compute and timing

- **Preprocess budget**: 30 min per map, split by framework across `TaskScheduler::initialize`, `MAPFPlanner::initialize`, and `Executor::initialize`.
- **Per tick budget**: 100 ms (action move time limit).
- **Per planning cycle**: `planCommTimeLimit` ms (cycle-level budget; typically hundreds of ms to a few seconds).
- **Eval hardware**: AMD EPYC 7R13, 32 vCPUs, 128 GiB RAM, NVIDIA A10G GPU.
- **Local dev hardware**: Apple M4 Pro, 10 cores, 24 GB RAM. Approx 1.5–2.5× slower than eval. Docker harness required for timing-accurate local runs.
- **No internet** during eval.

### 2.3 Competition constraints

- **12 evaluation instances across 7 maps** (v3.1.0): maze-32-32-2, room-64-64-16, random-64-64-10, Boston_0_256, Fulfilment (140×500), orz900d (1491×656), Iron Harvest (1800×1912).
- Iron Harvest is 3.44 M cells — all-pairs heuristics infeasible.
- `agentCounter = 3` in observed eval configs (actions complete in 3 ticks, not 10 as older docs suggested).
- Delay model: `DelayConfig` with Bernoulli or Poisson event trigger + Uniform or Gaussian duration. Observed example: `pDelay=0.001`, duration 15–40 ticks uniform (Iron Harvest) or 5–20 gaussian (orz900d). Hidden configs for main-round instances; must be robust to wider parameter sweeps.

### 2.4 Hidden information

- Main-round eval instances hide task files, agent counts, delay configs. Per-map tuning is educated guessing; online self-calibration is required.

---

## 3. Architecture overview

### 3.1 Framework extension points (inherited from Start-Kit v3.1.0)

```
                  SharedEnvironment (blackboard, synced per cycle)
                  │  task_pool, agent_states, assigned_tasks,
                  │  staged_actions, curr_timestep, delayIntervals
                  ▼
  Slow loop (every planCommTimeLimit ms)
     Entry::compute()
       ├─ TaskScheduler::plan       ← OURS (Scheduler track)
       ├─ TaskManager.set_task_assignment (framework, validates)
       ├─ MAPFPlanner::plan         ← default in Sched/Exec tracks
       └─ Executor::process_new_plan ← OURS (Execution track)

  Fast loop (every action_move_time_limit ms, 100 ms default)
     Simulator::move()
       ├─ Executor::next_command    ← OURS (Execution track)
       ├─ ActionModel::step (framework, collision catch → Wait override)
       └─ DelayGenerator::nextTick (framework, injects delays)
```

### 3.2 Shared precomputed data

Both scheduler and executor consume the same precomputed artifacts. Scheduler computes them during its `initialize`; executor reads them read-only (the Combined track will share one preprocess stage).

```cpp
struct PrecomputedData {
    vector<vector<int>> h_table;       // sparse BFS from sampled key cells
    vector<int>  key_cells;            // source cell indices for h_table
    SpatialIndex task_endpoint_index;  // 2-D bucket hash on grid; KDTree fallback
    vector<float> traffic_map;         // per-cell congestion prior (normalized)
    vector<float> traffic_prefix_sum;  // 2D prefix sum for O(1) rectangle queries
    vector<int>  bottleneck_cells;
    unordered_set<int> bottleneck_set;
    vector<uint8_t> region_class;      // CORRIDOR / ROOM / OPEN / INTERSECTION
};
```

### 3.3 Unit decomposition

| Unit | Purpose | Inputs | Outputs | Depends on |
|---|---|---|---|---|
| `Preprocess` | Compute sparse heuristics, traffic prior, bottleneck detection | map, time limit | `PrecomputedData` | map grid |
| `CandidatePruner` | Sparse k-nearest task matching per agent | agents, tasks, h_table | agent → k candidate tasks | `PrecomputedData` |
| `CostMatrix` | Compute assignment costs on pruned candidates | pruned candidates, delay config, live+prior traffic | sparse cost matrix | `CandidatePruner`, `PrecomputedData` |
| `Assignment` | Solve min-cost bipartite on sparse matrix | cost matrix, time budget | assignment | `CostMatrix` |
| `LNSRepair` | Parallel destroy + repair | assignment, cost matrix, budget | improved assignment | `Assignment` |
| `DriftDetector` | Flag stale actions when predicted/actual diverge | predicted + actual state, `agentCounter` | per-agent stale flag | — |
| `SafetyScorer` | Compute `p_safe` per agent under delay model | agent state, next N actions, DelayConfig, traffic, bottlenecks | per-agent float 0..1 | delay model + `PrecomputedData` |
| `OnlineDelayEstimator` | Observe actual delays, estimate effective `pDelay` | delay events over last N ticks | `pDelay_eff` | delay event log |
| `GoStopPolicy` | Combine drift + safety + cell-empty check | per-agent state, plan, all others | per-agent GO/STOP | `DriftDetector`, `SafetyScorer` |

Each unit is testable in isolation.

---

## 4. Scheduler design (Track 1, due May 15)

### 4.1 Default scheduler (baseline to beat)

`default_planner/scheduler.cpp::schedule_plan` iterates free agents × free tasks and picks min-makespan greedy. `flow.cpp` Frank-Wolfe is for planner path traffic, not scheduler assignment.

### 4.2 Approach

Replace greedy with cost-matrix-driven min-cost bipartite assignment augmented by LNS repair. Cost function dominates throughput (2024 Kitty Knight insight: weighting > solver).

### 4.3 Preprocessing (`TaskScheduler::initialize`)

Time budget from framework; estimated split per map:

| Map | Time est | BFS sources | Traffic walks | Bottleneck |
|---|---|---|---|---|
| maze, room, random-64, Boston, Fulfilment | 60–120 s | all free cells (all-pairs) | 10 k | Tarjan full |
| orz900d (978 k cells) | 200 s | sampled 5 k key cells | 5 k | Tarjan full |
| Iron Harvest (3.44 M cells) | 500–800 s | sampled 2 k key cells | 2 k | Tarjan on free-cell graph |

Key-cell sampling strategy: task endpoints (from task file, available at preprocess) + bottleneck seeds + uniform grid samples. Include ALL known task endpoints where feasible; fall back to on-demand A* for non-keyed cells.

Parallelism: 32-thread BFS pool, lock-free column writes. Traffic walks trivially parallel. Tarjan single-threaded (fast enough).

Memory guard: Iron Harvest 2 k × 3.44 M × int32 ≈ 27.5 GiB + spatial index ≈ fits in 128 GiB. All-pairs on Iron Harvest (10 k × 3.44 M × 4 B ≈ 138 GiB) is over budget; forbidden.

### 4.4 Cost function

```
cost(agent a, task t) =
    w_len     × path_len_multi_errand(a, t)      // primary driver
  + w_delay   × expected_delay(path, delay_eff)  // probabilistic cost
  + w_cong    × congestion_sum(path, traffic)    // flow avoidance
  - w_idle    × idle_bonus(a)                    // favour idle agents
  + w_balance × assigned_count(a)                // workload balance
```

- `path_len_multi_errand`: sum of h_table hops across the full errand chain, `h(a → err₁) + h(err₁ → err₂) + … + h(err_{K-1} → err_K)`. Falls back to bounded A* when an errand cell is not a key cell (budget cap per evaluation).
- `expected_delay`: Bernoulli → `len · pDelay_eff · E[duration]`; Poisson → `λ · len · E[duration]`. Uses blended `pDelay_eff` from `OnlineDelayEstimator` + configured value (50/50 after 500 ticks of observation). Ownership: in Scheduler track the scheduler maintains its own instance by reading `delayIntervals` from `SharedEnvironment`; in Execution track the executor owns it (§5.4); in Combined they share a single instance held on `Entry`.
- `congestion_sum`: prefix-sum O(1) rectangle query on `traffic_prefix_sum`. Blended `0.7 · live_traffic + 0.3 · prior_traffic`; `live_traffic` comes from the **previous cycle's** planner output (scheduler runs before planner in `Entry::compute`; live traffic from THIS cycle unavailable).
- `idle_bonus`: bonus proportional to idle ticks since last completion.
- `assigned_count`: penalty proportional to number of currently assigned tasks.

Weights `w_*` tuned per map; see §4.9.

### 4.5 Candidate pruning

Full matrix is infeasible at scale (Iron Harvest 10 k × 10 k × 1 μs ≈ 100 s). Prune:

1. Build a spatial index over task endpoints during `initialize` (2-D bucket hash on grid coordinates for O(1) lookups on grids; KDTree fallback for non-grid topology).
2. For each agent `a`, query `k_prune` nearest free task endpoints (per-map value from §4.9; default range 20–50).
3. `CostMatrix` evaluates only `n × k_prune` entries (e.g. Iron Harvest 10 k × 50 = 500 k; at 1 μs each ≈ 500 ms, within budget).
4. Lazy fill during LNS — cache cost evaluations; compute on demand, not upfront.

Edge case: fewer than `k_prune` tasks available → reduce `k` dynamically; when very sparse, fall back to all-candidate matrix.

### 4.6 Assignment solver selection

| Free agent count | Solver | Rationale |
|---|---|---|
| n < 500 | Hungarian (dense on pruned cost) | Optimal, O(n³) ≈ 10⁸ ops, sub-second |
| 500 ≤ n < 5000 | Sparse min-cost flow (SSP or scaling) | Handles sparsity of `n × k` matrix |
| n ≥ 5000 | Greedy nearest + LNS | Hungarian and dense MCF both infeasible at 10 k |

Budget within `plan(time_limit)`:
- 10 % initial greedy / Hungarian seed.
- 85 % parallel LNS iterations.
- 5 % validation margin (never return invalid schedule).

### 4.7 LNS repair

- **Warm start**: initial solution = previous cycle's assignment + new free agents patched in greedily. Saves 30–40 % of LNS budget per cycle.
- **Destroy heuristic (default)**: worst-cost — pick agents with highest `cost(a, t_assigned)`; remove top `destroy_frac` (0.05–0.10).
- Alternative destroys (A/B): random, congestion-heavy (ADDRESS adaptive in P1 stretch).
- **Repair**: for each destroyed agent, pick best available task within its pruned candidate list. Validate assignment constraints (no same-task-multi-agent, respect opened tasks).
- **Parallel LNS workers** (32 vCPUs): each worker operates on a private copy of the assignment and a disjoint destroy subset; atomic compare-exchange on a shared best-cost counter; periodic synchronization (every k iterations). Lock-free best-solution publish.
- **Lazy cost evaluation**: `cost_cache` hashmap avoids recomputing known cells.

### 4.8 Main plan flow

```cpp
void TaskScheduler::plan(int time_limit, vector<int>& proposed_schedule) {
    auto deadline = clock::now() + ms(time_limit);

    free_agents = snapshot_free_agents();
    free_tasks  = snapshot_free_tasks();
    prev_traffic = read_previous_cycle_traffic_or_prior();

    candidates = pruner.prune(free_agents, free_tasks, k_per_map);
    cost_view  = cost_matrix.lazy_view(candidates, prev_traffic, delay_cfg);

    auto solver = pick_solver(free_agents.size());
    int init_budget = 0.10 * time_limit;
    assignment = warm_start(prev_assignment, free_agents, free_tasks);
    assignment = solver->refine(cost_view, assignment, init_budget);

    int lns_budget = 0.85 * time_limit;
    assignment = lns_repair.parallel_improve(assignment, cost_view, destroy_frac_per_map, lns_budget);

    validate_and_commit(assignment, proposed_schedule);
    prev_assignment = assignment;  // for next-cycle warm start
}
```

### 4.9 Per-map hyperparameters

```json
{
  "maze-32-32-2":    { "solver": "hungarian", "k_prune": 20, "destroy_frac": 0.10, "w_len": 1.0, "w_delay": 0.5, "w_cong": 2.0, "w_idle": 0.3, "w_balance": 0.5 },
  "room-64-64-16":   { "solver": "hungarian", "k_prune": 20, "destroy_frac": 0.10, "w_len": 1.0, "w_delay": 0.5, "w_cong": 2.5, "w_idle": 0.3, "w_balance": 0.5 },
  "random-64-64-10": { "solver": "hungarian", "k_prune": 30, "destroy_frac": 0.05, "w_len": 1.0, "w_delay": 0.3, "w_cong": 1.0, "w_idle": 0.3, "w_balance": 0.3 },
  "Boston_0_256":    { "solver": "mincost_flow", "k_prune": 30, "destroy_frac": 0.07, "w_len": 1.0, "w_delay": 0.5, "w_cong": 1.5, "w_idle": 0.3, "w_balance": 0.5 },
  "Fulfilment":      { "solver": "mincost_flow", "k_prune": 30, "destroy_frac": 0.08, "w_len": 1.0, "w_delay": 0.8, "w_cong": 3.0, "w_idle": 0.3, "w_balance": 0.5 },
  "orz900d":         { "solver": "mincost_flow", "k_prune": 40, "destroy_frac": 0.05, "w_len": 1.0, "w_delay": 0.5, "w_cong": 1.5, "w_idle": 0.3, "w_balance": 0.5 },
  "iron_harvest":    { "solver": "greedy_lns",  "k_prune": 50, "destroy_frac": 0.03, "w_len": 1.0, "w_delay": 0.3, "w_cong": 1.0, "w_idle": 0.3, "w_balance": 0.3 }
}
```

Map detection: match `env->grid->filename` against known map file list; fallback default config used if no match.

### 4.10 Invariants

- Schedule validation runs before commit; invalid entries are dropped (set to `-1` = no assignment) rather than fail the cycle.
- Time-limit polling every LNS iteration; returns best-so-far on deadline.
- Fallback ladder: Hungarian fails → MCF → greedy → previous-cycle schedule → all agents idle.
- Never-crash: outermost try-catch around `plan`; on exception, return previous cycle's `proposed_schedule` unchanged.

---

## 5. Executor design (Track 2, due May 15)

### 5.1 Default executor (baseline to beat)

`default_planner/default_executor.cpp` — TPG-based chain-follow; GO if at front of temporal plan graph queue; otherwise STOP.

### 5.2 Approach (D + B)

1. Detect stale actions when predicted and actual state diverge (D).
2. Gate GO on probabilistic safety score computed under the delay model (B).

Drop the TPG hard-gate from the policy combiner. Prior custom impl attempted chain-follow around the TPG gate and caused 17–54 % regressions on most maps, because when the gate is bypassed the framework collision check override both agents to Wait. Trust the framework's collision catch as the final safety net; avoid doubling up gates.

### 5.3 Per-agent state

```cpp
struct AgentExecState {
    int agent_id;
    State predicted_state;        // expected next-tick state
    State actual_state;           // observed next-tick state
    int plan_cursor;              // index into staged_actions[agent_id]
    int drift_ticks;              // consecutive mismatched ticks
    bool on_bottleneck_path;
    int next_bottleneck_tick;
    int consecutive_delay_events;
    float p_delay_online;         // maintained by OnlineDelayEstimator
};
```

### 5.4 `OnlineDelayEstimator`

Hidden eval `DelayConfig` values may differ from any stored estimate. Run in parallel to config-read:

- Maintain sliding window of last `W = 500` ticks.
- Count observed delay events per agent; estimate `pDelay_observed = events / (W · n_agents)`.
- Blended effective value: `pDelay_eff = 0.5 · pDelay_config + 0.5 · pDelay_observed` after warm-up (500 ticks); before warm-up use `pDelay_config` fully.
- Similar for duration distribution moments (mean, variance).

### 5.5 `DriftDetector`

Stale when:
- `drift_ticks ≥ agentCounter` (one full action worth of drift; default `agentCounter = 3`) AND
- `actual_state.location != predicted_state.location` (cell-level mismatch, not just counter disagreement).

Both conditions required — avoids false stales during normal mid-action ticks.

Response: convert upcoming FW/CR/CCR actions to W (stale-to-Wait). Keep `plan_cursor` unchanged; wait for next `planCommTimeLimit` cycle when planner publishes a fresh plan.

### 5.6 `SafetyScorer`

Concrete formula per agent, evaluated over the next `N_lookahead` planned actions:

```
p_self_safe = (1 - pDelay_eff)^N_lookahead

p_nbr_safe = Π over neighbors imminently approaching agent's path:
             1 - P(collision_within_window | neighbor delay distribution)

bottleneck_weight = 0.6 if agent is entering a bottleneck cell within the window
                  = 1.0 otherwise

p_safe = p_self_safe · p_nbr_safe · bottleneck_weight
```

Imminent neighbors: agents whose planned trajectory intersects ours within `N_lookahead` ticks, scanned via spatial hash over planned states.

Per-map `τ` threshold: if `p_safe < τ` → STOP; else GO (subject to cell-empty pre-check).

### 5.7 `GoStopPolicy` decision order

```
1. If DriftDetector flags stale → return W-override
2. Compute p_safe via SafetyScorer
3. Pre-check target cell empty for this tick's intended GO
4. If p_safe < τ OR target not empty → return STOP
5. Else → return GO
```

No TPG queue hard-gate; policy is conservative-by-probability, not by strict turn order.

### 5.8 Main executor flow

```cpp
void Executor::process_new_plan(const Plan& plan) {
    for (auto& as : agent_states) {
        as.plan_cursor = 0;
        as.drift_ticks = 0;
        as.predicted_state = env->curr_states[as.agent_id];
        as.on_bottleneck_path = scan_bottleneck(plan[as.agent_id], pd.bottleneck_set);
        as.next_bottleneck_tick = first_bottleneck_tick(plan[as.agent_id], pd.bottleneck_set);
    }
}

vector<ExecutionCommand> Executor::next_command() {
    // Snapshot actuals
    for (auto& as : agent_states) as.actual_state = env->curr_states[as.agent_id];

    // Online delay update
    online_delay.observe(env->delay_events_since_last_tick);

    // Parallel per-agent decision
    vector<ExecutionCommand> cmds(num_agents);
    #pragma omp parallel for schedule(static)
    for (int i = 0; i < num_agents; ++i) {
        cmds[i] = policy.decide(agent_states[i], plan, delay_cfg, pd, agent_states);
    }

    // Update predicted state + cursor after decision
    for (int i = 0; i < num_agents; ++i) update_agent_after_command(agent_states[i], cmds[i], plan);

    return cmds;
}
```

Thread safety: per-agent writes into private slots; reads on `agent_states[]` use a snapshot taken before the parallel region.

### 5.9 Per-map hyperparameters

```json
{
  "maze-32-32-2":    { "tau": 0.60, "N_lookahead": 5, "drift_threshold_multiplier": 1.0 },
  "room-64-64-16":   { "tau": 0.65, "N_lookahead": 4, "drift_threshold_multiplier": 1.0 },
  "random-64-64-10": { "tau": 0.50, "N_lookahead": 3, "drift_threshold_multiplier": 1.0 },
  "Boston_0_256":    { "tau": 0.55, "N_lookahead": 4, "drift_threshold_multiplier": 1.5 },
  "Fulfilment":      { "tau": 0.70, "N_lookahead": 5, "drift_threshold_multiplier": 1.5 },
  "orz900d":         { "tau": 0.55, "N_lookahead": 4, "drift_threshold_multiplier": 1.5 },
  "iron_harvest":    { "tau": 0.50, "N_lookahead": 3, "drift_threshold_multiplier": 1.5 }
}
```

`drift_threshold = agentCounter × drift_threshold_multiplier`.

### 5.10 Deadlock guard

When `num_tasks_finished_in_last_N_ticks == 0` for `N = 50` ticks AND `count(command == W) > 80 %` for those ticks → pick one agent at random with `p_safe` closest to `τ`; force GO regardless of safety. One perturbation per detection event, then re-evaluate.

### 5.11 Invariants

- Cell-empty pre-check before any GO — avoids framework collision catch cycles.
- Outermost try-catch in `next_command`; fallback on exception is to return all-W vector.
- Per-tick budget 100 ms; if the parallel region exceeds 80 ms, commit decisions made so far and fill remainder with W.
- `plan_cursor` only advances on GO (not on STOP / W).

---

## 6. Data flow

### 6.1 Scheduler-cycle flow

1. Framework syncs `SharedEnvironment` to scheduler thread.
2. `TaskScheduler::plan` reads `task_pool`, `agent_states`, previous traffic/assignment.
3. Scheduler builds pruned cost view, runs solver, LNS-refines, writes `proposed_schedule`.
4. `TaskManager::set_task_assignment` validates and applies. Invalid entries logged as `numScheduleErrors` (must remain 0).
5. `MAPFPlanner::plan` produces fresh plan for the planning horizon.
6. `Executor::process_new_plan` ingests plan and re-evaluates bottleneck tagging.

### 6.2 Execution-tick flow

1. Framework syncs `SharedEnvironment` (`curr_states`, delay events, `staged_actions`).
2. `Executor::next_command`:
   - snapshots actual states,
   - runs `OnlineDelayEstimator`,
   - parallel per-agent policy decision,
   - updates predicted states / plan cursors,
   - returns commands.
3. `ActionModel::step` commits actions and overrides unsafe ones to Wait.
4. `DelayGenerator::nextTick` triggers delays for the next tick.

### 6.3 Preprocessing flow

1. `TaskScheduler::initialize(time_limit)` / `Executor::initialize(time_limit)` parse map.
2. Sparse BFS (32-thread pool) populates `h_table` from key cells (task endpoints + bottleneck seeds + grid samples).
3. Random-walk traffic estimation populates `traffic_map`; 2D prefix sums computed for O(1) rectangle queries.
4. Tarjan finds cut-vertices; corridor cells (degree ≤ 2) are union-ed in.
5. Region classification fills `region_class`.
6. All artifacts are stored as members; Combined track shares one preprocess stage.

---

## 7. Error handling

### 7.1 Scheduler

| Failure | Response |
|---|---|
| Approaching `time_limit` mid-LNS | Return best-so-far; log iterations completed |
| Out-of-memory on cost allocation | Fall back to greedy solver (no matrix) |
| Hungarian numerical issue | Retry with MCF; on repeated failure, greedy |
| Invalid assignment entries | Drop offenders (task_id = -1); log count |
| All solvers fail | Return previous cycle's `proposed_schedule` (no-op cycle) |
| Exception in `plan` | Restore `proposed_schedule = prev_schedule`; log and continue |

### 7.2 Executor

| Failure | Response |
|---|---|
| Policy exception | Fallback to TPG-like minimal policy (GO if cell empty, else STOP) for this tick |
| Per-tick budget exceeded | Commit decisions so far; remaining agents → W |
| All-W deadlock detected (§5.10) | Single-agent perturbation |
| Missing / corrupt `PrecomputedData` | Fall back to safety policy assuming open map (no bottleneck weighting) |
| Exception in `next_command` | Return all-W vector; log and continue |

### 7.3 Graceful-degradation ladder

```
Best:    full GoStopPolicy (drift + safety + cell-check)
         │ exception or budget miss
Better:  cell-empty-only policy (GO if empty else STOP)
         │ data corrupt
OK:      all-W fallback (framework Wait)  — never crash submission
```

---

## 8. Testing strategy

### 8.1 Unit tests (scope: algorithm core only)

TDD discipline on: `CostMatrix`, `Assignment` (Hungarian + MCF + greedy), `LNSRepair`, `DriftDetector`, `SafetyScorer`, `OnlineDelayEstimator`, `CandidatePruner`, `Preprocess::bfs`, `Preprocess::bottleneck`.

Skip TDD on: glue code (CLI flags, config JSON loaders, logging) — covered by integration tests only.

Location: `tests/scheduler_unit/*.cpp`, `tests/executor_unit/*.cpp` using gtest. CMake already wires `ctest`.

### 8.2 Integration tests

- `tests/scheduler_integration.cpp`: run `TaskScheduler::plan` on a fixed random_64 instance, assert task-finished count ≥ default baseline.
- `tests/executor_integration.cpp`: run 1000 ticks on maze with default planner + default scheduler, assert no crashes and task count ≥ default.
- `tests/smoke_test.sh`: build + 1000 ticks on random_64 + maze + room; asserts `numScheduleErrors == 0`, `numPlannerErrors == 0`.

### 8.3 Benchmark / regression

- `lorr-bench --quick` (maze + room + random_64, 1000 ticks each): pre-commit.
- `lorr-bench --full` (all 12 instances, 5000 ticks): nightly + pre-submit.
- `lorr-chaos` sweeps `pDelay ∈ {0, 0.001, 0.005, 0.01, 0.05, 0.1}` × `maxDelay ∈ {10, 20, 40}` on small maps: weekly.
- Docker eval harness mirroring `RunInDocker.sh`: pre-submit.

### 8.4 Baseline policy

1. Re-run default planner + default scheduler + default executor on all 12 v3.1.0 instances.
2. Store scores as `benchmarks/baselines/v3.1.0_default.json` — the ONLY baseline for regression comparison.
3. Delete all prior-impl baselines (obsolete).

### 8.5 Never-regress gates (run before submission)

- `numScheduleErrors == 0` on all 12 instances.
- `numPlannerErrors == 0` (we don't touch planner in these tracks).
- `numEntryTimeouts < 5` per instance; flag any sudden increase.
- Task-finished count ≥ 95 % of previous-best custom submission on ≥ 6/7 maps; no map worse than 85 %.

### 8.6 Observability

Structured logs to stderr (respects `-c` verbosity):
- Per scheduler cycle: prune time, cost build time, solver time, LNS iterations, tasks assigned.
- Per executor tick: stale count, STOP count, GO count, policy time.
Output JSON diagnostics surfaced via `mapf-evaluate` skill.

---

## 9. Workflow and timeline

### 9.1 Week 1 (Apr 17 – Apr 23) — shared infrastructure

- Re-baseline v3.1.0 default on all 12 instances; store results.
- Rewrite `lorr-bench` skill scripts (output to `/tmp/lorr-bench/<timestamp>/`).
- Build Docker eval harness mirroring `RunInDocker.sh`.
- Implement `Preprocess` module (BFS + traffic + bottleneck).
- Implement `CandidatePruner` (KDTree over task endpoints).
- Unit tests for preprocess + pruner.

### 9.2 Weeks 2–3 (Apr 24 – May 7) — scheduler build

- Implement `CostMatrix`, `Assignment` (Hungarian + MCF + greedy), `LNSRepair`.
- Plug into `TaskScheduler::plan`; warm-start + parallel LNS.
- Per-map hyperparameter search via `lorr-bench --full` nightly runs.
- Target: beat default on small + medium maps by end of week 3.

### 9.3 Weeks 3–4 (May 1 – May 14) — executor build (overlap with scheduler polish)

- Implement `DriftDetector`, `SafetyScorer`, `OnlineDelayEstimator`, `GoStopPolicy`.
- Plug into `Executor::next_command` and `Executor::process_new_plan`.
- Chaos sweeps on small maps (`lorr-chaos`).
- Target: beat default on small + medium maps under 2× `pDelay` sweeps by May 12.

### 9.4 Final push (May 11 – May 15)

- Submit scheduler and executor to their respective tracks; observe leaderboard.
- Tune weights and thresholds per map based on feedback.
- Final submission by May 15 AOE.

### 9.5 Weeks 5–8 (May 16 – Jun 15) — Combined track

- Separate brainstorm session for Combined planner.
- Integrate scheduler + executor + custom planner.
- Add congestion management (GGO / APF / LTM candidates).
- Jun 15 AOE final Combined submission.

### 9.6 Friction explicitly removed

- No per-section re-approval during brainstorm (batch review only at end).
- No TDD for glue code.
- No per-commit full-bench; quick-bench only.
- No `writing-plans` ceremony for polish passes after initial scaffold + two MVPs.
- No Python prototype; C++ directly.

---

## 10. Risk register

| Risk | Likelihood | Impact | Mitigation |
|---|---|---|---|
| Iron Harvest OOM / timeout | Medium | High (1/12 instance zero) | Key-cell-only h_table; greedy-LNS fallback; profile memory; always-safe W fallback |
| Hidden DelayConfig differs from examples | High | Medium | `OnlineDelayEstimator` blends after 500 ticks; robust τ defaults |
| v3.1.0 default improved → our wins smaller | Medium | Medium | Re-baseline day 1; focus on maps where default is weakest |
| Solo context-switch cost between scheduler and executor | Medium | Medium | Shared infra in week 1 minimizes future refactor; weeks 3–4 overlap is deliberate |
| Local M4 Pro timing mispredicts server | High | Medium | Docker harness; scale factor from first submission; profile on docker locally |
| Prior anti-patterns re-introduced (chain-follow, OpsPlanner resume) | Low | High | Explicit anti-pattern list in TODO.md; code review every PR against it |
| Time-budget miss in `plan` | Medium | High | Strict deadline polling; 5 % safety margin; fallback to previous schedule |
| Per-map hyperparameters overfit to example instances | High | Medium | Weight sweeps wider than needed; self-adapting weights (P1 stretch) |

---

## 11. Appendix A — SOTA evaluation summary

### 11.1 Used in this design

- Rossano et al. uncertainty-aware MRTA — probabilistic task costs (cost fn component).
- UTS probabilistic scheduling thesis — stochastic objectives framing.
- Li et al. AAAI 2021 LMAPF warehouse heuristics — bounded-horizon + multi-errand lookahead.
- Hoenig et al. RA-L 2019 persistent MAPF execution — temporal constraint graph inspiration for delay buffers (executor).
- 2024 Kitty Knight approach — cost weighting > solver choice insight.

### 11.2 Deferred to Combined / Phase 5

- PIE with execution delays (Zhang AAAI 2025) — needs planner cooperation; Combined only.
- REMAP (arXiv Nov 2025) — execution-informed planning; Combined only.
- RL-RH-PP (Zheng JAIR 2603.23838) — path-level priority RL; Combined Phase 5.
- SILLM CNN destroy (ICRA 2025) — only if classical > 0.85.
- GRAND GNN+RL scheduler — only if classical > 0.85.
- MGGO (Zhang March 2026), Static GGO (IJCAI 2024), APF (AAMAS 2025), LTM (arXiv 2026) — Combined congestion layer.

### 11.3 Rejected outright

- EWC / replay / lifelong RL: no online training during eval.
- ADP branch-and-price (POMS 2021): domain mismatch (no human pickers in LORR).
- Metaheuristic order picking: marginal gain, domain mismatch.
- MAPF-GPT (AAAI 2025): below classical at scale.

---

## 12. Appendix B — Anti-patterns from prior implementation

Documented so we do not re-introduce them:

- **Recursive chain-follow in executor** (BTPG-style "GO because blocker is moving away") → framework collision override caused 17–54 % regressions on every map except paris in prior impl.
- **OpsPlanner multi-step resume** → 36 k+ boundary errors from stale misoriented actions.
- **Plan from `curr_states` but simulate from `predicted_states`** → drift causes permanent stale-action stalls.
- **Always-GO strategies** → boundary-error explosion from same drift cause.
- **Classical TPG queue as hard gate alongside safety scorer** → double-gating makes executor pessimistic; prior chain-follow was an attempt to work around this, which then broke.

---

## 13. Cross-references

- Strategy tracker: `docs/lorr/TODO.md` (updated alongside this spec).
- Reference docs: `docs/lorr/{roadmap, algorithm-stack, winner-analysis, competition-rules, open-source-repos}.md`.
- Skills: `.claude/skills/{lorr-bench, lorr-chaos, mapf-evaluate}`.
- Graph baseline: `graphify-out/` (refresh after first implementation pass).
