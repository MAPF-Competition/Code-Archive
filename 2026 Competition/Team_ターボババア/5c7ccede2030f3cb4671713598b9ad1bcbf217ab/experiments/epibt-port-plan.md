# EPIBT (NMS 2024) 포팅 계획 및 코드 분석

# Team_No_Man's_Sky (LoRR 2024) — Sparse Checkout Report

## Location
- Repo cloned (sparse, blob:none) at: `<local-scratch>/epibt/Code-Archive`
- Exact folder name in archive: `2024 Competition/Team_No_Man's_Sky`
- Full path: `<local-scratch>/epibt/Code-Archive/2024 Competition/Team_No_Man's_Sky`
- Total size: **292 MB**

## Structure (top level = 6 submission snapshots keyed by commit hash + README.md)
Per the team README's results table:
- `44950d1b61b7482b4529a9dc127fa9d220962bdc` — **winning "All" track entry (score 9.842)**, also Line Honors RANDOM-05/GAME/SORTATION. Version 2.1.1. 57 MB. **Use this one.**
- `301069167914419387481e519e0ab8a3d49e636b` — Planner-track entry (8.783), 57 MB
- `ed9fbfc6b9ca407616e98f8f020e987b0f8cfe44` — Scheduler-track entry (6.876), 55 MB
- `faa15de96d1521a81d54bc4cb72a0fa6f2302a58` — Line Honors WAREHOUSE, 57 MB
- `e323feb67c2d117d7f24103ed6704f7040e017af` — Line Honors RANDOM-03/04, 57 MB
- `1f654b03f36505971d3adb5b8514a8c00260008e` — Test round, version 2.0.0, 9.5 MB

Inside `44950d1b.../` (main entry): `src/`, `inc/` (start-kit driver), `Solution/` (their code: Planner, Scheduler, Objects, Data, Tools, Python), `Solution2/` (alternative RHCR/LaCAM2/LNS-based planner), `scripts/` (44 MB of guidance-weight files `.w` + generators), `example_problems/` (6.5 MB), `PlanViz/`, `configs/`, CMakeLists.txt, compile.sh.

`Solution/` subtree: `Planner/{eplanner.cpp,hpp, PIBT/, Default/}`, `Scheduler/{scheduler,scheduler_solver,journey_graph,hungarian}.{cpp,hpp}`, `Objects/{Basic,Containers,Environment,GraphGuidanceBuilder}` (environment includes graph_guidance, guidance_map, dynamic_heuristic_matrix, operations_map, robot_handler, workload_map).

## EPIBT planner entry points (in `44950d1b.../`)
- Start-kit hook: `src/MAPFPlanner.cpp` — `MAPFPlanner::plan(int time_limit, vector<Action> &actions)` at line 44; delegates to `smart_planner.plan(time_limit, actions)` (line 51); `initialize()` at line ~20. Header: `inc/MAPFPlanner.h` (holds `EPlanner eplanner;` and `SmartMAPFPlanner smart_planner;`, `virtual void plan(int time_limit, std::vector<Action> &plan);`).
- Their planner core: `Solution/Planner/eplanner.{hpp,cpp}` — `class EPlanner` with `std::pair<std::vector<Action>, std::vector<uint32_t>> plan(TimePoint end_time);`. It constructs `PIBTS main_pibt_solver(get_robots_handler().get_robots(), end_time)` under `#ifdef ENABLE_PIBTS`.
- EPIBT algorithm itself = `class PIBTS` in `Solution/Planner/PIBT/pibts.{hpp,cpp}` (the string "EPIBT" does not appear in code; the enhanced-PIBT is named PIBTS). Also `pibt.cpp`, `pibt2.cpp`, `pmps.cpp` (parallel PIBT variants), standalone `PIBT/main/pibt_main.cpp`.

## LOC (planner core, `Solution/Planner/`)
- `PIBT/pibts.cpp` 1026 + `pibts.hpp` 123 (main EPIBT)
- `PIBT/pibts_old.cpp` 1195 + hpp 140; `pibt2.cpp` 639 + 83; `pibt.cpp` 186 + 29; `pmps.cpp` 619 + 111; `eplanner.cpp` 182 + `eplanner.hpp` 16 → **Planner dir total: 4,349 LOC**
- Entire `Solution/` C++ (.cpp/.hpp): **12,135 LOC**

## License / README notes
- `LICENSE`: dual-licensed — start-kit files under `LICENSE_ROBOT_RUNNER`; team code under `LICENSE_PARTICIPANT`.
- `LICENSE_PARTICIPANT`: MIT-style, "Copyright (c) 2024 No Man's Sky" — permissive (free use/modify/distribute).
- Team `README.md` at folder root contains only results tables mapping commit dirs to tracks/scores; per-snapshot docs are start-kit markdown (`readme/`, Prepare_Your_Submission.md, etc.).
- Note: `scripts/` contains precomputed guidance weight files (`*.w`, ~44 MB) plus Python generators (`gen_weight_*.py`) — these are runtime inputs for the guidance maps.

---

All analysis complete. Below is the report.

---

# Porting Team No Man's Sky 2024 EPIBT → LoRR 2026 Start-Kit (v3.1.0): Feasibility Report

Sources analyzed:
- NMS winning entry: `<local-scratch>/epibt/Code-Archive/2024 Competition/Team_No_Man's_Sky/44950d1b61b7482b4529a9dc127fa9d220962bdc/` (referred to as `NMS/`)
- 2026 kit v3.1.0: `<local-scratch>/startkit-main/` (referred to as `SK/`)

---

## 1. NMS 2024 Planner Architecture

### Pipeline (winning "All" entry, settings: `ENABLE_PIBTS`, `ENABLE_GG`, `ENABLE_PIBTS_ANNEALING`, `ENABLE_PIBTS_TRICK`, `ENABLE_SCHEDULER_CHANGE_TASK`, `DISABLE_AGENTS`, `THREADS=32`)

```
MAPFPlanner::plan(time_limit, vector<Action>&)          [NMS/src/MAPFPlanner.cpp:44]
  └─ update_environment(env)  → RobotsHandler (node, target, priority per robot)
  └─ EPlanner::plan(end_time = plan_start + time_limit − 50ms)   [Solution/Planner/eplanner.cpp]
       └─ PIBTS main_pibt_solver(robots, end_time)   ← shared greedy-PIBT initial solution
       └─ spawn 32 std::thread, each: copy of PIBTS, independent seed
            └─ PIBTS::solve(seed): greedy pass (temp=0) then SA loop:
                 pick random robot r, try_build(r) (PIBT-style priority-inheritance
                 rebuild of r's operation + displaced neighbors), Metropolis accept
                 exp(−Δ/score/temp), temp *= 0.999 per step; operation depth
                 re-randomized every 128 steps (3–5, per-map policy)
       └─ join, pick best-scoring thread's solution (best-of-32 portfolio, not shared-state LNS)
```

### Operations (EPIBT core)
- `Operation = std::array<Action, DEPTH=5>` — **a hardcoded pool of 129 five-action sequences** (string literal in `Solution/Objects/Environment/operations.cpp`, e.g. `FFFFF`, `RFWFW`, `WWWWW`), filtered to forbid trailing/rotation-redundant patterns. Ops are bucketed by effective depth 3/4/5 (`get_operations_ids(d)`), and the SA switches `current_depth` 3–5 (map-dependent: RANDOM-05 → 4; CITY/GAME → 3–4; else 3–5).
- Collision reservation is **per-depth**: `used_pos[pos][0..4]` and `used_edge[edge][0..4]` — i.e., the final joint solution is a **vertex/edge-collision-free 5-step joint plan** by construction.
- Scoring: per-robot guidance-weighted distance improvement (`get_smart_dist_IMPL` uses precomputed `HeuristicMatrix` over the guidance-weighted directed graph) × robot power, plus a bonus for passing the target early.

### 2024 plan signature — single-step output
`void MAPFPlanner::plan(int time_limit, vector<Action> &actions)` — **they returned exactly one action per agent per timestep**: `PIBTS::get_actions()` (pibts.cpp:992) emits only `op[0]` of each robot's best operation (with a special-case substitution when the chosen op is `WWWWW`: pick the rotation that minimizes next-step heuristic). The full 5-step plan was recomputed from scratch every 1-second timestep and the tail thrown away.

### KEY QUESTION — mapping internal multi-step operations onto 2026 `Plan`
**Natural fit, with one sizing caveat.**
- 2026 `MAPFPlanner::plan(int time_limit, Plan&)` wants `plan.actions[agent] = vector<Action>` (multi-step). Default emits `num_steps = min_comm_time/(action_time*max_counter)+1` steps (`SK/src/MAPFPlanner.cpp:37`). With shipped example configs (`agentCounter=3`, `actionMoveTimeLimit=100ms`, `planCommTimeLimit=1000ms`): **num_steps = 4**.
- EPIBT already produces a **jointly collision-free 5-step operation per agent** — you can emit the first `num_steps` actions of `get_operations()[best_desires[r]]` directly instead of just `op[0]`. This is arguably a *better* fit than 2024: the tail EPIBT used to discard is now actually executed, and the executor's TPG/MCP (`SK/inc/Executor.h`) enforces visiting-order dependencies under stochastic delays, so per-depth vertex/edge disjointness is exactly the safety property it wants.
- Required adjustments (small, localized in `get_actions()`/`eplanner`):
  1. The `WWWWW`-desire substitution currently swaps in a single rotation; in multi-step mode emit `[CR/CCR, W, W, ...]` — trivial.
  2. **If `num_steps > 5`** (min_comm up to 5000ms ⇒ up to ~17 steps): must loop EPIBT episodes with an internal state rollout (advance each robot along its operation's `EPath` via `get_omap().get_poses_path`, re-run PIBTS, concatenate) — the same pattern the 2026 default planner uses (`SK/default_planner/planner.cpp:385`). ~150–250 LOC.
  3. Budget split across rollout iterations instead of one monolithic SA run.
- Timing is favorable: 2026 gives the planner the full `min_comm_time` (default 1000ms) **in a background thread while the simulator keeps moving** (`SK/src/CompetitionSystem.cpp:213-228`), and a late plan is only a throughput loss (agents finish staged actions then wait), not the 2024 hard 1s deadline. EPIBT's anytime SA degrades gracefully — good match.

---

## 2. API Drift 2024 → 2026 (every NMS-used surface)

| NMS usage (file) | 2024 | 2026 | Impact |
|---|---|---|---|
| `MAPFPlanner::plan` (src/MAPFPlanner.cpp) | `vector<Action>&`, 1 action/agent | `Plan&` with `actions: vector<vector<Action>>`, multi-step | **Rewrite hook + get_actions (see §1)** |
| `env->curr_states` (robot_handler.cpp:22) | live states | **predicted post-staged-window snapshot** (`Simulator::sync_shared_env`: `curr_states = predict_states`); live states are `system_states`; also new `start_states` | No code change — planning from the predicted snapshot is exactly right. Do NOT switch to `system_states`. |
| `State` fields | `location, orientation, timestep` | + `counter` (multi-tick actions), `delay{min,max,inDelay}`, `current_action` | NMS reads only location/orientation → compiles & works; delay robustness is the executor's job (MCP/TPG). Optionally deprioritize `inDelay` agents later. |
| `env->curr_timestep` (environment.cpp `update_environment` gating; DISABLE_LATE_AGENTS math) | +1 per 1s step | planning timestep advances by window per episode; `system_timestep` added | Gating logic still works (any monotone change triggers update). `TestInfo::steps_num` horizon math must be re-derived in **ticks/max_counter** units. |
| `env->map_name` (environment.cpp:113) | `warehouse_large.map`, `sortation_large.map`, `brc202d.map`, `Paris_1_256.map`, `random-32-32-20.map` | `Boston_0_256.map`, `orz900d.map`, `scene_mp_2p_01.map`, `maze-32-32-2.map`, `random-64-64-10.map`, `room-64-64-16.map`, `warehouse_long_corridor_large.map` | **Every 2026 map hits `FAILED_ASSERT("undefined map")`** — full rewrite of map detection + MapType/TestType enums. |
| `env->task_pool`, `curr_task_schedule`, `new_tasks`, `new_freeagents` (robot_handler.cpp:30-40) | `unordered_map<int,Task>`, `Task{locations, idx_next_loc, agent_assigned, t_revealed}` | **identical** (`SK/inc/Tasks.h`) | None. |
| `env->goal_locations` | `vector<vector<pair<int,int>>>` | same format, still filled by `Entry::update_goal_locations` | NMS ignores it anyway (uses task_pool). None. |
| new env fields | — | `min_planner_communication_time`, `action_time`, `max_counter`, `staged_actions` | **Must consume** to compute `num_steps`. |
| Timing model | plan() called every simulated timestep (1s wall each); overrun ⇒ all-wait step | `compute()` called once per `min_comm` window (default 1000ms, spec range 250–5000ms) in a detached thread; scheduler slice runs first inside the same budget; sim runs concurrently at 100ms ticks, `agentCounter=3` ticks/action; horizon `simulationTime=5000` ticks ≈ 1667 actions | end_time computation (`plan_start_time + time_limit − 50ms`) ports as-is; the NMS scheduler's fixed slice constants (`SCHEDULER_REBUILD_DP_TIME=350` etc.) only matter if we also take their scheduler. |
| Threads | 32 hardcoded (`settings.hpp: THREADS=32`), planner had the machine to itself during its 1s | 32 vCPU (16C/32T, AMD, per `SK/Evaluation_Environment.md`), but simulator main thread + executor + (our) scheduler run **concurrently** with the planner thread | Reduce to ~24–28 SA threads; make `THREADS` runtime-derived (`hardware_concurrency()-k`). |

---

## 3. Per-Map Guidance / Tuning Inventory

What is hand-crafted and where:
1. **`Solution/Objects/Environment/graph_guidance.cpp`** — per-(cell,dir,action) edge weights. `set_warehouse()`/`set_sortation()`: alternating one-way row/column patterns via bitmasks (`0b10100101`, `0b1001`, `0b1100`) plus literal coordinate patches (`add(3,0,10,cols-1,…)`, `add(125,0,137,…)`) — **keyed to exact 2024 sortation/warehouse dims (140×500)**. `set_city()`/`set_game()` are empty (uniform weights + wall handling). PENALTY=200 / OK=20 / default=1.
2. **`Solution/Objects/Environment/guidance_map.cpp`** — ASCII arrow overlays (`>v<^`) drawn programmatically for warehouse and loaded from **`Solution/Data/guidance_map_random.txt`** for random-32-32-20 (runtime relative-path read — must be vendored and CWD-correct). Used only for RANDOM in the winning entry (`init_environment`: RANDOM → `GraphGuidance(GuidanceMap)`, all others → hand-coded `GraphGuidance(env)`).
3. **`Solution/Objects/Environment/info.cpp`** — hardcoded `TestInfo{steps_num, max_task_assigned}` table per test; `max_task_assigned` drives `DISABLE_AGENTS` (e.g. GAME caps active agents at 2500, RANDOM-03/04 at 400): a **first-order performance knob** identified by agent count within a map family (`update_environment` switches TestType on `env.num_of_agents`).
4. **PIBTS depth policy** (`pibts.cpp:solve/update_current_depth`) — per-map operation depth randomization ranges.
5. **`scripts/*.w`** (44 MB) — offline-learned weight files + Python generators (`gen_weight_*.py`). **Not loaded by the winning binary** (all `read("scripts/...w")` calls are commented out; they feed the excluded `Solution2` and the `GGbuilder` offline tool). Do not vendor.

Re-tuning needed for 2026 (all 7 families are new maps):
- `warehouse_long_corridor_large` (140×500, 10,147 free — different layout from 2024 warehouse's 12,985): re-derive one-way corridor masks; likely the easiest and highest-value.
- `random-64-64-10` (3,687 free, 400 agents), `maze-32-32-2` (666 free, 40 agents), `room-64-64-16` (3,646 free, 150 agents): small/dense — regenerate guidance maps (their `gen_weight_random.py` pipeline is in `scripts/`) or start uniform; retune `max_task_assigned` caps (this was worth ~+10-20% on 2024 randoms).
- `Boston_0_256` (47,768 free), `orz900d` (96,603 free): 2024 CITY/GAME used *uniform* guidance anyway → nothing to port, just enable.
- `scene_mp_2p_01` (iron, 1912×1800, **2,217,759 free**, 10,000 agents): no 2024 analogue; guidance moot until the memory problem (below) is solved.
- New instance-detection layer: map_name/dims → family; agent-count → TestType analogue; and `steps_num` re-expressed in action-steps (5000 ticks / 3 ≈ 1667).

---

## 4. Port Effort Estimate

### Files to vendor (~9.3k LOC planner+objects; ~6k after pruning)
- Keep: `Solution/settings.{hpp,cpp}`, `Solution/Objects/{Basic,Containers}/*`, `Solution/Objects/Environment/{map,graph,graph_guidance,guidance_map,heuristic_matrix,dynamic_heuristic_matrix,dhmr,info,operations,operations_map,robot_handler,environment}.*`, `Solution/Planner/{eplanner.*, PIBT/pibts.*, PIBT/pibt2.*}`, `Solution/Data/guidance_map_random.txt` (template), `Solution/Tools/tools.*` (timer utils).
- Drop: `Solution/Planner/PIBT/{pibt,pibts_old,pmps}*`, `Planner/Default`, `Scheduler/*` (keep our scheduler), `Solution2/` (57 MB RHCR/LaCAM2 stack, excluded from their own winning build per CMakeLists), `scripts/*.w`, spdlog/OpenMP link deps (only needed by Solution2).
- Modify (~600–900 LOC total): `src/MAPFPlanner.cpp` hook (~80), `PIBTS::get_actions` → multi-step (~60), rollout loop for num_steps>5 (~200), `environment.cpp` map detection + init (~150), `info.cpp` tables (~50), `settings.hpp` thread count (~10), heuristic backend swap (see risk #1, ~300+).

### Integration risks (ranked)
1. **Memory — the dominant risk.** `HeuristicMatrix` is a full dense `free_cells × (4·free_cells)` uint16 table (heuristic_matrix.cpp:60), and `OperationsMap` precomputes 3 `EPath` tables per (node × 129 ops) (~60 B each):
   | Map | free | HM | OperationsMap |
   |---|---|---|---|
   | 2024 Paris (worst 2024) | 47,240 | ~17.9 GB | ~1.5 GB |
   | Boston_0_256 | 47,768 | ~18.3 GB | ~1.5 GB |
   | orz900d | 96,603 | **~74.7 GB — infeasible** | ~6 GB |
   | iron scene_mp_2p_01 | 2,217,759 | **~19.7 TB — impossible** | **~69 GB — impossible** |
   Also infeasible in *build time* within the 30s preprocess limit. **Mandatory rework**: lazy per-goal heuristic tables keyed by task locations (the 2026 default planner's `global_heuristictable` pattern), plus computing operation paths on the fly (`OperationsMap::get_paths` is a cheap 5-action simulation; killing the precompute costs ~2–5% planner throughput). This touches the hottest inner loop (`get_smart_dist_IMPL`) — correctness-sensitive.
2. **Thread oversubscription**: 32 SA threads + sim thread + executor + scheduler on 32 vCPU; also `HeuristicMatrix`/`init_default_heuristic` spawn 32 threads in preprocessing. Cap at ~24.
3. **Global singleton state** (`get_graph()`, `get_hm()`, static `already_init`…): fine in-process, but blocks running EPIBT and our planner side by side unless selection happens once at init.
4. **Runtime file reads / stray writes**: `Solution/Data/guidance_map_random.txt` (relative path), `Printer` opens `printer.txt` in CWD — embed the data file as a string literal, disable file printer for submission.
5. **num_steps > 5 configurations** (min_comm up to 5000ms) need the rollout loop; untested territory for EPIBT.
6. **Russian-comment, assert-dense codebase** with `_exit`/`FAILED_ASSERT` paths — strip or soften asserts for submission (`ENABLE_ASSERT` already off by default).

### Step-by-step port plan

**2-day variant (small/medium maps only, EPIBT behind a per-map switch):**
- D1 AM: vendor pruned `Solution/` into our repo; fix includes vs 2026 `inc/`; new map detection (maze/random/room/warehouse/city families → EPIBT; game/iron → fall back to our current guided-PIBT+ALT); make `THREADS` runtime.
- D1 PM: rewrite `MAPFPlanner::plan` → Plan output; multi-step `get_actions` (num_steps ≤ 5 path only, clamp `num_steps = min(num_steps, 5)` and let executor idle-fill if ever larger); wire `min_planner_communication_time/action_time/max_counter`.
- D2 AM: local runs on maze/random/room/warehouse examples vs current planner (task-trend comparison); fix TestInfo caps (start `max_task_assigned = num_agents`).
- D2 PM: memory/time profiling on Boston (18 GB HM — if eval RAM < ~32 GB, drop Boston to fallback too); assert-hardening; submission dry-run. **Scope excludes orz + iron (fallback) and any guidance retuning beyond defaults.**
- Deliverable: EPIBT on 4–5 of 7 families, zero risk to the rest.

**4-day variant (adds the two big maps + tuning):**
- D1: as above.
- D2: **lazy heuristic backend** — per-goal-location on-demand Dijkstra over the guidance-weighted graph with LRU cache (task targets are the only queried targets; `robot_handler` computes `task_dist` chains, so cache per task location); delete OperationsMap precompute in favor of on-the-fly path simulation.
- D3: enable orz900d + iron; num_steps>5 rollout loop; thread-count and SA-step budget tuning per family; `DISABLE_AGENTS` caps for maze/room/random via sweep.
- D4: warehouse_long_corridor one-way guidance masks (adapt `set_warehouse` to the new layout); regression matrix across all 7 examples × 3 seeds vs current planner; delay-heavy config test (iron's minDelay=15/maxDelay=40); submission packaging.

---

## 5. GO / NO-GO Recommendation

**Recommendation: CONDITIONAL GO — 4-day variant, shipped as a per-map-family planner switch with our current guided-PIBT+ALT as fallback; NO-GO on a whole-sale replacement of the working submission.**

Reasoning:
- **Expected gain is real and largest exactly where we're weakest**: EPIBT's 2024 edge came from congestion (RANDOM line honors at every density, GAME +26% over their own planner-track entry). 2026's maze-32-32-2 (40 agents / 666 cells), random-64-64-10 (400/3,687), room-64-64-16 (150/3,646) are the same dense regime; the 3–5-step operation lookahead + best-of-32 SA portfolio historically beats one-step guided PIBT by 15–40% there. On orz900d (game-like, 1800 agents) 2024 evidence also favors EPIBT. Bonus: the 2026 multi-step API lets EPIBT *execute* the operation tails it used to discard, so the architecture fits better than in the year it won.
- **Iron is a poor fit without major surgery**: 2.2 M free cells kills every dense precomputed structure (HM, OperationsMap, even `Graph`'s 8.9 M-node tables are ~1 GB each but buildable); at 10,000 agents on a sparse map, congestion is low and our current planner's traffic-flow guidance is competitive — expected EPIBT delta there is small relative to the engineering risk. Keep fallback on iron even in the 4-day plan unless D3 profiling surprises positively.
- **Risk containment is cheap**: the switch is one branch at `initialize()` (map_name known before any planning); untouched families run byte-identical code to today's submission. The main destabilization vector is the shared build (vendored 6k LOC, threads, asserts) — mitigated by stripping `Solution2`, disabling file I/O, and capping threads.
- **Hard prerequisites for GO**: (a) confirm eval-box RAM ≥ ~32 GB before enabling Boston-class maps with the dense HM, otherwise lazy backend is mandatory even for the 2-day scope; (b) a clean 5000-tick run on every enabled family with `disableStagedActionValidation` off (staged-prefix validation must pass); (c) no regression > 2% on any fallback family (should be exactly 0 by construction).
- If only 2 days are available: do the 2-day variant (maze/random/room/warehouse only). That alone is likely worth more leaderboard points than any tuning of the current planner on those maps, at near-zero risk to the rest of the submission.