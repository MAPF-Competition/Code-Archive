---
name: lorr-startkit-interface
description: "LoRR Start-Kit v3.1.0 — what to implement, class/function signatures, build/run commands, file formats"
metadata: 
  node_type: memory
  type: project
  originSessionId: 8517732b-251d-41c7-bd3b-5825a7b31d38
---

LoRR Start-Kit (https://github.com/MAPF-Competition/Start-Kit, v3.1.0 for the 2026 edition). C++; Python via pybind11 exists in-kit (`python/user_planner/` etc.) but 2026 official Python support listed as "coming soon".

**You implement (in `src/`; headers in `inc/` are unmodifiable and overwritten by the evaluator):**
- `TaskScheduler.cpp`: `initialize(int preprocess_time_limit)`; `plan(int time_limit, vector<int>& proposed_schedule)` — task id or -1 per robot.
- `MAPFPlanner.cpp`: `initialize(...)`; `plan(int time_limit, Plan& plan)` where `Plan { vector<vector<Action>> actions; }` — multi-step sequences per agent. Actions: `FW=0, CR=1, CCR=2, W=3`; orientation 0=E,1=S,2=W,3=N.
- `Executor.cpp`: `process_new_plan(int sync_time_limit, Plan&, vector<vector<Action>>& staged_actions)`; `next_command(int exec_time_limit, vector<ExecutionCommand>&)` — GO/STOP per robot per tick.
- `Entry.cpp` (optional, Combined): `compute(int time_limit, Plan&, vector<int>& proposed_schedule)` — default splits time 50/50 scheduler/planner.

All state via `SharedEnvironment*` (`inc/SharedEnv.h`): `num_of_agents, rows, cols, vector<int> map`, `curr_states` (location/orientation/counter/delay), `task_pool`, `curr_task_schedule`, `staged_actions`, delay distributions, `file_storage_path` (for 30-min-per-map unscored preprocessing output).

**Timeout behavior (soft limits):** late scheduler → previous assignment kept; late planner → robots continue staged actions then wait; late executor tick → all STOP. Preprocessing 30 min is hard (exit 124).

**Build/run:** CMake ≥3.16 + Boost + pybind11; `./compile.sh` must produce `./build/lifelong`. Local test: `./build/lifelong --inputFile ./example_problems/random.domain/random_32_32_20_100.json -o test.json`. `./RunInDocker.sh` replicates eval sandbox. Deps via `apt.txt`/`pip.txt`. `upgrade_start_kit.sh` merges kit updates.

**Baseline:** `default_planner/` = PIBT with traffic-flow guidance + default scheduler/executor; single-track entries get defaults for unimplemented components.

**Formats:** MovingAI-style maps (`@`/`T` obstacle, `.` free, `E` endpoint, `S` pickup; cell index = row*width+col); problem JSON has `mapFile/agentFile/taskFile/teamSize/numTasksReveal/agentCounter/delayConfig`; output JSON has `numTaskFinished`, `actualPaths`/`plannerPaths`, `errors`, `numEntryTimeouts` — visualize with PlanViz.

Related: [[lorr-competition-overview]], [[lorr-resources]].
