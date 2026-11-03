# League of Robot Runners 2026 - Competition Notes

**Team:** Trzy Kwaterki (`janwan2003`)
**Repo:** `MAPF-COMPETITION-REPOS/LORR26_janwan2003`
**Track:** All (Combined) - prize pool $5,000
**First submission:** 2026-03-19

---

## First Submission Results (2026-03-19)

| Map | Tasks Finished | Score | Line Honours | Warnings |
|---|---|---|---|---|
| brc202d_500 | 540 | 0.966 | 0 | None |
| paris_1_256_250 | 284 | 1.000 | 1 | None |
| random_32_32_20_100 | 332 | 0.971 | 0 | None |
| sortation_large_2000 | 4582 | 1.000 | 1 | None |
| warehouse_large_5000 | 7173 | 0.996 | 0 | None |
| **Total** | **12911** | **4.933** | **2** | - |

**Line Honours** = best score on that map across all teams.
**Score** = normalized to [0, 1] per map, where 1.0 = best known result.

### Analysis
- Perfect 1.0 on `paris_1_256_250` and `sortation_large_2000`
- Weakest: `brc202d_500` (0.966) and `random_32_32_20` (0.971) - room to improve
- Zero warnings across all maps

---

## Competition Rules Summary

### What is LORR?
The League of Robot Runners is a competition for **Multi-Agent Path Finding (MAPF)** - coordinating hundreds/thousands of robots in warehouse-like environments. Robots must complete tasks (visit sequences of locations) without colliding.

### Architecture: Two-Rate Control Loop
The system has a **slow loop** (planning) and a **fast loop** (execution):

```
            Slow loop (planning update)           Fast loop (execution tick)
            ~~~~~~~~~~~~~~~~~~~~~~~~~             ~~~~~~~~~~~~~~~~~~~~~~~~
    +-------------+     +---------+        +----------+     +-----------+
    |  Scheduler  | --> | Planner | -----> | Executor | --> | Simulator |
    +-------------+     +---------+        +----------+     +-----------+
    Assigns tasks to     Plans paths        Picks next       Validates &
    free agents          for agents         actions          moves agents
```

Each **planning update** triggers the scheduler and planner. Between updates, the **executor** is called every tick to feed the next action from the plan to the simulator.

### Three Modifiable Components

| Component | File (header) | File (source) | Role |
|---|---|---|---|
| **TaskScheduler** | `inc/TaskScheduler.h` | `src/TaskScheduler.cpp` | Assigns tasks from the task pool to free agents |
| **MAPFPlanner** | `inc/MAPFPlanner.h` | `src/MAPFPlanner.cpp` | Computes collision-free paths for all agents |
| **Executor** | `inc/Executor.h` | `src/Executor.cpp` | Selects next action from planned path each tick |

You can also add new files (e.g., `my_planner/` directory).

### Competition Tracks & File Restrictions

| Track | Prize | Can Modify | Cannot Modify |
|---|---|---|---|
| **Combined (All)** | $5,000 | Scheduler, Planner, Executor + new files | Core engine files (see below) |
| **Path-Planning** | $2,500 | Planner only + new files | Scheduler, Executor, Entry |
| **Task-Scheduling** | $2,500 | Scheduler only + new files | Planner, Executor, Entry |
| **Best-Known Solutions** | $1,000 | Any | Core engine files |

### Unmodifiable Files (ALL tracks)
These are **always overwritten** during evaluation:
```
src/ActionModel.cpp, src/Evaluation.cpp, src/Logger.cpp, src/States.cpp,
src/driver.cpp, src/CompetitionSystem.cpp, src/Grid.cpp, src/common.cpp,
src/TaskManager.cpp, src/Simulator.cpp, src/DelayGenerator.cpp

inc/ActionModel.h, inc/Evaluation.h, inc/Logger.h, inc/SharedEnv.h,
inc/Tasks.h, inc/CompetitionSystem.h, inc/Grid.h, inc/States.h,
inc/common.h, inc/TaskManager.h, inc/Simulator.h, inc/DelayGenerator.h

default_planner/Memory.h, default_planner/heap.h, default_planner/pibt.cpp,
default_planner/search_node.h, default_planner/planner.h,
default_planner/search.cpp, default_planner/utils.cpp,
default_planner/TrajLNS.h, default_planner/flow.cpp,
default_planner/heuristics.cpp, default_planner/pibt.h,
default_planner/scheduler.cpp, default_planner/search.h,
default_planner/utils.h, default_planner/Types.h, default_planner/flow.h,
default_planner/heuristics.h, default_planner/planner.cpp,
default_planner/scheduler.h
```

**Note:** `default_planner/const.h` is NOT in the unmodifiable list - it's safe to tune.

### Timing Budgets
- **Preprocessing:** 30 minutes total (split between scheduler and planner `initialize()`)
- **Planning update:** ~1 second (split between scheduler `plan()` and planner `plan()`)
- **Executor:** 200ms per tick (fast loop)
- **Plan processing:** 200ms for the simulator to process planned paths
- Exceeding time limits = **timeout error** (bad for score)

### Actions & Movement
Agents operate on a grid. Available actions per tick:
- `F` (Forward), `CR` (Clockwise rotate), `CCR` (Counter-clockwise rotate), `W` (Wait)
- Multi-tick: `F` takes multiple ticks depending on direction. Rotations take multiple ticks.
- **Delays** can be injected at runtime (simulating real-world robot slowdowns)
- **Geometric collision model**: agents occupy a circle, collisions checked during movement

### Scoring
- Score per map = `your_tasks_finished / best_known_tasks_finished`
- Total score = sum of per-map scores (max 5.0 for 5 maps)
- **Line Honours** = you have the best score on that map
- 5 successful evaluation attempts per day

### Benchmark Maps
1. **random_32_32_20** - Small random grid, 100 agents
2. **warehouse_large** - Large warehouse layout, 5000 agents
3. **sortation_large** - Sortation center, 2000 agents
4. **paris_1_256** - City map (Paris), 250 agents
5. **brc202d** - Game map (Baldur's Gate), 500 agents

---

## Our Implementation (v1)

### What We Changed (5 files)

1. **`my_planner/my_scheduler.cpp`** (NEW) - Hungarian algorithm task scheduler
2. **`my_planner/my_scheduler.h`** (NEW) - Header for above
3. **`src/TaskScheduler.cpp`** (MODIFIED) - Wired up our scheduler instead of default
4. **`default_planner/const.h`** (MODIFIED) - Tuned timing parameters
5. **`CMakeLists.txt`** (MODIFIED) - Added `my_planner/` to build

### Hungarian Algorithm Scheduler
Instead of the default greedy nearest-task scheduler, we use the **Hungarian algorithm** (Kuhn-Munkres) for optimal task-agent assignment:

- Computes a cost matrix: `cost[agent][task] = Manhattan distance via heuristic`
- Solves the assignment problem optimally in O(n^3)
- Capped at 400x400 matrix to stay within time budget
- Falls back to greedy for larger problem sizes or on timeout
- Gives scheduler only 1/3 of time budget (instead of 1/2) so the anytime planner gets more time

### Timing Rebalance (`const.h`)
- `PLANNER_TIMELIMIT_TOLERANCE`: 10ms -> **20ms** (more safety margin for planner)
- `SCHEDULER_TIMELIMIT_TOLERANCE`: 10ms -> **0ms** (our scheduler handles its own timing)

### Compliance Check
All modified files are allowed for the Combined track:
- `src/TaskScheduler.cpp` - modifiable in Combined and Scheduling tracks
- `default_planner/const.h` - not on any unmodifiable list
- `CMakeLists.txt` - not on any unmodifiable list
- `my_planner/*` - new files, always allowed

---

## Submission Process

### How to Submit
1. Make changes in the local clone of `LORR26_janwan2003`
2. `git add`, `git commit`, `git push origin main`
3. Go to https://www.leagueofrobotrunners.org/submission
4. Select branch (`main`), track (`All`), click **Start Evaluation**
5. Wait for evaluation to complete (~10-20 min)
6. Results appear on the submission page

### Limits
- **5 successful evaluation attempts per day**
- Evaluation server: AMD EPYC 7R32 (32 cores), 128GB RAM, NVIDIA A10G GPU
- Docker: `pytorch/pytorch:2.5.1-cuda11.8-cudnn9-devel`, Ubuntu 22.04, no internet
- Extra packages via `apt.txt` and `pip.txt`
- Large files via "Large File Storage" on the website

### Local Testing
```bash
# Compile
cd LORR26_janwan2003
./compile.sh

# Run on an example problem
./build/lifelong --inputFile example_problems/random_20.json -o test_output.json

# Run in Docker (matches evaluation environment)
./RunInDocker.sh example_problems/random_20.json test_output.json
```

---

## Ideas for Improvement

### Scheduler
- [ ] Use actual pathfinding distances instead of heuristic for cost matrix
- [ ] Consider task urgency / deadlines in cost function
- [ ] Pre-compute distance tables during preprocessing phase
- [ ] Batch assignments more intelligently (don't assign all at once)

### Planner
- [ ] Replace default PIBT with a custom planner (CBS, EECBS, LaCAM, etc.)
- [ ] Use the GPU (NVIDIA A10G is available!)
- [ ] Implement prioritized planning with better priority schemes
- [ ] Add traffic-aware heuristics

### Executor
- [ ] Smarter action selection (currently uses default)
- [ ] Collision avoidance at execution level
- [ ] Dynamic replanning triggers

### Infrastructure
- [ ] Use preprocessing time for distance map computation
- [ ] Large file storage for pre-computed heuristics
- [ ] Profile on the evaluation hardware specs
