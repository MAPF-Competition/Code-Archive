# Agent Memory for LORR26_ssfc

This file is a handoff note for Codex or another coding agent working on this repo from a different machine.

## Repo Overview

This repository is a League of Robot Runners / MAPF Competition Start-Kit for LoRR 2026. It is a C++17 project with optional Python components through pybind11.

Current start-kit version:

```text
3.1.0
```

Main executable:

```text
lifelong
```

Important runtime call chain:

```text
src/driver.cpp
  -> BaseSystem::simulate(...)
  -> Entry::compute(...)
       -> TaskScheduler::plan(...)
       -> Entry::update_goal_locations(...)
       -> MAPFPlanner::plan(...)
  -> Executor::process_new_plan(...) / Executor::next_command(...)
```

Primary implementation files:

```text
src/TaskScheduler.cpp
inc/TaskScheduler.h
src/MAPFPlanner.cpp
inc/MAPFPlanner.h
src/Executor.cpp
src/Entry.cpp
```

Python fallback/user examples live under:

```text
python/user_planner/pyMAPFPlanner.py
python/user_scheduler/pyTaskScheduler.py
python/user_executor/pyExecutor.py
```

## Build and Run Notes

README suggests Linux/WSL style build:

```bash
mkdir build
cmake -B build ./ -DCMAKE_BUILD_TYPE=Release
make -C build -j
./build/lifelong --inputFile ./example_problems/...json -o output.json
```

On Windows, the README recommends WSL. The CMake file also has Windows/vcpkg-specific paths, but WSL is likely the safer path.

There was no `build/` directory when this note was created.

## Current HEAD Configuration

At current HEAD:

```text
commit: cc12b1665c37db3f462f2fde0b7f5574cf6e8861
branch: main
remote: origin https://github.com/MAPF-COMPETITION-REPOS/LORR26_ssfc.git
```

Current scheduler setting in `inc/TaskScheduler.h`:

```cpp
double active_agent_ratio = 0.4;
double bottleneck_penalty = 20.0;
double bottleneck_jam_coefficient = 1.2;
int max_agent_allowed = 128;
int max_task_allowed = 128;
double epsilon = 1;

std::string task_assignment_method =
    "capacity_limited_auction_bottleneck_penalty_scheduler";
```

Current planner setting in `inc/MAPFPlanner.h`:

```cpp
std::string path_planning_method = "default_planner";
```

The tidal highway fields still exist but are inactive while `path_planning_method` is `default_planner`:

```cpp
int tidal_highway_penalty = 40;
int tidal_min_phase_steps = 30;
int tidal_max_phase_steps = 90;
```

## Current Scheduler Behavior

The active scheduler function is:

```cpp
TaskScheduler::capacity_limited_auction_bottleneck_penalty_scheduler(...)
```

It applies a capacity limit and then runs auction assignment.

Capacity logic:

```cpp
base_active_limit = max(64, env->num_of_agents * active_agent_ratio);
backlog_bonus = 0;
active_limit = min(env->num_of_agents, base_active_limit);
remaining_capacity = max(0, active_limit - active_agents);
release_limit = max(8, env->num_of_agents / 80);
remaining_capacity = min(remaining_capacity, release_limit);
```

For 4000 agents:

```text
active_limit = 1600
release_limit = 50
maximum newly assigned agents per scheduling call = 50
```

The candidate agent count is:

```cpp
min(remaining_capacity, free_tasks.size())
```

The scheduler builds a cost matrix over candidate agents and all free tasks, then calls:

```cpp
auction_sum(cost_matrix, work_assignment, epsilon);
```

Cost formula:

```cpp
cost = pure_dist + crossed_bottlenecks * bottleneck_penalty;
```

At HEAD:

```text
bottleneck_penalty = 20.0
epsilon = 1
```

Important: `max_agent_allowed` and `max_task_allowed` are not directly used by the current active scheduler. They are used by other Hungarian/auction/snatch-style variants.

## ORZ-Specific Assumptions

`TaskScheduler::initialize` currently rejects non-ORZ-size maps:

```cpp
if (env == nullptr || env->rows != 656 || env->cols != 1491)
{
    std::cout << "TaskScheduler only supports orz map in this build: rows=..."
    sigint_handler(1);
    return;
}
```

This repo is therefore tuned for the ORZ map / 4000-agent experiment path, not a clean general-purpose start-kit.

ORZ bottleneck helpers in `TaskScheduler`:

```cpp
build_orz_region_id()
get_orz_region_id(...)
build_orz_region_bottleneck_crossing_count()
get_orz_region_bottleneck_crossing_count(...)
get_orz_loc_bottleneck_crossing_count(...)
get_current_orz_bottleneck_agent_count()
get_orz_loc_bottleneck_agent_load_penalty(...)
```

## Executor State

`src/Executor.cpp` is currently almost fully delegated to the default executor:

```cpp
DefaultPlanner::execute_initialize(...)
DefaultPlanner::execute_process_new_plan(...)
DefaultPlanner::execute_next_command(...)
```

Most custom behavior is in scheduler/planner, not executor.

## Commit History Notes Already Investigated

### f7b0d6561ceb00d81c57cbb718b9c80ab48f49d9

Commit message:

```text
测试orz的bottleneck_penalty = 40.0
```

Scheduler:

```cpp
std::string task_assignment_method = "greedy_sum_bottleneck_penalty";
double active_agent_ratio = 0.4;
double bottleneck_penalty = 40.0;
double epsilon = 4;
```

Planner:

```cpp
std::string path_planning_method = "orz_tidal_highway";
int tidal_highway_penalty = 40;
int tidal_min_phase_steps = 30;
int tidal_max_phase_steps = 90;
```

The active scheduler formula was:

```cpp
dist += DefaultPlanner::get_h(env, c_loc, loc)
      + get_orz_loc_bottleneck_crossing_count(c_loc, loc) * bottleneck_penalty;
```

`active_agent_ratio` and `epsilon` were not directly used by this greedy function.

### 9f7f6569e9bd3faf352782c941cccb59090c7d78

Commit message:

```text
double active_agent_ratio = 0.4; double bottleneck_penalty = 40
```

Scheduler:

```cpp
std::string task_assignment_method = "capacity_limited_bottleneck_penalty_scheduler";
double active_agent_ratio = 0.4;
double bottleneck_penalty = 40.0;
double epsilon = 4;
```

Planner:

```cpp
std::string path_planning_method = "orz_tidal_highway";
```

Behavior:

```text
Adds active-agent capacity limiting.
For 4000 agents: active_limit = 1600, release_limit = 50.
Task score = pure_dist + crossed_bottlenecks * 40.0.
```

`epsilon` still was not used by this non-auction scheduler.

### cc12b1665c37db3f462f2fde0b7f5574cf6e8861

Commit message:

```text
double epsilon = 1;
```

Scheduler:

```cpp
std::string task_assignment_method = "capacity_limited_auction_bottleneck_penalty_scheduler";
double active_agent_ratio = 0.4;
double bottleneck_penalty = 20.0;
double bottleneck_jam_coefficient = 1.2;
double epsilon = 1;
```

Planner:

```cpp
std::string path_planning_method = "default_planner";
```

Behavior:

```text
Capacity-limited auction scheduler.
Cost = pure_dist + crossed_bottlenecks * 20.0.
Uses auction_sum(..., epsilon), so epsilon is meaningful here.
```

## Working Advice for Future Codex

When asked "what did commit X use?", inspect the commit snapshot, not just the diff:

```bash
git show <commit>:inc/TaskScheduler.h
git show <commit>:src/TaskScheduler.cpp
git show <commit>:inc/MAPFPlanner.h
```

Useful search commands:

```bash
git show <commit>:inc/TaskScheduler.h | rg "task_assignment_method|active_agent_ratio|bottleneck_penalty|epsilon|max_agent_allowed|max_task_allowed"
git show <commit>:inc/MAPFPlanner.h | rg "path_planning_method|tidal_highway_penalty"
git show <commit>:src/TaskScheduler.cpp | rg "void TaskScheduler::plan|capacity_limited|auction|bottleneck"
```

Prefer reading the enabled function body before answering, because many parameters exist in the header but only some are used by the selected scheduler.

Likely next useful analysis:

1. Compare result scores from `doc/lorr26_result.xlsx` against these commits.
2. Benchmark current HEAD against `example_problems/game.domain/orz-example_1800.json` or `guess_problems/game.domain/orz-example_4000.json` if local dependencies/build are available.
3. Consider whether `default_planner` at HEAD is intended, because earlier ORZ commits used `orz_tidal_highway`.
