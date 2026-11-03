# Changelog

## This repository (Straple / fork)

> ⚠ Записи ниже — исторические; ссылаются на переименованный/удалённый код
> (`ExecutorRollingPolicy.cpp`→`executor_rolling_policy.cpp`, `LORR_STRAPLE_*`→`LORR_*`,
> удалённые `benchmark_multi.py`/`benchmark_one.py`).

Version 3.1.3 - 2026-04-19
----------------------------
Added:
- Added EPIBT5 (`LORR_STRAPLE_PLANNER_MODE == 10`), an EPIBT-derived planner with bounded multi-dependency backtracking inspired by MD-PIBT.
- EPIBT5 can collect multiple blockers for one candidate operation and try to replan the whole dependency set with snapshot/rollback, instead of discarding all multi-agent conflicts immediately.
- Added EPIBT5 tuning knobs:
  - `LORR_STRAPLE_EPIBT5_MAX_DEPENDENCIES` (`C`) for maximum blockers in one dependency set;
  - `LORR_STRAPLE_EPIBT5_MAX_MULTI_ATTEMPTS_PER_BUILD` (`A`) for bounded multi-conflict attempts per build;
  - `LORR_STRAPLE_EPIBT5_OVERLAP` for optional swept-box overlap checks;
  - `LORR_STRAPLE_EPIBT5_SEED_TAIL` for operation-tail inheritance as a preferred candidate (`ABC -> BCW`).
- Added comparison runner `scripts/run_compare_epibt_vs_epibt5_random400_5000_pdelay_waitstats_docker.sh` for EPIBT vs EPIBT5 sweeps in the `lorr-bench:pt251-cu121` Docker image.

Changed:
- EPIBT5 tail inheritance now inserts the previous operation tail at the front of each agent's candidate list rather than hard-reserving inherited tails. This keeps regular PIBT/multi-conflict replanning available when inherited tails conflict.
- EPIBT5 runtime defaults are now `C=2`, `A=12`, `overlap=1`, `seed_tail=1`; the comparison runner uses the same EPIBT5 defaults and `pDelay=0.02` when those arguments are omitted.
- Current best recorded `random400 pDelay=0.00 steps=5000` EPIBT5 configuration is `C=2`, `A=32`, `overlap=1`, `seed_tail=1`: `462` finished tasks (`0.0924` throughput), compared with `452` for EPIBT5 overlap-only and `406` for EPIBT baseline.

Removed:
- Removed an unsuccessful planner branch: source files, CMake planner option, bridge mode 9, planner enum entry, and benchmark-script choices were deleted/updated.
- Removed the active R->C / C->R turn-reversal penalty experiment from EPIBT5 and the EPIBT5 comparison runner. The idea reduced local opposite-turn counts but did not improve end-to-end throughput in tested configurations (`auto`, `50`), so it is kept only as historical context.

Version 3.1.2 - 2026-04-12
----------------------------
Changed:
- LORR_STRAPLE_PLANNER_MODE == 8 (EPIBT3): after ActionModelWithRotate::step(...), the bridge now builds output plan from corrected first-step LoRR actions (fill_plan_with_waits_after_first) instead of raw horizon conversion.
- Bridge robot sync now propagates delay state and derives delay_prefix_ticks from LoRR snapshot (State::delay.inDelay) with optional env override LORR_STRAPLE_DELAY_PREFIX_TICKS (default: 1).
- Build config now supports explicit executor-policy selection via CMake cache variable `LORR_EXECUTOR_POLICY` (`DEFAULT` or `ROLLING`).
- Rolling executor decision logic in `solution/src/executor/ExecutorRollingPolicy.cpp` now includes recursive forward-chain resolution (`chain-push`) and keeps this mode enabled by default to maximize completed tasks under EPIBT3.
- Throughput check on `random-400` with `2000` steps (EPIBT3): current rolling default reaches `numTaskFinished=160` vs default executor baseline `numTaskFinished=146`.

Added:
- EPIBT3 geometric overlap conflict checks on micro-slots (reserved_motions + swept-box collision test with configurable LORR_STRAPLE_AGENT_SIZE) in addition to discrete node/edge reservations.
- EPIBT3 micro-motion reconstruction per reserved slot, including partial first primitive progress alignment.
- EPIBT3 shifted micro-reservations: a delay prefix is reserved first, then operation reservations are time-shifted, reducing artificial full-macro-step waits under delay.
- New rolling executor policy implementation in `solution/src/executor/ExecutorRollingPolicy.cpp` (default-compatible plan processing plus delay-aware GO/STOP and fairness by blocked-forward aging), integrated without modifying `src/Executor.cpp`.
- Optional executor tuning knobs for rolling policy via env vars:
  - `LORR_EXECUTOR_CHAIN_PUSH` (on/off recursive follower release),
  - `LORR_EXECUTOR_CHAIN_PUSH_MIN_BLOCKED` (minimum blocked-forward age to apply chain-push),
  - `LORR_EXECUTOR_QUEUE_BYPASS` (aggressive queue bypass; experimental).

Fixed:
- EPIBT3 reservation bookkeeping now keeps geometric reservation state synchronized in add_path/remove_path.

Version 3.1.1 - 2026-04-11
----------------------------
Fixed:
- Entry ownership model: `Entry` now initializes both planner and scheduler in all constructors and safely releases owned resources (`planner`, `scheduler`, and optionally `env`).
- Planner/scheduler ownership model: `MAPFPlanner` and `TaskScheduler` now track whether they own `env`, preventing accidental double free when sharing `SharedEnvironment`.
- Ownership safety hardening: `Entry`, `MAPFPlanner`, and `TaskScheduler` are now non-copyable and non-movable to prevent accidental shallow-copy double-free issues.
- Straple planner timing budget: `MAPFPlanner` now passes the remaining computed budget (clamped to `>= 0`) to Straple init/plan calls instead of the full original limit.
- Straple scheduler timing budget: `TaskScheduler::initialize()` now passes the computed scheduler budget (clamped to `>= 0`) to Straple init.
- Timing clamp consistency: default and Straple scheduler/planner paths now consistently clamp computed time budgets to non-negative values before forwarding them to implementation calls.
- Build script robustness: `compile.sh` now uses `mkdir -p build` so repeated local builds do not fail when `build/` already exists.

Version 3.1.0 (fork) - 2026-04-11
----------------------------
Changed:
- Backfilled changelog from git history for commits `feb1edc..7154f6a` (the previous changelog did not track these repository changes).
- Refactored Straple integration and bridge wiring in the root track (`CMakeLists.txt`, `src/MAPFPlanner.cpp`, `src/TaskScheduler.cpp`, `solution/src/bridge/*`), including start-kit boundary marking (`6cc1808`).
- Updated benchmarking workflow and matrix scripts (`scripts/benchmark_multi.py`, `scripts/benchmark_one.py`, earlier matrix script variants), plus local benchmark outputs in `logs/` (`5bbf513`, `e19b6ec`, `1cc7f60`).

Added:
- Added Straple solution subtree and planner stack integration (`feb1edc`), then iterated via bridge/refactoring commits (`aa9cec7`, `38de29d`, `d721bc1`).
- Added EPIBT2 support (`35a37ff`), EPIBT2_LNS support (`3c9adf0`), and EPIBT3 support (`7154f6a`) with corresponding CMake options and bridge paths.
- Added multi-action behavior updates in EPIBT operation flow (`8dcb6af`).
- Added expanded local test scenarios:
  - random team-size variants 200..800 (`3ef4fcb`);
  - simple domain variants 1..9 (`b06c451`);
  - single-agent random smoke scenario (`1f5af89`).
- Added PlanViz bundle and examples under `PlanViz/` (`343f8b8`).
- Added result snapshots under `results/` (`460bee9`, plus subsequent updates).

Fixed:
- Multiple hotfixes to bridge/actions/benchmark setup (`0be0288`, `605e3b5`, `99aeb3a`, `1f5af89`, `ad3fb64`).
- Action handling hotfixes around operation behavior and produced results (`ad3fb64`).

## Upstream Start-Kit (merged to 3.1.0)

Version 3.1.0 - 2026-04-11
----------------------------
Added:
- Added a new Python interface layer with unified bindings for planner, scheduler, and executor (`python/common`) plus Python user templates and package init files.
- Added large benchmark/example instance sets for maze, room, and iron harvest domains.

Changed:
- Refactored execution pipeline and shared environment synchronization to improve staged-plan execution and assignment/update ordering.
- Improved default planner/scheduler behavior for larger maps and higher agent counts.

Fixed:
- Fixed race-condition and timeout-control issues in scheduling/execution flow.
- Fixed robustness issues in action validation and executor error handling under delayed and windowed execution.

Version 3.0.0 - 2026-03-13
----------------------------
Added:
- Added support for the `Execution` component to process plans from planning and execution plans under execution uncertainty.
- Added support for multistep / staged planner execution with periodic planner communication.
- Added runtime delay generation via `delayConfig` in the input JSON.
- Added delay interval output (`delayIntervals`) to the output JSON for `outputScreen <= 2`.
- Added `--prettyPrintJson` option to write human-readable formatted JSON output.
- Added configurable action counter support via `agentCounter` in the input JSON and `agentMaxCounter` in the output JSON.
- Added compressed path segment metadata in the output JSON via `outputSegmentSize`.

Changed:
- Updated the simulator to use an executor-driven planning/execution flow instead of directly consuming returned actions.
- Updated the action model to support the new collision checking model based on agent footprint (`agentSize`) rather than point occupancy only.
- Updated the output JSON to include delay information, segmented path metadata, and the current starter-kit version string.
- Updated timing controls to distinguish preprocessing time, initial planning time, planner communication interval, per-action execution time, and executor plan-processing time.
- Updated the input format documentation to describe `delayConfig`, `agentCounter`, `--prettyPrintJson`, and delay interval output.

Version 2.1.2 - 2025-01-19
----------------------------
Fixed:
- Bug: If an entry abandons an agent's task without re-assigning a new task, the task manager does not apply this abandon command.
- Bug: Upgrade file list missing default planner files.

Version 2.1.1 - 2024-11-18
----------------------------
Fixed:
- Bug: Solution costs counted multiple times.
- Bug: When reassigning a task to an agent with a smaller id, `task->agent_assigned` will be reset to -1 instead of the smaller id agent.  

Added:
- Docs explaining the anytime behaviour of the default planner.


Version 2.1.0 - 2024-11-15
----------------------------
Added:
- Added `new_tasks` API to `SharedEnvironment` to notify the entry of new tasks released at the current timestep.
- Added `new_freeagents` API to `SharedEnvironment` to notify the entry of new free robots, who newly completed their assigned task, at the current timestep.
- Added `--logDetailLevel` option to specify the level of details of the log file.

Changes:
- API `vector<Task> task_pool` in `SharedEnvironment` is now removed. Use `unordered_map<int, Task> task_pool` instead, which uses `task_id` as the key.
- Documentation updated to reflect the changes in the API.
- The competition system now waits for entry to return and records the number of timeouts, then progress to the simulator. This prevents the entry using the unrecorded time spent on the simulator.
- Output JSON records a number of entry timeouts, invalid schedules, and invalid actions.
- Default Scheduler now uses the new API to schedule tasks.
- The `update_goal_locations` function in Default Entry is updated to use the new `task_pool` API. (Warning, when updating your entry, make sure you review the changes on `Entry.cpp` and decide how you adapt the changes to your entry implementation.)
- Update the Python binding to support the updated API.
- Updated the example python scheduler to use the new API. (Warning, when updating, make sure you review the changes on `pyTaskScheduler.py` and decide how you adapt the changes to your scheduler implementation.)
- Assigning `task_id` `-1` to an agent to indicate no assigned task. This drops any existing but unopened task. However, assign `-1` to an agent with opened task leads to an invalid schedule error

Version 2.0.0 - 2024-10-2
----------------------------

Added:
- Added support for task scheduler
- Added default planner and task scheduler implementation
- Added support for combined track
- Added Python support for new tracks
- Added Evaluation_Environment.md with details of the evaluation environment

Changes:
- Time limit uses `ms` as the unit
- Input-output format of the starter kit updated for the 2024 competition, with support for tasks with precedence constraints
- Updated documentation for new features
- Updated RunInDocker.sh to recreate the evaluation environment used for the 2024 competition
- Evaluation environment support PyTorch and CUDA
- rename Prepare_Your_Planner.md to Prepare_Your_Submission.md


Version 1.1.5 - 2023-11-21
----------------------------
Fixed:
- An emergency fix on program crash if a log file is not set with CLI.

Version 1.1.4 - 2023-11-18
----------------------------
Fixed:
- Fixed a bug causing segmentation fault on preprocess timeout. Preprocess timeout will now terminate the program with exit code 124.
- Fixed a bug causing segmentation fault on reading env->goal_locations when the plan timelimit exceeded.

Changes:
- Updated documentation to explain the preprocess timeout behaviour.
- Updated documentation to better explain online timeout behaviour. In particular, we spell out that env->curr_timestep may increment during the `plan()` call if it exceeds the given plan timelimit.

Version 1.1.3 - 2023-10-24
----------------------------
Added:
- Add Working_with_Preprocessed_Data.md to explain how you can work with your preprocessed data.
- Add Debug_and_Visualiser_Your_Planner.md to explain how you can use the JSON output to debug and visualise with PlanViz
  
Changed:
- Additional option `OutputScreen` in the input argument, which allows you to choose the level of details of the output JSON file.
- Readme, Parepare_Your_Planner, and compile.sh suggests running the start-kit under repo root directory.
- Simplified duplicated output appears in couts and log files
- Updated documentation (add more descriptions regarding the coordination system in Prepare_Your_Planner.md)
- Updated documentation (add corresponding descriptions of `OutputScreen` in Input_Output_Format.md)
- Terminate all processes when the main process (the simulation) is terminated.

Fixed:
- Fixed issue with running start-kit under repo root directory python cannot find compiled MAPF module for importing.
- Fixed issue with missing fie_storage_path for pybind.

Version 1.1.2 - 2023-08-29
----------------------------
Fixed:
- Parsing 'T' symbol commit missing in the git history.


Version 1.1.1 - 2023-08-27
----------------------------
Added:
- More example problems for each map

Changed:
- Updated documentation (adding more descriptions regarding map symbols and task assignment strategy): Input_Output_Format.md
- Updated documentation (adding more instructions for windows users): README.md
- Updated documentation (adding more descriptions regarding coordination system of the map): Prepare_Your_Planner.md
- Remove unused class file in start kit: Validator.h Validator.cpp

Fixed:
- Fixed issue with example task file for start and goal locations are not connected.
- Fixed issue with detecting map symbol 'T'.
- Fixed issue with agents validation of out of the map boundary.

Version 1.1.0 - 2023-08-04
----------------------------
Added:
- Add changelog.md for tracking version changes
- More example problems for warehouse domain

Changed:
- Updated documentation (adding more descriptions): Input_Output_Format.md, Prepare_Your_Planner.md 
- Add upgrade instructions in README.md
- Add warnings in the logger when the number of tasks in the problem file is smaller than the team size
- Merge py_driver.cpp and drive.cpp into one
- Simplified the CMakeList for Python binding, allowing specifying Python version/executable with cmake flags.
- Add both ./python and ../python to the Python interpreter path. Allow custom path with config.json.

Fixed:
- Fixed issue with example task file for warehouse large only has 1000 tasks (smaller than team size), of which 10000 tasks must be replaced
- Fixed issue with edge conflict checking causing integer overflow bug.

Version 1.0.0 - 2023-07-13
----------------------------
Initial release of the project
