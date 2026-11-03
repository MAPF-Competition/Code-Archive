# LoRR MAPF Competition - Project Guide

## Overview
League of Robot Runners (LoRR) - Multi-Agent Path Finding yarismasi.
C++ ile `initialize()` ve `plan()` fonksiyonlarini implemente ediyoruz.
Depo ortamlarinda yuzlerce robotun carpismadan yol bulmasini saglayan algoritmalar gelistiriyoruz.
Lifelong planning: yeni gorevler dinamik olarak gelir. Yaklasik 1 saniye zaman limiti per episode.

## Build Commands (WSL uzerinden)

```bash
# Build
wsl -d Ubuntu-24.04 -- bash -c "cd '/mnt/c/Users/yunus emre kara/Desktop/Leagueofrobotrunners' && cmake -B build ./ -DPYTHON=false -DCMAKE_BUILD_TYPE=Release && make -C build -j\$(nproc)"

# Quick test (random, 100 agents)
wsl -d Ubuntu-24.04 -- bash -c "cd '/mnt/c/Users/yunus emre kara/Desktop/Leagueofrobotrunners' && timeout 60 ./build/lifelong --inputFile example_problems/random.domain/random_32_32_20_100.json -o test_output.json"

# Warehouse test (200 agents)
wsl -d Ubuntu-24.04 -- bash -c "cd '/mnt/c/Users/yunus emre kara/Desktop/Leagueofrobotrunners' && timeout 120 ./build/lifelong --inputFile example_problems/warehouse.domain/warehouse_small_200.json -o test_output.json"

# Full benchmark
wsl -d Ubuntu-24.04 -- bash -c "cd '/mnt/c/Users/yunus emre kara/Desktop/Leagueofrobotrunners' && bash scripts/benchmark.sh"
```

## Benchmark Caveats
- `src/driver.cpp` default `simulationTime` degeri `5000` tick'tir.
- `timeout 60` ve `timeout 120` ile kosturulan komutlar sadece smoke test icindir.
- Official score ile karsilastirma yaparken `-s 500` gibi kisa horizon kullanma.
- Official sonuca yakin local kiyas icin default `simulationTime=5000` ile ve kisa outer timeout olmadan test al.

## Architecture

### Key Types
- `SharedEnvironment* env`: map, agent states, goal locations, task info
- `State`: `{ location, timestep, orientation }` where orientation is `0=E, 1=S, 2=W, 3=N`
- `Action`: `FW`, `CR`, `CCR`, `W`, `NA`
- Grid: `env->map` (`vector<int>`, `0=passable`, `1=obstacle`), `env->rows`, `env->cols`
- Goals: `env->goal_locations[agent]` = vector of `<goal_loc, reveal_time>` pairs
- Tasks: `env->task_pool` (`task_id -> Task`), `env->curr_task_schedule` (`agent_id -> task_id`)

### API Contract
- `initialize(int preprocess_time_limit, SharedEnvironment* env)`: called once at start
  - Use this for precomputing heuristic tables and analyzing map topology
  - Generous time limit (30+ seconds)
- `plan(int time_limit, vector<vector<Action>>& actions, SharedEnvironment* env, int num_steps)`:
  - Called each episode, must fill actions within `time_limit` ms (about `1000ms`)
  - Budget target: stay near `800ms` to leave a safety margin

### Code Structure
- `default_planner/planner.cpp` - main algorithm (`initialize + plan`), primary file to modify
- `default_planner/pibt.cpp` - PIBT implementation
- `default_planner/flow.cpp` - traffic flow optimization (Frank-Wolfe)
- `default_planner/heuristics.cpp` - heuristic table computation
- `default_planner/search.cpp` - search algorithms (`A*`, `BFS`)
- `default_planner/scheduler.cpp` - task scheduling
- `default_planner/utils.cpp` - utility functions
- `inc/SharedEnv.h` - `SharedEnvironment`
- `inc/MAPFPlanner.h` - planner interface
- `inc/TaskScheduler.h` - task scheduler interface
- `src/` - competition framework

### Current Algorithm
Default planner uses PIBT + traffic flow optimization + guide paths.
- `initialize()`: sets up heuristic tables, TrajLNS data structure, random priorities
- `plan()`: computes flow-optimized guide paths, then runs PIBT for collision-free actions

## Success Metrics
- Throughput: tasks completed per timestep
- Runtime: stay under the per-call time limit
- No collisions: vertex or edge collisions invalidate the solution
- No timeouts: late `plan()` results can be discarded

## Session Protocol
1. Read `CHANGELOG.md` for recent progress and next priority.
2. Run a quick build to verify state.
3. Run a quick test to confirm functionality.
4. Work on one task at a time from the current priority list.
5. Test incrementally after each meaningful change.
6. Run benchmark before finishing.
7. Update `CHANGELOG.md` with completed work, metrics, failed approaches, and next priority.
8. Commit locally with a meaningful message.
9. Only push to the submission repo when the commit is an intentional submission candidate.

## Algorithm Development Roadmap
1. [DONE] Baseline: Default planner (PIBT + Flow + Guide Paths)
2. [ ] Analyze default planner performance and identify bottlenecks
3. [ ] Optimize heuristic computation (lazy or sparse tables for large maps)
4. [ ] Improve PIBT priority scheme
5. [ ] Enhance LNS neighborhood selection
6. [ ] Task scheduling optimization
7. [ ] Combined track integration

## Example Problems
- `example_problems/random.domain/random_32_32_20_100.json` - 100 agents, random grid
- `example_problems/warehouse.domain/warehouse_small_200.json` - 200 agents, warehouse
- `example_problems/warehouse.domain/warehouse_large_5000.json` - 5000 agents, large warehouse
- `example_problems/warehouse.domain/sortation_large_2000.json` - 2000 agents, sortation center
- `example_problems/city.domain/paris_1_256_250.json` - 250 agents, city map
- `example_problems/game.domain/brc202d_500.json` - 500 agents, game map

## Git Workflow
- `contest`: `MAPF-COMPETITION-REPOS/LORR26_yek44` (submission repo)
- `origin`: `yek44/LoRR-MAPF` (private backup)
- `upstream`: `MAPF-Competition/Start-Kit` (official start-kit)
- `main` should represent the last best known official solution, not every experiment.
- Use `exp/<date>-<short-desc>` branches for risky tuning and ablation work.
- Do not push every local commit to `contest/main`.
- To sync with upstream: `git fetch upstream && git merge upstream/main`

## Submission And Rollback Workflow
1. Start from the last stable point.
   - `git switch main`
   - `git pull --ff-only origin main`
   - `git switch -c exp/2026-04-08-guidance-tuning`
2. Before submit, freeze the candidate.
   - run local benchmark and smoke tests
   - `git add ...`
   - `git commit -m "submit: guidance tuning"`
   - `git tag submit-20260408-1730`
   - add a row to `SUBMISSION_LOG.md`
3. Push intentionally.
   - `git push origin HEAD`
   - `git push origin submit-20260408-1730`
   - `git push contest HEAD:main`
4. After the official result arrives:
   - if better or accepted: tag it as `official-best-<score>-<date>` and fast-forward local `main` to that commit
   - if worse: do not merge the experiment branch into local `main`; continue from the last `official-best-*` tag or from `main`
5. Safe rollback rule:
   - prefer branching again from the last good tag: `git switch -c exp/retry-from-best <official-best-tag>`
   - avoid rewriting local history just to go back
   - if the submission repo must point back to an older solution, prefer a deliberate rollback commit or a clearly documented rewind after checking `SUBMISSION_LOG.md`
6. Record every official result.
   - commit hash
   - submission id
   - local benchmark signal
   - official per-map tasks and score
   - keep the best official commit tagged forever
