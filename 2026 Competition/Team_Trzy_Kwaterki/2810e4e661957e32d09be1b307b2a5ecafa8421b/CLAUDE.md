# Robot Runner Project

## Critical Constraints
- **RAM is limited**: NEVER run more than 2 simulations in parallel. The large maps (warehouse_large_5000, brc202d_500) use massive amounts of RAM. Running all 6 at once crashed the system.
- Always run tests sequentially or at most 2 small ones in parallel.
- Prefer testing on random_32_32_20_100 first (smallest map, fastest to run).

## Build & Test
- Compile: `./compile.sh` from repo root
- Run a test: `./build/lifelong --inputFile example_problems/<domain>/<map>.json -o /tmp/output.json`
- Parse results: `python3 -c "import json; d=json.load(open('/tmp/output.json')); print('Tasks:', d['numTaskFinished'])"`

## Architecture
- **Scheduler**: `my_planner/my_scheduler.cpp` - Hungarian algorithm with BFS-distance cost function
- **Planner**: Default TFOG-PIBT (unmodifiable in default_planner/*.cpp/h except const.h)
- **Executor**: `src/Executor.cpp` - TPG-based motion conflict prevention
- **Entry**: `src/Entry.cpp` - orchestrates scheduler → goal update → planner
- **Tunable params**: `default_planner/const.h` (timing tolerances)

## Submission
- Repo: `git@github.com:MAPF-COMPETITION-REPOS/LORR26_janwan2003.git`
- Team: Trzy Kwaterki
- Track: "All" (Combined) on leagueofrobotrunners.org
- 5 successful submissions per day max
- Website is JS-only, can't scrape results

## Unmodifiable Files (Any Track)
All files in `default_planner/` EXCEPT `const.h`. See Prepare_Your_Submission.md for full list.

## Key Performance Insights
- **Planner time is the #1 lever**: More Frank-Wolfe iterations = better guide paths = more tasks
- **Adaptive scheduler time**: ≤200 agents → 1/5, 200-1000 → 1/4, >1000 → 1/3
- **Congestion-aware scheduling did NOT help** — adds overhead without benefit
- **Orientation penalty did NOT help** — misleading on maps with corridors
- **Heuristic pre-computation caused regression** — interferes with planner's lazy BFS state
- **Local scores ≠ evaluation scores** — evaluation servers have different hardware/timing

## Score History
- Submission 1: 4.933/5.0 (brc202d=0.966, paris=1.0, random=0.971, sortation=1.0, warehouse=0.996)
- Submission 2: (pending) adaptive time + tighter tolerances
