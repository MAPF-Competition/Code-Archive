# Phase 6 Changed Files

Status: complete.

## Intended Scope

- final validation docs only
- no source changes unless a submission contract issue is discovered

## Validation Commands

Completed:

```bash
rm -rf build && ./compile.sh && test -x ./build/lifelong && ls -l ./build/lifelong
```

Primary matrix:

```bash
./build/lifelong -i example_problems/maze.domain/maze-example_40.json -o <out> -s 1000 -c 3 -d 3
./build/lifelong -i example_problems/room.domain/room-example_150.json -o <out> -s 1000 -c 3 -d 3
./build/lifelong -i example_problems/random.domain/random-example_400.json -o <out> -s 1000 -c 3 -d 3
./build/lifelong -i example_problems/city.domain/bos-example_600.json -o <out> -s 1000 -c 3 -d 3
./build/lifelong -i example_problems/warehouse.domain/fulfill-example_2500.json -o <out> -s 1000 -c 3 -d 3
./build/lifelong -i example_problems/game.domain/orz-example_1800.json -o <out> -s 1000 -c 3 -d 3
./build/lifelong -i example_problems/iron_harvest.domain/iron-example_10000.json -o <out> -s 1000 -c 3 -d 3
```

Communication guards:

```bash
./build/lifelong -i example_problems/maze.domain/maze-example_40.json -o <out> -s 1000 -t 250 -c 3 -d 3
./build/lifelong -i example_problems/iron_harvest.domain/iron-example_10000.json -o <out> -s 500 -t 250 -c 3 -d 3
```

Submission contract checks:

```bash
rg -n "TaskScheduler::initialize|TaskScheduler::plan|class TaskScheduler|void initialize\\(|void plan\\(" inc/TaskScheduler.h src/TaskScheduler.cpp
rg -n "MAPFPlanner::initialize|MAPFPlanner::plan|Executor::initialize|Executor::process_new_plan|Executor::next_command|Entry::compute" inc src
git diff --name-only 0860b38..HEAD
test -x ./build/lifelong && file ./build/lifelong && ls -lh ./build/lifelong
```
