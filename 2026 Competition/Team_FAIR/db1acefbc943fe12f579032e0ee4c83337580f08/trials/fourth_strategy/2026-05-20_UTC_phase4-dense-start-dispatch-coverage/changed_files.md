# Phase 4 Changed Files

Status: complete.

## Source

- `src/TaskScheduler.cpp`
  - adds a dense-start dispatch scan profile
  - samples at most `256` free agents for bucket-density signals
  - activates only under observable high-backlog/high-bucket-density conditions
  - preserves the existing local, adjacent, and global fallback order
  - does not mutate environment, task pool, planner, executor, or robot state

## Trial Docs

- `trials/fourth_strategy/2026-05-20_UTC_phase4-dense-start-dispatch-coverage/*`
- `trials/fourth_strategy/README.md`
- `trials/fourth_strategy/fourth_strategy_plan.md`

## Verification Commands

Completed:

```bash
./compile.sh
cmake -B build_diag ./ -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_CXX_FLAGS="-DFOURTH_STRATEGY_DIAGNOSTICS"
make -C build_diag -j lifelong
```

Normal acceptance/guard runs:

```bash
./build/lifelong -i example_problems/warehouse.domain/fulfill-example_2500.json -o <out> -s 500 -c 3 -d 3
./build/lifelong -i example_problems/maze.domain/maze-example_40.json -o <out> -s 1000 -c 3 -d 3
./build/lifelong -i example_problems/room.domain/room-example_150.json -o <out> -s 1000 -c 3 -d 3
./build/lifelong -i example_problems/random.domain/random-example_400.json -o <out> -s 1000 -c 3 -d 3
./build/lifelong -i example_problems/city.domain/bos-example_600.json -o <out> -s 1000 -c 3 -d 3
./build/lifelong -i example_problems/warehouse.domain/fulfill-example_2500.json -o <out> -s 1000 -c 3 -d 3
./build/lifelong -i example_problems/game.domain/orz-example_1800.json -o <out> -s 1000 -c 3 -d 3
./build/lifelong -i example_problems/iron_harvest.domain/iron-example_10000.json -o <out> -s 1000 -c 3 -d 3
```

Diagnostic runs:

```bash
FOURTH_STRATEGY_DIAG_FILE=<csv> ./build_diag/lifelong -i example_problems/warehouse.domain/fulfill-example_2500.json -o <out> -s 500 -c 3 -d 3
FOURTH_STRATEGY_DIAG_FILE=<csv> ./build_diag/lifelong -i example_problems/warehouse.domain/fulfill-example_2500.json -o <out> -s 1000 -c 3 -d 3
FOURTH_STRATEGY_DIAG_FILE=<csv> ./build_diag/lifelong -i example_problems/room.domain/room-example_150.json -o <out> -s 1000 -c 3 -d 3
```

## Result Notes

- Phase 4 primary total: `2663`, up `+99` from Phase 0 `2564`.
- `fulfill_1000`: `605`, up `+100` from Phase 0 `505`.
- All hard-fail fields stayed zero.
- Code review found no scheduler-boundary violation or public-map hardcoding.
- A low-risk review item about sampling overhead was addressed by adding a
  static precheck before bucket sampling.
