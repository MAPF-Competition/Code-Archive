# Phase 01 Results

## Summary

Phase 1 passed the requested scaffold validation set.

Every executed run satisfied:

- `numScheduleErrors == 0`
- `numPlannerErrors == 0`
- `numEntryTimeouts == 0`

Throughput stayed close to the Phase 3e safety baseline. The scaffold does not intentionally use preprocessing data in `plan()`, so small score movement should be treated as timing/runtime variation rather than an algorithmic gain.

## Build

Passed:

```bash
./compile.sh
```

The build emitted only existing CMake policy warnings.

## Planned Runs

Core smoke/regression:

```bash
./build/lifelong -i example_problems/maze.domain/maze-example_40.json -o trials/second_strategy/2026-05-15_073445_UTC_second-strategy-phase1-preprocessing-scaffold/outputs/phase1_maze_1000.json -s 1000 -c 3
./build/lifelong -i example_problems/room.domain/room-example_150.json -o trials/second_strategy/2026-05-15_073445_UTC_second-strategy-phase1-preprocessing-scaffold/outputs/phase1_room_1000.json -s 1000 -c 3
./build/lifelong -i example_problems/random.domain/random-example_400.json -o trials/second_strategy/2026-05-15_073445_UTC_second-strategy-phase1-preprocessing-scaffold/outputs/phase1_random_1000.json -s 1000 -c 3
./build/lifelong -i example_problems/city.domain/bos-example_600.json -o trials/second_strategy/2026-05-15_073445_UTC_second-strategy-phase1-preprocessing-scaffold/outputs/phase1_bos_1000.json -s 1000 -c 3
```

Large short sanity:

```bash
./build/lifelong -i example_problems/game.domain/orz-example_1800.json -o trials/second_strategy/2026-05-15_073445_UTC_second-strategy-phase1-preprocessing-scaffold/outputs/phase1_game_500.json -s 500 -c 3
./build/lifelong -i example_problems/warehouse.domain/fulfill-example_2500.json -o trials/second_strategy/2026-05-15_073445_UTC_second-strategy-phase1-preprocessing-scaffold/outputs/phase1_warehouse_500.json -s 500 -c 3
./build/lifelong -i example_problems/iron_harvest.domain/iron-example_10000.json -o trials/second_strategy/2026-05-15_073445_UTC_second-strategy-phase1-preprocessing-scaffold/outputs/phase1_iron_500.json -s 500 -c 3
```

Preprocessing stress:

```bash
./build/lifelong -i example_problems/iron_harvest.domain/iron-example_10000.json -o trials/second_strategy/2026-05-15_073445_UTC_second-strategy-phase1-preprocessing-scaffold/outputs/phase1_iron_preprocess_stress.json -s 50 -p 1000 -c 3
```

Local runs also used `-d 3` and `-l <output log>` to keep stdout small while preserving logs.

## Metrics

| Run | Steps | Extra Options | numTaskFinished | numScheduleErrors | numPlannerErrors | numEntryTimeouts |
| --- | ---: | --- | ---: | ---: | ---: | ---: |
| maze-example_40 | 1000 | | 91 | 0 | 0 | 0 |
| room-example_150 | 1000 | | 153 | 0 | 0 | 0 |
| random-example_400 | 1000 | | 691 | 0 | 0 | 0 |
| bos-example_600 | 1000 | | 308 | 0 | 0 | 0 |
| orz-example_1800 | 500 | | 126 | 0 | 0 | 0 |
| fulfill-example_2500 | 500 | | 0 | 0 | 0 | 0 |
| iron-example_10000 | 500 | | 43 | 0 | 0 | 0 |
| iron-example_10000 | 50 | `-p 1000` | 0 | 0 | 0 | 0 |

## Decision

`keep` as a second-strategy scaffold phase.

The branch now has region preprocessing data available for Phase 2, while the online scheduler still uses the Phase 3e safety baseline behavior.
