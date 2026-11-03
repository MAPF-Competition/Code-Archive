# Phase 04 Results

## Summary

Phase 4 passed the required validation set.

Every final run satisfied:

- `numScheduleErrors == 0`
- `numPlannerErrors == 0`
- `numEntryTimeouts == 0`

Compared with Phase 3, the core total is effectively flat and the large short total improved.

## Build

Passed:

```bash
./compile.sh
```

The build emitted only existing CMake policy warnings.

## Runs

Core smoke/regression:

```bash
./build/lifelong -i example_problems/maze.domain/maze-example_40.json -o trials/second_strategy/2026-05-15_105831_UTC_second-strategy-phase4-delay-wait-heatmap/outputs/phase4_maze_1000.json -s 1000 -c 3
./build/lifelong -i example_problems/room.domain/room-example_150.json -o trials/second_strategy/2026-05-15_105831_UTC_second-strategy-phase4-delay-wait-heatmap/outputs/phase4_room_1000.json -s 1000 -c 3
./build/lifelong -i example_problems/random.domain/random-example_400.json -o trials/second_strategy/2026-05-15_105831_UTC_second-strategy-phase4-delay-wait-heatmap/outputs/phase4_random_1000.json -s 1000 -c 3
./build/lifelong -i example_problems/city.domain/bos-example_600.json -o trials/second_strategy/2026-05-15_105831_UTC_second-strategy-phase4-delay-wait-heatmap/outputs/phase4_bos_1000.json -s 1000 -c 3
```

Large short sanity:

```bash
./build/lifelong -i example_problems/game.domain/orz-example_1800.json -o trials/second_strategy/2026-05-15_105831_UTC_second-strategy-phase4-delay-wait-heatmap/outputs/phase4_game_500.json -s 500 -c 3
./build/lifelong -i example_problems/warehouse.domain/fulfill-example_2500.json -o trials/second_strategy/2026-05-15_105831_UTC_second-strategy-phase4-delay-wait-heatmap/outputs/phase4_warehouse_500.json -s 500 -c 3
./build/lifelong -i example_problems/iron_harvest.domain/iron-example_10000.json -o trials/second_strategy/2026-05-15_105831_UTC_second-strategy-phase4-delay-wait-heatmap/outputs/phase4_iron_500.json -s 500 -c 3
```

Short communication regression:

```bash
./build/lifelong -i example_problems/maze.domain/maze-example_40.json -o trials/second_strategy/2026-05-15_105831_UTC_second-strategy-phase4-delay-wait-heatmap/outputs/phase4_maze_1000_t250.json -s 1000 -c 3 -t 250
./build/lifelong -i example_problems/iron_harvest.domain/iron-example_10000.json -o trials/second_strategy/2026-05-15_105831_UTC_second-strategy-phase4-delay-wait-heatmap/outputs/phase4_iron_500_t250.json -s 500 -c 3 -t 250
```

## Metrics

| Run | Steps | Extra Options | Phase 3 | Phase 4 | Delta | numScheduleErrors | numPlannerErrors | numEntryTimeouts |
| --- | ---: | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| maze-example_40 | 1000 | | 96 | 95 | -1 | 0 | 0 | 0 |
| room-example_150 | 1000 | | 175 | 179 | +4 | 0 | 0 | 0 |
| random-example_400 | 1000 | | 722 | 725 | +3 | 0 | 0 | 0 |
| bos-example_600 | 1000 | | 367 | 360 | -7 | 0 | 0 | 0 |
| orz-example_1800 | 500 | | 126 | 130 | +4 | 0 | 0 | 0 |
| fulfill-example_2500 | 500 | | 0 | 0 | 0 | 0 | 0 | 0 |
| iron-example_10000 | 500 | | 84 | 87 | +3 | 0 | 0 | 0 |
| maze-example_40 | 1000 | `-t 250` | 97 | 104 | +7 | 0 | 0 | 0 |
| iron-example_10000 | 500 | `-t 250` | 97 | 95 | -2 | 0 | 0 | 0 |

Core total:

```text
Phase 3: 1360
Phase 4: 1359
Delta: -1
```

Large short total:

```text
Phase 3: 210
Phase 4: 217
Delta: +7
```

## Decision

`keep`.

Phase 4 keeps all safety counters clean, stays within the core keep threshold, and improves the large short sanity set. The scoring effect is modest and map-dependent, so the next phase should focus on runtime/candidate limits rather than increasing heat weights.
