# Phase 02 Results

## Summary

Phase 2 passed the requested validation set.

Every final run satisfied:

- `numScheduleErrors == 0`
- `numPlannerErrors == 0`
- `numEntryTimeouts == 0`

The first short-communication maze check exposed a timing-sensitive schedule warning. The final implementation gates region buckets off when `time_limit < 500ms`, keeping that profile on the Phase 3e global greedy path. The final rerun set below is clean.

## Build

Passed:

```bash
./compile.sh
```

The build emitted only existing CMake policy warnings.

## Planned Runs

Core smoke/regression:

```bash
./build/lifelong -i example_problems/maze.domain/maze-example_40.json -o trials/second_strategy/2026-05-15_095028_UTC_second-strategy-phase2-region-local-assignment/outputs/phase2_maze_1000.json -s 1000 -c 3
./build/lifelong -i example_problems/room.domain/room-example_150.json -o trials/second_strategy/2026-05-15_095028_UTC_second-strategy-phase2-region-local-assignment/outputs/phase2_room_1000.json -s 1000 -c 3
./build/lifelong -i example_problems/random.domain/random-example_400.json -o trials/second_strategy/2026-05-15_095028_UTC_second-strategy-phase2-region-local-assignment/outputs/phase2_random_1000.json -s 1000 -c 3
./build/lifelong -i example_problems/city.domain/bos-example_600.json -o trials/second_strategy/2026-05-15_095028_UTC_second-strategy-phase2-region-local-assignment/outputs/phase2_bos_1000.json -s 1000 -c 3
```

Large short sanity:

```bash
./build/lifelong -i example_problems/game.domain/orz-example_1800.json -o trials/second_strategy/2026-05-15_095028_UTC_second-strategy-phase2-region-local-assignment/outputs/phase2_game_500.json -s 500 -c 3
./build/lifelong -i example_problems/warehouse.domain/fulfill-example_2500.json -o trials/second_strategy/2026-05-15_095028_UTC_second-strategy-phase2-region-local-assignment/outputs/phase2_warehouse_500.json -s 500 -c 3
./build/lifelong -i example_problems/iron_harvest.domain/iron-example_10000.json -o trials/second_strategy/2026-05-15_095028_UTC_second-strategy-phase2-region-local-assignment/outputs/phase2_iron_500.json -s 500 -c 3
```

Short communication checks:

```bash
./build/lifelong -i example_problems/maze.domain/maze-example_40.json -o trials/second_strategy/2026-05-15_095028_UTC_second-strategy-phase2-region-local-assignment/outputs/phase2_maze_1000_t250.json -s 1000 -c 3 -t 250
./build/lifelong -i example_problems/iron_harvest.domain/iron-example_10000.json -o trials/second_strategy/2026-05-15_095028_UTC_second-strategy-phase2-region-local-assignment/outputs/phase2_iron_500_t250.json -s 500 -c 3 -t 250
```

Local runs also used `-d 3` and `-l <output log>` to keep stdout small while preserving logs.

## Metrics

| Run | Steps | Extra Options | Phase 1 | Phase 2 | Delta | numScheduleErrors | numPlannerErrors | numEntryTimeouts |
| --- | ---: | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| maze-example_40 | 1000 | | 91 | 98 | +7 | 0 | 0 | 0 |
| room-example_150 | 1000 | | 153 | 161 | +8 | 0 | 0 | 0 |
| random-example_400 | 1000 | | 691 | 725 | +34 | 0 | 0 | 0 |
| bos-example_600 | 1000 | | 308 | 369 | +61 | 0 | 0 | 0 |
| orz-example_1800 | 500 | | 126 | 122 | -4 | 0 | 0 | 0 |
| fulfill-example_2500 | 500 | | 0 | 1 | +1 | 0 | 0 | 0 |
| iron-example_10000 | 500 | | 43 | 86 | +43 | 0 | 0 | 0 |
| maze-example_40 | 1000 | `-t 250` | n/a | 90 | n/a | 0 | 0 | 0 |
| iron-example_10000 | 500 | `-t 250` | n/a | 97 | n/a | 0 | 0 | 0 |

Core total:

```text
Phase 1: 1243
Phase 2: 1353
Delta: +110
```

Large short total:

```text
Phase 1: 169
Phase 2: 209
Delta: +40
```

## Decision

`keep`.

Region-local assignment produced a clean safety profile and a strong core/iron improvement in this local validation set. The game short run regressed slightly, so Phase 3 should preserve the Phase 2 fallback behavior and avoid making locality more aggressive until traffic/bottleneck signals are available.
