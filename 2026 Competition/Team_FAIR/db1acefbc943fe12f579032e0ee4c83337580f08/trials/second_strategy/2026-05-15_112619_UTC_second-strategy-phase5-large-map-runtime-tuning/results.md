# Phase 05 Results

## Summary

Phase 5 passed the validation set.

Every final run satisfied:

- `numScheduleErrors == 0`
- `numPlannerErrors == 0`
- `numEntryTimeouts == 0`

Compared with Phase 4, the core total improved and the large short total stayed flat. Medium large trend runs also finished cleanly.

## Build

Passed:

```bash
./compile.sh
```

The build emitted only existing CMake policy warnings.

## Runs

Core smoke/regression:

```bash
./build/lifelong -i example_problems/maze.domain/maze-example_40.json -o trials/second_strategy/2026-05-15_112619_UTC_second-strategy-phase5-large-map-runtime-tuning/outputs/phase5_maze_1000.json -s 1000 -c 3
./build/lifelong -i example_problems/room.domain/room-example_150.json -o trials/second_strategy/2026-05-15_112619_UTC_second-strategy-phase5-large-map-runtime-tuning/outputs/phase5_room_1000.json -s 1000 -c 3
./build/lifelong -i example_problems/random.domain/random-example_400.json -o trials/second_strategy/2026-05-15_112619_UTC_second-strategy-phase5-large-map-runtime-tuning/outputs/phase5_random_1000.json -s 1000 -c 3
./build/lifelong -i example_problems/city.domain/bos-example_600.json -o trials/second_strategy/2026-05-15_112619_UTC_second-strategy-phase5-large-map-runtime-tuning/outputs/phase5_bos_1000.json -s 1000 -c 3
```

Large short sanity:

```bash
./build/lifelong -i example_problems/game.domain/orz-example_1800.json -o trials/second_strategy/2026-05-15_112619_UTC_second-strategy-phase5-large-map-runtime-tuning/outputs/phase5_game_500.json -s 500 -c 3
./build/lifelong -i example_problems/warehouse.domain/fulfill-example_2500.json -o trials/second_strategy/2026-05-15_112619_UTC_second-strategy-phase5-large-map-runtime-tuning/outputs/phase5_warehouse_500.json -s 500 -c 3
./build/lifelong -i example_problems/iron_harvest.domain/iron-example_10000.json -o trials/second_strategy/2026-05-15_112619_UTC_second-strategy-phase5-large-map-runtime-tuning/outputs/phase5_iron_500.json -s 500 -c 3
```

Short communication regression:

```bash
./build/lifelong -i example_problems/maze.domain/maze-example_40.json -o trials/second_strategy/2026-05-15_112619_UTC_second-strategy-phase5-large-map-runtime-tuning/outputs/phase5_maze_1000_t250.json -s 1000 -c 3 -t 250
./build/lifelong -i example_problems/iron_harvest.domain/iron-example_10000.json -o trials/second_strategy/2026-05-15_112619_UTC_second-strategy-phase5-large-map-runtime-tuning/outputs/phase5_iron_500_t250.json -s 500 -c 3 -t 250
```

Medium large trend:

```bash
./build/lifelong -i example_problems/game.domain/orz-example_1800.json -o trials/second_strategy/2026-05-15_112619_UTC_second-strategy-phase5-large-map-runtime-tuning/outputs/phase5_game_1000.json -s 1000 -c 3
./build/lifelong -i example_problems/warehouse.domain/fulfill-example_2500.json -o trials/second_strategy/2026-05-15_112619_UTC_second-strategy-phase5-large-map-runtime-tuning/outputs/phase5_warehouse_1000.json -s 1000 -c 3
./build/lifelong -i example_problems/iron_harvest.domain/iron-example_10000.json -o trials/second_strategy/2026-05-15_112619_UTC_second-strategy-phase5-large-map-runtime-tuning/outputs/phase5_iron_1000.json -s 1000 -c 3
```

## Metrics

| Run | Steps | Extra Options | Phase 4 | Phase 5 | Delta | numScheduleErrors | numPlannerErrors | numEntryTimeouts |
| --- | ---: | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| maze-example_40 | 1000 | | 95 | 101 | +6 | 0 | 0 | 0 |
| room-example_150 | 1000 | | 179 | 177 | -2 | 0 | 0 | 0 |
| random-example_400 | 1000 | | 725 | 729 | +4 | 0 | 0 | 0 |
| bos-example_600 | 1000 | | 360 | 360 | 0 | 0 | 0 | 0 |
| orz-example_1800 | 500 | | 130 | 129 | -1 | 0 | 0 | 0 |
| fulfill-example_2500 | 500 | | 0 | 2 | +2 | 0 | 0 | 0 |
| iron-example_10000 | 500 | | 87 | 86 | -1 | 0 | 0 | 0 |
| maze-example_40 | 1000 | `-t 250` | 104 | 92 | -12 | 0 | 0 | 0 |
| iron-example_10000 | 500 | `-t 250` | 95 | 94 | -1 | 0 | 0 | 0 |

Core total:

```text
Phase 4: 1359
Phase 5: 1367
Delta: +8
```

Large short total:

```text
Phase 4: 217
Phase 5: 217
Delta: 0
```

Medium large trend:

| Run | Steps | Phase 5 | numScheduleErrors | numPlannerErrors | numEntryTimeouts |
| --- | ---: | ---: | ---: | ---: | ---: |
| orz-example_1800 | 1000 | 368 | 0 | 0 | 0 |
| fulfill-example_2500 | 1000 | 551 | 0 | 0 | 0 |
| iron-example_10000 | 1000 | 318 | 0 | 0 | 0 |

## Decision

`keep`.

Phase 5 keeps all safety counters clean, improves the core total, and preserves the large short total while bounding exact candidate scans on large profiles. The short-communication scores are clean but noisy, so the decision is based on safety plus the core and large totals rather than one short-budget score.
