# Phase 03 Results

## Summary

Phase 3 passed the required validation set.

Every final run satisfied:

- `numScheduleErrors == 0`
- `numPlannerErrors == 0`
- `numEntryTimeouts == 0`

Compared with Phase 2, the core total improved slightly and the large short total stayed above the keep threshold.

## Build

Passed:

```bash
./compile.sh
```

The build emitted only existing CMake policy warnings.

## Runs

Core smoke/regression:

```bash
./build/lifelong -i example_problems/maze.domain/maze-example_40.json -o trials/second_strategy/2026-05-15_103401_UTC_second-strategy-phase3-shadow-traffic/outputs/phase3_maze_1000.json -s 1000 -c 3
./build/lifelong -i example_problems/room.domain/room-example_150.json -o trials/second_strategy/2026-05-15_103401_UTC_second-strategy-phase3-shadow-traffic/outputs/phase3_room_1000.json -s 1000 -c 3
./build/lifelong -i example_problems/random.domain/random-example_400.json -o trials/second_strategy/2026-05-15_103401_UTC_second-strategy-phase3-shadow-traffic/outputs/phase3_random_1000.json -s 1000 -c 3
./build/lifelong -i example_problems/city.domain/bos-example_600.json -o trials/second_strategy/2026-05-15_103401_UTC_second-strategy-phase3-shadow-traffic/outputs/phase3_bos_1000.json -s 1000 -c 3
```

Large short sanity:

```bash
./build/lifelong -i example_problems/game.domain/orz-example_1800.json -o trials/second_strategy/2026-05-15_103401_UTC_second-strategy-phase3-shadow-traffic/outputs/phase3_game_500.json -s 500 -c 3
./build/lifelong -i example_problems/warehouse.domain/fulfill-example_2500.json -o trials/second_strategy/2026-05-15_103401_UTC_second-strategy-phase3-shadow-traffic/outputs/phase3_warehouse_500.json -s 500 -c 3
./build/lifelong -i example_problems/iron_harvest.domain/iron-example_10000.json -o trials/second_strategy/2026-05-15_103401_UTC_second-strategy-phase3-shadow-traffic/outputs/phase3_iron_500.json -s 500 -c 3
```

Short communication regression:

```bash
./build/lifelong -i example_problems/maze.domain/maze-example_40.json -o trials/second_strategy/2026-05-15_103401_UTC_second-strategy-phase3-shadow-traffic/outputs/phase3_maze_1000_t250.json -s 1000 -c 3 -t 250
./build/lifelong -i example_problems/iron_harvest.domain/iron-example_10000.json -o trials/second_strategy/2026-05-15_103401_UTC_second-strategy-phase3-shadow-traffic/outputs/phase3_iron_500_t250.json -s 500 -c 3 -t 250
```

## Metrics

| Run | Steps | Extra Options | Phase 2 | Phase 3 | Delta | numScheduleErrors | numPlannerErrors | numEntryTimeouts |
| --- | ---: | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| maze-example_40 | 1000 | | 98 | 96 | -2 | 0 | 0 | 0 |
| room-example_150 | 1000 | | 161 | 175 | +14 | 0 | 0 | 0 |
| random-example_400 | 1000 | | 725 | 722 | -3 | 0 | 0 | 0 |
| bos-example_600 | 1000 | | 369 | 367 | -2 | 0 | 0 | 0 |
| orz-example_1800 | 500 | | 122 | 126 | +4 | 0 | 0 | 0 |
| fulfill-example_2500 | 500 | | 1 | 0 | -1 | 0 | 0 | 0 |
| iron-example_10000 | 500 | | 86 | 84 | -2 | 0 | 0 | 0 |
| maze-example_40 | 1000 | `-t 250` | 90 | 97 | +7 | 0 | 0 | 0 |
| iron-example_10000 | 500 | `-t 250` | 97 | 97 | 0 | 0 | 0 | 0 |

Core total:

```text
Phase 2: 1353
Phase 3: 1360
Delta: +7
```

Large short total:

```text
Phase 2: 209
Phase 3: 210
Delta: +1
```

## Decision

`keep`.

The shadow traffic penalty is conservative enough to preserve safety and Phase 2 gains. The result is not a large scoring jump, but it improves the core total, restores the game short run above Phase 2, and keeps short-communication checks clean.

The warehouse short run remains weak and should not drive further penalty tuning by itself. Phase 4 should focus on delay/wait heat rather than increasing static traffic pressure.
