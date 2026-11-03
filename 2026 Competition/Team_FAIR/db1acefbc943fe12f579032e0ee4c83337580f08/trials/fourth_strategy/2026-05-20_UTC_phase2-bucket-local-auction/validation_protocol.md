# Phase 2 Validation Protocol

All benchmark runs must be sequential. Raw JSON, logs, trends, and diagnostics
stay ignored.

## Build

```bash
./compile.sh
```

## Acceptance Matrix

These commands decide keep/revert:

```bash
./build/lifelong -i example_problems/maze.domain/maze-example_40.json -o trials/fourth_strategy/2026-05-20_UTC_phase2-bucket-local-auction/outputs/phase2_maze_1000.json -s 1000 -c 3
./build/lifelong -i example_problems/room.domain/room-example_150.json -o trials/fourth_strategy/2026-05-20_UTC_phase2-bucket-local-auction/outputs/phase2_room_1000.json -s 1000 -c 3
./build/lifelong -i example_problems/random.domain/random-example_400.json -o trials/fourth_strategy/2026-05-20_UTC_phase2-bucket-local-auction/outputs/phase2_random_1000.json -s 1000 -c 3
./build/lifelong -i example_problems/city.domain/bos-example_600.json -o trials/fourth_strategy/2026-05-20_UTC_phase2-bucket-local-auction/outputs/phase2_bos_1000.json -s 1000 -c 3
./build/lifelong -i example_problems/warehouse.domain/fulfill-example_2500.json -o trials/fourth_strategy/2026-05-20_UTC_phase2-bucket-local-auction/outputs/phase2_fulfill_1000.json -s 1000 -c 3
./build/lifelong -i example_problems/game.domain/orz-example_1800.json -o trials/fourth_strategy/2026-05-20_UTC_phase2-bucket-local-auction/outputs/phase2_orz_1000.json -s 1000 -c 3
./build/lifelong -i example_problems/iron_harvest.domain/iron-example_10000.json -o trials/fourth_strategy/2026-05-20_UTC_phase2-bucket-local-auction/outputs/phase2_iron_1000.json -s 1000 -c 3
```

## Communication Guards

```bash
./build/lifelong -i example_problems/maze.domain/maze-example_40.json -o trials/fourth_strategy/2026-05-20_UTC_phase2-bucket-local-auction/outputs/phase2_maze_t250_1000.json -s 1000 -t 250 -c 3
./build/lifelong -i example_problems/iron_harvest.domain/iron-example_10000.json -o trials/fourth_strategy/2026-05-20_UTC_phase2-bucket-local-auction/outputs/phase2_iron_t250_500.json -s 500 -t 250 -c 3
```

## Optional Stress/Trend

Run only if acceptance is ambiguous:

```bash
./build/lifelong -i example_problems/warehouse.domain/fulfill-example_2500.json -o trials/fourth_strategy/2026-05-20_UTC_phase2-bucket-local-auction/outputs/phase2_fulfill_1000_trend.json -s 1000 -c 3 -d 3 --taskTrendFile trials/fourth_strategy/2026-05-20_UTC_phase2-bucket-local-auction/outputs/phase2_fulfill_1000_trend.txt --taskTrendInterval 100
```

## Metrics

Record:

- `numTaskFinished`
- `numScheduleErrors`
- `numPlannerErrors`
- `numEntryTimeouts`
- `teamSize`
- `makespan`

Compare against Phase 0 acceptance, not trend-output stress numbers.
