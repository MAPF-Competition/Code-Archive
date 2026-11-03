# Phase 0 Validation Protocol

All runs must be sequential. Raw JSON, logs, and trend outputs stay ignored.

Phase 0 separates acceptance from diagnostic stress:

- Acceptance runs match historical second-strategy command shape and decide the
  baseline.
- Stress/trend runs are allowed only for diagnosis because scheduler throughput
  is sensitive to wall-clock budget effects.

## Build

```bash
./compile.sh
```

## Acceptance Primary Matrix

```bash
./build/lifelong -i example_problems/maze.domain/maze-example_40.json -o trials/fourth_strategy/2026-05-20_UTC_phase0-baseline-reproduction/outputs/phase0_accept_maze_1000.json -s 1000 -c 3
./build/lifelong -i example_problems/room.domain/room-example_150.json -o trials/fourth_strategy/2026-05-20_UTC_phase0-baseline-reproduction/outputs/phase0_accept_room_1000.json -s 1000 -c 3
./build/lifelong -i example_problems/random.domain/random-example_400.json -o trials/fourth_strategy/2026-05-20_UTC_phase0-baseline-reproduction/outputs/phase0_accept_random_1000.json -s 1000 -c 3
./build/lifelong -i example_problems/city.domain/bos-example_600.json -o trials/fourth_strategy/2026-05-20_UTC_phase0-baseline-reproduction/outputs/phase0_accept_bos_1000.json -s 1000 -c 3
./build/lifelong -i example_problems/warehouse.domain/fulfill-example_2500.json -o trials/fourth_strategy/2026-05-20_UTC_phase0-baseline-reproduction/outputs/phase0_accept_fulfill_1000.json -s 1000 -c 3
./build/lifelong -i example_problems/game.domain/orz-example_1800.json -o trials/fourth_strategy/2026-05-20_UTC_phase0-baseline-reproduction/outputs/phase0_accept_orz_1000.json -s 1000 -c 3
./build/lifelong -i example_problems/iron_harvest.domain/iron-example_10000.json -o trials/fourth_strategy/2026-05-20_UTC_phase0-baseline-reproduction/outputs/phase0_accept_iron_1000.json -s 1000 -c 3
```

## Acceptance Communication Guards

```bash
./build/lifelong -i example_problems/maze.domain/maze-example_40.json -o trials/fourth_strategy/2026-05-20_UTC_phase0-baseline-reproduction/outputs/phase0_accept_maze_t250_1000.json -s 1000 -t 250 -c 3
./build/lifelong -i example_problems/iron_harvest.domain/iron-example_10000.json -o trials/fourth_strategy/2026-05-20_UTC_phase0-baseline-reproduction/outputs/phase0_accept_iron_t250_500.json -s 500 -t 250 -c 3
```

## Stress/Trend Matrix

Run only after acceptance, and do not use these numbers for keep/revert
performance decisions.

```bash
./build/lifelong -i example_problems/maze.domain/maze-example_40.json -o trials/fourth_strategy/2026-05-20_UTC_phase0-baseline-reproduction/outputs/phase0_maze_1000.json -s 1000 -c 3 -d 3 --taskTrendFile trials/fourth_strategy/2026-05-20_UTC_phase0-baseline-reproduction/outputs/phase0_maze_1000_trend.txt --taskTrendInterval 100
./build/lifelong -i example_problems/room.domain/room-example_150.json -o trials/fourth_strategy/2026-05-20_UTC_phase0-baseline-reproduction/outputs/phase0_room_1000.json -s 1000 -c 3 -d 3 --taskTrendFile trials/fourth_strategy/2026-05-20_UTC_phase0-baseline-reproduction/outputs/phase0_room_1000_trend.txt --taskTrendInterval 100
./build/lifelong -i example_problems/random.domain/random-example_400.json -o trials/fourth_strategy/2026-05-20_UTC_phase0-baseline-reproduction/outputs/phase0_random_1000.json -s 1000 -c 3 -d 3 --taskTrendFile trials/fourth_strategy/2026-05-20_UTC_phase0-baseline-reproduction/outputs/phase0_random_1000_trend.txt --taskTrendInterval 100
./build/lifelong -i example_problems/city.domain/bos-example_600.json -o trials/fourth_strategy/2026-05-20_UTC_phase0-baseline-reproduction/outputs/phase0_bos_1000.json -s 1000 -c 3 -d 3 --taskTrendFile trials/fourth_strategy/2026-05-20_UTC_phase0-baseline-reproduction/outputs/phase0_bos_1000_trend.txt --taskTrendInterval 100
./build/lifelong -i example_problems/warehouse.domain/fulfill-example_2500.json -o trials/fourth_strategy/2026-05-20_UTC_phase0-baseline-reproduction/outputs/phase0_fulfill_1000.json -s 1000 -c 3 -d 3 --taskTrendFile trials/fourth_strategy/2026-05-20_UTC_phase0-baseline-reproduction/outputs/phase0_fulfill_1000_trend.txt --taskTrendInterval 100
./build/lifelong -i example_problems/game.domain/orz-example_1800.json -o trials/fourth_strategy/2026-05-20_UTC_phase0-baseline-reproduction/outputs/phase0_orz_1000.json -s 1000 -c 3 -d 3 --taskTrendFile trials/fourth_strategy/2026-05-20_UTC_phase0-baseline-reproduction/outputs/phase0_orz_1000_trend.txt --taskTrendInterval 100
./build/lifelong -i example_problems/iron_harvest.domain/iron-example_10000.json -o trials/fourth_strategy/2026-05-20_UTC_phase0-baseline-reproduction/outputs/phase0_iron_1000.json -s 1000 -c 3 -d 3 --taskTrendFile trials/fourth_strategy/2026-05-20_UTC_phase0-baseline-reproduction/outputs/phase0_iron_1000_trend.txt --taskTrendInterval 100
./build/lifelong -i example_problems/maze.domain/maze-example_40.json -o trials/fourth_strategy/2026-05-20_UTC_phase0-baseline-reproduction/outputs/phase0_maze_1000_t250.json -s 1000 -t 250 -c 3 -d 3 --taskTrendFile trials/fourth_strategy/2026-05-20_UTC_phase0-baseline-reproduction/outputs/phase0_maze_1000_t250_trend.txt --taskTrendInterval 100
./build/lifelong -i example_problems/iron_harvest.domain/iron-example_10000.json -o trials/fourth_strategy/2026-05-20_UTC_phase0-baseline-reproduction/outputs/phase0_iron_500_t250.json -s 500 -t 250 -c 3 -d 3 --taskTrendFile trials/fourth_strategy/2026-05-20_UTC_phase0-baseline-reproduction/outputs/phase0_iron_500_t250_trend.txt --taskTrendInterval 100
```
