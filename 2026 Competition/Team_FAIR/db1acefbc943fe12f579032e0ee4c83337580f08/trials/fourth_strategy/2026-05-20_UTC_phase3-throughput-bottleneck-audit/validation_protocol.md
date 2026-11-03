# Phase 3 Validation Protocol

All performance judgments use normal acceptance commands. Diagnostic runs are
for explanation only.

## Builds

Normal acceptance build:

```bash
./compile.sh
```

Diagnostic build:

```bash
cmake -B build_fourth_diag ./ -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_CXX_FLAGS="-DFOURTH_STRATEGY_DIAGNOSTICS"
make -C build_fourth_diag -j lifelong
```

## Normal Acceptance Sanity

These commands verify normal-build behavior remains safe:

```bash
./build/lifelong -i example_problems/warehouse.domain/fulfill-example_2500.json -o trials/fourth_strategy/2026-05-20_UTC_phase3-throughput-bottleneck-audit/outputs/phase3_accept_fulfill_1000.json -s 1000 -c 3
./build/lifelong -i example_problems/city.domain/bos-example_600.json -o trials/fourth_strategy/2026-05-20_UTC_phase3-throughput-bottleneck-audit/outputs/phase3_accept_bos_1000.json -s 1000 -c 3
./build/lifelong -i example_problems/game.domain/orz-example_1800.json -o trials/fourth_strategy/2026-05-20_UTC_phase3-throughput-bottleneck-audit/outputs/phase3_accept_orz_1000.json -s 1000 -c 3
```

## Diagnostic Matrix

```bash
FOURTH_STRATEGY_DIAG_FILE=trials/fourth_strategy/2026-05-20_UTC_phase3-throughput-bottleneck-audit/diagnostics/fulfill_1000.csv ./build_fourth_diag/lifelong -i example_problems/warehouse.domain/fulfill-example_2500.json -o trials/fourth_strategy/2026-05-20_UTC_phase3-throughput-bottleneck-audit/outputs/phase3_diag_fulfill_1000.json -s 1000 -c 3
FOURTH_STRATEGY_DIAG_FILE=trials/fourth_strategy/2026-05-20_UTC_phase3-throughput-bottleneck-audit/diagnostics/fulfill_500.csv ./build_fourth_diag/lifelong -i example_problems/warehouse.domain/fulfill-example_2500.json -o trials/fourth_strategy/2026-05-20_UTC_phase3-throughput-bottleneck-audit/outputs/phase3_diag_fulfill_500.json -s 500 -c 3
FOURTH_STRATEGY_DIAG_FILE=trials/fourth_strategy/2026-05-20_UTC_phase3-throughput-bottleneck-audit/diagnostics/bos_1000.csv ./build_fourth_diag/lifelong -i example_problems/city.domain/bos-example_600.json -o trials/fourth_strategy/2026-05-20_UTC_phase3-throughput-bottleneck-audit/outputs/phase3_diag_bos_1000.json -s 1000 -c 3
FOURTH_STRATEGY_DIAG_FILE=trials/fourth_strategy/2026-05-20_UTC_phase3-throughput-bottleneck-audit/diagnostics/room_1000.csv ./build_fourth_diag/lifelong -i example_problems/room.domain/room-example_150.json -o trials/fourth_strategy/2026-05-20_UTC_phase3-throughput-bottleneck-audit/outputs/phase3_diag_room_1000.json -s 1000 -c 3
FOURTH_STRATEGY_DIAG_FILE=trials/fourth_strategy/2026-05-20_UTC_phase3-throughput-bottleneck-audit/diagnostics/random_1000.csv ./build_fourth_diag/lifelong -i example_problems/random.domain/random-example_400.json -o trials/fourth_strategy/2026-05-20_UTC_phase3-throughput-bottleneck-audit/outputs/phase3_diag_random_1000.json -s 1000 -c 3
```

## Metrics

Always record:

- `numTaskFinished`
- `numScheduleErrors`
- `numPlannerErrors`
- `numEntryTimeouts`
- CSV aggregate summaries

Diagnostic scores are not keep/revert performance metrics.
