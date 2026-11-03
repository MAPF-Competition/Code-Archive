# Phase 4 Validation Protocol

All runs are sequential. Normal-build JSON decides keep/revert. Diagnostic CSV
is explanation only.

## Build

```bash
./compile.sh
cmake -B build_diag ./ -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_CXX_FLAGS="-DFOURTH_STRATEGY_DIAGNOSTICS"
make -C build_diag -j lifelong
```

## Baseline Before Source Change

```bash
./build/lifelong -i example_problems/warehouse.domain/fulfill-example_2500.json \
  -o trials/fourth_strategy/2026-05-20_UTC_phase4-dense-start-dispatch-coverage/outputs/baseline_fulfill_500.json \
  -s 500 -c 3 -d 3

FOURTH_STRATEGY_DIAG_FILE=trials/fourth_strategy/2026-05-20_UTC_phase4-dense-start-dispatch-coverage/diagnostics/baseline_fulfill_500.csv \
  ./build_diag/lifelong -i example_problems/warehouse.domain/fulfill-example_2500.json \
  -o trials/fourth_strategy/2026-05-20_UTC_phase4-dense-start-dispatch-coverage/outputs/baseline_diag_fulfill_500.json \
  -s 500 -c 3 -d 3
```

## Phase 4 Gate

```bash
./build/lifelong -i example_problems/warehouse.domain/fulfill-example_2500.json \
  -o trials/fourth_strategy/2026-05-20_UTC_phase4-dense-start-dispatch-coverage/outputs/phase4_fulfill_500.json \
  -s 500 -c 3 -d 3

FOURTH_STRATEGY_DIAG_FILE=trials/fourth_strategy/2026-05-20_UTC_phase4-dense-start-dispatch-coverage/diagnostics/phase4_fulfill_500.csv \
  ./build_diag/lifelong -i example_problems/warehouse.domain/fulfill-example_2500.json \
  -o trials/fourth_strategy/2026-05-20_UTC_phase4-dense-start-dispatch-coverage/outputs/phase4_diag_fulfill_500.json \
  -s 500 -c 3 -d 3
```

Continue only if hard-fail fields stay zero and diagnostics show improved early
assignment coverage.

## Guard Matrix

```bash
./build/lifelong -i example_problems/maze.domain/maze-example_40.json -o <out> -s 1000 -c 3 -d 3
./build/lifelong -i example_problems/room.domain/room-example_150.json -o <out> -s 1000 -c 3 -d 3
./build/lifelong -i example_problems/random.domain/random-example_400.json -o <out> -s 1000 -c 3 -d 3
./build/lifelong -i example_problems/city.domain/bos-example_600.json -o <out> -s 1000 -c 3 -d 3
./build/lifelong -i example_problems/warehouse.domain/fulfill-example_2500.json -o <out> -s 1000 -c 3 -d 3
./build/lifelong -i example_problems/game.domain/orz-example_1800.json -o <out> -s 1000 -c 3 -d 3
./build/lifelong -i example_problems/iron_harvest.domain/iron-example_10000.json -o <out> -s 1000 -c 3 -d 3
```
