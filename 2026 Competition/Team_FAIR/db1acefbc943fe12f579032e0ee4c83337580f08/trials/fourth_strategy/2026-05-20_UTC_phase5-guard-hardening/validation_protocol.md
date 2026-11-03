# Phase 5 Validation Protocol

All runs are sequential.

## Build

```bash
./compile.sh
cmake -B build_diag ./ -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_CXX_FLAGS="-DFOURTH_STRATEGY_DIAGNOSTICS"
make -C build_diag -j lifelong
```

## Normal Guards

```bash
./build/lifelong -i example_problems/maze.domain/maze-example_40.json \
  -o trials/fourth_strategy/2026-05-20_UTC_phase5-guard-hardening/outputs/phase5_maze_t250.json \
  -s 1000 -t 250 -c 3 -d 3

./build/lifelong -i example_problems/iron_harvest.domain/iron-example_10000.json \
  -o trials/fourth_strategy/2026-05-20_UTC_phase5-guard-hardening/outputs/phase5_iron_500_t250.json \
  -s 500 -t 250 -c 3 -d 3
```

## Sentinel Repeats

```bash
./build/lifelong -i example_problems/room.domain/room-example_150.json -o <out> -s 1000 -c 3 -d 3
./build/lifelong -i example_problems/random.domain/random-example_400.json -o <out> -s 1000 -c 3 -d 3
```

Run each sentinel at least three times unless the first two runs already show a
hard-fail or clear collapse.

## Diagnostic Activation Audit

```bash
FOURTH_STRATEGY_DIAG_FILE=<csv> ./build_diag/lifelong -i <input> -o <out> -s <horizon> -c 3 -d 3
```

Record dense-start activation rows and hard-fail fields for `room`, `random`,
`maze_t250`, `iron_t250`, and any ambiguous guard.
