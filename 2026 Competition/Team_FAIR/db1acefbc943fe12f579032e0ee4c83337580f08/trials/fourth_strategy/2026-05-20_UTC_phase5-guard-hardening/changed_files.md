# Phase 5 Changed Files

Status: complete.

## Intended Scope

Phase 5 should be documentation and validation only unless guard diagnostics
show a causal source issue.

## Actual Scope

- no source changes
- added Phase 5 guard-hardening trial docs
- updated fourth-strategy milestone docs

## Validation Commands

Completed:

```bash
./compile.sh
cmake -B build_diag ./ -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_CXX_FLAGS="-DFOURTH_STRATEGY_DIAGNOSTICS"
make -C build_diag -j lifelong
```

Normal guards:

```bash
./build/lifelong -i example_problems/maze.domain/maze-example_40.json -o <out> -s 1000 -t 250 -c 3 -d 3
./build/lifelong -i example_problems/iron_harvest.domain/iron-example_10000.json -o <out> -s 500 -t 250 -c 3 -d 3
```

Sentinel repeats:

```bash
./build/lifelong -i example_problems/room.domain/room-example_150.json -o <out> -s 1000 -c 3 -d 3
./build/lifelong -i example_problems/random.domain/random-example_400.json -o <out> -s 1000 -c 3 -d 3
```

Diagnostic activation audit:

```bash
FOURTH_STRATEGY_DIAG_FILE=<csv> ./build_diag/lifelong -i <input> -o <out> -s <horizon> [-t 250] -c 3 -d 3
```

## Result Notes

- `maze_1000_t250`: `97`
- `iron_500_t250`: `94`
- `room_1000` repeats: `190, 176, 183`
- `random_1000` repeats: `722, 738, 736`
- dense-start rows: `0` for `room`, `random`, `maze_t250`, and `iron_t250`
- all hard-fail fields stayed zero
