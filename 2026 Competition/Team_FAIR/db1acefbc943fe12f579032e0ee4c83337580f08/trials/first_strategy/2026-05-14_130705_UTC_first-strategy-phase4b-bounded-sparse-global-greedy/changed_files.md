# Phase 4b Changed Files

## Experiment

Phase 4b modified `src/TaskScheduler.cpp` to add a bounded global greedy assignment path for large/high-contention situations.

The trial also added this directory under `trials/` with:

| File | Purpose |
| --- | --- |
| `phase_04b_algorithm_overview.md` | Algorithm hypothesis and Phase 3d difference |
| `results.md` | Benchmark result and decision |
| `changed_files.md` | Trial trace |
| `outputs/.gitignore` | Keeps raw benchmark JSON/log files out of git |

## Verification Commands

```bash
./compile.sh
./build/lifelong -i example_problems/maze.domain/maze-example_40.json -o trials/2026-05-14_130705_UTC_first-strategy-phase4b-bounded-sparse-global-greedy/outputs/phase4b_seq_maze.json -s 1000 --outputScreen 3 -l trials/2026-05-14_130705_UTC_first-strategy-phase4b-bounded-sparse-global-greedy/outputs/phase4b_seq_maze.log -d 3
./build/lifelong -i example_problems/room.domain/room-example_150.json -o trials/2026-05-14_130705_UTC_first-strategy-phase4b-bounded-sparse-global-greedy/outputs/phase4b_seq_room.json -s 1000 --outputScreen 3 -l trials/2026-05-14_130705_UTC_first-strategy-phase4b-bounded-sparse-global-greedy/outputs/phase4b_seq_room.log -d 3
./build/lifelong -i example_problems/random.domain/random-example_400.json -o trials/2026-05-14_130705_UTC_first-strategy-phase4b-bounded-sparse-global-greedy/outputs/phase4b_seq_random.json -s 1000 --outputScreen 3 -l trials/2026-05-14_130705_UTC_first-strategy-phase4b-bounded-sparse-global-greedy/outputs/phase4b_seq_random.log -d 3
./build/lifelong -i example_problems/city.domain/bos-example_600.json -o trials/2026-05-14_130705_UTC_first-strategy-phase4b-bounded-sparse-global-greedy/outputs/phase4b_seq_city.json -s 1000 --outputScreen 3 -l trials/2026-05-14_130705_UTC_first-strategy-phase4b-bounded-sparse-global-greedy/outputs/phase4b_seq_city.log -d 3
```

## Commit Trace

Experiment commit: `90c6d36`

Restore action: required because Phase 4b failed the performance keep criteria.
