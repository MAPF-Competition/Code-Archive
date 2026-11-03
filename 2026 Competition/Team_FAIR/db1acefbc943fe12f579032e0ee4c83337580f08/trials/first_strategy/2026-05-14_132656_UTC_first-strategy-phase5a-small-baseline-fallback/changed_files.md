# Phase 5a Changed Files

## Experiment

Phase 5a modified `src/TaskScheduler.cpp` to call the default scheduler for small/medium instances and sanitize the resulting schedule.

The trial also added this directory under `trials/` with:

| File | Purpose |
| --- | --- |
| `decision_rationale.md` | Why this trial was chosen and what was learned |
| `phase_05a_algorithm_overview.md` | Algorithm difference from Phase 3d |
| `results.md` | Safety result and rollback decision |
| `changed_files.md` | Trial trace |
| `outputs/.gitignore` | Keeps raw benchmark JSON files out of git |

## Verification Commands

```bash
./compile.sh
./build/lifelong -i example_problems/maze.domain/maze-example_40.json -o trials/2026-05-14_132656_UTC_first-strategy-phase5a-small-baseline-fallback/outputs/phase5a_maze.json -s 1000 --outputScreen 3 -l trials/2026-05-14_132656_UTC_first-strategy-phase5a-small-baseline-fallback/outputs/phase5a_maze.log -d 3
./build/lifelong -i example_problems/room.domain/room-example_150.json -o trials/2026-05-14_132656_UTC_first-strategy-phase5a-small-baseline-fallback/outputs/phase5a_room.json -s 1000 --outputScreen 3 -l trials/2026-05-14_132656_UTC_first-strategy-phase5a-small-baseline-fallback/outputs/phase5a_room.log -d 3
```

## Commit Trace

Experiment commit: `090dc23`

Restore action: required because Phase 5a failed the schedule safety rule.
