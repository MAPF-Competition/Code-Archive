# Baseline Results

## Context

- Branch: `first_startegy`
- Base commit: `890efaa`
- Code state: start-kit default scheduler, before Phase 1 implementation
- Build command: `./compile.sh`
- Common run options: `-s 1000 --outputScreen 3`

Build completed successfully. CMake emitted developer warnings only.

## Commands

```bash
./build/lifelong -i example_problems/maze.domain/maze-example_40.json -o trials/2026-05-14_055931_UTC_first-strategy-phase1/outputs/baseline_maze.json -s 1000 --outputScreen 3
./build/lifelong -i example_problems/room.domain/room-example_150.json -o trials/2026-05-14_055931_UTC_first-strategy-phase1/outputs/baseline_room.json -s 1000 --outputScreen 3 -l trials/2026-05-14_055931_UTC_first-strategy-phase1/outputs/baseline_room.log -d 3
./build/lifelong -i example_problems/random.domain/random-example_400.json -o trials/2026-05-14_055931_UTC_first-strategy-phase1/outputs/baseline_random.json -s 1000 --outputScreen 3 -l trials/2026-05-14_055931_UTC_first-strategy-phase1/outputs/baseline_random.log -d 3
./build/lifelong -i example_problems/city.domain/bos-example_600.json -o trials/2026-05-14_055931_UTC_first-strategy-phase1/outputs/baseline_city.json -s 1000 --outputScreen 3 -l trials/2026-05-14_055931_UTC_first-strategy-phase1/outputs/baseline_city.log -d 3
```

## Metrics

| problem | numTaskFinished | numScheduleErrors | numPlannerErrors | numEntryTimeouts | makespan | sumOfCost |
|---|---:|---:|---:|---:|---:|---:|
| maze-example_40 | 98 | 0 | 0 | 0 | 1000 | n/a |
| room-example_150 | 162 | 0 | 0 | 0 | 1000 | n/a |
| random-example_400 | 657 | 0 | 0 | 0 | 1000 | n/a |
| bos-example_600 | 308 | 0 | 0 | 0 | 1000 | n/a |

## Observations

- All baseline runs completed successfully.
- `outputScreen 3` omits `sumOfCost` in the generated JSON, so this trial uses `numTaskFinished` and error counters as primary metrics.
- Each `-s 1000` run took roughly 85-90 seconds wall time because the default planner uses the available planning interval repeatedly. Subsequent phase runs should be expected to take a similar amount of time.
