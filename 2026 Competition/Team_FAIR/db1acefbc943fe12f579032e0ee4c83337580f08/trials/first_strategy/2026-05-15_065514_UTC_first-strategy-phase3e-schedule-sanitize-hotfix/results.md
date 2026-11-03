# Phase 03e Results

## Summary

Phase 3e passed the requested safety validation set.

Every executed run satisfied:

- `numScheduleErrors == 0`
- `numPlannerErrors == 0`
- `numEntryTimeouts == 0`

Throughput is lower than the recorded Phase 3d table on the four core smoke cases. That is expected for this hotfix because the sanitizer preserves `task.agent_assigned` ownership and clears stale cross-agent proposals instead of allowing not-yet-open assigned tasks to be reshuffled. Phase 3e's keep/reject criterion is schedule safety, not public-score improvement.

## Build

Passed:

```bash
./compile.sh
```

The build emitted only existing CMake policy warnings.

## Commands

Core smoke/regression:

```bash
./build/lifelong -i example_problems/maze.domain/maze-example_40.json -o trials/first_strategy/2026-05-15_065514_UTC_first-strategy-phase3e-schedule-sanitize-hotfix/outputs/phase3e_maze_1000.json -s 1000 -c 3
./build/lifelong -i example_problems/room.domain/room-example_150.json -o trials/first_strategy/2026-05-15_065514_UTC_first-strategy-phase3e-schedule-sanitize-hotfix/outputs/phase3e_room_1000.json -s 1000 -c 3
./build/lifelong -i example_problems/random.domain/random-example_400.json -o trials/first_strategy/2026-05-15_065514_UTC_first-strategy-phase3e-schedule-sanitize-hotfix/outputs/phase3e_random_1000.json -s 1000 -c 3
./build/lifelong -i example_problems/city.domain/bos-example_600.json -o trials/first_strategy/2026-05-15_065514_UTC_first-strategy-phase3e-schedule-sanitize-hotfix/outputs/phase3e_bos_1000.json -s 1000 -c 3
```

Maze warning defense:

```bash
./build/lifelong -i example_problems/maze.domain/maze-example_40.json -o trials/first_strategy/2026-05-15_065514_UTC_first-strategy-phase3e-schedule-sanitize-hotfix/outputs/phase3e_maze_5000.json -s 5000 -c 3
./build/lifelong -i example_problems/maze.domain/maze-example_40.json -o trials/first_strategy/2026-05-15_065514_UTC_first-strategy-phase3e-schedule-sanitize-hotfix/outputs/phase3e_maze_5000_t250.json -s 5000 -c 3 -t 250
```

Large sanity:

```bash
./build/lifelong -i example_problems/game.domain/orz-example_1800.json -o trials/first_strategy/2026-05-15_065514_UTC_first-strategy-phase3e-schedule-sanitize-hotfix/outputs/phase3e_game_500.json -s 500 -c 3
./build/lifelong -i example_problems/warehouse.domain/fulfill-example_2500.json -o trials/first_strategy/2026-05-15_065514_UTC_first-strategy-phase3e-schedule-sanitize-hotfix/outputs/phase3e_warehouse_500.json -s 500 -c 3
./build/lifelong -i example_problems/iron_harvest.domain/iron-example_10000.json -o trials/first_strategy/2026-05-15_065514_UTC_first-strategy-phase3e-schedule-sanitize-hotfix/outputs/phase3e_iron_500.json -s 500 -c 3
```

The local runs also used `-d 3` and `-l <output log>` after the first maze run to avoid large info logs on stdout.

## Metrics

| Run | Steps | numTaskFinished | numScheduleErrors | numPlannerErrors | numEntryTimeouts |
| --- | ---: | ---: | ---: | ---: | ---: |
| maze-example_40 | 1000 | 93 | 0 | 0 | 0 |
| room-example_150 | 1000 | 147 | 0 | 0 | 0 |
| random-example_400 | 1000 | 680 | 0 | 0 | 0 |
| bos-example_600 | 1000 | 302 | 0 | 0 | 0 |
| maze-example_40 | 5000 | 406 | 0 | 0 | 0 |
| maze-example_40, `-t 250` | 5000 | 273 | 0 | 0 | 0 |
| orz-example_1800 | 500 | 126 | 0 | 0 | 0 |
| fulfill-example_2500 | 500 | 0 | 0 | 0 | 0 |
| iron-example_10000 | 500 | 41 | 0 | 0 | 0 |

## Decision

`keep` as a safety hotfix.

Phase 3e should be treated as the safer submission form of the first-strategy line. It preserves the Phase 3d free-agent/free-task greedy structure, but it intentionally sanitizes the outgoing schedule more strictly before the simulator validator sees it.
