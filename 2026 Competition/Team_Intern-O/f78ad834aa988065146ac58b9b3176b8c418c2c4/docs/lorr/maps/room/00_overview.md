# room — Overview

> Per `docs/lorr/07_evaluation_environment_and_scoring.md` §1, `docs/lorr/runs/per_map_analysis.md`, and the LoRR public competition page.

## Map facts

- **Map file:** `example_problems/room.domain/maps/room-64-64-16.map`
- **Header:** `type octile`, `height 64`, `width 64`
- **Dimensions:** 64 × 64 = 4,096 cells
- **Free cells:** 3,646
- **Obstacle cells (`@`):** 450
- **Emitter cells (`E`):** 0
- **Service cells (`S`):** 0
- **2-sweep BFS diameter (estimate):** 204
- **Free-cell density:** 89.0%

## Topology

Public-page description (Moving-AI Labs `room-64-64-16`): a **rooms-and-corridors** map. The 64×64 grid is partitioned by walls into **16 rooms** (4×4 arrangement, each room ~16×16), connected by **doorways** (single-cell or few-cell openings) in the dividing walls. Most cells are inside rooms (high local connectivity); doorways are the structural bottleneck.

From the .map content: walls run as long horizontal/vertical strips (`@` runs of length 16) with **periodic doorway gaps** every 16 cells. Each room is essentially open — agents move freely inside but must funnel through doorways to cross between rooms.

## Map "feel"

This is the **doorway-bottleneck** map. Inside a room, agents have full mobility (degree 4 throughout); transitions between rooms are forced through 1–2 cell openings. Throughput is gated by **doorway-occupancy scheduling**, similar in spirit to maze junctions but with much larger "free zones" between bottlenecks.

Compared to the rest of the suite: `maze` is *all* corridor; `room` is *all* room with corridor-only at the doorways; `random` has no structural rooms; `warehouse` has structured E/S pipelines that bypass any room-style decomposition.

## Fixture

One local instance, `room-example_150.json`:

| Field | Value |
|---|---|
| `mapFile` | `maps/room-64-64-16.map` |
| `agentFile` | `agents/room-example_250.agents` (250 entries; truncated to teamSize) |
| `taskFile` | `tasks/room-example_250.tasks` (1,375 tasks) |
| `teamSize` | 150 (truncates the 250-agent file to first 150) |
| `numTasksReveal` | 1.5 |
| `agentCounter` | 3 |
| `agentSize` | 1.0 |
| `delayConfig` | `poisson` event, `uniform` duration, `pDelay=0.01`, `minDelay=10`, `maxDelay=30` |

**Agents:** 250 in file, 150 active. **Tasks:** 1,375 total, **all 2-errand** (per `runs/per_map_analysis.md`).
**First-errand frequency tail:** flat (top hotspot frequency = 4 at cells `1710, 3206`).

## Leaderboard score (submission #3, `fc0a449`, 2026-04-25)

Two evaluator fixtures held out:

| Instance | Tasks | Our score | Best is X× ours |
|---|---:|---:|---:|
| room-A | 2 | 0.482 | 2.07× |
| room-B | 467 | 0.740 | 1.35× |

Combined contribution to the 6.969 total: 1.222 / 2.000 (61.1%). **room-A is statistically noisy** — only 2 tasks; a single task missed shifts the ratio dramatically.
