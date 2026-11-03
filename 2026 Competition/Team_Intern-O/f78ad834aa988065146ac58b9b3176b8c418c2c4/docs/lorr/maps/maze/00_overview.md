# maze — Overview

> Per `docs/lorr/07_evaluation_environment_and_scoring.md` §1, `docs/lorr/runs/per_map_analysis.md`, and the LoRR public competition page.

## Map facts

- **Map file:** `example_problems/maze.domain/maps/maze-32-32-2.map`
- **Header:** `type octile`, `height 32`, `width 32`
- **Dimensions:** 32 × 32 = 1,024 cells
- **Free cells:** 666
- **Obstacle cells (`@`):** 358
- **Emitter cells (`E`):** 0
- **Service cells (`S`):** 0
- **2-sweep BFS diameter (estimate):** 142
- **Free-cell density:** 65.0%

## Topology

Quoted public-page description (per `07_evaluation_environment_and_scoring.md` §1's referenced source — the maze fixture is named `maze-32-32-2` in the standard Moving-AI Labs benchmark family): a small **maze** topology dominated by **single-cell-wide corridors and dead-ends**. Walls form rectangular obstructions cutting the 32×32 grid into long, narrow passages. There are essentially no open areas — every free cell is a corridor segment or a junction.

Visually the map is a checkerboard of `@..@..@` runs (3-cell repeating pattern) interleaved with horizontal/vertical corridor segments. Many free cells have only **two free neighbours** (degree 2 — pure corridor) and a few **three or four** (junctions). Tight junctions are the bottleneck.

## Map "feel"

This is the **most-constrained-topology** map in the suite. Two agents heading in opposite directions on a 1-cell corridor produce a **forced deadlock** unless one backs into a junction; cross-traffic at junctions is the primary collision pattern. Throughput is gated by **junction-occupancy scheduling**, not by hotspot saturation.

Compared to the rest of the suite: `random` and `room` have similar grid sizes but far more free space; `warehouse` has structured pipelines that route most traffic into pre-disjoint lanes; `maze` has neither — every passage is shared and reversible.

## Fixture

One local instance, `maze-example_40.json`:

| Field | Value |
|---|---|
| `mapFile` | `maps/maze-32-32-2.map` |
| `agentFile` | `agents/maze-example_40.agents` |
| `taskFile` | `tasks/maze-example_40.tasks` |
| `teamSize` | 40 |
| `numTasksReveal` | 1.5 |
| `agentCounter` | 3 |
| `agentSize` | 1.0 |
| `delayConfig` | `bernoulli` event, `gaussian` duration, `pDelay=3e-4`, `minDelay=5`, `maxDelay=12` |

**Agents:** 40 (file lists 40 unique start cells, e.g. `1005`).
**Tasks:** 160 total, **all 2-errand** (pickup → delivery).
**First-errand frequency tail:** flat (top hotspot frequency = 3 at cells `203` and `1020`); 666 free cells barely separate from 160 task pickups.

## Leaderboard score (submission #3, `fc0a449`, 2026-04-25)

This map is graded as **two separate fixtures** on the live evaluator (the public test suite holds out at least two maze instances per the `Per-Map` table):

| Instance | Tasks | Our score | Best is X× ours |
|---|---:|---:|---:|
| maze-A | 78 | 0.473 | 2.11× |
| maze-B | 126 | 0.558 | 1.79× |

Combined contribution to the 6.969 total: 1.031 / 2.000 (51.6%). The local fixture (`maze-example_40`, 160 tasks) sits between these two on the task-count axis.
