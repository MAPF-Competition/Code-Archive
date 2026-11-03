# game_orz — Overview

> Per `docs/lorr/07_evaluation_environment_and_scoring.md` §1, `docs/lorr/runs/per_map_analysis.md`, and the LoRR public competition page.

## Map facts

- **Map file:** `example_problems/game.domain/maps/orz900d.map`
- **Header:** `type octile`, `height 656`, `width 1491`
- **Dimensions:** 656 × 1491 = 978,096 cells
- **Free cells:** 96,603
- **Obstacle cells (`@`):** 881,493
- **Emitter cells (`E`):** 0
- **Service cells (`S`):** 0
- **2-sweep BFS diameter (estimate):** 3,500
- **Free-cell density:** 9.9%

## Topology

Public-page description (Moving-AI Labs `orz900d`, derived from a video game called Dragon Age — large open game-terrain map): a sparse, high-aspect-ratio map (1491 wide × 656 tall) with **dense terrain obstacles** representing a fantasy game world. Free cells form a **branching tree of natural pathways** through the obstacles — wide open zones connected by narrow chokepoints, with occasional dead-ends. The `T` cells in the map represent additional terrain that's still navigable but visually distinct; for our purposes it functions as `.` (free).

From the .map content: large `@` regions (mountains, walls, buildings) interspersed with sinuous free paths. Path widths vary from 1-cell chokepoints to 50+ cell open valleys.

## Map "feel"

A **sparse-but-large** map. Very low free-cell density (10%) on a very large grid (~1M cells total). Pathways are *naturally* corridor-like (because obstacles are large) but with much more variation than the rectilinear maze. Throughput is gated by **chokepoints** — narrow regions that all traffic between two zones must traverse.

Compared to the rest: similar in spirit to `iron_harvest` (also a game-terrain map with sparse free cells) but smaller and with less agent density. Smaller absolute scale than iron but larger than city.

## Fixture

One local instance, `orz-example_1800.json`:

| Field | Value |
|---|---|
| `mapFile` | `maps/orz900d.map` |
| `agentFile` | `agents/orz-example_1800.agents` |
| `taskFile` | `tasks/orz-example_1800.tasks` |
| `teamSize` | 1,800 |
| `numTasksReveal` | 1.5 |
| `agentCounter` | 3 |
| `agentSize` | 1.0 |
| `delayConfig` | `bernoulli` event, `gaussian` duration, `pDelay=0.001`, `minDelay=5`, `maxDelay=20` |

**Agents:** 1,800. **Tasks:** 7,200 total, **all 2-errand** (per `runs/per_map_analysis.md`).
**First-errand frequency tail:** flat (top hotspot frequency = 3 at cells `732948, 360178`); 96,603 free cells barely cover 7,200 task pickups → density ≈ 0.075 tasks per free cell.

## Leaderboard score (submission #3, `fc0a449`, 2026-04-25)

One evaluator fixture:

| Instance | Tasks | Our score | Best is X× ours |
|---|---:|---:|---:|
| orz | 2,803 | 0.776 | 1.29× |

Contribution to the 6.969 total: 0.776 / 1.000 (77.6%). Currently a strong score — second-highest among our non-warehouse maps (after city's 0.823).
