# random — Overview

> Per `docs/lorr/07_evaluation_environment_and_scoring.md` §1, `docs/lorr/runs/per_map_analysis.md`, and the LoRR public competition page.

## Map facts

- **Map file:** `example_problems/random.domain/maps/random-64-64-10.map`
- **Header:** `type octile`, `height 64`, `width 64`
- **Dimensions:** 64 × 64 = 4,096 cells
- **Free cells:** 3,687
- **Obstacle cells (`@`):** 409
- **Emitter cells (`E`):** 0
- **Service cells (`S`):** 0
- **2-sweep BFS diameter (estimate):** 125
- **Free-cell density:** 90.0%

## Topology

Public-page description (Moving-AI Labs `random-64-64-10`): a **uniformly-random obstacle map** with ~10% obstacle density. Obstacles are scattered single cells (no contiguous walls); free cells form one large connected component. There are no rooms, no corridors, no E/S markers — just an open grid with mild clutter.

From the .map content: most rows have 5–10 `@` cells distributed without pattern. The connectivity is **near-uniform**: every free cell has degree 3 or 4 with only occasional dead-ends.

## Map "feel"

The **least-structured** map in the suite. There's no decomposition into rooms, no pipelines, no doorways — agents fan out radially toward task targets, and the throughput is gated by **density-driven local congestion** (PIBT's classical regime). This is the map closest to the original Moving-AI Labs MAPF benchmark spirit.

Compared to the rest: `maze` and `room` have structural bottlenecks; `random` has only the bottleneck of *itself* (every cell is a small bottleneck because there's always *some* alternative route, so no single cell dominates). Throughput here is sensitive to **micro-routing decisions**.

## Fixture

One local instance, `random-example_400.json`:

| Field | Value |
|---|---|
| `mapFile` | `maps/random-64-64-10.map` |
| `agentFile` | `agents/random-example_400.agents` |
| `taskFile` | `tasks/random-example_400.tasks` |
| `teamSize` | 400 |
| `numTasksReveal` | 1.5 |
| `agentCounter` | 3 |
| `agentSize` | 1.0 |
| `delayConfig` | `bernoulli` event, `uniform` duration, `pDelay=0.01`, `minDelay=1`, `maxDelay=4` |

**Agents:** 400. **Tasks:** 3,200 total, **mixed errand counts** (per `runs/per_map_analysis.md`):
- 2-errand: 1,076 (33.6%)
- 3-errand: 1,071 (33.5%)
- 4-errand: 1,053 (32.9%)

This is the **only non-warehouse map with multi-errand tasks**. Multi-errand means each task involves a sequence of pickups/deliveries, increasing each agent's effective in-flight load.

**First-errand frequency tail:** flat (top hotspot frequency = 5 at cells `2947, 397`); 3,687 free cells share 3,200 task pickups → density ≈ 0.87 tasks per free cell.

## Leaderboard score (submission #3, `fc0a449`, 2026-04-25)

One evaluator fixture:

| Instance | Tasks | Our score | Best is X× ours |
|---|---:|---:|---:|
| rand-A | 5,779 | 0.763 | 1.31× |

Contribution to the 6.969 total: 0.763 / 1.000 (76.3%). Already in the top half of our per-map performance, so improvement margin is **moderate** (1.31×).
