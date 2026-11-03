# city — Overview

> Per `docs/lorr/07_evaluation_environment_and_scoring.md` §1, `docs/lorr/runs/per_map_analysis.md`, and the LoRR public competition page.

## Map facts

- **Map file:** `example_problems/city.domain/maps/Boston_0_256.map`
- **Header:** `type octile`, `height 256`, `width 256`
- **Dimensions:** 256 × 256 = 65,536 cells
- **Free cells:** 47,768
- **Obstacle cells (`@`):** 17,768
- **Emitter cells (`E`):** 0
- **Service cells (`S`):** 0
- **2-sweep BFS diameter (estimate):** 544
- **Free-cell density:** 72.9%

## Topology

Public-page description (Moving-AI Labs `Boston_0_256`): a **city street-grid map** derived from real urban data (Boston, USA). Obstacles are **city blocks** — large rectangular building footprints; free cells are **streets** that form a connected road network. Wide multi-lane streets coexist with narrower side roads.

From the .map content: large `@`-runs of length 30–80 cells form the buildings; free cells form rectilinear streets running mostly horizontal/vertical with occasional diagonals. Street widths vary from 1 cell (alleys) to 20+ cells (boulevards).

## Map "feel"

A **road-network** map: most agent travel happens along arterials, with intersections as the natural decision points. Unlike `room` (uniform open rooms with bottleneck doorways), city has **graded connectivity** — a spectrum from wide boulevards to narrow alleys. Path planning is dominated by **arterial preference**: the shortest geometric path may go through alleys, but the highest-throughput path uses boulevards.

Compared to the rest: closest in spirit to `orz900d` (game terrain with broad open paths interrupted by obstacles), but city has more deterministic geometry (rectilinear streets vs. orz's curved natural terrain).

## Fixture

One local instance, `bos-example_600.json`:

| Field | Value |
|---|---|
| `mapFile` | `maps/Boston_0_256.map` |
| `agentFile` | `agents/bos-example_600.agents` |
| `taskFile` | `tasks/bos-example_600.tasks` |
| `teamSize` | 600 |
| `numTasksReveal` | 1.5 |
| `agentCounter` | 3 |
| `agentSize` | 1.0 |
| `delayConfig` | `poisson` event, `gaussian` duration, `pDelay=0.01`, `minDelay=10`, `maxDelay=25` |

**Agents:** 600. **Tasks:** 3,600 total, **all 2-errand** (per `runs/per_map_analysis.md`).
**First-errand frequency tail:** flat (top hotspot frequency = 3 at cell `24586 = (96,10)`); 47,768 free cells dominate 3,600 task pickups → density ≈ 0.075 tasks per free cell. Very sparse.

## Leaderboard score (submission #3, `fc0a449`, 2026-04-25)

One evaluator fixture:

| Instance | Tasks | Our score | Best is X× ours |
|---|---:|---:|---:|
| bos | 6,510 | 0.823 | 1.21× |

Contribution to the 6.969 total: 0.823 / 1.000 (82.3%). **Our highest-scoring map.** Closest to virtual best of any map. Improvement margin is small (1.21×) but every percentage matters in relative scoring.
