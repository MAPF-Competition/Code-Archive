# iron_harvest — Overview

> Per `docs/lorr/07_evaluation_environment_and_scoring.md` §1, `docs/lorr/runs/per_map_analysis.md`, and the LoRR public competition page.

## Map facts

- **Map file:** `example_problems/iron_harvest.domain/maps/scene_mp_2p_01.map`
- **Header:** `type octile`, `height 1912`, `width 1800`
- **Dimensions:** 1,912 × 1,800 = 3,441,600 cells
- **Free cells:** 2,217,759
- **Obstacle cells (`@`):** 1,223,841
- **Emitter cells (`E`):** 0
- **Service cells (`S`):** 0
- **2-sweep BFS diameter (estimate):** 3,250
- **Free-cell density:** 64.4%

## Topology

Public-page description (Iron Harvest — a real-time strategy game; `scene_mp_2p_01` is a 2-player multiplayer map): a **massive game-terrain map** depicting an early-20th-century battlefield. Free cells form open battlefields, fields, paths, and resource zones; obstacles represent buildings, trees, walls, terrain features. Compared to orz this is **much larger** and has **higher free-cell density** but with **scattered obstacles** rather than concentrated ones.

From the .map content: alternating large open zones with scattered single-cell and small-cluster obstacles. Some major "rivers" (long wall-like obstacle runs) divide the map into broad regions.

## Map "feel"

The **largest, densest, most-agent-loaded** map in the suite. 10,000 agents on 2.2M free cells gives an agent density of ~0.45% — sparse spatially but **dense per task path**. Throughput is gated by **agent-cross-traffic**: with so many agents fanning out radially toward task hotspots, the central regions become congested even though there's no structural bottleneck.

This map is the **single highest-leverage opportunity on the leaderboard** (per `docs/lorr/05_audit_register.md` §F1 and A7). At 0.275 ratio (best is 3.64×), iron has the largest absolute headroom (0.725) of any map by a factor of 2.5 over the next worst.

Compared to the rest: closest to orz in spirit (game terrain with sparse obstacles) but **5× larger** in free-cell count and **5.5× more agents**. The structural decomposition that helps orz (zones + chokepoints) may not exist clearly here — need to verify via preprocessing.

## Fixture

One local instance, `iron-example_10000.json`:

| Field | Value |
|---|---|
| `mapFile` | `maps/scene_mp_2p_01.map` |
| `agentFile` | `agents/iron-example_10000.agents` |
| `taskFile` | `tasks/iron-example_10000.tasks` |
| `teamSize` | 10,000 |
| `numTasksReveal` | 1.0 |
| `agentCounter` | 3 |
| `agentSize` | 1.0 |
| `delayConfig` | `bernoulli` event, `uniform` duration, `pDelay=0.001`, `minDelay=15`, `maxDelay=40` |

**Agents:** 10,000 (file lists 10,000 unique start cells).
**Tasks:** 25,000 total, **all 2-errand** (per `runs/per_map_analysis.md`).
**numTasksReveal = 1.0** (the only map with this value — every other map is 1.5; means tasks reveal at exactly the rate they're consumed, no buffer).
**First-errand frequency tail:** flat (top hotspot frequency = 3 at cell `765872 = (425, 872)`); 2.2M free cells absorb 25,000 task pickups → density ≈ 0.011 tasks per free cell. **Sparsest task density of any map.**

## Leaderboard score (submission #3, `fc0a449`, 2026-04-25)

One evaluator fixture:

| Instance | Tasks | Our score | Best is X× ours |
|---|---:|---:|---:|
| iron | 15,358 | **0.275** | **3.64×** |

Contribution to the 6.969 total: 0.275 / 1.000 (27.5%). **The lowest-scoring map by a wide margin.** Maximum absolute headroom: 0.725. **The highest-leverage improvement opportunity on the entire leaderboard.**
