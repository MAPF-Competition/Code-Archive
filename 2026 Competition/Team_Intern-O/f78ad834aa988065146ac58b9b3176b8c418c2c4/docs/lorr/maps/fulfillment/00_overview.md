# fulfillment — Overview

> Per `docs/lorr/07_evaluation_environment_and_scoring.md` §1, `docs/lorr/runs/per_map_analysis.md`, and the LoRR public competition page.

## Map facts

- **Map file:** `example_problems/warehouse.domain/maps/warehouse_long_corridor_large.map`
- **Header:** `type octile`, `height 140`, `width 500`
- **Dimensions:** 140 × 500 = 70,000 cells
- **Free cells:** 38,643
- **Obstacle cells (`@`):** 31,357
- **Emitter cells (`E`):** **352** — verified by audit A2.2-receipt; matches framework §X.4
- **Service cells (`S`):** **28,144**
- **2-sweep BFS diameter (estimate):** 630
- **Free-cell density:** 55.2%

## Topology

Public-page description: a **warehouse fulfillment** map. Long horizontal corridors run east-west; vertical "shelf bays" of `@`-blocks separate the corridors; emitters (`E`) sit at corridor mouths and service stations (`S`) are scattered around the shelf-bay perimeters. The structure is **vertex-disjoint by design** — 352 emitter cells feed into 352 disjoint pipelines that each terminate at one of the 28,144 service cells.

This is the **only map with explicit E and S markers**. The `EmitterToService` strategy in `closure_receipt::extract_pipeline_endpoints` triggers on the presence of these markers — and is the reason fulfill is currently the only map where the OPOCH receipt fires.

## Map "feel"

The **archetypal MAPF benchmark**: structured pipelines, strong vertex-disjoint matching between source and sink, with throughput limited by the number of E cells (352). Default PIBT performs reasonably because the corridor structure is enforced by the geometry; OPOCH's receipt-biased scheduler outperforms because it pre-assigns each robot a home pipeline.

This is the map where the framework's core claim — "MAPF is a binary resource packet" (per `07_negation_action_anchor.md` §17) — has the cleanest concrete realization: every corridor is a vertex-disjoint resource, and the closure substrate `Σ_Π = μT_G` reduces to a flow polytope per audit A2.2-receipt.

## Fixture

One local instance, `fulfill-example_2500.json`:

| Field | Value |
|---|---|
| `mapFile` | `maps/warehouse_long_corridor_large.map` |
| `agentFile` | `agents/fulfill-example_2500.agents` |
| `taskFile` | `tasks/fulfill-example_2500.tasks` |
| `teamSize` | 2,500 |
| `numTasksReveal` | 1.5 |
| `agentCounter` | 3 |
| `agentSize` | 1.0 |
| `delayConfig` | `poisson` event, `gaussian` duration, `pDelay=0.003`, `minDelay=2`, `maxDelay=8` |

**Agents:** 2,500. **Tasks:** 22,500 total, **mixed errand counts**:
- 2-errand: 11,273 (50.1%)
- 3-errand: 11,227 (49.9%)

**First-errand frequencies:** **all top-10 first-errand cells are E cells** (frequencies 80–87) — this is the structural fingerprint of `EmitterToService`. Tasks are revealed exclusively at emitters.

## Leaderboard score (submission #3, `fc0a449`, 2026-04-25)

This map is graded as **three separate fixtures** on the live evaluator:

| Instance | Tasks | Our score | Best is X× ours |
|---|---:|---:|---:|
| fulfill-A | 9,799 | 0.775 | 1.29× |
| fulfill-B | 19,973 | 0.692 | 1.45× |
| fulfill-C | 5,195 | 0.612 | 1.63× |

Combined contribution: 2.079 / 3.000 (69.3%). The progression A → B → C trends toward worse scores as tasks increase — suggesting our receipt-biased scheduler holds at low team sizes but degrades when the agent-density per emitter rises.
