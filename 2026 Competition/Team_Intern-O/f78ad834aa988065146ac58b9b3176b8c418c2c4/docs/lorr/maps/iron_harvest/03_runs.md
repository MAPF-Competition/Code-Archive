# iron_harvest — submission history

| Submission | Commit | Score (iron) | Δ-from-prior | Notes |
|---|---|---:|---:|---|
| #3 | `fc0a449` | 0.275 | — | Receipt-biased TaskScheduler did NOT fire on iron (no E/S markers). Default PIBT only. **Lowest score on the leaderboard.** |

## Submission #3 analysis (commit `fc0a449`)

- **Best is 3.64× ours** — the largest gap of any map by a factor of 1.7 over the next-worst (maze-A at 2.11×).
- TaskScheduler fell back to default greedy (no E/S markers, A6 pre-flight).
- **iron is the single highest-leverage opportunity on the entire leaderboard.** Per A7 (deferred audit item), this map deserves dedicated investigation if A6 alone doesn't lift it above 0.5.
- Per `docs/lorr/runs/per_map_analysis.md`: "Iron has 10,000 agents on 2.2M free cells. Default PIBT does single-target greedy A* with collision-avoidance, which scales poorly when agents fan out radially toward all hotspots — they cross-thread and stall each other. A receipt with up to 10,000 vertex-disjoint agent-start → hotspot paths gives every agent a 'home pipeline' that does not cross any other agent's preferred lane."
- The framework predicts (per `docs/anchors/07_negation_action_anchor.md` §17 + LB.5): once a pipeline scaffold lights up, the action algebra factors per-pipeline and the substrate becomes tractable. Without it, iron's 9 × 10^11-indicator substrate is unmanageable.

