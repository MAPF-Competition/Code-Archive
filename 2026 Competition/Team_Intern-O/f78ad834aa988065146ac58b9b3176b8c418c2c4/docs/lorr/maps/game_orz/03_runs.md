# game_orz — submission history

| Submission | Commit | Score (orz) | Δ-from-prior | Notes |
|---|---|---:|---:|---|
| #3 | `fc0a449` | 0.776 | — | Receipt-biased TaskScheduler did NOT fire on orz (no E/S markers). Default PIBT only. |

## Submission #3 analysis (commit `fc0a449`)

- **Best is 1.29× ours** — moderate gap, similar to fulfill-A.
- TaskScheduler fell back to default greedy (no E/S markers, A6 pre-flight).
- A6 should produce a small bump; the largest leverage is A9 (chokepoint-aware planner) — orz has more pronounced chokepoints than city, so the lift here should exceed city's projection.

