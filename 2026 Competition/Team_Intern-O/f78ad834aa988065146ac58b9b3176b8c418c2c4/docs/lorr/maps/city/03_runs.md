# city — submission history

| Submission | Commit | Score (bos) | Δ-from-prior | Notes |
|---|---|---:|---:|---|
| #3 | `fc0a449` | 0.823 | — | Receipt-biased TaskScheduler did NOT fire on city (no E/S markers). Default PIBT only. |

## Submission #3 analysis (commit `fc0a449`)

- **Best is 1.21× ours** — closest gap to leader of any map. We're at 82.3% of virtual-best.
- TaskScheduler fell back to default greedy (no E/S markers, A6 pre-flight).
- city's strong baseline suggests default PIBT handles road-network maps well — improvements need to be subtle (arterial preference) rather than structural (per-room scheduling).
- A9 (arterial-aware MAPFPlanner) is the biggest lever here.

