# random — submission history

| Submission | Commit | Score (rand-A) | Δ-from-prior | Notes |
|---|---|---:|---:|---|
| #3 | `fc0a449` | 0.763 | — | Receipt-biased TaskScheduler did NOT fire on random (no E/S markers). Default PIBT only. |

## Submission #3 analysis (commit `fc0a449`)

- **rand-A at 0.763** is already in the top half of our scores. Best is 1.31× — moderate improvement margin.
- TaskScheduler fell back to default greedy (no E/S markers, A6 pre-flight).
- Random is the **least-structured** map; A6 alone is expected to give a small bump (~0.04).
- The biggest lift here will come from A2.2 (full substrate solve) — random is exactly the regime where Dantzig-Wolfe master/pricing dominates because there's no structural shortcut.

