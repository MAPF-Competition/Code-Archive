# maze — submission history

| Submission | Commit | Score (maze-A) | Score (maze-B) | Combined | Δ-from-prior | Notes |
|---|---|---:|---:|---:|---:|---|
| #3 | `fc0a449` | 0.473 | 0.558 | 1.031 | — | Receipt-biased TaskScheduler did NOT fire on maze (no E/S markers). Default PIBT only. |

## Submission #3 analysis (commit `fc0a449`)

- **Best is 2.11× ours on maze-A (78 tasks)** and **1.79× on maze-B (126 tasks)**.
- Score gap is the largest of any non-warehouse map *in percentage terms* (after iron).
- TaskScheduler fell back to default greedy because `closure_receipt::build_receipt_for_problem` matched on E/S markers and produced a degenerate receipt (`pipelines.len() == 0`).
- A6 (per-map receipt generalization) is the immediate fix — `AgentToTaskHotspot` strategy lights up on maze.

