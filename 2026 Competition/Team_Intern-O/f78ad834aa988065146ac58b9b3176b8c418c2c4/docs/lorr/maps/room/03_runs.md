# room — submission history

| Submission | Commit | Score (room-A) | Score (room-B) | Combined | Δ-from-prior | Notes |
|---|---|---:|---:|---:|---:|---|
| #3 | `fc0a449` | 0.482 | 0.740 | 1.222 | — | Receipt-biased TaskScheduler did NOT fire on room (no E/S markers). Default PIBT only. |

## Submission #3 analysis (commit `fc0a449`)

- **room-A is task-count noise** (2 tasks). Score 0.482 is "best did 1 more than us, that's 100% delta on a 2-task instance".
- **room-B at 0.740** is the *real* signal: 467 tasks, 1.35× from best. Plenty of room.
- TaskScheduler fell back to default greedy (no E/S markers, A6 pre-flight).
- A6's `AgentToTaskHotspot` strategy will light up here; room-aware refinement (per `02_strategy.md`) is the next iteration.

