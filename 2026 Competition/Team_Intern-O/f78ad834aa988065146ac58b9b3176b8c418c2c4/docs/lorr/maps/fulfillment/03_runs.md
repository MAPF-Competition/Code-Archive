# fulfillment — submission history

| Submission | Commit | A | B | C | Combined | Δ-from-prior | Notes |
|---|---|---:|---:|---:|---:|---:|---|
| #2 | `f7257db` | ~0.76 | ~0.68 | ~0.60 | ~2.04 | — | Default PIBT only (estimated baseline). |
| #3 | `fc0a449` | 0.775 | 0.692 | 0.612 | 2.079 | +0.04 | OPOCH-derived TaskScheduler with `EmitterToService` receipt fired here. **First OPOCH win on the leaderboard.** |

## Submission #3 analysis (commit `fc0a449`)

- The **only** map family where the OPOCH receipt fired in submission #3 — `EmitterToService` triggered on the 352 emitter cells.
- Combined +0.04 over baseline matches the leaderboard's overall +0.028 contribution; fulfillment is doing all the heavy lifting in submission #3.
- Trend A → C (decreasing scores with increasing tasks) suggests our scheduler scales poorly: at 19,973 tasks (B) and especially at 5,195 tasks with high agent-density (C), the receipt assignment falls behind virtual-best.
- Per `docs/anchors/07_negation_action_anchor.md` LB.5, the +0.028 is "the parity contribution of a single `g_{S_warehouse}` move on the leaderboard's combined-score Walsh support". Closing per-map receipts adds more `g_{S_map}` moves; closing the substrate (A2.2) replaces the partial moves with the optimum.

