# iter1B-signal results — what to penalize (STUCK_SIGNAL_MODE) on fulfill

**Date:** 2026-06-26. Vehicle: EPIBTX(3) STEP, TOPK_HUNGARIAN_GREEDY, GG=ENABLE, 10k, real pDelay,
p4×t16, λ=6 (default). `--env-sweep LORR_EPIBTX_STUCK_SIGNAL_MODE=1,0,2`. Source out_*.json.
What the collector accumulates into the heatmap that feeds the DHM (executor_dispatch.cpp:695-733):
- 1 PRESENCE (default): every active agent heats its cell.
- 0 WAIT: only agents that executed WAIT (loc+ori+counter unchanged) — genuine stuck.
- 2 MOVEMENT: only agents that moved this tick.

## Results (finished tasks)

| signal_mode | fulfill-A (10000) | Δ vs PRESENCE | fulfill-B (5000) | Δ vs PRESENCE |
|---|---|---|---|---|
| 2 MOVEMENT | 18916 | **−6.0%** | 29747 | **−1.3%** |
| 1 PRESENCE (default) | 20122 | — | 30129 | — |
| **0 WAIT** | **20529** | **+2.0%** | **30486** | **+1.2%** |

(PRESENCE baseline 20122/30129 ≈ iter1A λ6 20038/30017, +0.4% noise → validates run.)

## Finding
**Clean monotonic ordering WAIT > PRESENCE > MOVEMENT on BOTH maps.** Random noise (BACKGROUND
nondeterminism, ~1-3%) would scramble the ordering — the perfect consistency means this is real signal.
- **WAIT (+1.2-2.0%):** targets cells with GENUINE jams (agents actually stuck), not transient
  presence. Sharper congestion field → DHM routes around real bottlenecks, not crowds.
- **MOVEMENT (−1.3..−6.0%, regression):** penalizes cells where agents successfully MOVE — i.e. the
  healthy flow corridors. Counterproductive: pushes agents AWAY from working routes. Reviewer's
  "filter parked agents" hypothesis is WRONG; the opposite is true.
- PRESENCE (current default) is the middle: dilutes the jam signal with flowing agents.

## Verdict & next
**WAIT (signal_mode=0) is a candidate improvement (+1.2-2.0%, consistent).** Anchor subsequent sweeps
on WAIT. The decay=0.99 cell in iter1B-decay (running) is a 3rd WAIT rep → ongoing confirmation. Final
cumulative gain to be confirmed by a 2-run A/B (best-WAIT-config vs PRESENCE-default) before shipping.
WAIT has sub-knobs to explore: `stuck_streak_scale`/`stuck_streak_cap` (amplify consecutive waits),
`stuck_threshold`. Idea D ("reward good traversal") note: MOVEMENT-as-penalty fails, which suggests a
MOVEMENT-as-REWARD (discount good-flow cells) is the right sign — but Dijkstra forbids negative edges,
so test via op-level reward knobs (obj_path_progress / tflow_reward), iter2.
