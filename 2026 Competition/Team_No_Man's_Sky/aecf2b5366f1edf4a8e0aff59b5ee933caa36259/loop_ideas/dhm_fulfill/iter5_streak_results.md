# iter5 — WAIT streak_scale on fulfill — NEGATIVE (WAIT default streak=0 optimal)

**Date:** 2026-06-26. Vehicle: EPIBTX(3) STEP, TOPK_HUNGARIAN_GREEDY, GG=ENABLE, 10k, p4×t16, WAIT
(new default signal_mode=0). `--env-sweep LORR_EPIBTX_STUCK_STREAK_SCALE=0,0.5,1.0`. streak_scale
(executor_dispatch.cpp:716-724) amplifies a cell's heat for CONSECUTIVE waits: weight·(1+scale·min(streak-1,cap)).

## Results (finished tasks)

| streak_scale | fulfill-A (10000) | Δ | fulfill-B (5000) | Δ |
|---|---|---|---|---|
| **0 (off, default WAIT)** | **20703** | — | **30632** | — |
| 0.5 | 20465 | −1.1% | 30475 | −0.5% |
| 1.0 | 20327 | −1.8% | 30374 | −0.8% |

## Finding — streak HURTS, WAIT(streak=0) is optimal
Monotonic regression on both maps. Amplifying persistent-wait cells OVER-CONCENTRATES the heatmap on a
few super-stuck spots (e.g. a permanently-blocked cell); under MAXNORM (penalty/field_max) that single
peak inflates field_max and CRUSHES the gradient on the moderate jams — losing the broad congestion map.
Uniform WAIT weight (streak=0) gives a better-distributed jam field. → no refinement; WAIT default optimal.

## Campaign closure — DHM tuning-knob space EXHAUSTED
| knob | verdict |
|---|---|
| **signal_mode** | **WAIT = WIN (+1.3-3% warehouse), SHIPPED** (default 1→0) |
| λ (dijkstra_lambda) | saturated (plateau [3,6]) |
| decay (stuck_decay) | saturated (0.99 optimal) |
| streak (stuck_streak_scale) | NEGATIVE (−0.5..−1.8%) |
| penalty_cap | no-op (max penalty = λ·scale = 24) |
| reward (obj_path_progress) | NEGATIVE (−4..−16%, antagonist to DHM) |
| spatial-spread (stuck_spread_mode) | **already ON** — default = 2u (cheby), NOT 0 (memory was stale) |

NB: cheby-spread (mode 2) is the COMPILED DEFAULT (config.hpp:1767), so all iter1-5 runs already had it on;
the WAIT win is measured on top of it. iter6 sweeps spread_mode {0,2,4} (ortho / cheby-default / BFS-
geodesic) to check if the dense-tuned cheby is also optimal for warehouse geometry — last DHM-fulfill knob.
