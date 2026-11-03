# iter9 — DHM coverage (budget_ms) on fulfill (WAIT) — NOT a lever; DHM dimension space EXHAUSTED

**Date:** 2026-06-26. EPIBTX(3) STEP, GG=ENABLE, 10k, p4×t16, WAIT default.
`--env-sweep LORR_EPIBTX_DIJKSTRA_BUDGET_MS=40,80,160`. budget_ms caps the per-recompute deadline →
higher = more goal-rows built per pass = better DHM coverage (default 40ms covers only ~3% of fulfill's
~1180 targets/pass).

## Results (finished tasks)

| budget_ms | fulfill-A (10000) | fulfill-B (5000) |
|---|---|---|
| **40 (default)** | **20642** | **30621** |
| 80 | 20574 | 30510 |
| 160 | 20633 | 30466 |

## Finding — coverage is NOT a lever; default 40 optimal
fulfill-A: flat (±0.3%). fulfill-B: monotonic slight decline (−0.4%, −0.5%). Raising budget does NOT help:
the recompute is AMORTIZED (recompute_every=5 + importance×staleness priority) → high-traffic goals get
covered within a few boundaries anyway; the long tail of rare goals (few agents) doesn't matter. Higher
budget just STEALS solve time (on fulfill-B's tight 900ms plan budget, 160ms = 18% steal → −0.5%). Default
budget=40 is optimal.

## ★★ CAMPAIGN EXHAUSTIVELY COMPLETE — every DHM dimension tested
| dimension | knob | verdict |
|---|---|---|
| **signal (what to penalize)** | **stuck_signal_mode** | **WAIT = THE WIN (+2.4/1.5% EPIBTX3, +0.8/1.3% LNS), SHIPPED** |
| magnitude | dijkstra_lambda | saturated (plateau [3,6]) |
| temporal shape | stuck_decay / decay_mode | saturated (0.99 optimal) |
| spatial shape | stuck_spread_mode | optimal at default cheby(2) |
| weighting | stuck_streak_scale | negative |
| clamp | dijkstra_penalty_cap | no-op (max pen 24) |
| reward | obj_path_progress | negative (antagonist) |
| **coverage** | **dijkstra_budget_ms / recompute** | **flat/negative (amortized)** |
| generalization | (dense/random) | neutral, no regression |

**DHM on fulfill is FULLY TUNED.** The single lever is WHAT the heatmap measures (penalize genuine
WAIT-jams). Magnitude, both shapes, weighting, reward, coverage — all saturated/negative/optimal. 9 benches
+ idea workflow. No remaining in-scope DHM lever; further fulfill-throughput gains would need a DIFFERENT
subsystem (scheduler / executor / guidance) or a structurally new congestion mechanism. PR #9 [Submit].
