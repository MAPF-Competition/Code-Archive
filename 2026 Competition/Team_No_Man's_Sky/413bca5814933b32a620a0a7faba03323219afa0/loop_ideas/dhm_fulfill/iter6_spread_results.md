# iter6 — spread_mode on fulfill (WAIT) — cheby(2) default optimal, not a lever

**Date:** 2026-06-26. Vehicle: EPIBTX(3) STEP, TOPK_HUNGARIAN_GREEDY, GG=ENABLE, 10k, p4×t16, WAIT.
`--env-sweep LORR_EPIBTX_STUCK_SPREAD_MODE=0,2,4`. spread = how the WAIT-jam heat diffuses to neighbor
cells (collector emit, executor_dispatch.cpp:558): 0 ortho-min, 2 cheby 8-connected (DEFAULT), 4 BFS-
geodesic (wall-respecting). NB cheby(2) is the COMPILED DEFAULT (config.hpp:1767) — memory said 0, stale.

## Results (finished tasks)

| spread_mode | fulfill-A (10000) | fulfill-B (5000) |
|---|---|---|
| 0 (ortho-min) | 20203 | 30340 |
| **2 (cheby, DEFAULT)** | **20416** | **30479** |
| 4 (BFS geodesic) | 20401 | 30303 |

## Finding
**cheby(2), the current default, is OPTIMAL on both maps.** Less spread (mode 0) hurts (−1.0% A / −0.5% B);
wall-respecting BFS (mode 4) ≈ cheby on A, slightly worse on B (−0.6%). So diffusing the sharp WAIT-jam
points into a chebyshev gradient (default) is the right shape; neither minimal-ortho nor wall-aware-BFS
improves it. → spread is already optimally set, NOT a lever.

## ★ CAMPAIGN COMPLETE — DHM fully tuned on fulfill
Every DHM knob explored:
| knob | verdict |
|---|---|
| **signal_mode** | **WAIT = THE WIN (+1.3-3%), SHIPPED (default 1→0, PR #9)** |
| λ | saturated (plateau [3,6]) |
| decay | saturated (0.99 optimal) |
| streak | negative (−0.5..−1.8%) |
| penalty_cap | no-op (max pen = λ·scale = 24) |
| reward (obj_path_progress) | negative (−4..−16%, antagonist) |
| spread_mode | optimal at default cheby(2) |

WAIT is the single lever; everything else is saturated/negative/already-optimal. Next: iter7 validates the
WAIT default change on the FLAGSHIP planner EPIBTX_LNS(4) — the submission uses LNS d4, not the research
vehicle EPIBTX(3), so confirm the default flip also helps the production planner before final submit.
