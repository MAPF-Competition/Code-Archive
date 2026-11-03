# depth_lns_fulfill

EPIBTX_LNS fulfill depth-sweep (2026-06-26, planning-5). STEP, 10k ticks, p4×t16, real pDelay,
PULL_JSON=0. Closes the Task A gap (LNS fulfill depth — prior had only cited 2026-06-25).

Result: fulfill-A d3 best (22931); d4 -11.9% (20203), d5 -24.7% (17275) — depth hurts monotonically
(budget-bound: deeper base starves LNS sweeps). fulfill-B flat (35166/35325/35579). Best = d3.
Reproduces 2026-06-25 (fulfill-A d4 -12.5%) within 0.6%.

Analysis: ../../solution/readme/planners/epibt_depth_research_2026-06-26.md

Command:
--scenarios fulfill-A fulfill-B --planners EPIBTX_LNS --threads 16 --parallel 4 --env-sweep LORR_EPIBT_DEPTH=3,4,5
