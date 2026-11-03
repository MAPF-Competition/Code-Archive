# EPIBT depth & solve_passes — code-truth findings (2026-06-26)

Verified by reading the actual code (not docs/comments). Source of truth = code.

## Flagship defaults (config.hpp kDefaults — VERIFIED, corrects stale notes)
- `planner.type` = **EPIBTX_LNS** (config.hpp:1498). ⚠ `BENCHMARK_BASELINES.md:48` claims
  default = `EPIBTX` — **STALE**. Code says EPIBTX_LNS (matches step_sync_depth_matrix_2026-06-25).
- `planner.mode` = **STEP** (config.hpp:1523).
- `planner.epibt.depth` = **3**, `.revisit` = 10 (config.hpp:1528-1529).
- `planner.epibtx.solve_passes` = **4** (config.hpp:1746). ⚠ The FIELD doc-comment at
  config.hpp:730 says "1 (default) — single-pass" — **STALE/WRONG**. The initializer (1746)
  and its own comment (1736-1745, "⬆ 2→4 (2026-06-14)") confirm default = **4**.
- `planner.epibtx.op_inherit` = **true** (config.hpp:1756).
- scheduler TOPK_HUNGARIAN_GREEDY·BACKGROUND, executor PRIORITY_TPG, guidance ENABLE.

## Depth lever
- env `LORR_EPIBT_DEPTH` → `cfg.planner.epibt.depth` (config.cpp:253), applied
  UNCONDITIONALLY (independent of planner flag). CSV "planner type" column encodes it as
  `EPIBTX(N)` / `EPIBTX_LNS(N)` where N = depth → `scripts/epibtx_depth_sweep.py` filters on it.

## solve_passes mechanics (Task B — code trace)

### EPIBTX (non-LNS) persistent path — `epibtx_persistent_round`, planner_dispatch.cpp:799-817
```
EPIBTX::solve();                       // pass 1 (with op_inherit warm-start bias active)
if (op_inherit) recompute_objective_unbiased();   // strip bias, recompute clean score (keeps desires)
max_passes = solve_passes;             // default 4
if (op_inherit && max_passes < 2) max_passes = 2;  // <-- FLOOR: solve_passes=1 becomes 2
for (pass=1; pass<max_passes; pass++) {
    EPIBTX::solve();
    if (cur_score <= prev_score + 1e-9) break;     // score-gated early-stop
    prev_score = cur_score;
}
```
- **Default (solve_passes=4, op_inherit=true):** up to 4 passes, score-gated (often early-stops
  at 2 on converged simple/tunnel; uses more on under-converged dense).
- **`LORR_EPIBTX_SOLVE_PASSES=1` alone does NOT give a true single pass** — the op_inherit floor
  forces max_passes=2 (pass1 + 1 gated extra). To get a genuine single pass we must bypass the floor.
- Routed only for STEP/SYNC_STEP (`persistent_=true`, planner_dispatch.cpp:895). PlannerMode::DEFAULT
  uses fresh-solver single solve() (planner_dispatch.cpp:902-903) — not this loop.

### EPIBTX_LNS path — `EPIBTX_LNS::solve()`, epibtx_lns.cpp:292-395
```
EPIBTX::solve();                       // baseline pass 1
if (lns_double_base()) EPIBTX::solve();// baseline pass 2 — env LORR_LNS_DOUBLE_BASE, default OFF
if (op_inherit && inherit_bias_active_) recompute_objective_unbiased();
// ... LNS destroy/repair sweep loop until budget (lns_sweeps_), budget-bound ...
```
- **`solve_passes` is NOT read on the LNS path at all** (planner_dispatch.cpp:794-798 just calls
  `solve(seed)`).
- **EPIBTX_LNS baseline is ALREADY single-pass by default** (`lns_double_base()` reads
  `LORR_LNS_DOUBLE_BASE`, default false → exactly ONE `EPIBTX::solve()` baseline + LNS sweeps).
- ⚠ Task-B premise "LNS does multi baseline passes" is INCORRECT per code. The only baseline-pass
  lever for LNS is `LORR_LNS_DOUBLE_BASE` (0=single default, 1=double). So the meaningful LNS
  experiment is single (default) vs DOUBLE baseline — measure if more baseline helps/hurts.

## Task B implementation plan (branch planning-6)
True single-pass for EPIBTX needs to honor solve_passes=1 despite the op_inherit floor.
Cleanest reversible (default byte-identical, since default solve_passes=4 ≥ 2 never hits floor):
add `bool single_pass` (default false), env `LORR_EPIBTX_SINGLE_PASS`. In the EPIBTX case:
```
const bool single_pass = get_config().planner.epibtx.single_pass;
uint32_t max_passes = get_config().planner.epibtx.solve_passes;
if (single_pass) {
    max_passes = 1;                                   // exactly pass 1 + recompute, skip loop
} else if (op_inherit && max_passes < 2) {
    max_passes = 2;
}
```
- Edits: config.hpp (field decl after solve_passes:737 + initializer after :1746); config.cpp
  (env parse after :335 + LOG line :549); planner_dispatch.cpp:804-807.
- single_pass affects ONLY plain EPIBTX (LNS path doesn't use this loop).

## Task B test matrix
- EPIBTX single-pass:  `--planners EPIBTX     --env-sweep LORR_EPIBTX_SINGLE_PASS=0,1`
- LNS baseline-pass:   `--planners EPIBTX_LNS --env-sweep LORR_LNS_DOUBLE_BASE=0,1`  (0=single default)
Metric focus: `planner.epibtx.solve_ms_avg` (speed), `finished` (throughput), recursion_avg,
lns_sweeps_avg (does LNS get MORE sweeps when baseline is cheaper?), planner.wait_share.
