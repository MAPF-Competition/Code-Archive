# autoresearch iter1 — lens: fulfill-C STEP gap, cheap map-agnostic levers

Code-anchored review of the STEP prediction collapse on fulfill-C and the existing
runtime gates. Source of truth = code I read in `executor_dispatch.cpp` +
benchmarked results in `loop_ideas/fulfill_c/iter2,3,6`.

## What the gates actually do (verified in code)

- `step_sync_resolve_div_threshold()` (`executor_dispatch.cpp:1928`) +
  `step_sync_resolve_rej_threshold()` (`:1949`) + `step_sync_smallmap_threshold()`
  (`:1967`) are read once from env, default `-1` (off → byte-identical flagship).
- Applied at `:3411-3479`. On a boundary, if divergence-fraction (Gate 1, `:3439`),
  reject-fraction (Gate 2, `:3446`, via `predict_resolve_external`), or small-map
  (Gate 3, `:3421`) trips, the worker horizon is DROPPED and the plan is recomputed
  **synchronously on actual state** via `next_command_micro_planner` (`:3475`, the
  same proven SYNC path as cold-start). Otherwise the cheap async horizon is applied.
- `step_boundary_period(action_cost)` (`:2914`) reads `LORR_STEP_PERIOD`; default 0
  → `max(1, action_cost)`. It is now **fully coherent** (iter6 rewire): consume
  boundary (`:3196`), launch gate (`:4299`), predict depth (`:3014` arg), worker
  budget (`:2961`), and wait_until (`:3316`) all use it.

## Decisive measured outcome — gates FAIL, period works (do not re-litigate)

From `iter2_results.md` / `iter3_results_decomposition.md` (fulfill-C, 10k ticks,
EPIBTX/STEP flagship, same binary):

| config | finished | vs baseline 4399 | vs SYNC 8689 |
|---|---:|---:|---:|
| STEP baseline | 4399 | — | 51% |
| **SYNC_STEP (ceiling)** | **8689** | +97.5% | — |
| RESOLVE_DIV=25 | 5591 | +27% | 64% |
| RESOLVE_DIV=35 | 3662 | **−17%** | — |
| RESOLVE_REJ=0 (fires every boundary) | 5957 | +35% | 69% |
| RESOLVE_REJ=30 | 4294 | −2% | — |
| **STEP_PERIOD=2** | **6421** | **+44.7%** | 74% |
| **STEP_PERIOD=1** | **8326** | **+87.6%** | 96% |

**The DIV/REJ gates are a confirmed dead-end**: even REJ=0 (resolve on *every*
boundary) caps at 5957, not 8689 — the per-boundary async machinery overhead (poll +
O(N) predict_resolve over 10000 agents + worker launch + discarded solve) plus
intermittent mixing of sync/async boundaries beats it down. Tuning any
threshold is wasted effort.

**`LORR_STEP_PERIOD` is the only lever that closes the gap** and it is fully wired
and map-agnostic (a single scalar, no `if(map)`, no per-map dispatch). period=1
drops divergence 36%→1.08%, recovers 96% of SYNC throughput while staying async.

## Why period works where iter3 predicted it wouldn't

iter3 (`iter3_step_period_analysis.md:160-167`) argued period<action_cost "cannot
help" because 66% of divergence is mid-primitive and a re-plan at tick 5 of a
10-tick primitive is ignored. **iter6 empirically refuted this**: period=2 gave
+44.7%. The mechanism iter3 missed: the predictor rolls only `boundary_period` ticks
(`:2710` `for t<action_cost` where the arg = boundary_period), so a short period
makes the *predicted launch state* close to actual → the worker plans from a
near-correct picture, collapsing the 57-64% mid-primitive divergence at the *source*
(launch), not by interrupting primitives at consume.

## The shippability question for period=2 (the real risk)

`LORR_STEP_PERIOD` default = action_cost, which is **per-map**: 10 on
fulfill-C/maze-A/room-B, 5 on fulfill-A, 3 on orz/iron/bos/fulfill-B/rand. A global
`LORR_STEP_PERIOD=2` therefore:
- fulfill-C/maze-A/room-B: 10→2 (5× more replans) — the big win.
- fulfill-A: 5→2; orz/iron/bos/fulfill-B/rand: 3→2 — modest increase.

Two regression vectors on large/heavy maps (action_cost=3, window_size 6-11):
1. **Worker budget** = `period×action_time−20` = `2×100−20 = 180ms` (`:2961`),
   independent of the map's plan_budget (action_time is the constant 100ms move
   limit, `CompetitionSystem.cpp:298`). Baseline period=3 already gives only 280ms.
   orz/fulfill-A EPIBTX solve is heavy (window_size=11) — at 180ms it may not finish
   → stale staged.
2. **Dead-tick cost**: on a boundary tick main blocks in `wait_until` up to
   `period×action_time−5` (`:3316`) > the 100ms move limit → `move_all_wait(1)` burns
   a tick. period=2 makes boundaries 1.5× more frequent on ac=3 maps than baseline.
   (period=1 on fulfill-C measured dead~0, but ac=3 heavy maps differ.)

period=2 is **NOT proven shippable** — it has never been measured on
dense/iron/orz/bos/fulfill-A. The same A/B gap as wholesale SYNC_STEP applies in
principle (SYNC_STEP was −8% on fulfill-A, −5.5% on bos, iter1). It is, however, far
less aggressive than period=1 and the single cheapest principled experiment.

## Findings (ranked) — see StructuredOutput for full detail

1. **[idea, conf 7] Benchmark `LORR_STEP_PERIOD=2` global A/B** on
   dense+iron+orz+bos+fulfill-A/B/C. The lever is already wired, map-agnostic,
   reversible (unset = byte-identical). +44.7% on fulfill-C is the prize; the only
   open question is large-map budget regression (vectors above). This is THE cheapest
   principled experiment and the missing data point. Cannot be flag-default-on until
   measured.
2. **[idea, conf 6] If period=2 regresses heavy maps, decouple worker-budget from
   period**: keep `boundary_period=2` for replan frequency but cap the worker budget
   at `min(action_cost, K)×action_time` or the map's real plan_budget, so orz/fulfill-A
   get their full solve time while still replanning every 2 ticks. Map-agnostic
   (driven by action_cost which the harness sets, not by map name).
3. **[idea, conf 5] Runtime-adaptive period via hysteresis** (sticky, not
   per-boundary): measure rolling divergence (already computed at `:3229`); when it
   exceeds a threshold for several consecutive boundaries, *latch* period to 1-2 and
   stay there (un-latch only after sustained low divergence). This avoids the
   per-boundary sync/async thrashing that killed DIV/REJ — it changes the *steady-state
   regime*, not individual boundaries. Map-agnostic scalar. Higher risk/effort;
   measure period=2 first.
4. **[idea, conf 4] DIV/REJ gates are a dead-end — stop tuning them** and consider
   documenting/retiring the thresholds; they were measured (iter2/3) and cap at 5957
   well below SYNC 8689 due to overhead + intermittent firing.

## Not re-proposed (known dead-ends)
zero-predict (iter7, −38% dense), global period=1 (risky on large, iter6 open),
warm-start/op_inherit (shipped), DIV/REJ threshold tuning (iter2/3 fail), wholesale
STEP→SYNC_STEP (iter1, −8% A / −5.5% bos), per-map mode dispatch (forbidden).
