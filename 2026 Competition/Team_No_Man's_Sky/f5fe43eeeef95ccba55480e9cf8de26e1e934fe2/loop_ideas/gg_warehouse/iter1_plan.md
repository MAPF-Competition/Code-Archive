# GG warehouse iter1 — col_sections lane-granularity sweep on fulfill (never-swept lever)

**Date:** 2026-06-27. Run from `scheduling-14` (regret default-off = inert → flagship binary; baseline cell
cols=6 confirms). **Pure env-sweep, NO code change.**

## Context — why this lever
fulfill-throughput campaign: DHM exhausted (env iter1-9 + code iter10, PR#10 [neg]), scheduler regret
within-noise (iter11, PR#11 [neg]). 3 grounded scouts → combined-flagship near-exhausted; remaining EV =
GG-highway (literature's top warehouse lever, "barely touched"). **Found:** `GraphGuidance::set_warehouse()`
(graph_guidance.cpp:133) is ALREADY fully env-parametrized — `LORR_GG_WAREHOUSE_{PENALTY,OK,ROW_SECTIONS,
COL_SECTIONS}` (:181-184) + 12 profiles (:139-178). Flagship default = profile 0: penalty=90, ok=20,
row_sections=1, **col_sections=6**. **grep confirms ZERO records of any GG_WAREHOUSE sweep** in
loop_ideas/readme/baselines → genuinely never tested. (Scout 3 wrongly said params "not env-exposed" — the
code has the env knobs; the real gap is they were never SWEPT.)

GG is the single biggest warehouse multiplier (historically ~30 vs ~10 throughput with/without). col_sections
= number of alternating-direction vertical flow lanes across the warehouse cols (~500 wide → 6 sections ≈ 83
cols each). Hard-coded 6 may be mis-tuned. Cheapest possible high-impact lever.

## Test — col_sections sweep, fulfill-A/B
```
PULL_JSON=0 ./scripts/run_remote.sh --scenarios fulfill-A fulfill-B --planners 'EPIBTX(3)' \
  --schedulers TOPK_HUNGARIAN_GREEDY --guidances ENABLE --steps 10000 \
  --parallel 4 --threads 16 --build-jobs 64 \
  --env-sweep 'LORR_GG_WAREHOUSE_COL_SECTIONS=2,4,6,8'
```
GG ENABLE (flagship) → set_warehouse runs → col_sections env applies. cols=6 = same-run baseline (must match
known fulfill baseline ~20565/30540 → confirms regret-code inert + sweep wired). Acceptance: delta vs cols=6
must clear ~1-3% fulfill noise to be a win. If a direction trends up (finer 8 or coarser 4), extend the sweep
(10/12 or 3/5) to find the peak. If flat → col_sections tuned at 6, GG-highway-proper (one-way redesign) is
the high-effort next step.

## Why this is the right next cut (vs full GG-highway redesign)
The high-effort GG-highway (paired one-way corridors, ELTE-style) is premature: first cheaply sweep the
EXISTING parametrized snake-grid. If the hard-coded col_sections/penalty are suboptimal, a 1-line default
change captures it. Only if the snake is tuned does the structural redesign become justified. Disciplined:
cheap env-sweep before high-effort refactor.
