# DHM fulfill — ranked experiment queue (from idea-gen workflow wf_de86f852, 2026-06-26)

21 ideas, 3 lenses, reviewer-verified vs code. Flag names confirmed in config.cpp.
**SYNTAX FIX:** reviewer wrote `={a,b,c}` (brace) — WRONG for shell/benchmark.py. Correct is
`--env-sweep 'KEY=a,b,c'` (quoted, comma). All commands below corrected.

**Anchoring:** hold λ at the iter1A winner (default 6 unless curve says otherwise). Vehicle fixed:
`--scenarios fulfill-A fulfill-B --planners 'EPIBTX(3)' --schedulers TOPK_HUNGARIAN_GREEDY
--guidances ENABLE --steps 10000 --parallel 4 --threads 16 --build-jobs 64`, prefix `PULL_JSON=0`.
Benches are SERIAL (one build dir) → batch to minimize total cells, avoid cartesian blowup.

## Batched plan (run after iter1A, in priority order)

### iter1B-signal — "за что штрафовать" (6 cells)
`--env-sweep 'LORR_EPIBTX_STUCK_SIGNAL_MODE=1,0,2'`
(1 PRESENCE default / 0 WAIT / 2 MOVEMENT). Exp 8 (score 6) + Exp 9 (5) + baseline. MOVEMENT
filters parked-station agents; WAIT = stuck≥streak only. executor_dispatch.cpp:695-733.

### iter1B-decay — "функция затухания" (top, score 7.5; ~14 cells, split if needed)
MULT first: `--env-sweep 'LORR_EPIBTX_STUCK_DECAY=0.90,0.95,0.99,0.997'`  (4×2=8)
then LINEAR if decay matters: add `--env-sweep 'LORR_EPIBTX_STUCK_DECAY_MODE=1'` over
`'LORR_EPIBTX_STUCK_DECAY=0.90,0.95,0.99'` (3×2=6). Halflife now ~69 ticks @0.99; sweep targets
faster forget for stable warehouse hotspots. movement_heatmap.cpp:20-44.

### iter1B-shaping — "разные константы" (penalty formula)
- cap (score 7): `--env-sweep 'LORR_EPIBTX_DIJKSTRA_PENALTY_CAP=0,50,100,200'` (4×2=8)
- scale (6.5): `--env-sweep 'LORR_EPIBTX_DIJKSTRA_SCALE=4,6,8,10'` (4×2=8)
- threshold (untested): `--env-sweep 'LORR_EPIBTX_DIJKSTRA_THRESHOLD=0,0.1,0.2,0.3'` (4×2=8)
  NB MAXNORM by field_max → threshold gates low-heat cells; cap clamps station spikes that
  deflate the gradient. dynamic_heuristic_matrix.cpp:245-262.

### iter2-reward — "поощрять, не только штрафовать" (existing knobs, no code)
- obj_path_progress on warehouse (score 6.5, user's "шёл прямо к цели"):
  `--env-sweep 'LORR_EPIBTX_OBJ_PATH_PROGRESS_RANDOM_ONLY=false' --env-sweep 'LORR_EPIBTX_OBJ_PATH_PROGRESS_LAMBDA=0.5,1.0,2.0'`
- tflow follow reward (needs service): `LORR_EPIBTX_TFLOW_FOLLOW=true` +
  `LORR_EPIBTX_TFLOW_REWARD_LAMBDA=...` (check compute cost/setup first).
- obj_arrive_bonus, obj_follow_lambda — secondary.

### iter1B-coverage (orthogonal, score 6.5/5.5)
- recompute_every: `--env-sweep 'LORR_EPIBTX_DIJKSTRA_RECOMPUTE_EVERY=3,5'`
- recompute_after_solve: `--env-sweep 'LORR_EPIBTX_DIJKSTRA_RECOMPUTE_AFTER_SOLVE=true'`
- apply_mode EXCESS: `--env-sweep 'LORR_EPIBTX_DIJKSTRA_APPLY_MODE=1' --env-sweep 'LORR_EPIBTX_DIJKSTRA_EXCESS_LAMBDA=0.5'`

## Deferred (code, iter2+)
- **Percentile/robust normalization** (Exp 17/21): replace `field_max=read_max()` with a robust
  percentile in dynamic_heuristic_matrix.cpp:245 (~30 lines) — IF iter1 shows a single hot parked
  station crushes the gradient (cap sweep is the cheap proxy test first). default-off.
- **Signed flow signal** (idea D pure form): new signal_mode that penalizes WAIT and discounts
  MOVEMENT, penalty floored at 0 (Dijkstra-safe). Only if env reward-knobs underdeliver.

## Dropped (dup / already-tried): partition-DHM, scheduler-DHM, anticipatory-combined,
static-congestion-HM, directional-ablation, plain λ-sweep (=iter1A). Full reviewer output:
tasks/w3k2ct3i2.output.
