# DHM improvement on fulfill-A/B — iteration plan

**Goal:** improve DynamicHeuristicMatrix (congestion-Dijkstra) throughput on warehouse
maps fulfill-A (10000 agents) / fulfill-B (5000 agents).

**Test vehicle (fixed all iterations):** planner `EPIBTX(3)` (plain, not LNS), mode STEP
(config default), scheduler `TOPK_HUNGARIAN_GREEDY`, guidance `ENABLE` (GG — submission
default, config.hpp:2079; measure feature on top of GG, not DISABLE), 10000 ticks, real
pDelay (never `--delay disable`), `--parallel 4 --threads 16`, `PULL_JSON=0`.

**Acceptance threshold:** fulfill 1-run noise ~1-3%. A win counts only if Δfinished is
outside noise AND holds across 2 runs (report spread). Systematic, not "close".

## Code map (verified against source)
- Heatmap field + decay: `src/environment/movement_heatmap.{hpp,cpp}`.
  - `begin_commit(tick,size,decay,decay_mode)` — decay: mode0 MULT `v*=decay`; mode1 LINEAR
    `v-=(1-decay)` floor0. Called once/tick from collector. (movement_heatmap.cpp:14)
  - `accumulate(cell,weight,add_mode,cap)` — add_mode0 SUM / 1 MAX, high-side cap. (mh.cpp:52)
- Collector (what feeds heatmap): `collect_movement_heatmap_from_execution`
  (executor_dispatch.cpp:437). decay fed by `cfg.stuck_decay`/`stuck_decay_mode` (:471).
  `stuck_signal_mode` (:476): 0 WAIT, 1 PRESENCE(default), 2 MOVEMENT. NB executor side has
  NO goal info (:429) → "progress toward goal" not computable here.
  On fulfill (WAREHOUSE, not RANDOM) additive `stuck` is OFF (random_only gate) → heatmap
  feeds ONLY the DHM (dijkstra).
- DHM penalty calc + backward Dijkstra: `src/environment/dynamic_heuristic_matrix.cpp`.
  `penalty(cell)=round(λ·(heat[cell]/field_max − threshold)·scale)`, high-cap; added to
  FORWARD edges only. Dial bucket / Dijkstra → edge weights MUST be ≥0.
- Apply in planner: `EPIBTX::get_smart_dist_IMPL` (epibtx_score.cpp:76). apply_mode0 REPLACE
  `base=dyn`.
- DHM recompute: `async_step_planner.cpp` lambda `recompute_dijkstra` (~:451), on STEP worker.

## User's 4 ideas → knob mapping
- **A. decay function** → `LORR_EPIBTX_STUCK_DECAY` (0.99) + `LORR_EPIBTX_STUCK_DECAY_MODE`
  (0 MULT / 1 LINEAR). Env-only, no code.
- **B. various constants** → `LORR_EPIBTX_DIJKSTRA_{LAMBDA(6),SCALE(4),THRESHOLD(0),
  PENALTY_CAP(0)}`. Env-only, no code.
- **C. what to penalize** → `LORR_EPIBTX_STUCK_SIGNAL_MODE` (0/1/2). Env-only, no code.
- **D. reward good traversal (not only penalize)** → NEW code. Pure form blocked: goal not
  available on executor side + Dijkstra forbids negative edges. Implement as a *relative*
  reward: signed signal (penalize WAIT cells, discount MOVEMENT/flow cells) with per-cell
  penalty floored at 0 → high-flow lanes become cost-free vs congested cells. default-off.

## Iterations
- **1A (running, no code):** λ-curve `LORR_EPIBTX_DIJKSTRA_LAMBDA=0,3,6,9,12`. λ0 = DHM-off
  baseline; λ6 = current (must reproduce baseline ~fulfill-A 19200 / fulfill-B 29500). Tells
  if penalty magnitude has headroom for EPIBTX(3).
- **1B (no code):** around best λ, sweep SIGNAL_MODE {0,1,2} × DECAY {0.95,0.99,0.997} ×
  DECAY_MODE {0,1}; then SCALE/THRESHOLD/PENALTY_CAP shaping.
- **2 (code, default-off):** signed flow signal (idea D). Also check TrafficFlow follow-service
  (already partially built, see project_trafficflow_follow_service) for overlap before writing.

## Baseline refs (BENCHMARK_BASELINES.md, EPIBTX d3 STEP, 2026-06-22/25)
- fulfill-A (10000): ~19248–19935. fulfill-B (5000): ~29540–30052.
- (EPIBTX_LNS d3 STEP for context: A 22997, B 35042 — not our vehicle.)

## Apply-path findings (epibtx_score.cpp, read 2026-06-26) — important for idea D
On fulfill (WAREHOUSE, not RANDOM): concave compression is gated OFF
(`dist_compress_random_only`) → DHM REPLACE `base=dyn` is applied LINEAR/uncompressed →
λ-curve should be responsive (no log-squash ceiling like on RANDOM).

DHM penalty normalizes by `field_max` (MAXNORM, dynamic_heuristic_matrix.cpp:245) → the
ABSOLUTE heat scale (`stuck_wait_weight`) divides out; only the RELATIVE heat distribution
+ `threshold` (relative cutoff) + `scale` matter to the DHM. So tuning wait_weight alone is
inert for DHM; `threshold`/`scale`/decay-shape are the real shapers.

**Idea D ("reward good traversal") is largely ALREADY built, default-off — TEST first, don't reinvent:**
- TrafficFlow follow-service (epibtx_score.cpp:330-384): `tflow_congestion_penalty_lambda`
  (A: penalize predicted-busy end-cell), **`tflow_reward_lambda`** (B: `dist−=λ·alignment_score`
  — reward for moving ALONG the flow ribbon), `tflow_penalty_lambda` (C: off-ribbon penalty).
  Needs `tflow_follow=true` + the background follow service (cost TBD). per-agent, stale-guarded.
- `obj_path_progress_lambda` (:114): bonus for ops making per-cell progress to goal (F-F-F >
  R-R-F) — "went straight to goal" at op level. RANDOM-only gated by default (check warehouse).
- `obj_arrive_bonus` (update_score:726): bonus for ops that actually reach goal.
- `obj_follow_lambda` (update_score:667): convoy / follow-the-leader bonus.
- `congestion_lambda` (:102): cross-tick congestion EMA lift (g_epibtx_congestion).
- additive `stuck_*` (:145-212): movement-heatmap penalty w/ stuck_path_mode (END/SUM/MAX/MEAN),
  norm_mode, apply_mode (LIN/SQRT/LOG1P), post_compress. RANDOM-only by default → off on fulfill.

Dijkstra/Dial-bucket needs edge weights ≥0 → a NEW cell-level signed reward can only be
relative (penalty floored at 0). But the op-level reward knobs above sidestep that (they
subtract from `dist` after the DHM, not from Dijkstra edges) → cleaner path for idea D.

## iter1A run
id=20260626T221906Z (remote), running. Command in main transcript. plan_budget A=5000/B=900.
