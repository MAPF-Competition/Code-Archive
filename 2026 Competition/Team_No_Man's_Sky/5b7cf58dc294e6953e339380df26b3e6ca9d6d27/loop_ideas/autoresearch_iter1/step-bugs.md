# STEP executor correctness — bug hunt (autoresearch iter1)

Lens: STEP async pipeline correctness. Verified against the real harness
(`src/Simulator.cpp::move`, `src/ActionModel.cpp::result_state`, `inc/Counter.h`).

## Verdict: flagship STEP pipeline is fundamentally sound on real maps
- Real-map data (`logs/benchmark_results_{rand,maze,room}-*.csv`):
  `motion.dead_tick_fraction ≈ 0` on RANDOM, `≈0.001` on MAZE/ROOM. The
  busy-wait pacing (executor_dispatch.cpp:4333) + adaptive budget keep
  wall-overrun dead ticks at zero. No silent agent-drop on the default path.
- Prediction model (`predict_states_after_action_cost_multitick`,
  executor_dispatch.cpp:2670-2851) faithfully mirrors ActionModel counter
  progression: fresh action `count=1` then `>=maxCount` check, mid-primitive
  `count++` then advance+reset — matches `Counter::tick()` and
  `ActionModelWithRotate::result_state`. No off-by-one found.
- op_inherit warm-start on flagship (worker non-LNS branch): bias set
  (epibtx.cpp via `set_inherit_bias_active(true)`), pass1 biased,
  `recompute_objective_unbiased()` clears `inherit_bias_active_=false`
  (epibtx.cpp:1119), pass2 unbiased. Correct.
- MovementHeatmap / dynamic_hm cross-thread access is race-free by
  double-buffer: main writes `badness_`, worker reads `published_`, publish
  (`badness_→published_`) happens under the launch lock only when worker idle
  (async_step_planner.cpp:72-100). Flagship `dijkstra_recompute_after_solve=false`
  (PRE-solve) → no post-solve background read. Safe.
- Predict snapshot (`step_async_last_predicted`) and the DIV/REJ/RESYNC gates
  are observation-only on the flagship (all gates default-off). They do not
  alter flagship behavior.

## Finding 1 (idea, med conf): LNS-default mismatch dispatch vs worker
- `async_step_planner.cpp:27-45` (worker): `LORR_ASYNC_STEP_LNS` unset →
  `enabled = (planner.type == EPIBTX_LNS)` → **false** on flagship (type=EPIBTX)
  → worker runs double-pass EPIBTX (no LNS).
- `executor_dispatch.cpp:1998-2011` (dispatch): same env unset → **hardcoded
  true**. Comment claims "зеркалит async_step_planner.cpp" — it does NOT
  (the comment lies).
- Consequence on flagship: dispatch believes LNS is ON → enables
  `step_planner_log_enabled()` (stderr heartbeat every 500 boundaries) and
  `async_step_lns_adaptive()` (adaptive worker budget), while the worker runs
  non-LNS double-pass.
- Impact: mostly self-correcting (data: dead≈0, rand solve≈26ms within budget;
  on sparse maps solve<2.3ms so even a shrunk ~20ms budget is plenty). Main
  effects are (a) stray stderr heartbeat noise and (b) a latent risk that the
  adaptive controller shrinks the worker deadline toward `move_tl/5≈20ms` on
  δ≈0 maps and truncates a 2-pass EPIBTX that wanted 20-80ms. Low measurable
  risk on current maps but real correctness-of-intent bug.
- Fix: make `async_step_lns_enabled_here()` mirror the worker (return
  `planner.type==EPIBTX_LNS` when env unset), so heartbeat+adaptive only
  activate when the worker actually runs LNS. Flag-gateable; default-off
  changes flagship logging only, behavior byte-identical otherwise.

## Finding 2 (idea, low-med conf): wait_until budget decoupled from worker deadline
- `next_command_step_planner` blocks up to `period*action_time-5` (~980ms,
  executor_dispatch.cpp:3315-3319) when `poll()` failed AND warm. This budget
  is independent of the worker's actual (possibly adaptive) deadline set in
  `launch_async_step_solve_after_guard` (executor_dispatch.cpp:2980).
- If the worker overruns its own deadline (EPIBTX checks deadline only at
  recursion boundaries, epibtx.cpp:1455/2738 — a long pass can blow past it),
  main blocks the full ~980ms → Simulator burns ~period-1 dead all-wait ticks
  at that boundary (Simulator.cpp:146-157). Then the unconditional `launch()`
  may block AGAIN on `state_!=RUNNING` (async_step_planner.cpp:72) until the
  worker finishes — compounding.
- Currently masked: busy-wait pacing gives the worker `period*action_time` wall
  across the period, so `poll()` usually succeeds and this path is rarely hit
  (data: dead≈0). Latent/fragile, not a live flagship regression.
- Fix idea: cap the `wait_until` budget at the worker's actual launch deadline
  (`last_launch_budget_ms`) plus a small margin, so a missed poll costs at most
  one `move_time_limit` overrun instead of a full period. Flag-gateable.

## Checked and NOT bugs (for iteration history)
- Boundary skip from dead-tick burning: boundary fires on `%period==0` every
  tick; burns at a boundary land exactly on the next boundary (period-1 dead +
  1). Monotonic timestep, no skipped re-plan.
- STEP_STALE_FLUSH (executor_dispatch.cpp:4050) guards mid-primitive
  (`counter.count!=0 continue`) and moved agents — only rewrites stuck-free
  `F→W`. Safe.
- Predict env-swap for guard (executor_dispatch.cpp:2742) is main-thread-only
  and `predict_guard_enabled()` default-off; worker never touches env.
- Statics (`g_step_async_warm`, budget controller, `g_micro_prev_*`) do not
  leak across scenarios — benchmark.py runs one process per scenario.
