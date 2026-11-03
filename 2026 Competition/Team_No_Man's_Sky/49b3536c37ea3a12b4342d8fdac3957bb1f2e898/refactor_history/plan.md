# Dispatch refactor — commit plan (behavior-preserving)

Goal (user): organize planner/scheduler/executor dispatch into cleaner switch-based
form, readable code, no runtime behavior change (tuned submission). Build/verify only
via `scripts/run_remote.sh`. Each refactor = its own commit.

## unique_ptr "init once" verdict
Literal idea is byte-identically INFEASIBLE except where already done. Every solver ctor
takes `Robots&` (mutable, per-call), `TimePoint end_time`, `const vector<uint32_t>& seed`
(+ `min_plan_steps` for MSEPIBTX). Only `EPIBTX`/`PEPIBTX` expose `clear(TimePoint)` for
reuse — executor_dispatch ALREADY caches EPIBTX/PEPIBTX/PEPIBTX_LNS2 as file-static
`unique_ptr` with `clear()`. Other solvers have no reset → caching would carry stale
reservations = behavior change. So: NO new caching; real win is collapsing dispatch
boilerplate.

## Commits (ordered safest-first)
1. refactor(executor): use `executor_is_smart()` in next_command smart-family check
   (executor_dispatch.cpp ~3688-3691). risk=low.
2. refactor(scheduler): collapse 8 `is_*` bools + if/else chain into a function-pointer
   switch `straple_schedule_fn(SchedulerType)` (shared_env_bridge.cpp 1906-1962). risk=low.
3. refactor: extract `compute_min_plan_steps(env)` + `planner_is_msepibtx_family(pt)`
   shared header helpers; replace triplicated formula/case-list (executor 834-839,
   1069-1084; bridge 3091-3093). Header-only, no CMake change. Keeps PMSEPIBTX_LNS4..9
   bridge-only drift intact. risk=low.
4. refactor(bridge): de-dup epibt-family `switch(pt)` via templated
   `run_epibt_family_solver` helper + DEBUG_INFO inside it (shared_env_bridge.cpp
   2681-2989). risk=medium.
5. refactor(executor): single `executor_backend()` classifier → `switch` in the 4
   Executor methods (executor_dispatch.cpp). deps=[1]. risk=medium.

## Verify command (smoke compile+run, flagship kDefaults)
```
./scripts/run_remote.sh --scenarios simple-1 --planners EPIBTX \
    --schedulers TOPK_HUNGARIAN_GREEDY --guidances DISABLE --executors PRIORITY_TPG \
    --steps 200 --threads 1 --parallel 1
```
Single-thread, no `--delay disable`. (`--steps 200` = smoke; simple-1 has no embedded
per-scenario sim_ticks.)

## Flagged drift (do NOT fix inside these commits)
- (a) MSEPIBTX case-list triplicated; PMSEPIBTX_LNS4..9 already bridge-only.
- (b) g_epibtx_debug_tick sourced differently (roll[0].timestep vs env->system_timestep) — diag only.
