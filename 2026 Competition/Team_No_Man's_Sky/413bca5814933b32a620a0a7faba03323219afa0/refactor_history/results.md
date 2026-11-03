# Dispatch refactor — results

5 behavior-preserving commits, each verified to compile + smoke-run remotely
(`run_remote.sh`, simple-1, EPIBTX/TOPK_HUNGARIAN_GREEDY/DISABLE/PRIORITY_TPG, 200 ticks,
single-thread, real delay). All builds rc=0, no planner/schedule errors, no Invalid Actions.

| # | commit | files | net |
|---|--------|-------|-----|
| 1 | reuse executor_is_smart() in next_command | executor_dispatch.cpp | small |
| 2 | scheduler dispatch via SchedulerType switch | shared_env_bridge.cpp | −12 |
| 3 | extract planner_is_msepibtx_family() predicate | bridge + internal hpp + executor_dispatch | small |
| 4 | epibt-family switch via run_epibt_family_solver helper | shared_env_bridge.cpp | −96 |
| 5 | executor_backend() classifier switch in 4 Executor methods | executor_dispatch.cpp | +13 |
| 6 | unify min_plan_steps into guarded compute_min_plan_steps | bridge + internal hpp + executor_dispatch | small |

## Behavior equivalence notes
- All edits are pure code-motion / de-duplication; concrete solver types, ctor overloads
  (3-arg vs 4-arg min_plan_steps), solve shapes (solve / solve(seed) / solve_mt /
  solve_parallel / double-solve), DEBUG_INFO labels, EPIBTX g_epibtx_debug_tick stamp,
  scheduler skip_first_tick / half-budget sync, and DEFAULT-executor reset/trace/assert
  are all preserved verbatim.
- Commit 5 cannot affect the flagship (EPIBTX/STEP/PRIORITY_TPG): process_new_plan and
  next_command return on the PlannerMode::STEP early-out (untouched) BEFORE reaching the
  new switch; initialize/mcp reach the switch but PRIORITY_TPG maps to the identical call.
- Smoke throughput on the 1-agent/200-tick cell wiggles (1↔2 finished tasks) run-to-run —
  inherent async STEP-worker timing nondeterminism, not a refactor effect (the changed
  code is bypassed under STEP; confirmed by re-running the same HEAD commit).

## unique_ptr "init once" (user's example) — verdict
Byte-identically infeasible except where already done. Solver ctors bind per-call
Robots&/end_time/seed; only EPIBTX/PEPIBTX expose clear(TimePoint), and executor_dispatch
ALREADY caches EPIBTX/PEPIBTX/PEPIBTX_LNS2 as file-static unique_ptr + clear(). No new
caching introduced (would change a tuned submission's behavior). Win = dispatch readability.

## Flagged latent issues
- (a) FIXED in commit 6: min_plan_steps formula differed between sites — executor
  (run_micro_solver) guarded the denominator with std::max(1, action_time*max_counter)
  while bridge (plan_paths_impl) did NOT (latent div-by-zero/UB). Unified into the guarded
  compute_min_plan_steps(env) helper; identical for all real scenarios, hardens the
  degenerate denominator==0 case.
- (b) g_epibtx_debug_tick sourced differently per site (roll[0].timestep in bridge vs
  env->system_timestep in executor) — diagnostic-only inconsistency.
- (c) MSEPIBTX-family case list is genuinely triplicated; PMSEPIBTX_LNS4..9 already
  bridge-only (executor's run_micro_solver / planner_is_msepibtx_family cover only LNS..LNS3).
