# Phase 1 — final diagnostic-metric spec (post-debate + critique)

Decisions: D1 = single enriched channel for EPIBTX/PEPIBTX flagship family (keep struct name
`EpibtxCallStat`, keep JSON `planner.epibtx.*` stable; MT counters under distinct `mt_*` names).
D2 = host Phase-2 in viewer.html (3rd metricsChart canvas + overlay layers, feature-detected).
All new counters are StatCounter/LORR_STAT-gated → zero submission overhead.

## PLANNER (extend EpibtxCallStat + EpibtxAggregate + Result.diag_*; fill in epibtx_persistent_round)
Existing per-boundary: recursion, max_chain_depth, lns_sweeps, planned_forward, planned_wait,
solve_ms, n_agents.
NEW per-boundary (need getters in epibtx.hpp unless noted; all already set in epibtx_build/solve):
- build_total, build_accept_first_try, build_accept_via_chain, build_rejected, build_timeout
- op_considered, op_accepted
- push_chain_count, push_chain_depth_sum  (getters get_push_chain_count/get_push_chain_depths_sum EXIST)
- agents_wait_final, agents_move_final
- phase_solve_loop_us, phase_cleanup_us, phase_init_smart_dist_us  (LORR_STAT-gated chrono)
DROP: horizon_forward_count (dup of planned_forward), exit_reason (flagship pure-deadline → const).
MT (planner_type PEPIBTX_LNS2 only; distinct names): mt_iterations, mt_chains_accepted,
mt_committed_delta — from PEPIBTX_LNS2 WorkerContext aggregate. STRETCH (verify accumulation gate).

Aggregate (motion_metrics planner.epibtx.*): keep existing; ADD derived
build_reject_share, accept_first_try_share, accept_via_chain_share, build_timeout_share,
op_accept_rate, push_chain_depth_avg, agents_wait_final_share, phase_solve_loop_ms_avg,
phase_cleanup_ms_avg, phase_init_smart_dist_ms_avg, build_total_avg. MT → planner.mtlns.* if done.
Series (planner.series.*): ADD build_rejected, build_timeout, op_considered, op_accepted,
agents_wait_final, phase_solve_loop_us, push_chain_count, push_chain_depth_sum (curves).

## SCHEDULER (virtual last_diag_stats() on base Scheduler, override in topk; extend schedulerCallStat)
- mode_used (0 greedy / 1 hungarian)  [topk_.mode_used]
- refine_churn (refine_swaps+refine_repls)  [topk_]
- topk_unique_tasks  [topk_]
- solve_budget_remaining_us (int64, may be <0)  [stats_.solve_budget_remaining_us]
- free_tasks, fixed_taken (DpStatsCommon COUNTERS, not vectors)  [stats_]
DROP unmatched_agents (derive n_agents-assigned). Plumb via new struct SchedulerDiagStats +
virtual last_diag_stats() returning zeros by default (mirror last_phase_ms scheduler.hpp:88).
Aggregate (scheduler.series_agg.* or scheduler.diag.*): hungarian_share (mode_used==1 fraction),
refine_churn_avg, topk_unique_tasks_avg, solve_budget_remaining_us_min/avg, free_tasks_avg.
Series (scheduler.series.*): mode_used, refine_churn, free_tasks, solve_budget_remaining_us.

## EXECUTOR (extend executorCallStat; fold counts into existing O(N) loops)
- headguard_rewrites: capture int return of apply_head_conflict_guard (executor_dispatch.cpp:4594) — free.
- agents_in_delay: count env->system_states[i].delay.inDelay inside the existing executor_observe loop.
- agents_stuck: count exec_diag_state().consecutive_stuck[i] >= kStuckTicks (=100) inside same loop (1-tick lag OK).
STOP-cause split DROPPED (predicate in priority_tpg TU, not reachable at observe; headguard_rewrites
+ agents_in_delay approximate it).
Aggregate (executor.*): headguard_rewrites_sum/avg, agents_in_delay_avg/max, agents_stuck_avg/max.
Series (executor.series.*): headguard_rewrites, agents_in_delay, agents_stuck.

## ENVIRONMENT: keep as-is (agents_moving/waiting/occupied). No additions.

## THROUGHPUT (src/motion_metrics.cpp): FIX line 467 `== li->second - 1` → `== li->second`
(confirmed: TaskManager.cpp:140-155 + Tasks.h:32; finish event seq = idx_next_loc = L).
finished must equal numTaskFinished.

## CSV (scripts/benchmark.py MOTION_METRIC_FIELDS): add the new scalar dot-paths
(planner.epibtx.*, scheduler.*, executor.*, planner.mtlns.* if done). Only whitelist → columns.

## Validation
- Fast plumbing: a small/short run (rand-A --steps ~1500-2000 or random64-500) → inspect out.json
  metrics.*.series.* present + non-zero + sensible; CSV columns filled.
- Faithful: rand-A --steps 10000 ON. Overhead: ON vs OFF (--no-stats) same tick count, throughput
  + solve_ms within noise. Submission OFF build compiles (benchmark.py --no-stats).
