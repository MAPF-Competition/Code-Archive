#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "$0")/.." && pwd)"
CONST_FILE="$ROOT_DIR/default_planner/const.h"
SCHEDULER_FILE="$ROOT_DIR/src/TaskScheduler.cpp"

# NOTE: default_planner/const.h is on the any-track unmodifiable list
# (Evaluation_Environment.md) and is overwritten server-side; the stock value
# must stay 1 — with num_steps=4 a value of 10 reserves 2000ms for PIBT at
# 5000 agents and starves the flow phase entirely.
grep -Eq 'const int PIBT_RUNTIME_PER_100_AGENTS = 1;' "$CONST_FILE"

grep -Eq 'map_area <= 10000' "$SCHEDULER_FILE"
grep -Eq 'time_limit / 8' "$SCHEDULER_FILE"
grep -Eq 'map_area <= 100000' "$SCHEDULER_FILE"
grep -Eq 'time_limit / 4' "$SCHEDULER_FILE"
grep -Eq 'time_limit / 3' "$SCHEDULER_FILE"
grep -Eq 'std::max\(5,' "$SCHEDULER_FILE"

# Routing must come from the tested policy, not a hard-coded constant
# (the hard-coded `g_use_default_scheduler = false` was the committed
# embodiment of the known fulfill-map regression).
grep -Eq 'SchedulerPolicy::use_default_scheduler' "$SCHEDULER_FILE"
! grep -Eq 'Always use custom scheduler for now' "$SCHEDULER_FILE"

# The DEFAULT delegation must reproduce the v3.1.0 budget convention
# (time_limit/2 - tolerance), which won the fulfill maps in competition.
grep -Eq 'time_limit / 2 - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE' "$SCHEDULER_FILE"

# Both custom paths (batch and per-agent) must check their deadline; the
# batch path previously ran O(N_free * T) + cold-BFS lookups unchecked and
# could steal seconds from the planner budget.
DEADLINE_CHECKS=$(grep -c 'steady_clock::now() > endtime' "$SCHEDULER_FILE")
[ "$DEADLINE_CHECKS" -ge 3 ]

# Internal errand cost must use true BFS distances when tables are complete
# (Manhattan only as the cold fallback).
grep -Eq 'g_precomputed \? fast_dist' "$SCHEDULER_FILE"

# A/B override hooks must exist (read once at init; unset in evaluation).
grep -Eq 'LORR_SCHEDULER' "$SCHEDULER_FILE"
grep -Eq 'LORR_REASSIGN' "$SCHEDULER_FILE"
grep -Eq 'LORR_WAREHOUSE_CUSTOM' "$ROOT_DIR/src/scheduler_policy.h"
grep -Eq 'warehouse_custom_probe_routes_custom' "$SCHEDULER_FILE"
grep -Eq -- '-e LORR_WAREHOUSE_CUSTOM[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq '"LORR_WAREHOUSE_CUSTOM": \("warehouse_custom", False, "opt-in"\)' "$ROOT_DIR/scripts/verify_knobs.py"
grep -Eq 'onoff\("warehouse_custom"' "$ROOT_DIR/src/TaskScheduler.cpp"

# ATPP-style reassignment must be wired into the custom path (record after
# base assignment, refine within the scheduler budget).
grep -Eq 'reassignment\.h' "$SCHEDULER_FILE"
REFINE_CALLS=$(grep -c 'refine_assignments(env, proposed_schedule, endtime)' "$SCHEDULER_FILE")
[ "$REFINE_CALLS" -ge 3 ]

# BFS warm-up must be all-or-nothing within a memory budget (unbounded
# warm-up OOM-killed the 8g bench container on fulfill-class maps; partial
# scan-order warm-up wastes memory on roots tasks never query).
grep -Eq 'warmup_covers_all' "$SCHEDULER_FILE"
grep -Eq 'LORR_WARMUP_MB' "$SCHEDULER_FILE"

# --- dp_fork (combined-track delay-aware line) --------------------------------
# The fork must exist, be wired behind env knobs (default ON; =default
# reverts to organizer baseline), be compiled by CMake, and never reopen
# namespace DefaultPlanner (decision layer lives in DPFork; the shared data
# layer stays in default_planner/).
for f in planner pibt flow search default_executor; do
    test -f "$ROOT_DIR/src/dp_fork/$f.cpp"
    test -f "$ROOT_DIR/src/dp_fork/$f.h"
done
test -f "$ROOT_DIR/src/dp_fork/dp_common.h"
test -f "$ROOT_DIR/src/DelayClock.h"
grep -Eq 'LORR_PLANNER' "$ROOT_DIR/src/MAPFPlanner.cpp"
grep -Eq 'DPFork::plan' "$ROOT_DIR/src/MAPFPlanner.cpp"
grep -Eq 'LORR_EXEC' "$ROOT_DIR/src/Executor.cpp"
grep -Eq 'DelayClock::observe' "$ROOT_DIR/src/Executor.cpp"
grep -Eq 'src/dp_fork/\*\.cpp' "$ROOT_DIR/CMakeLists.txt"
! grep -Eq 'namespace DefaultPlanner *\{' "$ROOT_DIR"/src/dp_fork/*.cpp "$ROOT_DIR"/src/dp_fork/*.h

# I1 delay-aware executor: truthful window sim (frozen_sim_steps), gated by
# LORR_DELAY_AWARE (default OFF since the 2026-06-11 incident).
grep -Eq 'LORR_DELAY_AWARE' "$ROOT_DIR/src/dp_fork/default_executor.cpp"
grep -Eq 'frozen_sim_steps' "$ROOT_DIR/src/dp_fork/default_executor.cpp"
grep -Eq 'DelayClock::long_frozen' "$ROOT_DIR/src/dp_fork/default_executor.cpp"

# Safe congestion-bypass (the RE-ENGINEERED I1, LORR_EXEC_BYPASS, R2 default
# OFF): the order-non-mutating frozen-head bypass that replaced the tainted
# occupied_now order-swap. Every flip is HARD-GATED by the L6 invalid-action
# checker (src/dp_fork/action_check.h, the single source of truth the bench
# audits) -- the regression rig the original ship-check lacked.
grep -Eq 'LORR_EXEC_BYPASS' "$ROOT_DIR/src/dp_fork/default_executor.cpp"
grep -Eq 'action_check.h' "$ROOT_DIR/src/dp_fork/default_executor.cpp"
grep -Eq 'would_move_conflict_geometric' "$ROOT_DIR/src/dp_fork/default_executor.cpp"
test -f "$ROOT_DIR/src/dp_fork/action_check.h"
# The bench (L6 rig) and the executor MUST share action_check.h.
grep -Eq 'action_check.h' "$ROOT_DIR/tools/bench_exec.cpp"
grep -Eq 'SAFE_BYPASS' "$ROOT_DIR/tools/bench_exec.cpp"
# Knob registered AT BIRTH in all three R2 places (bench.sh -e passthrough,
# verify_knobs.py KNOB_MAP opt-in default OFF, the [Knobs] banner).
grep -Eq '\-e LORR_EXEC_BYPASS' "$ROOT_DIR/scripts/bench.sh"
grep -Eq '"LORR_EXEC_BYPASS": \("exec_bypass", False, "opt-in"\)' "$ROOT_DIR/scripts/verify_knobs.py"
grep -Eq 'onoff\("exec_bypass"' "$ROOT_DIR/src/TaskScheduler.cpp"
grep -Eq 'LORR_BTPG_SWITCH' "$ROOT_DIR/src/dp_fork/btpg_switch.h"
grep -Eq '\-e LORR_BTPG_SWITCH' "$ROOT_DIR/scripts/bench.sh"
grep -Eq '"LORR_BTPG_SWITCH": \("btpg_switch", False, "opt-in"\)' "$ROOT_DIR/scripts/verify_knobs.py"
grep -Eq 'onoff\("btpg_switch"' "$ROOT_DIR/src/TaskScheduler.cpp"

# rovnou from-scratch lane: born default-OFF with the same bench/banner/verify
# contract as every measured arm. Hot-path env reads are allowed only inside
# EpisodeConfig::resolve(); framework and dp_fork symbols must not leak into
# the standalone code.
test -f "$ROOT_DIR/rovnou/IMPLEMENTATION_PLAN.md"
test -f "$ROOT_DIR/rovnou/adapters/rovnou_entry.cpp"
test -f "$ROOT_DIR/rovnou/core/episode_config.h"
test -f "$ROOT_DIR/rovnou/static/static_data.h"
test -f "$ROOT_DIR/rovnou/static/preprocess_main.cpp"
test -f "$ROOT_DIR/rovnou/slow/slow_loop.h"
test -f "$ROOT_DIR/rovnou/fast/commit_assembler.h"
test -f "$ROOT_DIR/rovnou/adapters/planner_bridge.h"
test -f "$ROOT_DIR/rovnou/adapters/scheduler_bridge.h"
test -f "$ROOT_DIR/rovnou/adapters/executor_bridge.h"
grep -Eq 'add_subdirectory\(rovnou EXCLUDE_FROM_ALL\)' "$ROOT_DIR/CMakeLists.txt"
grep -Eq 'target_sources\(lifelong PRIVATE rovnou/adapters/rovnou_entry.cpp\)' "$ROOT_DIR/CMakeLists.txt"
grep -Eq 'target_link_libraries\(lifelong PRIVATE .*rovnou_core' "$ROOT_DIR/CMakeLists.txt"
grep -Eq '\-e LORR_ROVNOU[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq '\-e LORR_ROVNOU_FAST[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq '\-e LORR_ROVNOU_TRACE_AGENTS[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq '"LORR_ROVNOU": \("rovnou", False, "opt-in"\)' "$ROOT_DIR/scripts/verify_knobs.py"
grep -Eq '"LORR_ROVNOU_FAST": \("rovnou_fast", False, "opt-in"\)' "$ROOT_DIR/scripts/verify_knobs.py"
grep -Eq '"LORR_ROVNOU_BURST_THREADS": \("rovnou_burst_threads", "1", "nonnegative-int"\)' "$ROOT_DIR/scripts/verify_knobs.py"
grep -Eq 'onoff\("rovnou"' "$ROOT_DIR/src/TaskScheduler.cpp"
grep -Eq 'rovnou_burst_threads=' "$ROOT_DIR/src/TaskScheduler.cpp"
ROVNOU_GETENV="$(
    grep -RInE 'std::getenv|getenv\(' "$ROOT_DIR/rovnou" \
        --include='*.h' --include='*.cpp' \
        | grep -v '/core/episode_config.h' \
        | grep -v '/tests/' || true
)"
[ -z "$ROVNOU_GETENV" ]
# rovnou must not DEPEND on the incumbent lane: eval overwrites default_planner/*
# pristine, so a symbol dependency dies at submission. The rule is about includes
# and symbols, not prose -- this used to grep the whole file and so failed on the
# first comment that said "ported from dp_fork/lane_field.h". A guard that is
# always red is a guard nobody runs, and this one had `make test-standalone` down
# for weeks.
! grep -RInE '^[[:space:]]*#[[:space:]]*include[[:space:]]*[<"][^">]*(default_planner|dp_fork)' \
    "$ROOT_DIR/rovnou" --include='*.h' --include='*.cpp'
! grep -RInE '\b(DPFork|DefaultPlanner)[[:space:]]*::' \
    "$ROOT_DIR/rovnou" --include='*.h' --include='*.cpp'

# I2 frozen-aware assignment: never park new tasks on long-frozen agents
# (episode-granularity streaks; legal in the scheduler track).
grep -Eq 'LORR_FROZEN_SCHED' "$ROOT_DIR/src/TaskScheduler.cpp"
grep -Eq 'sched_long_frozen' "$ROOT_DIR/src/TaskScheduler.cpp"
grep -Eq 'LORR_SCHED_LOG' "$ROOT_DIR/src/TaskScheduler.cpp"
grep -Eq '\[SCHEDLOG\]' "$ROOT_DIR/src/TaskScheduler.cpp"
grep -Eq -- '-e LORR_SCHED_LOG' "$ROOT_DIR/scripts/bench.sh"

# Late-plan desync hardening: no unguarded .front() on possibly-empty TPG
# queues in the fork executor (UB segfaulted a release run).
EMPTY_GUARDS=$(grep -c 'empty-guard' "$ROOT_DIR/src/dp_fork/default_executor.cpp")
[ "$EMPTY_GUARDS" -ge 3 ]

# Run-killer fixes: graceful astar no-path (no exit(1) in the fork) and
# predicted_states desync repair.
! grep -Eq 'error in astar: no path found' "$ROOT_DIR/src/dp_fork/search.cpp"
grep -Eq 'Desync repair' "$ROOT_DIR/src/dp_fork/default_executor.cpp"
grep -Eq 'plan_broken' "$ROOT_DIR/src/dp_fork/default_executor.cpp"

# I4: FW convergence cap + unconditional heuristic seeding.
grep -Eq 'LORR_FW_CAP' "$ROOT_DIR/src/dp_fork/flow.cpp"
grep -Eq 'LORR_FW_MS' "$ROOT_DIR/src/dp_fork/flow.cpp"
grep -Eq 'fw_deadline' "$ROOT_DIR/src/dp_fork/flow.cpp"
grep -Eq 'max_fw_passes' "$ROOT_DIR/src/dp_fork/flow.cpp"
grep -Eq 'UNCONDITIONAL in the fork' "$ROOT_DIR/src/dp_fork/planner.cpp"

# I3: planner delay-awareness (LLLG frozen-as-obstacle + MAWPF rotation
# ranking), all soft-cost and knob-gated.
test -f "$ROOT_DIR/src/dp_fork/delay_state.h"
grep -Eq 'LORR_PLANNER_DELAY' "$ROOT_DIR/src/dp_fork/delay_state.h"
grep -Eq 'LORR_ROT_RANK' "$ROOT_DIR/src/dp_fork/delay_state.h"
grep -Eq 'rebuild_delay_state' "$ROOT_DIR/src/dp_fork/planner.cpp"
grep -Eq 'traj_hits_big_frozen' "$ROOT_DIR/src/dp_fork/planner.cpp"
grep -Eq 'is_frozen_agent' "$ROOT_DIR/src/dp_fork/pibt.cpp"
grep -Eq 'penalty_at' "$ROOT_DIR/src/dp_fork/search.cpp"

# Stage-1 guide-A* turn g-cost: the MECHANISM (turn_penalty.h, LORR_TURN_W
# env override) stays wired, but ALL per-map defaults are 0 after the
# 2026-07-03 prod verdict — random's dev 12/12 win did NOT transfer
# (submissions {6464,6529} vs pre-turn_w {6878..7178}, -7.2% no overlap);
# boston reverted with it (same knob, prod-inconclusive on its own).
test -f "$ROOT_DIR/src/dp_fork/turn_penalty.h"
grep -Eq 'LORR_TURN_W' "$ROOT_DIR/src/dp_fork/turn_penalty.h"
grep -Eq 'map_default_w\(\)' "$ROOT_DIR/src/dp_fork/turn_penalty.h"
grep -Eq 'TurnPenalty::map_default_w\(\) = mc0.turn_w' "$ROOT_DIR/src/TaskScheduler.cpp"
grep -Eq 'TurnPenalty::map_default_w\(\) = mc.turn_w' "$ROOT_DIR/src/dp_fork/planner.cpp"
grep -Eq 'int turn_w = 0;' "$ROOT_DIR/src/dp_fork/map_config.h"
grep -Eq 'with_turn_w\(' "$ROOT_DIR/src/dp_fork/map_config.h"
grep -Eq 'turn_w=2 REVERTED' "$ROOT_DIR/src/dp_fork/map_config.h"

# Oracle bring-up single-path (2026-07-03 M1a void-measurement incident):
# TaskScheduler initializes FIRST, so BOTH entry points must go through
# init_full (alt_k + iron ALT-pin flag + subset cache). A hardcoded
# init(env, 16, ...) at either site silently kills LORR_ALT_K and the pin.
grep -Eq 'DistOracle::init_full\(env\)' "$ROOT_DIR/src/TaskScheduler.cpp"
grep -Eq 'DistOracle::init_full\(env\)' "$ROOT_DIR/src/dp_fork/planner.cpp"
! grep -Eq 'DistOracle::init\(env, 16,' "$ROOT_DIR/src/TaskScheduler.cpp"
grep -Eq 'map_alt_fallback_ref\(\) = DPFork::identify_map' "$ROOT_DIR/src/dp_fork/dist_oracle.h"
grep -Eq 'std::getenv\("LORR_GOAL_BFS"\)' "$ROOT_DIR/src/dp_fork/dist_oracle.h"
grep -Eq 'goal_bfs_lru_target_tables' "$ROOT_DIR/src/dp_fork/dist_oracle.h"
grep -Eq 'kGoalBfsDefaultLruTables = 512' "$ROOT_DIR/src/dp_fork/dist_oracle.h"
! grep -Eq 'prewarm_goal_bfs' "$ROOT_DIR/src/dp_fork/dist_oracle.h"
! grep -Eq 'prewarm_goal_bfs' "$ROOT_DIR/src/dp_fork/planner.cpp"
grep -Eq 'goal_bfs_test' "$ROOT_DIR/CMakeLists.txt"

# O1C v3 background BFS prefetch (docs/O1C_V3_BG_PREFETCH_PLAN.md): the ONE
# gate lives in dist_oracle.h (goal_bfs_prefetch.h delegates to it), requires
# LORR_GOAL_BFS=on, and the per-goal dedup mutex is the SAME shared registry
# parallel_guide.h uses (no second hashed-mutex array anywhere).
grep -Eq 'std::getenv\("LORR_GOAL_BFS_PREFETCH"\)' "$ROOT_DIR/src/dp_fork/dist_oracle.h"
grep -Eq 'inline bool goal_bfs_prefetch_enabled\(\)' "$ROOT_DIR/src/dp_fork/dist_oracle.h"
grep -Eq 'return DistOracle::goal_bfs_prefetch_enabled\(\);' "$ROOT_DIR/src/dp_fork/goal_bfs_prefetch.h"
grep -Eq 'PlannerActiveGuard' "$ROOT_DIR/src/dp_fork/goal_bfs_prefetch.h"
grep -Eq 'PlannerActiveGuard' "$ROOT_DIR/src/dp_fork/planner.cpp"
grep -Eq 'detail::goal_locks\(\)' "$ROOT_DIR/src/dp_fork/goal_bfs_prefetch.h"
grep -Eq 'detail::goal_locks\(\)' "$ROOT_DIR/src/dp_fork/dist_oracle.h"
test -f "$ROOT_DIR/src/dp_fork/goal_lock_registry.h"
grep -Eq 'goal_bfs_prefetch_test' "$ROOT_DIR/CMakeLists.txt"

# HARD RULE (submission 6a468802 Run-Evaluation-Failed): the eval server
# OVERWRITES default_planner/* with the organizers' pristine copies before
# compiling. dp_fork must therefore NEVER depend on symbols we add to
# default_planner headers (base_flow/metrics broke the eval build while
# compiling fine locally). Solver-owned state lives in src/dp_fork/*.
! grep -Eq 'base_flow|TrajLNSMetrics|trajlns_metrics' "$ROOT_DIR/default_planner/TrajLNS.h"
! grep -rEq 'trajLNS\.base_flow|lns\.base_flow|trajLNS\.metrics|lns\.metrics' "$ROOT_DIR/src/dp_fork"

# SolverStats mechanism counters: compile-time gated like TickDump (zero
# production cost), wired into every delay feature so A/B regressions can
# be attributed to mechanisms, not just outcomes.
grep -Eq 'SolverStats::emit' "$ROOT_DIR/src/Executor.cpp"
grep -Eq 'kBypassFired' "$ROOT_DIR/src/dp_fork/default_executor.cpp"
grep -Eq 'kReassignSwaps' "$ROOT_DIR/src/TaskScheduler.cpp"
grep -Eq 'kFwPasses' "$ROOT_DIR/src/dp_fork/flow.cpp"
grep -Eq 'kPibtFrozenHolds' "$ROOT_DIR/src/dp_fork/pibt.cpp"
grep -Eq 'kStallTicks' "$ROOT_DIR/inc/SolverStats.h"
grep -Eq 'kCongestionStallTicks' "$ROOT_DIR/inc/SolverStats.h"
grep -Eq 'kExogenousFreezeTicks' "$ROOT_DIR/inc/SolverStats.h"
grep -Eq 'kExecutorOverrunWaitTicks' "$ROOT_DIR/inc/SolverStats.h"
grep -Eq 'kEmptyQueueStopTicks' "$ROOT_DIR/inc/SolverStats.h"
grep -Eq 'kPlannedTurnTicks' "$ROOT_DIR/inc/SolverStats.h"
grep -Eq 'kActualTurnTicks' "$ROOT_DIR/inc/SolverStats.h"
grep -Eq 'kSafetyBlockedTicks' "$ROOT_DIR/inc/SolverStats.h"
grep -Eq 'kAdgBlockedTicks' "$ROOT_DIR/inc/SolverStats.h"
grep -Eq 'kDelayBlockedTicks' "$ROOT_DIR/inc/SolverStats.h"
grep -Eq 'kGuidePathsRequired' "$ROOT_DIR/inc/SolverStats.h"
grep -Eq 'kGuidePathsProcessed' "$ROOT_DIR/inc/SolverStats.h"
grep -Eq 'kCandidateOpsGenerated' "$ROOT_DIR/inc/SolverStats.h"
grep -Eq 'kCandidateOpsAccepted' "$ROOT_DIR/inc/SolverStats.h"
grep -Eq 'kCandidateOpsRejected' "$ROOT_DIR/inc/SolverStats.h"
grep -Eq 'kCandidateScoreBefore' "$ROOT_DIR/inc/SolverStats.h"
grep -Eq 'kCandidateScoreAfter' "$ROOT_DIR/inc/SolverStats.h"
grep -Eq 'kCandidateScoreGain' "$ROOT_DIR/inc/SolverStats.h"
grep -Eq 'kCandidateTurnPenalty' "$ROOT_DIR/inc/SolverStats.h"
grep -Eq 'kCandidateFlowPenalty' "$ROOT_DIR/inc/SolverStats.h"
grep -Eq 'kLnsCandidates' "$ROOT_DIR/inc/SolverStats.h"
grep -Eq 'kLnsAccepted' "$ROOT_DIR/inc/SolverStats.h"
grep -Eq 'kLnsRejected' "$ROOT_DIR/inc/SolverStats.h"
grep -Eq 'kLnsCostGain' "$ROOT_DIR/inc/SolverStats.h"
grep -Eq 'kPibtCandidatesGenerated' "$ROOT_DIR/inc/SolverStats.h"
grep -Eq 'kPibtCandidatesTried' "$ROOT_DIR/inc/SolverStats.h"
grep -Eq 'kPibtCandidatesSelected' "$ROOT_DIR/inc/SolverStats.h"
grep -Eq 'kPibtSelectedRankSum' "$ROOT_DIR/inc/SolverStats.h"
grep -Eq 'kPibtSelectedHGap' "$ROOT_DIR/inc/SolverStats.h"
grep -Eq '"v":7' "$ROOT_DIR/inc/SolverStats.h"
grep -Eq 'kCongestionStallTicks' "$ROOT_DIR/src/Simulator.cpp"
grep -Eq 'kExogenousFreezeTicks' "$ROOT_DIR/src/Simulator.cpp"
grep -Eq 'kExecutorOverrunWaitTicks' "$ROOT_DIR/src/Simulator.cpp"
grep -Eq 'kEmptyQueueStopTicks' "$ROOT_DIR/src/Simulator.cpp"
grep -Eq 'LORR_DEPSTOP_WIN' "$ROOT_DIR/src/Simulator.cpp"
grep -Eq '\[DEPSTOP\]' "$ROOT_DIR/src/Simulator.cpp"
grep -Eq '\[DEPSTOPTOP\]' "$ROOT_DIR/src/Simulator.cpp"
grep -Eq '\-e LORR_DEPSTOP_WIN' "$ROOT_DIR/scripts/bench.sh"
grep -Eq 'Counter::PlannedTurnTicks' "$ROOT_DIR/src/Simulator.cpp"
grep -Eq 'Counter::ActualTurnTicks' "$ROOT_DIR/src/Simulator.cpp"
grep -Eq 'Counter::SafetyBlockedTicks' "$ROOT_DIR/src/Simulator.cpp"
grep -Eq 'Counter::AdgBlockedTicks' "$ROOT_DIR/src/Simulator.cpp"
grep -Eq 'Counter::DelayBlockedTicks' "$ROOT_DIR/src/Simulator.cpp"
grep -Eq 'Counter::GuidePathsRequired' "$ROOT_DIR/src/dp_fork/planner.cpp"
grep -Eq 'Counter::GuidePathsProcessed' "$ROOT_DIR/src/dp_fork/planner.cpp"
grep -Eq 'kCandidateOpsGenerated' "$ROOT_DIR/src/dp_fork/epibt_core.h"
grep -Eq 'kCandidateOpsAccepted' "$ROOT_DIR/src/dp_fork/epibt_core.h"
grep -Eq 'kCandidateOpsRejected' "$ROOT_DIR/src/dp_fork/epibt_core.h"
grep -Eq 'kLnsCandidates' "$ROOT_DIR/src/dp_fork/winner_lns.h"
grep -Eq 'kLnsAccepted' "$ROOT_DIR/src/dp_fork/winner_lns.h"
grep -Eq 'kLnsRejected' "$ROOT_DIR/src/dp_fork/winner_lns.h"
grep -Eq 'kLnsCostGain' "$ROOT_DIR/src/dp_fork/winner_lns.h"

# P0a DistanceOracle: large-map Manhattan fallback replaced at all four
# callsites (fork A* exact tables, fork PIBT + scheduler ALT bounds).
test -f "$ROOT_DIR/src/dp_fork/dist_oracle.h"
grep -Eq 'LORR_ORACLE' "$ROOT_DIR/src/dp_fork/dist_oracle.h"
grep -Eq 'DistOracle::goal_table' "$ROOT_DIR/src/dp_fork/search.cpp"
grep -Eq 'DistOracle::alt_h' "$ROOT_DIR/src/dp_fork/pibt.cpp"
grep -Eq 'DistOracle::alt_h' "$ROOT_DIR/src/TaskScheduler.cpp"
grep -Eq 'update_fw_metrics\(TrajLNS& lns, const TimePoint' "$ROOT_DIR/src/dp_fork/flow.cpp"
grep -Eq 'dist2path.size\(\) > 8192' "$ROOT_DIR/src/dp_fork/flow.cpp"

# S1-M1 routing-supply levers: ALT landmark count, subset-8 admissible bound,
# stuck-first admission for the scarce guide-A* slots, and [PROG] fleet
# progress telemetry. Every runtime knob must have a gate, tests, bench
# passthrough, verify_knobs coverage, and a [Knobs] banner token.
test -f "$ROOT_DIR/src/dp_fork/alt_subset.h"
test -f "$ROOT_DIR/src/dp_fork/guide_admission.h"
test -f "$ROOT_DIR/tests/alt_subset_test.cpp"
test -f "$ROOT_DIR/tests/guide_admission_test.cpp"
grep -Eq 'std::getenv\("LORR_ALT_K"\)' "$ROOT_DIR/src/dp_fork/dist_oracle.h"
grep -Eq 'std::getenv\("LORR_ALT_SEL"\)' "$ROOT_DIR/src/dp_fork/dist_oracle.h"
grep -Eq 'std::getenv\("LORR_ALT_SUBSET"\)' "$ROOT_DIR/src/dp_fork/alt_subset.h"
grep -Eq 'std::getenv\("LORR_GUIDE_ADMIT"\)' "$ROOT_DIR/src/dp_fork/guide_admission.h"
grep -Eq 'std::getenv\("LORR_GUIDE_ADMIT_FILL"\)' "$ROOT_DIR/src/dp_fork/guide_admission.h"
grep -Eq 'std::getenv\("LORR_PROG_LOG"\)' "$ROOT_DIR/src/dp_fork/guide_admission.h"
grep -Eq 'std::getenv\(name\)' "$ROOT_DIR/src/dp_fork/h0_probe.h"
grep -Eq 'LORR_ANTI_OSC' "$ROOT_DIR/src/dp_fork/h0_probe.h"
# (superseded 2026-07-03: alt_k wiring moved into DistOracle::init_full —
# the single bring-up path both entry points share; pinned above.)
grep -Eq 'init\(env, alt_k\(\), 3072\)' "$ROOT_DIR/src/dp_fork/dist_oracle.h"
grep -Eq 'alt_selection_mix' "$ROOT_DIR/src/dp_fork/dist_oracle.h"
grep -Eq 'choose_next_landmark_seed' "$ROOT_DIR/src/dp_fork/dist_oracle.h"
# (superseded 2026-07-03: subset-cache sizing lives in init_full now.)
grep -Eq 'resize_alt_subset_cache\(env->num_of_agents\)' "$ROOT_DIR/src/dp_fork/dist_oracle.h"
grep -Eq 'DistOracle::reset_altq_episode' "$ROOT_DIR/src/dp_fork/planner.cpp"
grep -Eq 'DistOracle::emit_altq_log' "$ROOT_DIR/src/dp_fork/planner.cpp"
grep -Eq 'alt_h_agent' "$ROOT_DIR/src/dp_fork/dist_oracle.h"
grep -Eq 'record_alt_query' "$ROOT_DIR/src/dp_fork/dist_oracle.h"
grep -Eq 'record_alt_plateau' "$ROOT_DIR/src/dp_fork/dist_oracle.h"
grep -Eq 'ensure_from_tables' "$ROOT_DIR/src/dp_fork/alt_subset.h"
grep -Eq 'alt_subset_cache\.ensure_from_tables' "$ROOT_DIR/src/dp_fork/dist_oracle.h"
grep -Eq 'DistOracle::alt_h_agent' "$ROOT_DIR/src/dp_fork/search.cpp"
grep -Eq 'DistOracle::alt_h_agent' "$ROOT_DIR/src/dp_fork/pibt.cpp"
grep -Eq 'GuideAdmission::anti_osc_prefers' "$ROOT_DIR/src/dp_fork/pibt.cpp"
grep -Eq 'remember_anti_osc_prev_loc' "$ROOT_DIR/src/dp_fork/pibt.cpp"
grep -Eq 'GuideAdmission::rank_stuck_first' "$ROOT_DIR/src/dp_fork/planner.cpp"
grep -Eq 'GuideAdmission::emit_prog' "$ROOT_DIR/src/dp_fork/planner.cpp"
grep -Eq 'admitted_stuck' "$ROOT_DIR/src/dp_fork/routing_supply.h"
grep -Eq 'admitted_backlog' "$ROOT_DIR/src/dp_fork/routing_supply.h"
grep -Eq 'gradient_carried' "$ROOT_DIR/src/dp_fork/routing_supply.h"
grep -Eq 'parse_altq_log' "$ROOT_DIR/scripts/kpi_extra.py"
grep -Eq 'parse_altq_log' "$ROOT_DIR/scripts/analyze_run.py"
grep -Eq 'parse_progress_log' "$ROOT_DIR/scripts/kpi_extra.py"
grep -Eq 'parse_progress_log' "$ROOT_DIR/scripts/analyze_run.py"
grep -Eq 'alt_subset_test' "$ROOT_DIR/CMakeLists.txt"
grep -Eq 'guide_admission_test' "$ROOT_DIR/CMakeLists.txt"
grep -Eq 'h0_probe_m1' "$ROOT_DIR/CMakeLists.txt"
grep -Eq 'h0_probe_alt_sel_mix' "$ROOT_DIR/CMakeLists.txt"
grep -Eq -- '-e LORR_H0[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq -- '-e LORR_ALT[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq -- '-e LORR_ALT_K[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq -- '-e LORR_ALT_SEL[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq -- '-e LORR_ALT_SUBSET[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq -- '-e LORR_GUIDE_ADMIT[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq -- '-e LORR_PROG_LOG[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq -- '-e LORR_ANTI_OSC[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq '"LORR_ALT_SUBSET": \("alt_subset", False, "opt-in"\)' "$ROOT_DIR/scripts/verify_knobs.py"
grep -Eq '"LORR_GUIDE_ADMIT": \("guide_admit", False, "stuck"\)' "$ROOT_DIR/scripts/verify_knobs.py"
grep -Eq '"LORR_GUIDE_ADMIT_FILL": \("guide_admit_fill", None, "map"\)' "$ROOT_DIR/scripts/verify_knobs.py"
grep -Eq '"LORR_PROG_LOG": \("prog_log", False, "opt-in"\)' "$ROOT_DIR/scripts/verify_knobs.py"
grep -Eq '"LORR_ANTI_OSC": \("anti_osc", False, "opt-in"\)' "$ROOT_DIR/scripts/verify_knobs.py"
grep -Eq '"LORR_ALT_K": \("alt_k", "16", "alt-k"\)' "$ROOT_DIR/scripts/verify_knobs.py"
grep -Eq '"LORR_ALT_SEL": \("alt_sel", "fp", "alt-sel"\)' "$ROOT_DIR/scripts/verify_knobs.py"
grep -Eq 'alt_k=' "$ROOT_DIR/src/TaskScheduler.cpp"
grep -Eq 'alt_sel=' "$ROOT_DIR/src/TaskScheduler.cpp"
grep -Eq 'onoff\("alt_subset", DPFork::AltSubset::enabled\(\)\)' "$ROOT_DIR/src/TaskScheduler.cpp"
grep -Eq 'onoff\("guide_admit", DPFork::GuideAdmission::stuck_enabled\(\)\)' "$ROOT_DIR/src/TaskScheduler.cpp"
grep -Eq 'onoff\("guide_admit_fill", DPFork::GuideAdmission::admit_fill_enabled\(' "$ROOT_DIR/src/TaskScheduler.cpp"
grep -Eq 'onoff\("prog_log", DPFork::GuideAdmission::prog_log_enabled\(\)\)' "$ROOT_DIR/src/TaskScheduler.cpp"
grep -Eq 'onoff\("anti_osc", DPFork::H0Probe::anti_osc_enabled\(\)\)' "$ROOT_DIR/src/TaskScheduler.cpp"

# S2 crisscross guidance: map-gated, env-overridable, wired into the fork
# A* edge cost in the same time-step units as g (the I3 unit lesson).
test -f "$ROOT_DIR/src/dp_fork/guidance.h"
test -f "$ROOT_DIR/src/dp_fork/map_config.h"
grep -Eq 'LORR_GUIDE' "$ROOT_DIR/src/dp_fork/guidance.h"
grep -Eq 'LORR_GUIDE_P' "$ROOT_DIR/src/dp_fork/guidance.h"
grep -Eq 'Guidance::edge_penalty' "$ROOT_DIR/src/dp_fork/search.cpp"
grep -Eq 'identify_map' "$ROOT_DIR/src/dp_fork/planner.cpp"

# Parallel guide-path build: map-default gate, bench passthrough, knob
# verification, banner, and planner dispatch all share the same enabled/allowed
# gate sources.
test -f "$ROOT_DIR/src/dp_fork/parallel_guide.h"
grep -Eq 'LORR_GUIDE_PAR' "$ROOT_DIR/src/dp_fork/parallel_guide.h"
grep -Eq 'std::getenv\("LORR_GUIDE_PAR"\)' "$ROOT_DIR/src/dp_fork/parallel_guide.h"
grep -Eq 'std::getenv\("LORR_GUIDE_PAR_BATCH"\)' "$ROOT_DIR/src/dp_fork/parallel_guide.h"
grep -Eq 'guide_par_map_default\(\)' "$ROOT_DIR/src/dp_fork/parallel_guide.h"
grep -Eq 'guide_par_batch_map_default\(\)' "$ROOT_DIR/src/dp_fork/parallel_guide.h"
grep -Eq 'guide_par_below_large_gate_map_default\(\)' "$ROOT_DIR/src/dp_fork/parallel_guide.h"
grep -Eq 'guide_par_allowed' "$ROOT_DIR/src/dp_fork/parallel_guide.h"
grep -Eq 'guide_par_batch_size' "$ROOT_DIR/src/dp_fork/parallel_guide.h"
grep -Eq 'guide_par_dist_oracle_safe' "$ROOT_DIR/src/dp_fork/parallel_guide.h"
grep -Eq 'batch_begin' "$ROOT_DIR/src/dp_fork/parallel_guide.h"
test -f "$ROOT_DIR/tests/parallel_guide_flow_snapshot_test.cpp"
test -f "$ROOT_DIR/tests/parallel_guide_gate_test.cpp"
grep -Eq 'parallel_guide_flow_snapshot_test' "$ROOT_DIR/CMakeLists.txt"
grep -Eq 'parallel_guide_gate_test' "$ROOT_DIR/CMakeLists.txt"
grep -Eq 'stale flow snapshot' "$ROOT_DIR/tests/parallel_guide_flow_snapshot_test.cpp"
grep -Eq -- '-e LORR_GUIDE_PAR[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq -- '-e LORR_GUIDE_PAR_BATCH[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq -- '-e LORR_GUIDE_MS[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq -- '-e LORR_GUIDE_SHARE[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq -- '-e LORR_GUIDE_ADMIT_FILL[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq -- '-e LORR_GOAL_BFS[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq -- '-e LORR_GOAL_BFS_PREFETCH[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq -- '-e LORR_GOAL_BFS_PREFETCH_THREADS[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq '"LORR_GUIDE_PAR": \("guide_par", None, "map"\)' "$ROOT_DIR/scripts/verify_knobs.py"
grep -Eq '"LORR_GUIDE_MS": \("guide_ms", "-1", "map-nonnegative-int"\)' "$ROOT_DIR/scripts/verify_knobs.py"
grep -Eq '"LORR_GUIDE_SHARE": \("guide_share", "off", "map-share"\)' "$ROOT_DIR/scripts/verify_knobs.py"
grep -Eq '"LORR_GUIDE_ADMIT_FILL": \("guide_admit_fill", None, "map"\)' "$ROOT_DIR/scripts/verify_knobs.py"
grep -Eq '"LORR_GOAL_BFS": \("goal_bfs", False, "opt-in"\)' "$ROOT_DIR/scripts/verify_knobs.py"
grep -Eq '"LORR_GOAL_BFS_PREFETCH": \("goal_bfs_prefetch", False, "opt-in"\)' "$ROOT_DIR/scripts/verify_knobs.py"
grep -Eq 'onoff\("goal_bfs_prefetch", DPFork::GoalBfsPrefetch::enabled\(\)\)' "$ROOT_DIR/src/TaskScheduler.cpp"
grep -Eq 'onoff\("guide_par", DPFork::guide_par_enabled\(\)\)' "$ROOT_DIR/src/TaskScheduler.cpp"
grep -Eq 'onoff\("guide_par_allowed", DPFork::guide_par_allowed\(env\)\)' "$ROOT_DIR/src/TaskScheduler.cpp"
grep -Eq 'guide_share=' "$ROOT_DIR/src/TaskScheduler.cpp"
grep -Eq 'guide_admit_fill' "$ROOT_DIR/src/TaskScheduler.cpp"
grep -Eq 'StaticGuide::guide_share\(\) >= 0' "$ROOT_DIR/src/TaskScheduler.cpp"
grep -Eq 'onoff\("goal_bfs", DPFork::DistOracle::goal_bfs_enabled\(\)\)' "$ROOT_DIR/src/TaskScheduler.cpp"
grep -Eq 'guide_par_map_default\(\) = mc0.guide_par' "$ROOT_DIR/src/TaskScheduler.cpp"
grep -Eq 'guide_par_batch_map_default\(\) = mc0.guide_par_batch' "$ROOT_DIR/src/TaskScheduler.cpp"
grep -Eq 'guide_par_below_large_gate_map_default\(\) = mc0.guide_par_below_large_gate' "$ROOT_DIR/src/TaskScheduler.cpp"
grep -Eq 'guide_share_map_default\(\) = mc0.guide_share' "$ROOT_DIR/src/TaskScheduler.cpp"
grep -Eq 'admit_fill_map_default\(\) = mc0.guide_admit_fill' "$ROOT_DIR/src/TaskScheduler.cpp"
grep -Eq 'guide_ms=' "$ROOT_DIR/src/TaskScheduler.cpp"
grep -Eq 'DPFork::guide_par_allowed\(env\) &&' "$ROOT_DIR/src/dp_fork/planner.cpp"
grep -Eq 'guide_par_map_default\(\) = mc.guide_par' "$ROOT_DIR/src/dp_fork/planner.cpp"
grep -Eq 'guide_par_batch_map_default\(\) = mc.guide_par_batch' "$ROOT_DIR/src/dp_fork/planner.cpp"
grep -Eq 'guide_par_below_large_gate_map_default\(\) = mc.guide_par_below_large_gate' "$ROOT_DIR/src/dp_fork/planner.cpp"
grep -Eq 'guide_share_map_default\(\) = mc.guide_share' "$ROOT_DIR/src/dp_fork/planner.cpp"
grep -Eq 'admit_fill_map_default\(\) = mc.guide_admit_fill' "$ROOT_DIR/src/dp_fork/planner.cpp"
grep -Eq 'GuideAdmission::admission_order' "$ROOT_DIR/src/dp_fork/planner.cpp"
grep -Eq 'StaticGuide::guide_share\(\) >= 0' "$ROOT_DIR/src/dp_fork/planner.cpp"
grep -Eq 'DPFork::guide_par_dist_oracle_safe\(\)' "$ROOT_DIR/src/dp_fork/planner.cpp"
grep -Eq 'GuideBudget::guide_ms_cap\(\)' "$ROOT_DIR/src/dp_fork/planner.cpp"
grep -Eq 'int guide_share\(\)' "$ROOT_DIR/src/dp_fork/static_guidance.h"
grep -Eq 'bool admit_fill_enabled\(\)' "$ROOT_DIR/src/dp_fork/guide_admission.h"
grep -Eq 'bool guide_par = false;' "$ROOT_DIR/src/dp_fork/map_config.h"
grep -Eq 'int guide_par_batch = 0;' "$ROOT_DIR/src/dp_fork/map_config.h"
grep -Eq 'bool guide_par_below_large_gate = false;' "$ROOT_DIR/src/dp_fork/map_config.h"
grep -Eq 'int guide_share = -1;' "$ROOT_DIR/src/dp_fork/map_config.h"
grep -Eq 'bool guide_admit_fill = false;' "$ROOT_DIR/src/dp_fork/map_config.h"
grep -Eq 'with_guide_share\(' "$ROOT_DIR/src/dp_fork/map_config.h"
grep -Eq 'with_guide_admit_fill\(' "$ROOT_DIR/src/dp_fork/map_config.h"
grep -Eq '\{"orz900d"' "$ROOT_DIR/src/dp_fork/map_config.h"
grep -Eq ', 80\)' "$ROOT_DIR/src/dp_fork/map_config.h"
grep -Eq 'with_guide_par_below_large_gate' "$ROOT_DIR/src/dp_fork/map_config.h"
grep -Eq 'with_guide_par\(with_fw_ms\(\{"iron", false, 8, 6000\}, -1\), 256\)' "$ROOT_DIR/src/dp_fork/map_config.h"
grep -Eq 'parallel_guide_gate_test.cpp' "$ROOT_DIR/Makefile"

# Idle guide pruning: kept as an opt-in probe because remote A/B reduced wall
# time but regressed task count. The pure policy is unit-tested; this guard pins
# wiring through bench passthrough, verifier, banner and planner.
test -f "$ROOT_DIR/src/dp_fork/guide_budget.h"
grep -Eq 'LORR_SKIP_IDLE_GUIDE' "$ROOT_DIR/src/dp_fork/guide_budget.h"
grep -Eq -- '-e LORR_SKIP_IDLE_GUIDE[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq '"LORR_SKIP_IDLE_GUIDE": \("skip_idle_guide", False, "opt-in"\)' "$ROOT_DIR/scripts/verify_knobs.py"
grep -Eq 'onoff\("skip_idle_guide", DPFork::GuideBudget::skip_idle_guide_enabled' "$ROOT_DIR/src/TaskScheduler.cpp"
grep -Eq 'GuideBudget::decide_refresh' "$ROOT_DIR/src/dp_fork/planner.cpp"
grep -Eq 'trajLNS.traj_dists\[i\].open.clear\(\)' "$ROOT_DIR/src/dp_fork/planner.cpp"
grep -Eq 'trajLNS.traj_dists\[i\].dist2path.clear\(\)' "$ROOT_DIR/src/dp_fork/planner.cpp"

# Guide rebuild ordering: keep the mechanism available for explicit probes, but
# do not ship it as a production map default. The 955370d regression made
# deadline-limited guide ordering suspect on large congested maps.
test -f "$ROOT_DIR/src/dp_fork/guide_order.h"
grep -Eq 'bool deadline_guide_order = false;' "$ROOT_DIR/src/dp_fork/map_config.h"
! grep -Eq 'with_deadline_guide_order\(\{"iron"' "$ROOT_DIR/src/dp_fork/map_config.h"
! grep -Eq 'with_deadline_guide_order\(\{"orz900d"' "$ROOT_DIR/src/dp_fork/map_config.h"
! grep -Eq 'with_deadline_guide_order\(\{"fulfill"' "$ROOT_DIR/src/dp_fork/map_config.h"
grep -Eq 'deadline_guide_order' "$ROOT_DIR/src/dp_fork/planner.cpp"
grep -Eq 'rank_agents' "$ROOT_DIR/src/dp_fork/guide_order.h"
grep -Eq 'GuideOrder::rank_agents' "$ROOT_DIR/src/dp_fork/planner.cpp"
grep -Eq 'for \(int i : guide_order\)' "$ROOT_DIR/src/dp_fork/planner.cpp"
grep -Eq 'preferred_order' "$ROOT_DIR/src/dp_fork/parallel_guide.h"

# EPIBT(3) opt-in action sampler (arena port, src/dp_fork/epibt_core.h).
# R2 — knobs are registered AT BIRTH in all three places, or the A/B is
# silently inert (the missing-passthrough incident): docker -e passthrough
# in bench.sh, verify_knobs.py KNOB_MAP (opt-in, default OFF per R3), and
# the [Knobs] banner calling the REAL gate (DPFork::EPIBT::enabled()),
# never a duplicated reimplementation.
test -f "$ROOT_DIR/src/dp_fork/epibt_core.h"
grep -Eq 'std::getenv\("LORR_EPIBT"\)' "$ROOT_DIR/src/dp_fork/epibt_core.h"
grep -Eq 'std::getenv\("LORR_EPIBT_AGE"\)' "$ROOT_DIR/src/dp_fork/epibt_core.h"
grep -Eq 'std::getenv\("LORR_EPIBT_SA"\)' "$ROOT_DIR/src/dp_fork/epibt_core.h"
grep -Eq 'std::getenv\("LORR_EPIBT_COMMIT1"\)' "$ROOT_DIR/src/dp_fork/epibt_core.h"
grep -Eq 'std::getenv\("LORR_EPIBT_FLOW_OP"\)' "$ROOT_DIR/src/dp_fork/epibt_core.h"
grep -Eq 'std::getenv\("LORR_EPIBT_STRAIGHT_OP"\)' "$ROOT_DIR/src/dp_fork/epibt_core.h"
grep -Eq 'std::getenv\("LORR_EPIBT_RACE"\)' "$ROOT_DIR/src/dp_fork/epibt_race.h"
grep -Eq 'std::getenv\("LORR_EPIBT_RACE_K"\)' "$ROOT_DIR/src/dp_fork/epibt_race.h"
grep -Eq 'std::getenv\("LORR_RACE_MEM_LOG"\)' "$ROOT_DIR/src/dp_fork/epibt_race.h"
grep -Eq -- '-e LORR_EPIBT[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq -- '-e LORR_EPIBT_AGE[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq -- '-e LORR_EPIBT_SA[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq -- '-e LORR_EPIBT_COMMIT1[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq -- '-e LORR_EPIBT_FLOW_OP[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq -- '-e LORR_EPIBT_STRAIGHT_OP[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq -- '-e LORR_EPIBT_RACE[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq -- '-e LORR_EPIBT_RACE_K[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq -- '-e LORR_RACE_MEM_LOG[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq '"LORR_EPIBT": \("epibt", False, "opt-in"\)' "$ROOT_DIR/scripts/verify_knobs.py"
grep -Eq '"LORR_EPIBT_AGE": \("epibt_age", False, "opt-in"\)' "$ROOT_DIR/scripts/verify_knobs.py"
grep -Eq '"LORR_EPIBT_SA": \("epibt_sa", False, "opt-in"\)' "$ROOT_DIR/scripts/verify_knobs.py"
grep -Eq '"LORR_EPIBT_COMMIT1": \("epibt_commit1", False, "opt-in"\)' "$ROOT_DIR/scripts/verify_knobs.py"
grep -Eq '"LORR_EPIBT_FLOW_OP": \("epibt_flow_op", False, "opt-in"\)' "$ROOT_DIR/scripts/verify_knobs.py"
grep -Eq '"LORR_EPIBT_STRAIGHT_OP": \("epibt_straight_op", False, "opt-in"\)' "$ROOT_DIR/scripts/verify_knobs.py"
grep -Eq '"LORR_EPIBT_RACE": \("epibt_race", False, "opt-in"\)' "$ROOT_DIR/scripts/verify_knobs.py"
grep -Eq '"LORR_RACE_MEM_LOG": \("race_mem_log", False, "opt-in"\)' "$ROOT_DIR/scripts/verify_knobs.py"
grep -Eq '"LORR_EPIBT_RACE_K": \("epibt_race_k", "0", "epibt-race-k"\)' "$ROOT_DIR/scripts/verify_knobs.py"
grep -Eq 'onoff\("epibt", DPFork::EPIBT::enabled\(\)\)' "$ROOT_DIR/src/TaskScheduler.cpp"
grep -Eq 'onoff\("epibt_sa", DPFork::EPIBT::sa_enabled\(\)\)' "$ROOT_DIR/src/TaskScheduler.cpp"
grep -Eq 'onoff\("epibt_commit1", DPFork::EPIBT::commit1_enabled\(\)\)' "$ROOT_DIR/src/TaskScheduler.cpp"
grep -Eq 'onoff\("epibt_flow_op", DPFork::EPIBT::flow_op_enabled\(\)\)' "$ROOT_DIR/src/TaskScheduler.cpp"
grep -Eq 'onoff\("epibt_straight_op", DPFork::EPIBT::straight_op_enabled\(\)\)' "$ROOT_DIR/src/TaskScheduler.cpp"
grep -Eq 'onoff\("epibt_age", DPFork::EPIBT::age_enabled\(\)\)' "$ROOT_DIR/src/TaskScheduler.cpp"
grep -Eq 'onoff\("epibt_race", DPFork::EpibtRace::enabled\(\)\)' "$ROOT_DIR/src/TaskScheduler.cpp"
grep -Eq 'onoff\("race_mem_log", DPFork::EpibtRace::mem_log_enabled\(\)\)' "$ROOT_DIR/src/TaskScheduler.cpp"
grep -Eq 'epibt_race_k=.*DPFork::EpibtRace::race_k\(\)' "$ROOT_DIR/src/TaskScheduler.cpp"
# The fork planner dispatches on the same single gate, and the EPIBT path
# keeps the R4 staging contract (same actions shape, env never mutated).
# EPIBT sits ON TOP of the guidance machinery (E0: skipping the shared
# setup + guide-path/flow phase measured -44% on warehouse): the dispatch
# happens AFTER setup/guide/flow, with the remaining (PIBT-share) budget
# and the episode TrajLNS so h ranks with get_gp_h like the incumbent PIBT.
grep -Eq 'if \(EPIBT::enabled\(\)\)' "$ROOT_DIR/src/dp_fork/planner.cpp"
grep -Eq 'EPIBT::core\(\)\.plan\(epibt_budget_ms, actions, env, num_steps' "$ROOT_DIR/src/dp_fork/planner.cpp"
grep -Eq 'DPFork::EpibtRace::plan\(env, request\)' "$ROOT_DIR/src/dp_fork/planner.cpp"
grep -Eq 'skipped=epibt_age' "$ROOT_DIR/src/dp_fork/planner.cpp"
grep -Eq 'shared_hash_before' "$ROOT_DIR/src/dp_fork/planner.cpp"
grep -Eq 'PlanOptions' "$ROOT_DIR/src/dp_fork/epibt_core.h"
grep -Eq 'reset_race_jitter' "$ROOT_DIR/src/dp_fork/epibt_core.h"
grep -Eq 'dummy_goals, &trajLNS\);' "$ROOT_DIR/src/dp_fork/planner.cpp"
grep -Eq 'get_gp_h\(\*lns_, k, cell\)' "$ROOT_DIR/src/dp_fork/epibt_core.h"
grep -Eq 'weighted_progress_score' "$ROOT_DIR/src/dp_fork/epibt_core.h"
grep -Eq 'Restarts::sa_accept' "$ROOT_DIR/src/dp_fork/epibt_core.h"
grep -Eq 'flow_op_penalty' "$ROOT_DIR/src/dp_fork/epibt_core.h"
grep -Eq 'straight_op_penalty' "$ROOT_DIR/src/dp_fork/epibt_core.h"
test -f "$ROOT_DIR/tests/epibt_race_test.cpp"
grep -Eq 'epibt_race_test\.cpp' "$ROOT_DIR/Makefile"

# Directed lane fields (src/dp_fork/lane_field.h): R2 registration at birth
# in all three places — bench.sh -e passthrough, verify_knobs.py KNOB_MAP
# (opt-in, R3 default OFF), [Knobs] banner via the REAL gate
# (DPFork::LaneField::enabled()). R1: weights are edge costs in base-unit 1
# (kOk=1 / kAgainst=10 — the winner's 10x ratio), never ticks, never masks.
test -f "$ROOT_DIR/src/dp_fork/lane_field.h"
grep -Eq 'std::getenv\("LORR_LANES"\)' "$ROOT_DIR/src/dp_fork/lane_field.h"
grep -Eq 'kOk = 1' "$ROOT_DIR/src/dp_fork/lane_field.h"
grep -Eq 'kAgainst = 10' "$ROOT_DIR/src/dp_fork/lane_field.h"
grep -Eq -- '-e LORR_LANES[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
# f1aa633: LORR_LANES became a THREE-STATE gate with a per-map default
# (fulfill ships true), so verify_knobs carries "map" semantics — unset
# env is skipped (the verifier cannot know the per-map expectation),
# explicit on/off still verifies strictly.
grep -Eq '"LORR_LANES": \("lanes", None, "map"\)' "$ROOT_DIR/scripts/verify_knobs.py"
grep -Eq 'onoff\("lanes", DPFork::LaneField::enabled\(\)\)' "$ROOT_DIR/src/TaskScheduler.cpp"
grep -Eq 'LaneField::instance\(\)\.init\(env, DPFork::identify_map\(env\)\)' "$ROOT_DIR/src/TaskScheduler.cpp"
test -f "$ROOT_DIR/tests/lane_field_test.cpp"
grep -Eq 'lane_field_test\.cpp' "$ROOT_DIR/Makefile"

# Orientation-aware h (src/dp_fork/orient_h.h): R2 birth registration in
# all three places, same contract as the lane-field block above.
test -f "$ROOT_DIR/src/dp_fork/orient_h.h"
grep -Eq 'std::getenv\("LORR_ORIENT"\)' "$ROOT_DIR/src/dp_fork/orient_h.h"
grep -Eq -- '-e LORR_ORIENT[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq '"LORR_ORIENT": \("orient", False, "opt-in"\)' "$ROOT_DIR/scripts/verify_knobs.py"
grep -Eq 'onoff\("orient", DPFork::OrientH::enabled\(\)\)' "$ROOT_DIR/src/TaskScheduler.cpp"
test -f "$ROOT_DIR/tests/orient_h_test.cpp"
grep -Eq 'orient_h_test\.cpp' "$ROOT_DIR/Makefile"

# Rotation-aware scheduler pickup cost (src/dp_fork/sched_orient.h): R2
# birth registration in all the same places. Reuses OrientH via the
# table APIs (decoupled from LORR_ORIENT), gated by its own
# LORR_SCHED_ORIENT, default OFF (the unset arm always shows off — no map
# flips sched_orient, so "opt-in" semantics like LORR_TRAFFIC).
test -f "$ROOT_DIR/src/dp_fork/sched_orient.h"
grep -Eq 'std::getenv\("LORR_SCHED_ORIENT"\)' "$ROOT_DIR/src/dp_fork/sched_orient.h"
grep -Eq -- '-e LORR_SCHED_ORIENT[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq '"LORR_SCHED_ORIENT": \("sched_orient", False, "opt-in"\)' "$ROOT_DIR/scripts/verify_knobs.py"
grep -Eq 'onoff\("sched_orient", DPFork::SchedOrient::enabled\(\)\)' "$ROOT_DIR/src/TaskScheduler.cpp"
test -f "$ROOT_DIR/tests/sched_orient_test.cpp"
grep -Eq 'sched_orient_test\.cpp' "$ROOT_DIR/Makefile"
# Ships OFF on every map (R3): the struct default stays false until a
# measured A/B flips one map in its own change set.
grep -Eq 'bool sched_orient = false;' "$ROOT_DIR/src/dp_fork/map_config.h"

# Lanes/orient WIRING: every consumer sits behind the same single gates
# (default OFF — the eval box sets no env vars): planner init is lazy
# (warm nothing; built() guard keeps it order-independent vs the
# scheduler's build), PIBT + EPIBT switch their ranking SOURCE to
# OrientH::h (the lanes live INSIDE the h, never as guide-path nudges),
# and the flow A* adds lane weights to g in base-edge units (R1).
# guidance.h stays untouched for the ungated mode (edge_penalty grep
# above).
grep -Eq 'LaneField::enabled\(\) && !LaneField::instance\(\)\.built\(\)' "$ROOT_DIR/src/dp_fork/planner.cpp"
grep -Eq 'OrientH::init\(env\)' "$ROOT_DIR/src/dp_fork/planner.cpp"
grep -Eq 'OrientH::h\(lns\.env, neighbor' "$ROOT_DIR/src/dp_fork/pibt.cpp"
grep -Eq 'OrientH::h\(lns\.env, prev_loc, prev_orientation, target\)' "$ROOT_DIR/src/dp_fork/pibt.cpp"
grep -Eq 'if \(OrientH::enabled\(\)\)' "$ROOT_DIR/src/dp_fork/epibt_core.h"
grep -Eq 'OrientH::h\(env_, cell, dir, goal_\[k\]\)' "$ROOT_DIR/src/dp_fork/epibt_core.h"
grep -Eq 'LaneField::enabled\(\) && LaneField::instance\(\)\.built\(\)' "$ROOT_DIR/src/dp_fork/search.cpp"
grep -Eq 'lanes\.weight\(curr->id, d\) - 1' "$ROOT_DIR/src/dp_fork/search.cpp"
# Per-map ship flags exist; declared defaults stay false. f1aa633 shipped
# fulfill lanes=true (gates passed BOTH regimes — the dual-budget rule),
# so the trailing-true guard now pins EXACTLY that one initializer:
# orient must never ship positionally, and no other map may flip lanes
# without updating this guard in the same validated change set.
grep -Eq 'bool lanes = false;' "$ROOT_DIR/src/dp_fork/map_config.h"
grep -Eq 'bool orient = false;' "$ROOT_DIR/src/dp_fork/map_config.h"
# fulfill ships lanes on (5th field true); initializer may have more
# trailing fields (fw/restarts/etc) — match the stable prefix. cap 0->6000
# (2026-07-02 density throttle: proxy_7500 3000t cap0=4332 -> cap6000=5605,
# +29%; no-op & DEFAULT-route-preserving below teamSize 6000 via the
# cap_requires_custom(cap, num_agents) seal condition).
grep -Eq '"fulfill", false, 2, 6000, true' "$ROOT_DIR/src/dp_fork/map_config.h"
# (The old positional ", true};" count guard was removed when fw/restarts
# trailing bools were added — the struct now has more fields; correctness
# of the aggregate initializers is verified by the actual compile steps in
# `make test-standalone`. The fulfill-lanes prefix check above is the
# meaningful R3 ship-flag assertion that remains stable.)

# Frank-Wolfe budget (2026-06-23): max_fw_passes default lowered 4 -> 1. FW is
# the dominant per-tick budget hog (iron guide_path 877ms/cycle = 94% of the
# planner). A profiled remote A/B proved the flow field is laid down in ONE
# pass: passes=1 holds the score on every FW-relevant map (random 2313 vs 2303,
# warehouse 5238 vs 5229 — far above the fw-OFF 4771, iron 671 vs 661) while
# slashing FW wall time (iron 877->68 ms/cycle = 13x). FW is NOT removed (the
# -5.1%/-8.8% losses are from passes=0); the struct default fw=true stays
# (random/warehouse NEED the field). LORR_FW_PASSES still overrides for probes.
# LORR_FW_MS additionally caps the FW wall slice for bench/probes without turning
# the flow field off. Production defaults keep non-iron maps uncapped (-1) to
# preserve the 9d93324 behavior; the broad ms-cap (6958d1f/b6c48cc) caused the
# 2026-06-26 -32% production regression (fulfill -50%, bos -20%, orz -16%).
# iron also ships uncapped after official submission 9ca1501 proved the 75ms
# rescue was a regression on both iron and the total score. Invalid negative env
# values fall back to the map default.
grep -Eq 'std::atoi\(p\) : 1;' "$ROOT_DIR/src/dp_fork/flow.cpp"
grep -Eq 'return n >= 1 \? n : 1;' "$ROOT_DIR/src/dp_fork/flow.cpp"
grep -Eq 'constexpr int kDefaultFwMsCap = -1;' "$ROOT_DIR/src/dp_fork/flow.cpp"
grep -Eq 'int& fw_ms_map_default\(\);' "$ROOT_DIR/src/dp_fork/flow.h"
grep -Eq 'int& fw_ms_map_default\(\)' "$ROOT_DIR/src/dp_fork/flow.cpp"
grep -Eq 'int fw_ms_cap\(\);' "$ROOT_DIR/src/dp_fork/flow.h"
grep -Eq 'int fw_ms_cap\(\)' "$ROOT_DIR/src/dp_fork/flow.cpp"
grep -Eq 'int& fw_replan_cap_map_default\(\);' "$ROOT_DIR/src/dp_fork/flow.h"
grep -Eq 'int& fw_replan_cap_map_default\(\)' "$ROOT_DIR/src/dp_fork/flow.cpp"
grep -Eq 'int fw_replan_cap\(\);' "$ROOT_DIR/src/dp_fork/flow.h"
grep -Eq 'int fw_replan_cap\(\)' "$ROOT_DIR/src/dp_fork/flow.cpp"
if awk '/int fw_ms_cap\(\)/,/^}/ { if ($0 ~ /static const int/) found=1 } END { exit found ? 0 : 1 }' "$ROOT_DIR/src/dp_fork/flow.cpp"; then
    echo "fw_ms_cap must not cache the first map default across maps" >&2
    exit 1
fi
grep -Eq 'LORR_FW_LOG' "$ROOT_DIR/src/dp_fork/flow.cpp"
grep -Eq '\[FWLOG\].*active_n' "$ROOT_DIR/src/dp_fork/flow.cpp"
grep -Eq 'replan_cap=' "$ROOT_DIR/src/dp_fork/flow.cpp"
grep -Eq 'std::getenv\("LORR_FW_MS"\)' "$ROOT_DIR/src/dp_fork/flow.cpp"
grep -Eq 'std::getenv\("LORR_FW_REPLAN_CAP"\)' "$ROOT_DIR/src/dp_fork/flow.cpp"
grep -Eq 'std::getenv\("LORR_FW_JACOBI"\)' "$ROOT_DIR/src/dp_fork/flow.cpp"
grep -Eq 'std::getenv\("LORR_FW_JACOBI_T"\)' "$ROOT_DIR/src/dp_fork/flow.cpp"
grep -Eq 'std::getenv\("LORR_FW_JACOBI_BATCH"\)' "$ROOT_DIR/src/dp_fork/flow.cpp"
grep -Eq 'std::getenv\("LORR_FW_MULTISTART"\)' "$ROOT_DIR/src/dp_fork/flow.cpp"
grep -Eq 'std::getenv\("LORR_FW_MULTISTART_N"\)' "$ROOT_DIR/src/dp_fork/flow.cpp"
grep -Eq 'std::getenv\("LORR_FW_NOPRICE"\)' "$ROOT_DIR/src/dp_fork/static_guidance.h"
grep -Eq 'live_pricing=' "$ROOT_DIR/src/dp_fork/static_guidance.h"
grep -Eq 'frank_wolfe_jacobi' "$ROOT_DIR/src/dp_fork/flow.cpp"
grep -Eq 'frank_wolfe_multistart' "$ROOT_DIR/src/dp_fork/flow.cpp"
grep -Eq 'flow_sumsq' "$ROOT_DIR/src/dp_fork/flow.cpp"
grep -Eq 'Restarts::seed_for' "$ROOT_DIR/src/dp_fork/flow.cpp"
grep -Eq 'fw_jacobi_test\.cpp' "$ROOT_DIR/Makefile"
grep -Eq 'fw_jacobi_test\.cpp' "$ROOT_DIR/CMakeLists.txt"
grep -Eq 'fw_multistart_test\.cpp' "$ROOT_DIR/Makefile"
grep -Eq 'fw_multistart_test\.cpp' "$ROOT_DIR/CMakeLists.txt"
grep -Eq 'return fw_ms_map_default\(\);' "$ROOT_DIR/src/dp_fork/flow.cpp"
grep -Eq 'return n >= 0 \? n : fw_ms_map_default\(\);' "$ROOT_DIR/src/dp_fork/flow.cpp"
grep -Eq 'return fw_replan_cap_map_default\(\);' "$ROOT_DIR/src/dp_fork/flow.cpp"
grep -Eq 'return n >= 0 \? n : fw_replan_cap_map_default\(\);' "$ROOT_DIR/src/dp_fork/flow.cpp"
grep -Eq 'std::chrono::milliseconds\(ms_cap\)' "$ROOT_DIR/src/dp_fork/flow.cpp"
grep -Eq 'fw_ms_map_default\(\) = mc0.fw_ms_cap;' "$ROOT_DIR/src/TaskScheduler.cpp"
grep -Eq 'fw_replan_cap_map_default\(\) = mc0.fw_replan_cap;' "$ROOT_DIR/src/TaskScheduler.cpp"
grep -Eq 'fw_ms_map_default\(\) = mc.fw_ms_cap;' "$ROOT_DIR/src/dp_fork/planner.cpp"
grep -Eq 'fw_replan_cap_map_default\(\) = mc.fw_replan_cap;' "$ROOT_DIR/src/dp_fork/planner.cpp"
grep -Eq 'fw_ms=' "$ROOT_DIR/src/TaskScheduler.cpp"
grep -Eq 'fw_replan_cap=' "$ROOT_DIR/src/TaskScheduler.cpp"
grep -Eq '"LORR_FW_MS": \("fw_ms", "-1", "map-nonnegative-int"\)' "$ROOT_DIR/scripts/verify_knobs.py"
grep -Eq '"LORR_FW_REPLAN_CAP": \("fw_replan_cap", "0", "map-nonnegative-int"\)' "$ROOT_DIR/scripts/verify_knobs.py"
grep -Eq '"LORR_FW_JACOBI": \("fw_jacobi", False, "opt-in"\)' "$ROOT_DIR/scripts/verify_knobs.py"
grep -Eq '"LORR_FW_MULTISTART": \("fw_multistart", False, "opt-in"\)' "$ROOT_DIR/scripts/verify_knobs.py"
grep -Eq '"LORR_FW_NOPRICE": \("fw_noprice", False, "opt-in"\)' "$ROOT_DIR/scripts/verify_knobs.py"
grep -Eq -- '-e LORR_FW_NOPRICE[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq -- '-e LORR_FW_MULTISTART[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq -- '-e LORR_FW_MULTISTART_N[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq 'onoff\("fw_multistart", DPFork::fw_multistart_enabled\(\)\)' "$ROOT_DIR/src/TaskScheduler.cpp"
grep -Eq 'onoff\("fw_noprice", DPFork::StaticGuide::fw_noprice_enabled\(\)\)' "$ROOT_DIR/src/TaskScheduler.cpp"
! grep -Eq 'std::atoi\(p\) : 4;' "$ROOT_DIR/src/dp_fork/flow.cpp"
grep -Eq 'bool fw = true;' "$ROOT_DIR/src/dp_fork/map_config.h"
grep -Eq 'int fw_ms_cap = -1;' "$ROOT_DIR/src/dp_fork/map_config.h"
grep -Eq 'int fw_replan_cap = 0;' "$ROOT_DIR/src/dp_fork/map_config.h"
grep -Eq 'with_fw_replan_cap' "$ROOT_DIR/src/dp_fork/map_config.h"
grep -Eq 'with_fw_ms\(\{"fulfill".*, -1\)' "$ROOT_DIR/src/dp_fork/map_config.h"
! grep -Eq 'without_fw' "$ROOT_DIR/src/dp_fork/map_config.h"

# Restart racing over PIBT rollouts (src/dp_fork/restart_racing.h): fills
# the FW-freed leftover episode budget in the INCUMBENT planner path. The
# rollout machinery is framework-coupled (no standalone replay), so this
# block guards the wiring; tests/restart_racing_test.cpp pins the pure
# layer (gate, seeds, class-preserving jitter, margin, scoring).
# R2 — knob registered AT BIRTH in all three places, via the REAL gate.
test -f "$ROOT_DIR/src/dp_fork/restart_racing.h"
grep -Eq 'std::getenv\("LORR_RESTARTS"\)' "$ROOT_DIR/src/dp_fork/restart_racing.h"
grep -Eq 'std::getenv\("LORR_RESTARTS_K"\)' "$ROOT_DIR/src/dp_fork/restart_racing.h"
grep -Eq 'std::getenv\("LORR_RACE_TPUT"\)' "$ROOT_DIR/src/dp_fork/restart_racing.h"
grep -Eq 'std::getenv\("LORR_RACE_SCORE"\)' "$ROOT_DIR/src/dp_fork/restart_racing.h"
grep -Eq 'std::getenv\("LORR_RACE_WRITEBACK"\)' "$ROOT_DIR/src/dp_fork/race_writeback.h"
grep -Eq 'std::getenv\("LORR_ACCEPT_LOG"\)' "$ROOT_DIR/src/dp_fork/race_accept_log.h"
grep -Eq 'std::getenv\("LORR_OPGEN_SCORE_LOG"\)' "$ROOT_DIR/src/dp_fork/op_gen_dump.h"
grep -Eq 'std::getenv\("LORR_BASE_DIVERSITY"\)' "$ROOT_DIR/src/dp_fork/restart_racing.h"
grep -Eq 'std::getenv\("LORR_BASE_RESTART"\)' "$ROOT_DIR/src/dp_fork/restart_racing.h"
grep -Eq 'std::getenv\("LORR_FW_REALLOC"\)' "$ROOT_DIR/src/dp_fork/fw_realloc.h"
grep -Eq -- '-e LORR_RESTARTS[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq -- '-e LORR_RESTARTS_K[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq -- '-e LORR_RACE_TPUT[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq -- '-e LORR_RACE_SCORE[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq -- '-e LORR_RACE_WRITEBACK[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq -- '-e LORR_ACCEPT_LOG[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq -- '-e LORR_OPGEN_SCORE_LOG[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
# LORR_TPUT_DIVERGE is a diagnostic-only knob (no solver behaviour, no verify_knobs
# entry), but it must still reach the Docker child or it is silent-inert there.
grep -Eq -- '-e LORR_TPUT_DIVERGE[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq -- '-e LORR_BASE_DIVERSITY[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq -- '-e LORR_BASE_RESTART[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq -- '-e LORR_FW_REALLOC[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq '"LORR_RESTARTS": \("restarts", None, "map"\)' "$ROOT_DIR/scripts/verify_knobs.py"
grep -Eq '"LORR_RACE_TPUT": \("race_tput", False, "opt-in"\)' "$ROOT_DIR/scripts/verify_knobs.py"
grep -Eq '"LORR_RACE_SCORE": \("race_score", "block", "race-score"\)' "$ROOT_DIR/scripts/verify_knobs.py"
grep -Eq '"LORR_RACE_WRITEBACK": \("race_writeback", "off", "race-writeback"\)' "$ROOT_DIR/scripts/verify_knobs.py"
grep -Eq '"LORR_ACCEPT_LOG": \("accept_log", False, "opt-in"\)' "$ROOT_DIR/scripts/verify_knobs.py"
grep -Eq '"LORR_OPGEN_SCORE_LOG": \("opgen_score_log", False, "opt-in"\)' "$ROOT_DIR/scripts/verify_knobs.py"
grep -Eq '"LORR_BASE_DIVERSITY": \("base_diversity", False, "opt-in"\)' "$ROOT_DIR/scripts/verify_knobs.py"
grep -Eq '"LORR_FW_REALLOC": \("fw_realloc", False, "opt-in"\)' "$ROOT_DIR/scripts/verify_knobs.py"
grep -Eq 'onoff\("restarts", DPFork::Restarts::enabled\(\)\)' "$ROOT_DIR/src/TaskScheduler.cpp"
grep -Eq 'onoff\("race_tput", DPFork::Restarts::throughput_objective_enabled\(\)\)' "$ROOT_DIR/src/TaskScheduler.cpp"
grep -Eq 'race_score=.*DPFork::Restarts::score_mode_name\(\)' "$ROOT_DIR/src/TaskScheduler.cpp"
grep -Eq 'race_writeback=.*DPFork::RaceWriteback::mode_name\(\)' "$ROOT_DIR/src/TaskScheduler.cpp"
grep -Eq 'onoff\("accept_log", DPFork::RaceAcceptLog::enabled\(\)\)' "$ROOT_DIR/src/TaskScheduler.cpp"
grep -Eq 'onoff\("opgen_score_log", DPFork::OpGenDump::score_enabled\(\)\)' "$ROOT_DIR/src/TaskScheduler.cpp"
grep -Eq 'onoff\("base_diversity", DPFork::Restarts::base_diversity_enabled\(\)\)' "$ROOT_DIR/src/TaskScheduler.cpp"
grep -Eq 'onoff\("fw_realloc", DPFork::FWRealloc::enabled\(\)\)' "$ROOT_DIR/src/TaskScheduler.cpp"
# Gate is checked in planner.cpp (R3 default OFF: snapshots + racing both
# sit behind it), the restart loop is hard-bounded, and the deadline margin
# formula min(50ms, remaining/10) exists in the single helper.
# Both anytime gates are still consulted together. Pinned as a substring, not as
# a whole `if (...)`: a third disjunct was added at planner.cpp:2346 and the
# literal-snippet form of this assertion went red on a semantically inert edit,
# taking `make test-standalone` down with it.
grep -Eq 'Restarts::planner_enabled\(\) \|\| Refine::enabled\(\)' "$ROOT_DIR/src/dp_fork/planner.cpp"
grep -Eq 'if \(Restarts::planner_enabled\(\)\)' "$ROOT_DIR/src/dp_fork/planner.cpp"
grep -Eq 'static_policy.skip_frank_wolfe \|\| DPFork::FWRealloc::enabled\(\)' "$ROOT_DIR/src/dp_fork/planner.cpp"
grep -Eq 'const int K = Restarts::restarts_k\(\);' "$ROOT_DIR/src/dp_fork/planner.cpp"
grep -Eq '!LocalPhi::enabled\(\) && !H0Probe::anti_osc_enabled\(\)' "$ROOT_DIR/src/dp_fork/planner.cpp"
grep -Eq 'restart < K' "$ROOT_DIR/src/dp_fork/planner.cpp"
grep -Eq 'proposals\(K\)' "$ROOT_DIR/src/dp_fork/planner.cpp"
grep -Eq 'results\(K\)' "$ROOT_DIR/src/dp_fork/planner.cpp"
grep -Eq 'kMaxRestarts = 8' "$ROOT_DIR/src/dp_fork/restart_racing.h"
grep -Eq 'want > 1024' "$ROOT_DIR/src/dp_fork/restart_racing.h"
grep -Eq 'want = kMaxRestarts' "$ROOT_DIR/src/dp_fork/restart_racing.h"
grep -Eq 'std::min<long long>\(50, remaining_ms / 10\)' "$ROOT_DIR/src/dp_fork/restart_racing.h"
grep -Eq 'remaining_ms <= Restarts::margin_ms\(remaining_ms\)' "$ROOT_DIR/src/dp_fork/planner.cpp"
grep -Eq 'Restarts::initial_base_seed\(\)' "$ROOT_DIR/src/dp_fork/planner.cpp"
grep -Eq 'Restarts::candidate_score' "$ROOT_DIR/src/dp_fork/planner.cpp"
grep -Eq 'round_throughput_score_v2' "$ROOT_DIR/src/dp_fork/op_objective.h"
grep -Eq 'OpGenDump::emit_score' "$ROOT_DIR/src/dp_fork/planner.cpp"
grep -Eq '\[OPGEN_SCORE\]' "$ROOT_DIR/scripts/opgen_corr.py"
grep -Eq 'RaceAcceptLog::emit' "$ROOT_DIR/src/dp_fork/planner.cpp"
grep -Eq 'followup_n=' "$ROOT_DIR/src/dp_fork/race_accept_log.h"
grep -Eq 'divergence=' "$ROOT_DIR/src/dp_fork/race_accept_log.h"
grep -Eq 'race_accept_ledger\.emit_due' "$ROOT_DIR/src/dp_fork/planner.cpp"
grep -Eq 'RaceWriteback::apply_traj_writeback' "$ROOT_DIR/src/dp_fork/planner.cpp"
grep -Eq 'RaceWriteback::apply_commit_writeback' "$ROOT_DIR/src/dp_fork/planner.cpp"
grep -Eq 'RaceWriteback::apply_committed_actions' "$ROOT_DIR/src/dp_fork/planner.cpp"
grep -Eq 'commit_apply' "$ROOT_DIR/src/dp_fork/planner.cpp"
grep -Eq 'commit_store' "$ROOT_DIR/src/dp_fork/race_writeback.h"
grep -Eq 'state_mismatch' "$ROOT_DIR/src/dp_fork/race_writeback.h"
grep -Eq 'sequential_slice_budget_ms' "$ROOT_DIR/src/dp_fork/epibt_race.h"
grep -Eq 'worker_budget_sum_ms' "$ROOT_DIR/src/dp_fork/planner.cpp"
grep -Eq 'parallel_safety' "$ROOT_DIR/src/dp_fork/epibt_race.h"
grep -Eq 'dist_oracle_lru' "$ROOT_DIR/src/dp_fork/epibt_race.h"
grep -Eq 'EPIBT::sa_enabled\(\)' "$ROOT_DIR/src/dp_fork/epibt_race.h"
grep -Eq 'EPIBT::opsa_enabled\(\)' "$ROOT_DIR/src/dp_fork/epibt_race.h"
grep -Eq 'OpGenVar::enabled\(\)' "$ROOT_DIR/src/dp_fork/epibt_race.h"
grep -Eq 'hash_trajlns' "$ROOT_DIR/src/dp_fork/epibt_race.h"
grep -Eq 'worker_model=core_clone' "$ROOT_DIR/src/dp_fork/planner.cpp"
! grep -Eq 'mt1\.seed\(0\)' "$ROOT_DIR/src/dp_fork/planner.cpp"
! grep -Eq 'srand\(0\)' "$ROOT_DIR/src/dp_fork/planner.cpp"
# Scoring rides the SAME ranking unit as the rollout (get_gp_h, R1) and the
# env restore between rollouts mirrors the incumbent restore (R4).
grep -Eq 'h_start\[i\] = get_gp_h\(trajLNS, i, original_states\[i\]\.location\)' "$ROOT_DIR/src/dp_fork/planner.cpp"
grep -Eq 'kRestartsRun' "$ROOT_DIR/inc/SolverStats.h"
grep -Eq 'kRestartsImproved' "$ROOT_DIR/src/dp_fork/planner.cpp"
test -f "$ROOT_DIR/tests/restart_racing_test.cpp"
test -f "$ROOT_DIR/tests/race_writeback_test.cpp"
test -f "$ROOT_DIR/tests/race_accept_log_test.cpp"
grep -Eq 'restart_racing_test\.cpp' "$ROOT_DIR/Makefile"
grep -Eq 'race_writeback_test\.cpp' "$ROOT_DIR/Makefile"
grep -Eq 'race_accept_log_test\.cpp' "$ROOT_DIR/Makefile"
grep -Eq 'op_gen_dump_test\.cpp' "$ROOT_DIR/Makefile"

# Flow-aware destroy-repair refine (src/dp_fork/refine.h): P1/P2 measurement
# arm. R2 registration must cover the real gate, docker env passthrough,
# verify_knobs, and the [Knobs] banner; K/PAR/THREADS/NBR are value knobs
# logged in [Refine] and must at least survive bench.sh.
test -f "$ROOT_DIR/src/dp_fork/refine.h"
grep -Eq 'std::getenv\("LORR_REFINE"\)' "$ROOT_DIR/src/dp_fork/refine.h"
grep -Eq -- '-e LORR_REFINE[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq -- '-e LORR_REFINE_K[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq -- '-e LORR_REFINE_PAR[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq -- '-e LORR_REFINE_THREADS[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq -- '-e LORR_REFINE_NBR[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq '"LORR_REFINE": \("refine", False, "opt-in"\)' "$ROOT_DIR/scripts/verify_knobs.py"
grep -Eq 'onoff\("refine", DPFork::Refine::enabled\(\)\)' "$ROOT_DIR/src/TaskScheduler.cpp"

# SA acceptance inside restart racing (LORR_SA, L4 bench prescription:
# tools/bench_l4.cpp — SA wins on open/dense + hd-delay snapshot classes,
# greedy seed + best-so-far retention mandatory; corridor classes flat).
# R2 birth registration in all three places, via the REAL three-state gate
# (sa_override()); the banner prints "auto" when unset because the
# effective state is map-dependent (MapConfig.sa_anneal).
grep -Eq 'std::getenv\("LORR_SA"\)' "$ROOT_DIR/src/dp_fork/restart_racing.h"
grep -Eq -- '-e LORR_SA[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq '"LORR_SA": \("sa", False, "opt-in"\)' "$ROOT_DIR/scripts/verify_knobs.py"
grep -Eq 'DPFork::Restarts::sa_override\(\)' "$ROOT_DIR/src/TaskScheduler.cpp"
# The planner dispatches on sa_enabled(map default) INSIDE the
# LORR_RESTARTS-gated path (R3: both knobs default OFF), with the greedy
# seed (identity_perm), local proposals (perturbed_perm), Metropolis
# acceptance (sa_accept) and unconditional best-so-far retention sharing
# the SAME bounded loop + margin as plain restarts.
grep -Eq 'Restarts::sa_enabled\(identify_map\(env\)\.sa_anneal\)' "$ROOT_DIR/src/dp_fork/planner.cpp"
grep -Eq 'Restarts::identity_perm\(post_setup_priority\)' "$ROOT_DIR/src/dp_fork/planner.cpp"
grep -Eq 'Restarts::perturbed_perm' "$ROOT_DIR/src/dp_fork/planner.cpp"
grep -Eq 'Restarts::sa_accept' "$ROOT_DIR/src/dp_fork/planner.cpp"
grep -Eq 'kSaT0Frac = 0.02' "$ROOT_DIR/src/dp_fork/restart_racing.h"
grep -Eq 'kSaCool = 0.85' "$ROOT_DIR/src/dp_fork/restart_racing.h"
# Per-map default: random/room/boston only, flipped via with_sa (never
# positionally — the trailing-true ship-flags grep above must stay valid).
grep -Eq 'bool sa_anneal = false;' "$ROOT_DIR/src/dp_fork/map_config.h"
grep -Eq 'with_sa\(\{"random-or-room"' "$ROOT_DIR/src/dp_fork/map_config.h"
grep -Eq 'with_sa\(\{"boston"' "$ROOT_DIR/src/dp_fork/map_config.h"
! grep -Eq 'with_sa\(\{"(fulfill|maze|orz900d|iron)"' "$ROOT_DIR/src/dp_fork/map_config.h"

# P1 winner-variant firing repair: warm-carry replan sets must reach PLNS /
# COOP / ASYNC workers instead of silently passing an empty set.
grep -Eq 'slot\.replan' "$ROOT_DIR/src/dp_fork/winner_gate.h"
grep -Eq 'carried_replan' "$ROOT_DIR/src/dp_fork/winner_gate.h"
grep -Eq 'solve_from\(bseed, breplan, bbud\)' "$ROOT_DIR/src/dp_fork/winner_gate.h"
grep -Eq 'coop\.solve_from\(lns\.paths\(\), carried_replan, remain\)' "$ROOT_DIR/src/dp_fork/winner_gate.h"
grep -Eq 'plns\.solve_from\(lns\.paths\(\), carried_replan, remain\)' "$ROOT_DIR/src/dp_fork/winner_gate.h"
! grep -Eq 'solve_from\([^;]*, \{\},' "$ROOT_DIR/src/dp_fork/winner_gate.h"

# Live congestion counter (src/dp_fork/congestion.h): the six-team meta's
# replacement for dynamic flow guidance (NCD-MIPT signal class) — per-cell
# occupancy counts over the first K steps of agents' current planned paths,
# added to successor ranking as W * count in gp_h step units (R1).
# R2 — knob registered AT BIRTH in all three places via the REAL gate
# (Congestion::enabled(), three-state like LORR_LANES; the banner prints
# the EFFECTIVE state because the map default is applied before it).
# LORR_CONG_W is the value knob (passthrough only, not banner-verified).
test -f "$ROOT_DIR/src/dp_fork/congestion.h"
grep -Eq 'std::getenv\("LORR_CONG"\)' "$ROOT_DIR/src/dp_fork/congestion.h"
grep -Eq 'std::getenv\("LORR_CONG_W"\)' "$ROOT_DIR/src/dp_fork/congestion.h"
grep -Eq -- '-e LORR_CONG[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq -- '-e LORR_CONG_W[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq '"LORR_CONG": \("cong", None, "map"\)' "$ROOT_DIR/scripts/verify_knobs.py"
grep -Eq 'onoff\("cong", DPFork::Congestion::enabled\(\)\)' "$ROOT_DIR/src/TaskScheduler.cpp"
grep -Eq 'Congestion::map_default_w\(\) = DPFork::identify_map\(env\)\.cong_w' "$ROOT_DIR/src/TaskScheduler.cpp"
grep -Eq '"LORR_PHI": \("phi", None, "map"\)' "$ROOT_DIR/scripts/verify_knobs.py"
grep -Eq 'onoff\("phi", DPFork::LocalPhi::enabled\(\)\)' "$ROOT_DIR/src/TaskScheduler.cpp"
grep -Eq 'LocalPhi::map_default\(\) = DPFork::identify_map\(env\)\.local_phi \? 1 : 0' "$ROOT_DIR/src/TaskScheduler.cpp"
# Production PIBT regret tie-break (Phase R) five-point registration.
grep -Eq 'std::getenv\("LORR_PIBT_REGRET"\)' "$ROOT_DIR/src/dp_fork/pibt_regret.h"
grep -Eq -- '-e LORR_PIBT_REGRET[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq '"LORR_PIBT_REGRET": \("pibt_regret", False, "opt-in"\)' "$ROOT_DIR/scripts/verify_knobs.py"
grep -Eq 'onoff\("pibt_regret", DPFork::PibtRegret::enabled\(\)\)' "$ROOT_DIR/src/TaskScheduler.cpp"
grep -Eq 'DPFork::PibtRegret::enabled\(\)' "$ROOT_DIR/src/dp_fork/pibt.cpp"
# Exact all-pairs oracle (P0) five-point registration.
grep -Eq 'std::getenv\("LORR_ALLPAIRS"\)' "$ROOT_DIR/src/dp_fork/allpairs_oracle.h"
grep -Eq -- '-e LORR_ALLPAIRS[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq '"LORR_ALLPAIRS": \("allpairs", False, "opt-in"\)' "$ROOT_DIR/scripts/verify_knobs.py"
grep -Eq 'onoff\("allpairs", DPFork::AllPairs::enabled\(\)\)' "$ROOT_DIR/src/TaskScheduler.cpp"
# P2 work-counter push bound (value knob: bench passthrough + wiring).
grep -Eq -- '-e LORR_PIBT_MAX_WORK[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq 'PibtWork::push_allowed' "$ROOT_DIR/src/dp_fork/pibt.cpp"
# BTPG v2 ghost switch five-point registration.
grep -Eq 'std::getenv\("LORR_BTPG_V2"\)' "$ROOT_DIR/src/dp_fork/btpg_switch.h"
grep -Eq '"LORR_BTPG_V2": \("btpg_v2", False, "opt-in"\)' "$ROOT_DIR/scripts/verify_knobs.py"
grep -Eq 'onoff\("btpg_v2", DPFork::BTPG::v2_enabled\(\)\)' "$ROOT_DIR/src/TaskScheduler.cpp"
# Wiring: counters rebuilt at EVERY rollout start — the incumbent episode
# AND each restart rollout (composability with LORR_RESTARTS: every
# restart must rank against the state the first rollout saw) — chosen
# destination cells accumulated per step, and BOTH rankers (PIBT successor
# loop + EPIBT op-endpoint, /*CONG-HOOK*/ marked) add the SAME gated
# W * level(cell) term from the single source (congestion.h).
CONG_REBUILDS=$(grep -c 'Congestion::counter().begin_episode(env)' "$ROOT_DIR/src/dp_fork/planner.cpp")
[ "$CONG_REBUILDS" -ge 2 ]
grep -Eq 'Congestion::counter\(\)\.add\(rolled_states\[aid\]\.location\)' "$ROOT_DIR/src/dp_fork/planner.cpp"
grep -Eq 'const int cong_w = Congestion::cong_w\(\);' "$ROOT_DIR/src/dp_fork/pibt.cpp"
grep -Eq 'cong_w \* Congestion::counter\(\)\.level\(neighbor\)' "$ROOT_DIR/src/dp_fork/pibt.cpp"
grep -Eq 'CONG-HOOK' "$ROOT_DIR/src/dp_fork/epibt_core.h"
grep -Eq 'Congestion::counter\(\)\.level\(p\.cell\[kOpLen\]\)' "$ROOT_DIR/src/dp_fork/epibt_core.h"
grep -Eq 'Congestion::counter\(\)\.begin_episode\(env\)' "$ROOT_DIR/src/dp_fork/epibt_core.h"
# R3: per-map default ships 0 (off) on EVERY map; R4: executor untouched.
grep -Eq 'int cong_w = 0;' "$ROOT_DIR/src/dp_fork/map_config.h"
! grep -Eq 'Congestion' "$ROOT_DIR/src/dp_fork/default_executor.cpp"
! grep -Eq 'Congestion' "$ROOT_DIR/src/Executor.cpp"
test -f "$ROOT_DIR/tests/congestion_test.cpp"
grep -Eq 'congestion_test\.cpp' "$ROOT_DIR/Makefile"

# Heap-greedy global task assignment (src/dp_fork/global_assign.h): the L5
# bench (tools/bench_sched.cpp) measured the default custom path's arbitrary
# agent order leaving 8.8-11.2% assignment-cost regret vs the Hungarian
# optimum; global-greedy order recovers ~70% at near-zero cost (verdict
# BUILD). R2 — knob registered AT BIRTH in all three places via the REAL gate
# (Congestion::/Restarts:: precedent): the gate function exists, bench.sh -e
# passthrough, verify_knobs.py KNOB_MAP (opt-in, R3 default OFF), and the
# [Knobs] banner calling DPFork::GlobalAssign::enabled() (never a duplicated
# reimplementation).
test -f "$ROOT_DIR/src/dp_fork/global_assign.h"
grep -Eq 'std::getenv\("LORR_GLOBAL_ASSIGN"\)' "$ROOT_DIR/src/dp_fork/global_assign.h"
grep -Eq -- '-e LORR_GLOBAL_ASSIGN[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq '"LORR_GLOBAL_ASSIGN": \("global_assign", None, "map"\)' "$ROOT_DIR/scripts/verify_knobs.py"
grep -Eq 'onoff\("global_assign", DPFork::GlobalAssign::enabled\(\)\)' "$ROOT_DIR/src/TaskScheduler.cpp"
# Routing + budget wiring: the gate forces CUSTOM (it replaces the TOP_K
# prefilter, which lives only in the custom path), the custom path calls
# GlobalAssign::assign instead of TOP_K, and the budget-confounder fix gives
# the global-assign arm the SAME /2 tier the DEFAULT delegation gets (not the
# custom path's /4 compute_scheduler_budget_ms tier) so an A/B isolates
# assignment quality, not the scheduler budget.
grep -Eq 'if \(DPFork::GlobalAssign::enabled\(\)\) \{' "$ROOT_DIR/src/TaskScheduler.cpp"
grep -Eq 'DPFork::GlobalAssign::assign\(env, proposed_schedule, free_agents' "$ROOT_DIR/src/TaskScheduler.cpp"
# Budget-confounder fix: the /2 tier now keys on the global-assign gate OR the
# min-cost-flow gate (both replace heap-greedy in the custom path and must be
# compared against the DEFAULT /2 delegation, not the custom /4 tier).
grep -Eq 'DPFork::GlobalAssign::enabled\(\) \|\|' "$ROOT_DIR/src/TaskScheduler.cpp"
grep -Eq 'time_limit / 2 - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE' "$ROOT_DIR/src/TaskScheduler.cpp"
# Burst guard + deadline discipline in the gate (t=0: free_agents*free_tasks
# can be millions of edges, so fall back to per-agent greedy above a cap;
# build loop deadline-checked like the default custom path).
grep -Eq 'kBurstPairCap = 2000000' "$ROOT_DIR/src/dp_fork/global_assign.h"
grep -Eq 'steady_clock::now\(\) > endtime' "$ROOT_DIR/src/dp_fork/global_assign.h"

# Production anytime-LNS gate (src/dp_fork/lns_gate.h): small-map A/Bs must
# prove activation in all three wiring points: bench.sh env passthrough,
# verify_knobs.py, and the [Knobs] banner calling the REAL gate.
test -f "$ROOT_DIR/src/dp_fork/lns_gate.h"
grep -Eq 'std::getenv\("LORR_LNS"\)' "$ROOT_DIR/src/dp_fork/lns_gate.h"
grep -Eq 'std::getenv\("LORR_LNS_PUSHINT"\)' "$ROOT_DIR/src/dp_fork/lns_gate.h"
grep -Eq 'std::getenv\("LORR_LNS_PRIO"\)' "$ROOT_DIR/src/dp_fork/lns_gate.h"
grep -Eq 'cfg\.pibt\.deferred_vacate = pushint_enabled\(\)' "$ROOT_DIR/src/dp_fork/lns_gate.h"
grep -Eq 'cfg\.priority_mode = priority_mode\(\)' "$ROOT_DIR/src/dp_fork/lns_gate.h"
grep -Eq 'ensure_lns_orient_ready\(env\)' "$ROOT_DIR/src/dp_fork/lns_gate.h"
grep -Eq 'lns_orient_cost_to_go\(env\)' "$ROOT_DIR/src/dp_fork/lns_gate.h"
grep -Eq 'lns\.set_agent_cell_heuristic' "$ROOT_DIR/src/dp_fork/lns_gate.h"
grep -Eq 'pibt_\.set_agent_heuristic\(gp_h_\)' "$ROOT_DIR/src/dp_fork/lacam_lns.h"
grep -Eq '"\[PUSHINT n=%d deferred=%lld completed=%lld expired=%lld leaked=%lld\]\\n"' "$ROOT_DIR/src/dp_fork/lns_gate.h"
grep -Eq -- '-e LORR_LNS[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq -- '-e LORR_LNS_PUSHINT[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq -- '-e LORR_LNS_PRIO[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq '"LORR_LNS": \("lns", None, "map"\)' "$ROOT_DIR/scripts/verify_knobs.py"
grep -Eq '"LORR_LNS_PUSHINT": \("lns_pushint", False, "opt-in"\)' "$ROOT_DIR/scripts/verify_knobs.py"
grep -Eq '"LORR_LNS_PRIO": \("lns_prio", "static", "lns-prio"\)' "$ROOT_DIR/scripts/verify_knobs.py"
grep -Eq 'onoff\("lns", DPFork::Lns::enabled\(\)\)' "$ROOT_DIR/src/TaskScheduler.cpp"
grep -Eq 'onoff\("lns_pushint", DPFork::Lns::pushint_enabled\(\)\)' "$ROOT_DIR/src/TaskScheduler.cpp"
grep -Eq 'lns_prio=.*DPFork::Lns::priority_mode_name\(\)' "$ROOT_DIR/src/TaskScheduler.cpp"

# 2024 Code-Archive audit scheduler levers (src/dp_fork/sched_extras.h +
# the steal-all path in src/reassignment.h): scheduler-side knob-gated mechanisms, ALL
# opt-in / default OFF (R3), each composing with the shipped heap-greedy
# global-assign path. NMS cost-shape + every-step stealing; Zn anonymous
# min-cost flow + per-cell cap; root/HCP-style pickup congestion, static
# narrow-cell penalties, doubleZ-style early-finish reservations, and task-age
# urgency discounts. R2 — every knob registered AT BIRTH in all
# three places (bench.sh -e passthrough, verify_knobs.py KNOB_MAP, [Knobs]
# banner via the REAL gate, never a duplicated reimplementation), default OFF.
test -f "$ROOT_DIR/src/dp_fork/sched_extras.h"
test -f "$ROOT_DIR/tests/sched_extras_test.cpp"
grep -Eq 'sched_extras_test\.cpp' "$ROOT_DIR/Makefile"

# 1. COST-SHAPE (LORR_COST_SHAPE = makespan|pickup|pickupk; K from
#    LORR_COST_K, default 5): reshapes the per-edge cost inside
#    GlobalAssign::assign. Default "makespan" (unchanged). NMS measured K=5
#    peak (RANDOM dist*1=7107 / *5=7277 / *6=7252).
grep -Eq 'std::getenv\("LORR_COST_SHAPE"\)' "$ROOT_DIR/src/dp_fork/sched_extras.h"
grep -Eq 'std::getenv\("LORR_COST_K"\)' "$ROOT_DIR/src/dp_fork/sched_extras.h"
grep -Eq 'return 5;' "$ROOT_DIR/src/dp_fork/sched_extras.h"
grep -Eq -- '-e LORR_COST_SHAPE[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq -- '-e LORR_COST_K[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq '"LORR_COST_SHAPE": \("cost_shape", False, "shape"\)' "$ROOT_DIR/scripts/verify_knobs.py"
grep -Eq 'onoff\("cost_shape", DPFork::SchedExtras::cost_shape_enabled\(\)\)' "$ROOT_DIR/src/TaskScheduler.cpp"
grep -Eq 'SchedExtras::shaped_cost\(' "$ROOT_DIR/src/dp_fork/global_assign.h"

# 2. SCHEDULER PICKUP CONGESTION (LORR_SCHED_CONG, W from
#    LORR_SCHED_CONG_W): root/HCP-style 3x3 pressure around current agent
#    cells, added to assignment cost in the same grid-step unit.
grep -Eq 'std::getenv\("LORR_SCHED_CONG"\)' "$ROOT_DIR/src/dp_fork/sched_extras.h"
grep -Eq 'std::getenv\("LORR_SCHED_CONG_W"\)' "$ROOT_DIR/src/dp_fork/sched_extras.h"
grep -Eq -- '-e LORR_SCHED_CONG[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq -- '-e LORR_SCHED_CONG_W[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq '"LORR_SCHED_CONG": \("sched_cong", False, "opt-in"\)' "$ROOT_DIR/scripts/verify_knobs.py"
grep -Eq 'onoff\("sched_cong", DPFork::SchedExtras::scheduler_congestion_enabled\(\)\)' "$ROOT_DIR/src/TaskScheduler.cpp"
grep -Eq 'make_pickup_pressure' "$ROOT_DIR/src/dp_fork/sched_extras.h"
grep -Eq 'assignment_pickup_bias' "$ROOT_DIR/src/dp_fork/global_assign.h"
grep -Eq 'pickup_bias_cost' "$ROOT_DIR/src/TaskScheduler.cpp"

# 3. NARROW PICKUP PENALTY (LORR_NARROW_PENALTY=N, 0=off default): static
#    edge/corridor pickup penalty from the root scheduler audit.
grep -Eq 'std::getenv\("LORR_NARROW_PENALTY"\)' "$ROOT_DIR/src/dp_fork/sched_extras.h"
grep -Eq -- '-e LORR_NARROW_PENALTY[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq '"LORR_NARROW_PENALTY": \("narrow", False, "count"\)' "$ROOT_DIR/scripts/verify_knobs.py"
grep -Eq 'onoff\("narrow", DPFork::SchedExtras::narrow_penalty_enabled\(\)\)' "$ROOT_DIR/src/TaskScheduler.cpp"
grep -Eq 'is_narrow_cell' "$ROOT_DIR/src/dp_fork/sched_extras.h"
grep -Eq 'assignment_pickup_bias' "$ROOT_DIR/src/dp_fork/global_assign.h"
grep -Eq 'assignment_pickup_bias' "$ROOT_DIR/src/TaskScheduler.cpp"

# 4. EARLY-FINISH RESERVATION (LORR_EARLY_FINISH, D from
#    LORR_EARLY_FINISH_D): final-leg agents may reserve leftover free tasks,
#    then bind them when the framework marks the agent free.
grep -Eq 'std::getenv\("LORR_EARLY_FINISH"\)' "$ROOT_DIR/src/dp_fork/sched_extras.h"
grep -Eq 'std::getenv\("LORR_EARLY_FINISH_D"\)' "$ROOT_DIR/src/dp_fork/sched_extras.h"
grep -Eq -- '-e LORR_EARLY_FINISH[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq -- '-e LORR_EARLY_FINISH_D[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq '"LORR_EARLY_FINISH": \("early_finish", False, "opt-in"\)' "$ROOT_DIR/scripts/verify_knobs.py"
grep -Eq 'onoff\("early_finish", DPFork::SchedExtras::early_finish_enabled\(\)\)' "$ROOT_DIR/src/TaskScheduler.cpp"
grep -Eq 'early_finish_candidate' "$ROOT_DIR/src/dp_fork/sched_extras.h"
grep -Eq 'apply_early_finish_reservations' "$ROOT_DIR/src/TaskScheduler.cpp"
grep -Eq 'reserve_early_finish_tasks' "$ROOT_DIR/src/TaskScheduler.cpp"

# 5. TASK AGE / URGENCY (LORR_TASK_AGE, W from LORR_TASK_AGE_W): older
#    not-yet-finished tasks get a bounded assignment-cost discount.
grep -Eq 'std::getenv\("LORR_TASK_AGE"\)' "$ROOT_DIR/src/dp_fork/sched_extras.h"
grep -Eq 'std::getenv\("LORR_TASK_AGE_W"\)' "$ROOT_DIR/src/dp_fork/sched_extras.h"
grep -Eq -- '-e LORR_TASK_AGE[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq -- '-e LORR_TASK_AGE_W[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq '"LORR_TASK_AGE": \("task_age", False, "opt-in"\)' "$ROOT_DIR/scripts/verify_knobs.py"
grep -Eq 'onoff\("task_age", DPFork::SchedExtras::task_age_enabled\(\)\)' "$ROOT_DIR/src/TaskScheduler.cpp"
grep -Eq 'apply_task_age' "$ROOT_DIR/src/dp_fork/sched_extras.h"
grep -Eq 'apply_task_age' "$ROOT_DIR/src/dp_fork/global_assign.h"
grep -Eq 'apply_task_age' "$ROOT_DIR/src/TaskScheduler.cpp"

# 6. PER-CELL CAP (LORR_PERCELL_CAP=N, 0=off default): at most N agents per
#    shared first-pickup cell per round (Zn location-conditioned spreading),
#    enforced in the GlobalAssign::assign sweep + burst fallback.
grep -Eq 'std::getenv\("LORR_PERCELL_CAP"\)' "$ROOT_DIR/src/dp_fork/sched_extras.h"
grep -Eq -- '-e LORR_PERCELL_CAP[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq '"LORR_PERCELL_CAP": \("percell_cap", False, "count"\)' "$ROOT_DIR/scripts/verify_knobs.py"
grep -Eq 'onoff\("percell_cap", DPFork::SchedExtras::percell_cap_enabled\(\)\)' "$ROOT_DIR/src/TaskScheduler.cpp"
grep -Eq 'cell_cap\.take\(' "$ROOT_DIR/src/dp_fork/global_assign.h"

# 7. ANONYMOUS MIN-COST FLOW (LORR_MINCOST_FLOW, default off): matches agents
#    to pickup CELLS anonymously (Hungarian when min(R,C)<=500 else an
#    auction/greedy fallback; burst guard mirrors global_assign). When on it
#    REPLACES heap-greedy in the custom global-assign path (forces CUSTOM,
#    same /2 budget tier, dispatched first in plan()).
grep -Eq 'std::getenv\("LORR_MINCOST_FLOW"\)' "$ROOT_DIR/src/dp_fork/sched_extras.h"
grep -Eq 'kHungarianMaxDim = 500' "$ROOT_DIR/src/dp_fork/sched_extras.h"
grep -Eq 'kBurstPairCap = 2000000' "$ROOT_DIR/src/dp_fork/sched_extras.h"
grep -Eq 'Reassignment::hungarian' "$ROOT_DIR/src/dp_fork/sched_extras.h"
grep -Eq -- '-e LORR_MINCOST_FLOW[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq '"LORR_MINCOST_FLOW": \("mincost_flow", False, "opt-in"\)' "$ROOT_DIR/scripts/verify_knobs.py"
grep -Eq 'onoff\("mincost_flow", DPFork::SchedExtras::mincost_flow_enabled\(\)\)' "$ROOT_DIR/src/TaskScheduler.cpp"
grep -Eq 'DPFork::SchedExtras::assign\(env, proposed_schedule, free_agents' "$ROOT_DIR/src/TaskScheduler.cpp"

# 8. EVERY-STEP STEALING (LORR_STEAL_ALL, default off): re-match ALL
#    not-started agents (idx_next_loc==0) each step instead of only the
#    lag>=kMinLag laggers, gated in refine_assignments via select_steal_all.
grep -Eq 'std::getenv\("LORR_STEAL_ALL"\)' "$ROOT_DIR/src/reassignment.h"
grep -Eq 'select_steal_all' "$ROOT_DIR/src/reassignment.h"
grep -Eq 'kMaxStealAll' "$ROOT_DIR/src/reassignment.h"
grep -Eq -- '-e LORR_STEAL_ALL[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq '"LORR_STEAL_ALL": \("steal_all", False, "opt-in"\)' "$ROOT_DIR/scripts/verify_knobs.py"
grep -Eq 'onoff\("steal_all", Reassignment::steal_all_enabled\(\)\)' "$ROOT_DIR/src/TaskScheduler.cpp"
grep -Eq 'Reassignment::steal_all_enabled\(\)' "$ROOT_DIR/src/TaskScheduler.cpp"
grep -Eq 'Reassignment::select_steal_all\(lags, Reassignment::kMaxStealAll\)' "$ROOT_DIR/src/TaskScheduler.cpp"

# --- GPU multi-source BFS distance backbone (LORR_GPU_DIST, R2 default OFF) --
# iron has ~2.2M walkable cells (~7x the dist_oracle exact-table limit);
# SYSU-LCIS's source-batched level-sync GPU BFS is the only archive precedent
# that scales distance preprocessing to it. R2 — registered AT BIRTH in all
# three places via the REAL gate (GlobalAssign/Congestion precedent): the gate
# function exists, bench.sh -e passthrough, verify_knobs.py KNOB_MAP (opt-in,
# default OFF), and the [Knobs] banner calling DPFork::GpuDist::enabled().
# SAFETY: all CUDA behind #ifdef LORR_CUDA + an always-compiled CPU twin that
# is the reference AND the fallback; the CMake build is CPU-only unchanged
# without CUDA, and the knob ships OFF until an eval-box diagnostic proves
# GPU==CPU bytes.
test -f "$ROOT_DIR/src/dp_fork/gpu_dist.h"
test -f "$ROOT_DIR/src/dp_fork/gpu_dist.cu"
test -f "$ROOT_DIR/tests/gpu_dist_test.cpp"
grep -Eq 'std::getenv\("LORR_GPU_DIST"\)' "$ROOT_DIR/src/dp_fork/gpu_dist.h"
grep -Eq -- '-e LORR_GPU_DIST[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq '"LORR_GPU_DIST": \("gpu_dist", False, "opt-in"\)' "$ROOT_DIR/scripts/verify_knobs.py"
grep -Eq 'onoff\("gpu_dist", DPFork::GpuDist::enabled\(\)\)' "$ROOT_DIR/src/TaskScheduler.cpp"
# ALL GPU code must be behind #ifdef LORR_CUDA (no-CUDA build == today).
grep -Eq '#ifdef LORR_CUDA' "$ROOT_DIR/src/dp_fork/gpu_dist.h"
# The CPU twin (always compiled) is the reference + fallback.
grep -Eq 'build_fields_cpu' "$ROOT_DIR/src/dp_fork/gpu_dist.h"
# Runtime device guard: device count != 1 OR a cudaError latches GPU off.
grep -Eq 'cudaGetDeviceCount' "$ROOT_DIR/src/dp_fork/gpu_dist.cu"
# CMake detects CUDA and falls back to a CPU-only build when absent.
grep -Eq 'check_language\(CUDA\)' "$ROOT_DIR/CMakeLists.txt"
grep -Eq 'sm_86|CMAKE_CUDA_ARCHITECTURES 86' "$ROOT_DIR/CMakeLists.txt"
grep -Eq 'LORR_CUDA' "$ROOT_DIR/CMakeLists.txt"
# The .cu is compiled ONLY when CUDA is found (conditional source var).
grep -Eq 'LORR_GPU_DIST_SRC' "$ROOT_DIR/CMakeLists.txt"

# --- Stall-triggered LaCAM deadlock rescue valve (LORR_RESCUE, R2 default OFF) --
# NOVEL_ARCHITECTURE_PROPOSALS 5.1. R2 -- the knob is registered AT BIRTH in all
# places: the REAL gate (rescue_valve.h enabled()), bench.sh -e passthrough (the
# gate + its value sub-knobs), verify_knobs.py KNOB_MAP (opt-in, R3 default OFF),
# and the [Knobs] banner calling the REAL gate. The sub-knobs are bench
# passthrough only (value knobs, like LORR_CONG_W), not banner-verified.
test -f "$ROOT_DIR/src/dp_fork/rescue_valve.h"
test -f "$ROOT_DIR/tests/rescue_valve_test.cpp"
grep -Eq 'std::getenv\("LORR_RESCUE"\)' "$ROOT_DIR/src/dp_fork/rescue_valve.h"
grep -Eq 'std::getenv\("LORR_RESCUE_BUDGET"\)' "$ROOT_DIR/src/dp_fork/rescue_valve.h"
grep -Eq 'std::getenv\("LORR_RESCUE_MAXN"\)' "$ROOT_DIR/src/dp_fork/rescue_valve.h"
grep -Eq 'std::getenv\("LORR_RESCUE_MIN"\)' "$ROOT_DIR/src/dp_fork/rescue_valve.h"
grep -Eq 'std::getenv\("LORR_RESCUE_WINDOW"\)' "$ROOT_DIR/src/dp_fork/rescue_valve.h"
# The valve only ever OVERRIDES a committed step; it never runs unless armed.
grep -Eq 'Rescue::enabled\(\)' "$ROOT_DIR/src/dp_fork/planner.cpp"
grep -Eq -- '-e LORR_RESCUE[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq -- '-e LORR_RESCUE_BUDGET[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq -- '-e LORR_RESCUE_MAXN[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq -- '-e LORR_RESCUE_MIN[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq -- '-e LORR_RESCUE_WINDOW[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq '"LORR_RESCUE": \("rescue", False, "opt-in"\)' "$ROOT_DIR/scripts/verify_knobs.py"
grep -Eq 'onoff\("rescue", DPFork::Rescue::enabled\(\)\)' "$ROOT_DIR/src/TaskScheduler.cpp"

# --- Cross-map guidance-transfer feature diagnostic (LORR_GUIDE_TRANSFER) -----
# NOVEL_ARCHITECTURE_PROPOSALS 5.5. R2: the REAL gate (guide_transfer.h
# enabled()), bench.sh -e passthrough, verify_knobs.py KNOB_MAP (opt-in, default
# OFF), and the [Knobs] banner. The actual transfer is offline (transfer.py +
# optimize.py --warm-start); the runtime knob only arms the feature diagnostic.
test -f "$ROOT_DIR/src/dp_fork/guide_transfer.h"
test -f "$ROOT_DIR/tests/guide_transfer_test.cpp"
test -f "$ROOT_DIR/scripts/ggo/transfer.py"
grep -Eq 'std::getenv\("LORR_GUIDE_TRANSFER"\)' "$ROOT_DIR/src/dp_fork/guide_transfer.h"
grep -Eq -- '-e LORR_GUIDE_TRANSFER[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq '"LORR_GUIDE_TRANSFER": \("guide_transfer", False, "opt-in"\)' "$ROOT_DIR/scripts/verify_knobs.py"
grep -Eq 'onoff\("guide_transfer", DPFork::GuideTransfer::enabled\(\)\)' "$ROOT_DIR/src/TaskScheduler.cpp"
# optimize.py must accept the transfer warm-start as its CMA initial mean.
grep -Eq -- '--warm-start' "$ROOT_DIR/scripts/ggo/optimize.py"
grep -Eq -- '--fwkeep' "$ROOT_DIR/scripts/ggo/optimize.py"
grep -Eq 'fwkeep=cfg\["fwkeep"\]' "$ROOT_DIR/scripts/ggo/optimize.py"
grep -Eq 'fw_skipped != 0' "$ROOT_DIR/scripts/ggo/evaluate.py"
grep -Eq 'treatment arm P: live_pricing=.*expected 0' "$ROOT_DIR/scripts/ggo/evaluate.py"
grep -Eq 'live_pricing": engagement\["live_pricing"\]' "$ROOT_DIR/scripts/ggo/evaluate.py"
test -f "$ROOT_DIR/tests/ggo_fwkeep_test.py"
grep -Eq 'ggo_fwkeep_test\.py' "$ROOT_DIR/Makefile"

# --- Articulation-point hierarchical decomposition diagnostic (LORR_HIER) -----
# NOVEL_ARCHITECTURE_PROPOSALS 5.3. R2: the REAL gate (hier_decomp.h enabled()),
# bench.sh -e passthrough, verify_knobs.py KNOB_MAP (opt-in, default OFF), and
# the [Knobs] banner. The articulation DFS is iterative (recursion-depth-safe on
# million-cell maps); the knob only arms the [HIER] diagnostic.
test -f "$ROOT_DIR/src/dp_fork/hier_decomp.h"
test -f "$ROOT_DIR/tests/hier_decomp_test.cpp"
grep -Eq 'std::getenv\("LORR_HIER"\)' "$ROOT_DIR/src/dp_fork/hier_decomp.h"
grep -Eq -- '-e LORR_HIER[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq '"LORR_HIER": \("hier", False, "opt-in"\)' "$ROOT_DIR/scripts/verify_knobs.py"
grep -Eq 'onoff\("hier", DPFork::Hier::enabled\(\)\)' "$ROOT_DIR/src/TaskScheduler.cpp"
# The DFS must be iterative (explicit stack), never recursive -- a recursive
# Tarjan overflows on iron (3.4M cells).
! grep -Eq 'articulation_points\([^)]*\)[[:space:]]*\{[^}]*articulation_points\(' "$ROOT_DIR/src/dp_fork/hier_decomp.h"
grep -Eq 'std::vector<int> stack;' "$ROOT_DIR/src/dp_fork/hier_decomp.h"

# --- Space-time junction reservation scheduler (LORR_JUNC_RESERVE) ------------
# NOVEL_ARCHITECTURE_PROPOSALS 5.2. R2: the REAL gate (junction_reservation.h
# enabled()), planner wiring, bench.sh -e passthrough (gate + horizon value
# knob), verify_knobs.py KNOB_MAP (opt-in, default OFF), and the [Knobs] banner.
test -f "$ROOT_DIR/src/dp_fork/junction_reservation.h"
test -f "$ROOT_DIR/tests/junction_reservation_test.cpp"
grep -Eq 'std::getenv\("LORR_JUNC_RESERVE"\)' "$ROOT_DIR/src/dp_fork/junction_reservation.h"
grep -Eq 'std::getenv\("LORR_JUNC_HORIZON"\)' "$ROOT_DIR/src/dp_fork/junction_reservation.h"
grep -Eq 'JuncReserve::enabled\(\)' "$ROOT_DIR/src/dp_fork/planner.cpp"
grep -Eq -- '-e LORR_JUNC_RESERVE[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq -- '-e LORR_JUNC_HORIZON[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq '"LORR_JUNC_RESERVE": \("junc_reserve", False, "opt-in"\)' "$ROOT_DIR/scripts/verify_knobs.py"
grep -Eq 'onoff\("junc_reserve", DPFork::JuncReserve::enabled\(\)\)' "$ROOT_DIR/src/TaskScheduler.cpp"
# The scheduler must only HOLD (WAIT) -- never reorder a committed plan (the
# BTPG -74.8% failure mode). A held agent's block is overwritten with waits.
grep -Eq 'actions\[i\]\.assign\(bl, W\)' "$ROOT_DIR/src/dp_fork/planner.cpp"

# --- Agent-microscope [TRACE] rails (docs/MICROSCOPE_PLAN.md §2) --------------
# Observation-only (env-gated default-OFF, no solver-behaviour token), so the
# guard is: the header + test exist, the layers are wired at their call sites,
# and every LORR_TRACE_* knob reaches the Docker child (the "silent-inert class"
# regression: a diagnostic that is unset in the eval container reports nothing).
test -f "$ROOT_DIR/src/dp_fork/trace.h"
test -f "$ROOT_DIR/tests/trace_test.cpp"
grep -Eq 'std::getenv\("LORR_TRACE_LEDGER"\)' "$ROOT_DIR/src/dp_fork/trace.h"
grep -Eq 'std::getenv\("LORR_TRACE_AGENTS"\)' "$ROOT_DIR/src/dp_fork/trace.h"
grep -Eq 'DPFork::Trace::emit' "$ROOT_DIR/src/dp_fork/planner.cpp"
grep -Eq 'DPFork::ExecProbe::trace_tick' "$ROOT_DIR/src/Executor.cpp"
grep -Eq 'ledger_add' "$ROOT_DIR/src/dp_fork/exec_probe.h"
grep -Eq -- '-e LORR_TRACE_LEDGER[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq -- '-e LORR_TRACE_AGENTS[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq -- '-e LORR_TRACE_OUT[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
# trace must stay observation-only: the OFF path is a guarded no-op (selected()),
# so a trace-disabled run is byte-identical.
grep -Eq 'if \(!should_trace\(c, agent, tick\)\) return;' "$ROOT_DIR/src/dp_fork/trace.h"

# --- PIBT verification bug fixes B1-B3 (docs/PIBT_VERIFY_PLAN.md §4) ----------
# B1: both parallel-rollout guards (refine + restart racing) must exclude the
# process-global LocalPhi + anti_osc singletons, or par workers race on them.
test "$(grep -c '!LocalPhi::enabled() && !H0Probe::anti_osc_enabled()' "$ROOT_DIR/src/dp_fork/planner.cpp")" -ge 2
# B3: getAction(prev, next_loc, env) must not fall off the end (UB); the init +
# trailing return are marked with the B3 review tag.
test "$(grep -c 'B3 (review)' "$ROOT_DIR/src/dp_fork/pibt.cpp")" -ge 2
grep -Eq 'return Action::W;' "$ROOT_DIR/src/dp_fork/pibt.cpp"

# --- T3 counterfactual replayer (docs/MICROSCOPE_PLAN.md §5) ------------------
# Dev-only, pure. The capability atoms (single-agent + fleet + intervention) and
# the RED tests must stay present; the replayer must never link into the eval
# binary (it lives under tools/, is not referenced by src/ or default_planner/).
test -f "$ROOT_DIR/tools/replayer/replayer.h"
test -f "$ROOT_DIR/tests/replayer_test.cpp"
grep -Eq 'inline std::vector<Pose> step_fleet' "$ROOT_DIR/tools/replayer/replayer.h"
grep -Eq 'inline std::vector<std::vector<Pose>> intervene_fleet' "$ROOT_DIR/tools/replayer/replayer.h"
! grep -rEq 'tools/replayer' "$ROOT_DIR/src" "$ROOT_DIR/default_planner"

# --- DOOR-DETOUR (docs/TIME_EVOLUTION_FINDINGS.md §5-P1) ----------------------
# Selective room delay-amplification lever (branch B). Three-set: the REAL gate
# (door_detour.h enabled()), pibt wiring, bench.sh -e passthrough (gate + weight),
# verify_knobs.py KNOB_MAP (opt-in, default OFF), and the [Knobs] banner token.
test -f "$ROOT_DIR/src/dp_fork/door_detour.h"
test -f "$ROOT_DIR/tests/door_detour_test.cpp"
grep -Eq 'std::getenv\("LORR_DOOR_DETOUR"\)' "$ROOT_DIR/src/dp_fork/door_detour.h"
grep -Eq 'std::getenv\("LORR_DOOR_DETOUR_W"\)' "$ROOT_DIR/src/dp_fork/door_detour.h"
grep -Eq 'DoorDetour::enabled\(\)' "$ROOT_DIR/src/dp_fork/pibt.cpp"
grep -Eq 'DoorDetour::penalty\(' "$ROOT_DIR/src/dp_fork/pibt.cpp"
grep -Eq -- '-e LORR_DOOR_DETOUR[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq -- '-e LORR_DOOR_DETOUR_W[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq '"LORR_DOOR_DETOUR": \("door_detour", False, "opt-in"\)' "$ROOT_DIR/scripts/verify_knobs.py"
grep -Eq 'onoff\("door_detour", DPFork::DoorDetour::enabled\(\)\)' "$ROOT_DIR/src/TaskScheduler.cpp"
# Selectivity #1 must be enforced (door-cell only) -- the I3 diff.
grep -Eq 'if \(!is_door\) return 0;' "$ROOT_DIR/src/dp_fork/door_detour.h"

# --- ERRAND LOOK-THROUGH (docs/ERRAND_LOOKTHROUGH_PLAN.md) --------------------
# Per-rollout steering override: steer an agent that reached its front goal
# toward its next errand mid-rollout. Four-set: REAL gate (errand_lookthrough.h
# enabled()), planner detection + passthrough wiring, causalPIBT signature +
# dist_seal-safe fallback-h (no lazy per-goal BFS), env passthrough, verify_knobs
# KNOB_MAP (opt-in, default OFF), and the [Knobs] banner token.
test -f "$ROOT_DIR/src/dp_fork/errand_lookthrough.h"
test -f "$ROOT_DIR/tests/errand_lookthrough_test.cpp"
grep -Eq 'std::getenv\("LORR_ERRAND_LOOKTHROUGH"\)' "$ROOT_DIR/src/dp_fork/errand_lookthrough.h"
# Per-rollout override storage lives on RolloutCtx (per-ctx = racing-safe), NOT
# a file-static -- the racing-separation invariant.
grep -Eq 'std::vector<int> task_override;' "$ROOT_DIR/src/dp_fork/rollout_ctx.h"
# Arrival detection (planner) + passthrough to causalPIBT, both env-gated.
grep -Eq 'ErrandLookthrough::next_override_target' "$ROOT_DIR/src/dp_fork/planner.cpp"
# The remaining errand chain is read from task_pool (this fork fills
# goal_locations with only the single current errand -- TaskContext.h), NOT
# goal_locations[1]. Locking the corrected data source.
grep -Eq 'env->task_pool.find\(tid\)' "$ROOT_DIR/src/dp_fork/planner.cpp"
grep -Eq 'ErrandLookthrough::enabled\(\) \? &ctx.task_override : nullptr' "$ROOT_DIR/src/dp_fork/planner.cpp"
# causalPIBT takes the override (nullptr default = byte-identical OFF path) and
# the override heuristic is dist_seal-safe: ALT / Manhattan, NEVER init_heuristic.
grep -Eq 'task_override = nullptr' "$ROOT_DIR/src/dp_fork/pibt.h"
grep -Eq 'errand_override_h' "$ROOT_DIR/src/dp_fork/pibt.cpp"
! grep -Eq 'errand_override_h.*init_heuristic|init_heuristic.*errand_override' "$ROOT_DIR/src/dp_fork/pibt.cpp"
# v0 [TURNAROUND] instrument tick supply (framework hook, one line).
grep -Eq 'RouteEff::set_tick' "$ROOT_DIR/src/Simulator.cpp"
grep -Eq -- '-e LORR_ERRAND_LOOKTHROUGH[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq '"LORR_ERRAND_LOOKTHROUGH": \("errand_lt", False, "opt-in"\)' "$ROOT_DIR/scripts/verify_knobs.py"
grep -Eq 'onoff\("errand_lt", DPFork::ErrandLookthrough::enabled\(\)\)' "$ROOT_DIR/src/TaskScheduler.cpp"

# --- ROOT_IMPROVEMENT_PLAN v2 Phase M/F instrumentation ----------------------
test -f "$ROOT_DIR/docs/ROOT_IMPROVEMENT_PLAN.md"
test -f "$ROOT_DIR/src/dp_fork/route_eff.h"
test -f "$ROOT_DIR/src/dp_fork/flow_sum.h"
test -f "$ROOT_DIR/tests/route_eff_test.cpp"
test -f "$ROOT_DIR/tests/flow_sum_test.cpp"
test -f "$ROOT_DIR/scripts/route_decomp.py"
test -f "$ROOT_DIR/scripts/field_synth.py"
test -f "$ROOT_DIR/tests/route_decomp_test.py"
test -f "$ROOT_DIR/tests/field_synth_test.py"
grep -Eq 'std::getenv\("LORR_ROUTE_EFF"\)' "$ROOT_DIR/src/dp_fork/route_eff.h"
grep -Eq 'std::getenv\("LORR_FLOWSUM"\)' "$ROOT_DIR/src/dp_fork/flow_sum.h"
grep -Eq 'std::getenv\("LORR_FLOWSUM_TOPK"\)' "$ROOT_DIR/src/dp_fork/flow_sum.h"
grep -Eq -- '-e LORR_FLOWSUM_TOPK[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq '\[ROUTE_EFF\]' "$ROOT_DIR/src/dp_fork/route_eff.h"
grep -Eq 'legs=' "$ROOT_DIR/src/dp_fork/route_eff.h"
grep -Eq '\[FLOWSUM\]' "$ROOT_DIR/src/dp_fork/flow_sum.h"
grep -Eq 'counterflow_total=' "$ROOT_DIR/src/dp_fork/flow_sum.h"
grep -Eq 'RouteEff::assign' "$ROOT_DIR/src/TaskManager.cpp"
grep -Eq 'RouteEff::reach_waypoint' "$ROOT_DIR/src/TaskManager.cpp"
grep -Eq 'RouteEff::add_move' "$ROOT_DIR/src/Simulator.cpp"
grep -Eq 'FlowSum::add_move' "$ROOT_DIR/src/Simulator.cpp"
grep -Eq 'onoff\("route_eff", DPFork::RouteEff::enabled\(\)\)' "$ROOT_DIR/src/TaskScheduler.cpp"
grep -Eq 'onoff\("flowsum", DPFork::FlowSum::enabled\(\)\)' "$ROOT_DIR/src/TaskScheduler.cpp"
grep -Eq -- '-e LORR_ROUTE_EFF[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq -- '-e LORR_FLOWSUM[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq '"LORR_ROUTE_EFF": \("route_eff", False, "opt-in"\)' "$ROOT_DIR/scripts/verify_knobs.py"
grep -Eq '"LORR_FLOWSUM": \("flowsum", False, "opt-in"\)' "$ROOT_DIR/scripts/verify_knobs.py"
grep -Eq 'WaitCode::PARKED' "$ROOT_DIR/src/dp_fork/trace.h"
grep -Eq 'wf\.parked = DPFork::PlannerCap::is_static_parked' "$ROOT_DIR/src/dp_fork/exec_probe.h"
grep -Eq 'wf\.parked = DPFork::PlannerCap::is_static_parked' "$ROOT_DIR/src/dp_fork/planner.cpp"
grep -Eq 'counterflow_scale' "$ROOT_DIR/scripts/field_synth.py"
grep -Eq 'field_induced' "$ROOT_DIR/scripts/route_decomp.py"
grep -Eq 'interaction_induced' "$ROOT_DIR/scripts/route_decomp.py"
grep -Eq 'rot_overhead' "$ROOT_DIR/scripts/route_decomp.py"
grep -Eq 'route_eff_test' "$ROOT_DIR/CMakeLists.txt"
grep -Eq 'flow_sum_test' "$ROOT_DIR/CMakeLists.txt"
grep -Eq 'field_synth_test' "$ROOT_DIR/CMakeLists.txt"
grep -Eq 'route_decomp_test' "$ROOT_DIR/CMakeLists.txt"
grep -Eq 'route_eff_test' "$ROOT_DIR/Makefile"
grep -Eq 'flow_sum_test' "$ROOT_DIR/Makefile"

# AE-1 realized-domain annealing (src/dp_fork/anneal_exec.h): single
# Metropolis chain over the committed block, acceptance = executor-model
# REPLAY completions (AE-0 calibration), never a proxy score. R2 birth
# registration: real gate + bench.sh passthrough + verify_knobs + banner +
# unit tests wired into ctest.
test -f "$ROOT_DIR/src/dp_fork/anneal_exec.h"
test -f "$ROOT_DIR/tests/anneal_exec_test.cpp"
grep -Eq 'std::getenv\("LORR_ANNEAL_EXEC"\)' "$ROOT_DIR/src/dp_fork/anneal_exec.h"
grep -Eq 'std::getenv\("LORR_ANNEAL_ITERS"\)' "$ROOT_DIR/src/dp_fork/anneal_exec.h"
grep -Eq 'std::getenv\("LORR_ANNEAL_EVAL_HORIZON"\)' "$ROOT_DIR/src/dp_fork/anneal_exec.h"
grep -Eq 'std::getenv\("LORR_ANNEAL_ADMISSION"\)' "$ROOT_DIR/src/dp_fork/anneal_exec.h"
grep -Eq -- '-e LORR_ANNEAL_EXEC[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq -- '-e LORR_ANNEAL_ITERS[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq -- '-e LORR_ANNEAL_EVAL_HORIZON[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq -- '-e LORR_ANNEAL_ADMISSION[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq '"LORR_ANNEAL_EXEC": \("anneal_exec", False, "opt-in"\)' "$ROOT_DIR/scripts/verify_knobs.py"
grep -Eq '"LORR_ANNEAL_EVAL_HORIZON":' "$ROOT_DIR/scripts/verify_knobs.py"
grep -Eq '"LORR_ANNEAL_ADMISSION":' "$ROOT_DIR/scripts/verify_knobs.py"
grep -Eq 'onoff\("anneal_exec", DPFork::AnnealExec::enabled\(\)\)' "$ROOT_DIR/src/TaskScheduler.cpp"
grep -Eq 'anneal_eval_horizon=' "$ROOT_DIR/src/TaskScheduler.cpp"
grep -Eq 'anneal_admission=' "$ROOT_DIR/src/TaskScheduler.cpp"
grep -Eq 'run_anneal_exec' "$ROOT_DIR/src/dp_fork/planner.cpp"
grep -Eq 'anneal_exec_test' "$ROOT_DIR/CMakeLists.txt"

# P1 dynamic priority cap (src/dp_fork/dyn_fleet.h): closest-to-completing
# active-set selection + parked weight-0 yield (NMS-2024 port; mechanism-
# distinct from the refuted dyn_cap.h distance-greedy key). R2 birth
# registration: real gate + bench.sh passthrough + verify_knobs + banner +
# unit tests wired into ctest.
test -f "$ROOT_DIR/src/dp_fork/dyn_fleet.h"
test -f "$ROOT_DIR/tests/dyn_fleet_test.cpp"
grep -Eq 'std::getenv\("LORR_DYN_FLEET"\)' "$ROOT_DIR/src/dp_fork/dyn_fleet.h"
grep -Eq 'std::getenv\("LORR_DYN_FLEET_ALPHA"\)' "$ROOT_DIR/src/dp_fork/dyn_fleet.h"
grep -Eq -- '-e LORR_DYN_FLEET[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq -- '-e LORR_DYN_FLEET_ALPHA[[:space:]]*\\' "$ROOT_DIR/scripts/bench.sh"
grep -Eq '"LORR_DYN_FLEET": \("dyn_fleet", False, "opt-in"\)' "$ROOT_DIR/scripts/verify_knobs.py"
grep -Eq 'onoff\("dyn_fleet", DPFork::DynFleet::enabled\(\)\)' "$ROOT_DIR/src/TaskScheduler.cpp"
grep -Eq 'DynFleet::enabled\(\)' "$ROOT_DIR/src/dp_fork/planner_cap.h"
grep -Eq 'dyn_fleet_test' "$ROOT_DIR/CMakeLists.txt"

# REGRESSION PIN (fc16e05..e167510 iron -52%): StaticGuide::requested() sits
# under flow_at() = once per guide-A* node expansion; its getenv MUST stay
# behind a static cache. A raw per-call getenv here cost -42% iron_mini
# (getenv environ scan x guide_par threads). If this grep fails, someone
# un-cached the hot-path env read again.
grep -Eq 'HOT PATH: live_pricing_enabled\(\) -> active\(\) -> requested\(\)' \
    "$ROOT_DIR/src/dp_fork/static_guidance.h"
grep -A16 'inline bool requested\(\)' "$ROOT_DIR/src/dp_fork/static_guidance.h" \
    | grep -Eq 'static const int env_v'

# --- rovnou hierarchical portal kernel + per-portal congestion price ---------
# Five-point knob registration. A knob that is not observable in the [Knobs]
# banner cannot be distinguished from a null result: a silently-off arm scores
# exactly like an inert one. Pin all five points.
PORTAL_GRAPH="$ROOT_DIR/rovnou/static/portal_graph.h"
PORTAL_HEUR="$ROOT_DIR/rovnou/fast/portal_heuristic.h"
PORTAL_LOAD="$ROOT_DIR/rovnou/mid/portal_load.h"
EPISODE_CFG="$ROOT_DIR/rovnou/core/episode_config.h"
BENCH_SH="$ROOT_DIR/scripts/bench.sh"
VERIFY_KNOBS="$ROOT_DIR/scripts/verify_knobs.py"

# 1. single gate, default OFF
grep -Eq 'bool enable_portal = false;' "$EPISODE_CFG"
grep -Eq 'bool portal_price = false;' "$EPISODE_CFG"
grep -Eq 'env_bool\("LORR_ROVNOU_PORTAL", false\)' "$EPISODE_CFG"
grep -Eq 'env_bool\("LORR_ROVNOU_PORTAL_PRICE", false\)' "$EPISODE_CFG"
# 2. [Knobs] banner token
grep -Eq 'onoff\("rovnou_portal", ' "$SCHEDULER_FILE"
grep -Eq 'onoff\("rovnou_portal_price",' "$SCHEDULER_FILE"
# 3. bench.sh docker -e allowlist
grep -Eq -- '-e LORR_ROVNOU_PORTAL \\' "$BENCH_SH"
grep -Eq -- '-e LORR_ROVNOU_PORTAL_PRICE \\' "$BENCH_SH"
# 4. verify_knobs KNOB_MAP
grep -Eq '"LORR_ROVNOU_PORTAL": \("rovnou_portal", False' "$VERIFY_KNOBS"
grep -Eq '"LORR_ROVNOU_PORTAL_PRICE": \("rovnou_portal_price", False' "$VERIFY_KNOBS"

# ONE GATE PER CROSSING CELL. Collapsing a contiguous crossing run onto one
# representative cell turned a 6-wide orz opening into a 1-cell bottleneck in
# h-space and gridlocked the map (failed_roots 0 -> 7964 at eval length);
# bundling the run into a single multi-source node instead breaks the descent
# invariant. Both regressions are silent -- pin the gate structure.
grep -Eq 'struct Gate' "$PORTAL_GRAPH"
grep -Eq 'int gate_count\(\)' "$PORTAL_GRAPH"
! grep -Eq 'const Crossing& mid = xs\[i \+ \(j - i\) / 2\];' "$PORTAL_GRAPH"

# PRICE IS AN EDGE COST, NEVER A POTENTIAL. `slow/region_price.h` added a coarse
# EXCESS to an unpriced fine distance, so h rose in every direction and the agent
# braked instead of rerouting. The crossing surcharge must live inside the
# Dijkstra relaxation.
grep -Eq 'cross_cost' "$PORTAL_HEUR"
grep -Eq 'return 1 \+ extra;' "$PORTAL_HEUR"
grep -Eq 'relax\(gd, pq, g\.partner_gate, top\.first \+ cross_cost\(g\.portal\)\);' "$PORTAL_HEUR"
# the priced distance must not be assembled as unpriced + price anywhere
! grep -Eq 'portal_price->potential' "$ROOT_DIR/rovnou/fast/goal_heuristic.h"

# Integer fixed point: a float EWMA would make the price (and hence the plan)
# depend on FP contraction across build flavours.
grep -Eq 'ewma_pm_' "$PORTAL_LOAD"
! grep -Eq '(float|double) ewma' "$PORTAL_LOAD"

# The per-goal Dijkstra is the cost of pricing: only invalidate on real change.
grep -Eq 'if \(cache\.portal_load\.recompute_price\(pc\)\)' "$ROOT_DIR/src/MAPFPlanner.cpp"

# --- rovnou executor-compatible step filter + staging trace ------------------
# `W` is never staged (default_executor.cpp drops it), so the staged queue is the
# sequence of NON-WAIT actions. Demoting a step-0 forward therefore promotes the
# next horizon forward to the queue head instead of removing it. Pin both the
# knob registration and that fact, so the filter is never "fixed" by deleting
# the comment that explains why it is not enough.
grep -Eq 'bool exec_compatible = true;' "$EPISODE_CFG"  # opt-out: executor-contract fix
grep -Eq 'env_bool\("LORR_ROVNOU_EXEC_COMPAT", true\)' "$EPISODE_CFG"
grep -Eq 'onoff\("rovnou_exec_compat",' "$SCHEDULER_FILE"
grep -Eq 'exec_compat_env == nullptr \|\| on\(exec_compat_env\)' "$SCHEDULER_FILE"
grep -Eq 'onoff\("stage_trace", ' "$SCHEDULER_FILE"
grep -Eq -- '-e LORR_ROVNOU_EXEC_COMPAT \\' "$BENCH_SH"
grep -Eq -- '-e LORR_STAGE_TRACE \\' "$BENCH_SH"
grep -Eq '"LORR_ROVNOU_EXEC_COMPAT": \("rovnou_exec_compat", False' "$VERIFY_KNOBS"
grep -Eq '"LORR_STAGE_TRACE": \("stage_trace", False' "$VERIFY_KNOBS"
# the filter must stay on the EXECUTED step only: filtering the later horizon is
# stricter than the executor and cost maze+guide_follow 214 -> 54 tasks.
grep -Eq 'if \(exec_compatible && step == 0\)' "$ROOT_DIR/rovnou/fast/live_pibt.h"
# PR-F4: a started turn keeps its target orientation until reached.
grep -Eq 'bool rot_commit = false;' "$EPISODE_CFG"
grep -Eq 'env_bool\("LORR_ROVNOU_ROT_COMMIT", false\)' "$EPISODE_CFG"
grep -Eq 'onoff\("rovnou_rot_commit",' "$SCHEDULER_FILE"
grep -Eq -- '-e LORR_ROVNOU_ROT_COMMIT \\' "$BENCH_SH"
grep -Eq '"LORR_ROVNOU_ROT_COMMIT": \("rovnou_rot_commit", False' "$VERIFY_KNOBS"
grep -Eq 'd = rot_goal\[ai\];' "$ROOT_DIR/rovnou/fast/live_pibt.h"

# PR-F5a: region heat instrument. Diagnostic only -- no planner state derives
# from it, and the per-tick executor ledger must not read getenv in the loop.
grep -Eq 'bool enable_heat = false;' "$EPISODE_CFG"
grep -Eq 'env_bool\("LORR_ROVNOU_HEAT", false\)' "$EPISODE_CFG"
grep -Eq 'onoff\("rovnou_heat", ' "$SCHEDULER_FILE"
grep -Eq -- '-e LORR_ROVNOU_HEAT \\' "$BENCH_SH"
grep -Eq '"LORR_ROVNOU_HEAT": \("rovnou_heat", False' "$VERIFY_KNOBS"
grep -Eq 'int heat_level\(\)' "$ROOT_DIR/src/dp_fork/default_executor.cpp"
! grep -Eq 'if \(std::getenv\("LORR_ROVNOU_HEAT"\) != nullptr\)$' "$ROOT_DIR/src/dp_fork/default_executor.cpp"
# density must divide by FREE cells: walls are not capacity
grep -Eq 'if \(grid.walkable\(grid.at\(r, c\)\)\) \+\+free_cells_;' "$ROOT_DIR/rovnou/telemetry/heat.h"

# PR-H: guide-path commitment. Without it, `run_guide_supply` re-searches EVERY
# active agent every call and `with_paths` resets the cursor, so GuideCursor's
# staleness machinery can never fire (measured: required=399 processed=399,
# fb_stale=0 deviation=0 on every plan call). Pin the ordering: the cursor must
# be consulted BEFORE the search, and the search must honour its mask.
grep -Eq 'bool guide_commit = false;' "$EPISODE_CFG"
grep -Eq 'env_bool\("LORR_ROVNOU_GUIDE_COMMIT", false\)' "$EPISODE_CFG"
grep -Eq 'onoff\("rovnou_guide_commit",' "$SCHEDULER_FILE"
grep -Eq -- '-e LORR_ROVNOU_GUIDE_COMMIT \\' "$BENCH_SH"
grep -Eq '"LORR_ROVNOU_GUIDE_COMMIT": \("rovnou_guide_commit", False' "$VERIFY_KNOBS"
grep -Eq 'const std::vector<char>\* needs' "$ROOT_DIR/rovnou/mid/guide_supply.h"
grep -Eq 'run_guide_supply_committed' "$ROOT_DIR/src/MAPFPlanner.cpp"
# cursor MAINTENANCE is separate from PIBT target selection, and `resolve`
# delegates to `observe` so "this guide is usable" has exactly one definition.
grep -Eq 'static GuideObservation observe' "$ROOT_DIR/rovnou/mid/guide_cursor.h"
grep -Eq 'const GuideObservation obs = observe\(grid, fleet, pool, window\);' "$ROOT_DIR/rovnou/mid/guide_cursor.h"
# the resupply reasons must PARTITION the demand, or a silent breakage is
# invisible again (fb_stale and deviation were structurally pinned at 0).
grep -Eq 'int needs\(\) const \{ return missing \+ stale \+ deviation; \}' "$ROOT_DIR/rovnou/mid/guide_cursor.h"
grep -Eq 'resupply_deviation=' "$ROOT_DIR/src/MAPFPlanner.cpp"
# with_paths resets the cursor -- that is WHY re-supplying everyone destroys
# commitment. If this ever stops being true, the commit path must be revisited.
grep -Eq 'path.cursor = 0;' "$ROOT_DIR/rovnou/mid/guide_path_pool.h"

# PR-I / PR-J: two REFUTED levers, pinned so they are not re-attempted.
# head_only makes a chain advance one agent per step (the executor's own order).
# It raises FWkept% 71 -> 81 (past dp_fork's 79) by PLANNING FEWER forwards:
# maze planned 24,906 -> 7,316, issued_F 12,633 -> 6,055, tasks 147 -> 68.
# FWkept% is a RATIO; never read it without `planned` / `issued_F`.
grep -Eq 'bool head_only = false;' "$EPISODE_CFG"
grep -Eq 'env_bool\("LORR_ROVNOU_HEAD_ONLY", false\)' "$EPISODE_CFG"
# turn_cost prices a quarter-turn like a cell. Both cost agentCounter ticks, so
# the weight is right -- but a one-step objective lets "stay" dodge a turn it
# still owes, so nobody ever turns: random 689 -> 16 tasks, maze 147 -> 0,
# frozen=400. A turn can only be priced inside a (cell, orientation) distance.
grep -Eq 'bool turn_cost = false;' "$EPISODE_CFG"
grep -Eq 'env_bool\("LORR_ROVNOU_TURN_COST", false\)' "$EPISODE_CFG"
grep -Eq 'const int rot_w = turn_cost \? kDistW : 1;' "$ROOT_DIR/rovnou/fast/live_pibt.h"
grep -Eq 'onoff\("rovnou_head_only", ' "$SCHEDULER_FILE"
grep -Eq 'onoff\("rovnou_turn_cost", ' "$SCHEDULER_FILE"

# the diagnostic knob must not be read on the per-tick executor path
! grep -Eq 'if \(const char\* tr = std::getenv\("LORR_STAGE_TRACE"\)\)' "$ROOT_DIR/src/dp_fork/default_executor.cpp"

echo "runtime_tuning_guard_test: ok"
