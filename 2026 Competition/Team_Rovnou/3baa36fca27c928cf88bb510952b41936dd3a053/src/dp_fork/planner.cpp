// Default planner baseline implementation.
//
// For each planning episode, this module updates guide paths with a bounded
// traffic-flow phase (Frank-Wolfe optimisation), then runs PIBT to produce
// a multi-step plan. Internal rollout builds future steps; the environment
// snapshot is restored after planning.
//
// References:
//   Chen, Z., Harabor, D., Li, J., & Stuckey, P. J. (2024). Traffic flow
//   optimisation for lifelong multi-agent path finding. AAAI Conference on
//   Artificial Intelligence, Vol. 38, No. 18, pp. 20674-20682.
//   https://ojs.aaai.org/index.php/AAAI/article/view/30054/31856
//
//   Okumura, K., et al. (2022). Priority Inheritance with Backtracking (PIBT)
//   for iterative multi-agent path finding. Artificial Intelligence, Vol. 310.

#include "planner.h"
#include "ProfTimer.h"
#include "congestion.h"
#include "delay_state.h"
#include "door_detour.h"
#include "door_service_wiring.h"
#include "../DelayClock.h"
#include "dist_oracle.h"
#include "epibt_core.h"
#include "epibt_probe.h"
#include "fw_realloc.h"
#include "guidance.h"
#include "guide_budget.h"
#include "guide_turn_probe.h"
#include "idle_dwell.h"
#include "guide_order.h"
#include "lns_gate.h"
#include "lane_field.h"
#include "room_zones.h"
#include "local_phi.h"
#include "op_gen_dump.h"
#include "epibt_race.h"
#include "ltm_field.h"
#include "occupancy_field.h"
#include "map_config.h"
#include "orient_h.h"
#include <atomic>

#include "a0_oracle_probe.h"
#include "anneal_exec.h"
#include "anneal_prefix_objective.h"
#include "dyn_fleet.h"
#include "executor_causal_lease.h"
#include "executor_execution_receipt.h"
#include "restart_racing.h"
#include "race_accept_log.h"
#include "race_writeback.h"
#include "trace.h"
#include "refine.h"
#include "rollout_ctx.h"
#include "errand_lookthrough.h"
#include "goal_bfs_prefetch.h"
#include "dist_seal.h"
#include "readonly_h.h"
#include "stall_probe.h"
#include "lacam_prod.h"
#include "rescue_valve.h"
#include "junction_reservation.h"
#include "static_guidance.h"
#include "trajlns_metrics.h"
#include "h0_probe.h"
#include "guide_admission.h"
#include "guide_taxonomy.h"
#include "routing_supply.h"
#include "opgen_shadow.h"
#include "op5_gate.h"
#include "op5_engine_facade.h"
#include "op5_race.h"
#include "op5_refiner.h"
#include "winner_gate.h"
#include "parallel_guide.h"
#include "planner_cap.h"
#include "turn_penalty.h"
#include "SolverStats.h"
#include "heuristics.h"
#include "SharedEnv.h"
#include "pibt.h"
#include "flow.h"
#include "const.h"
#include <chrono>
#include <iostream>
#include <stdexcept>
#include <thread>


namespace DPFork{

    static const char* debug_action_to_string(Action action)
    {
        switch (action)
        {
            case Action::FW: return "FW";
            case Action::CR: return "CR";
            case Action::CCR: return "CCR";
            case Action::W: return "W";
            case Action::NA: return "NA";
            default: return "UNKNOWN";
        }
    }

    //default planner data
    std::vector<int> decision; 
    std::vector<int> prev_decision;
    std::vector<double> p;
    std::vector<State> prev_states;
    std::vector<State> next_states;
    std::vector<int> ids;
    std::vector<double> p_copy;
    std::vector<bool> occupied;
    std::vector<DCR> decided;
    std::vector<bool> checked;
    std::vector<bool> require_guide_path;
    std::vector<int> dummy_goals;
    TrajLNS trajLNS;
    std::mt19937 mt1;
    GuideAdmission::ProgressTracker guide_progress_tracker;
    GuideAdmission::EpisodeProgress guide_episode_progress;
    RaceAcceptLog::Ledger race_accept_ledger;
    AnytimeStrategy anneal_strategy = AnytimeStrategy::kStuckPerturb;

    static void record_accept_if_enabled(
        const RaceAcceptLog::Summary& summary,
        const std::vector<std::vector<Action>>& accepted_actions)
    {
        if (!RaceAcceptLog::enabled()) return;
        RaceAcceptLog::emit(std::cerr, summary);
        race_accept_ledger.record(summary, accepted_actions);
    }

    static void emit_accept_followups_if_enabled(
        const SharedEnvironment* env,
        const std::vector<std::vector<Action>>& actions)
    {
        if (!RaceAcceptLog::enabled() || env == nullptr) return;
        race_accept_ledger.emit_due(std::cerr, env->system_timestep, actions);
    }

    static void emit_commit_stats(const char* phase,
                                  const RaceWriteback::CommitStats& stats)
    {
        std::cerr << "[WB] mode=" << phase
                  << " supported=" << (stats.supported ? 1 : 0)
                  << " active=" << (stats.active ? 1 : 0)
                  << " written=" << stats.written
                  << " skipped_goal=" << stats.skipped_goal
                  << " skipped_invalid=" << stats.skipped_invalid
                  << " horizon=" << stats.horizon
                  << " age=" << stats.age
                  << " reason=" << stats.reason << "\n";
    }

    static void apply_committed_actions_if_enabled(
        const SharedEnvironment* env,
        std::vector<std::vector<Action>>& actions)
    {
        if (!RaceWriteback::commit_enabled()) return;
        const RaceWriteback::CommitStats stats =
            RaceWriteback::apply_committed_actions(env, actions);
        if (stats.active) emit_commit_stats("commit_apply", stats);
    }

    static State rollout_next_state(const State& state, Action action, const SharedEnvironment* env)
    {
        State next = state;
        next.timestep = state.timestep + 1;

        if (action == Action::CR)
        {
            next.orientation = (state.orientation + 1) % 4;
            return next;
        }
        if (action == Action::CCR)
        {
            next.orientation = (state.orientation + 3) % 4;
            return next;
        }
        if (action != Action::FW)
        {
            return next;
        }

        int delta = 0;
        if (state.orientation == 0) delta = 1;
        if (state.orientation == 1) delta = env->cols;
        if (state.orientation == 2) delta = -1;
        if (state.orientation == 3) delta = -env->cols;

        int next_loc = state.location + delta;
        if (next_loc >= 0 && next_loc < env->map.size() && validateMove(state.location, next_loc, env))
        {
            next.location = next_loc;
        }
        return next;
    }

    static void initialize_dummy_goals_if_needed(SharedEnvironment* env)
    {
        if (env->curr_timestep != 0)
            return;
        dummy_goals.resize(env->num_of_agents);
        // Per-map idle-agent dwell dispersal (LORR_IDLE_DWELL, default OFF). When
        // enabled, an idle/cap-parked agent dwells at a peripheral, passage-
        // clearing cell instead of its spawn, so it stops OUT of the door-to-door
        // flow rather than on a one-wide door. OFF => byte-identical baseline
        // (dummy_goal = spawn cell). The gate is read once; clearance/radius too.
        const bool dwell = IdleDwell::enabled();
        const int dwell_clear = dwell ? IdleDwell::clearance() : 0;
        const int dwell_radius = dwell ? IdleDwell::radius() : 0;
        for(int i=0; i<env->num_of_agents; i++)
        {
            const int spawn = env->start_states.at(i).location;
            dummy_goals.at(i) = dwell
                ? IdleDwell::dwell_target(env->map, env->rows, env->cols, i,
                                          spawn, dwell_clear, dwell_radius)
                : spawn;
        }
    }

    // I3: refresh the frozen-agent snapshot for this episode. Long-frozen
    // agents (DelayClock streak >= 8 ticks) become soft obstacles: their
    // cells carry a capped penalty in PIBT ranking and flow A*, and PIBT
    // treats them as non-pushable.
    static void rebuild_delay_state(SharedEnvironment* env)
    {
        DelayState::enabled = DelayState::planner_delay_enabled();
        DelayState::cell_penalty.assign(env->map.size(), 0);
        DelayState::agent_frozen.assign(env->num_of_agents, 0);
        if (!DelayState::enabled) return;
        for (int i = 0; i < env->num_of_agents; i++)
        {
            if (!DelayClock::long_frozen(i)) continue;
            DelayState::agent_frozen[i] = 1;
            const State& st = env->curr_states[i];
            const int rem = DelayClock::expected_remaining(
                DelayClock::frozen_ticks(i), st.delay.minDelay, st.delay.maxDelay);
            if (st.location >= 0 &&
                st.location < static_cast<int>(DelayState::cell_penalty.size()))
            {
                DelayState::cell_penalty[st.location] = std::min(
                    DelayState::kPenaltyPerRemainingTick * rem,
                    DelayState::kMaxFrozenPenalty);
            }
        }
    }

    // Invalidate a guide path only when it crosses a LONG freeze (penalty
    // >= 100 ~ E[remaining] >= 33 ticks): mass-invalidation at 70% frozen
    // would thrash the budget-bounded rebuild loop.
    static bool traj_hits_big_frozen(const Traj& traj)
    {
        if (!DelayState::enabled) return false;
        for (int cell : traj)
        {
            if (DelayState::penalty_at(cell) >= 100) return true;
        }
        return false;
    }

    static void emit_trajlns_log_if_enabled(const SharedEnvironment* env)
    {
        if (!DPFork::TrajMetrics::enabled()) return;
        DPFork::TrajMetrics::store().observe_heuristic_entries(trajLNS.heuristics.size());
        DPFork::TrajMetrics::emit(std::cerr,
                                  env != nullptr ? env->system_timestep : 0,
                                  DPFork::TrajMetrics::store());
    }

    static void run_opgen_shadow_if_enabled(const SharedEnvironment* env,
                                            TimePoint episode_deadline)
    {
        if (!DPFork::OpGenShadow::enabled()) return;
        const auto t0 = std::chrono::steady_clock::now();
        DPFork::OpGenShadow::Stats stats;
        stats.tick = env != nullptr ? env->system_timestep : 0;
        stats.agents = env != nullptr ? env->num_of_agents : 0;
        if (env != nullptr) {
            stats.contract = DPFork::OpGenShadow::compute_window_contract(
                env->min_planner_communication_time,
                env->action_time,
                env->max_counter,
                DPFork::OpGenShadow::margin_slots());
            stats.would_commit = stats.contract.commit_slots;
        }
        stats.deadline_miss =
            std::chrono::steady_clock::now() >= episode_deadline;
        stats.wall_ms =
            std::chrono::duration_cast<std::chrono::milliseconds>(
                std::chrono::steady_clock::now() - t0).count();
        DPFork::OpGenShadow::emit(std::cerr, stats);
    }

    static void setup_multistep_episode_state(SharedEnvironment* env, TimePoint flow_end_time,
                                              std::vector<double>& local_priority)
    {
        rebuild_delay_state(env);
        DistOracle::reset_altq_episode();
        guide_episode_progress = GuideAdmission::EpisodeProgress{};
        const bool skip_idle_guide =
            GuideBudget::skip_idle_guide_enabled(is_large_map(env));
        const bool stale_guide_bypass =
            GuideBudget::stale_guide_bypass_enabled();

        prev_decision.clear();
        prev_decision.resize(env->map.size(), -1);
        for(int i=0; i<env->num_of_agents; i++)
        {
            // initialise heuristic tables for goals
            // (UNCONDITIONAL in the fork: the official minComm floor is
            // 250ms, where the flow budget collapses to <= 0 and the
            // baseline silently skipped seeding — degrading PIBT guidance
            // to Manhattan on exactly the hidden instances that need it.
            // init_heuristic only seeds the table root; the BFS itself
            // stays lazy.)
            {
                for (int j = 0; j < env->goal_locations[i].size(); j++)
                {
                    int goal_loc = env->goal_locations[i][j].first;
                    if (trajLNS.heuristics.find(goal_loc) == trajLNS.heuristics.end() ||
                        trajLNS.heuristics[goal_loc].empty()){
                        const bool metrics_on = DPFork::TrajMetrics::enabled();
                        const auto h0 = metrics_on
                            ? std::chrono::steady_clock::now()
                            : std::chrono::steady_clock::time_point();
                        init_heuristic(trajLNS.heuristics[goal_loc], env, goal_loc);
                        if (metrics_on) {
                            DPFork::TrajMetrics::store().record_heuristic_lazy_fill_us(
                                std::chrono::duration_cast<std::chrono::microseconds>(
                                    std::chrono::steady_clock::now() - h0).count());
                            DPFork::TrajMetrics::store().observe_heuristic_entries(
                                trajLNS.heuristics.size());
                        }
                    }
                }
            }

            // set goals/tasks
            if (env->goal_locations[i].empty()){
                trajLNS.tasks[i] = dummy_goals.at(i);
                local_priority[i] = p_copy[i];
            }
            else{
                trajLNS.tasks[i] = env->goal_locations[i].front().first;
            }

            // Detect guide-path mismatch (goal changed or no guide path). When
            // the experimental idle-guide budget gate is opted in, idle agents
            // stay out of the A* rebuild budget and stale task paths are
            // removed from the shared flow field.
            const bool has_real_task = !env->goal_locations[i].empty();
            const bool has_guide_path = !trajLNS.trajs[i].empty();
            const bool guide_ends_at_task =
                has_guide_path && trajLNS.trajs[i].back() == trajLNS.tasks[i];
            const bool guide_hits_big_frozen =
                guide_ends_at_task && traj_hits_big_frozen(trajLNS.trajs[i]);
            const auto guide_decision = GuideBudget::decide_refresh(
                skip_idle_guide, stale_guide_bypass,
                has_real_task, has_guide_path,
                guide_ends_at_task, guide_hits_big_frozen);
            if (guide_decision.clear_idle_guide) {
                remove_traj(trajLNS, i);
                trajLNS.trajs[i].clear();
                trajLNS.traj_dists[i].open.clear();
                trajLNS.traj_dists[i].dist2path.clear();
            }
            if (guide_decision.bypass_stale_rank) {
                // Keep the retained route in the shared FW flow while its
                // replacement is queued, but do not let PIBT rank cells by a
                // route whose endpoint belongs to the previous task.
                trajLNS.traj_dists[i].open.clear();
                trajLNS.traj_dists[i].dist2path.clear();
            }
            require_guide_path[i] = guide_decision.require_rebuild;
            if (guide_hits_big_frozen && require_guide_path[i]) {
                // detour around a long freeze
                SolverStats::inc(SolverStats::kGuideInvalidations);
            }

            // O1C v3 background BFS prefetch enqueue (default OFF; enabled()
            // check keeps this a no-op read of an env-cached bool otherwise).
            // Priority 1: this agent's goal, right where require_guide_path is
            // confirmed -- it is about to need a guide-path rebuild. Priority
            // 2: the NEXT errand beyond it, read the same read-only way
            // errand_lookthrough.h does (env->task_pool[...].locations[
            // idx_next_loc+1]; the full remaining chain lives on the Task, not
            // in env->goal_locations -- see that file's header comment).
            if (DPFork::GoalBfsPrefetch::enabled()) {
                if (require_guide_path[i]) {
                    DPFork::GoalBfsPrefetch::enqueue_backlog(trajLNS.tasks[i]);
                }
                const int sched_n =
                    static_cast<int>(env->curr_task_schedule.size());
                const int tid =
                    i < sched_n ? env->curr_task_schedule[i] : -1;
                if (tid >= 0) {
                    const auto task_it = env->task_pool.find(tid);
                    if (task_it != env->task_pool.end()) {
                        const auto& locs = task_it->second.locations;
                        const int idx = task_it->second.idx_next_loc;
                        const int nlocs = static_cast<int>(locs.size());
                        if (idx >= 0 && idx + 1 < nlocs) {
                            DPFork::GoalBfsPrefetch::enqueue_future_errand(
                                locs[idx + 1]);
                        }
                    }
                }
            }

            // update per-agent transient planning state
            assert(env->start_states[i].location >=0);
            prev_states[i] = env->start_states[i];
            next_states[i] = State();
            prev_decision[env->start_states[i].location] = i;
            if (decided[i].loc == -1){
                decided[i].loc = env->start_states[i].location;
                assert(decided[i].state == DONE::DONE);
            }
            if (prev_states[i].location == decided[i].loc){
                decided[i].state = DONE::DONE;
            }
            if (decided[i].state == DONE::NOT_DONE){
                decision.at(decided[i].loc) = i;
                next_states[i] = State(decided[i].loc,-1,-1);
            }

            // cross-episode priority update
            if(require_guide_path[i])
                local_priority[i] = p_copy[i];
            else if (!env->goal_locations[i].empty())
                local_priority[i] = local_priority[i]+1;

            if (!env->goal_locations[i].empty() && trajLNS.neighbors[env->start_states[i].location].size() == 1){
                local_priority[i] = local_priority[i] + 10;
            }

            const bool progress_excluded =
                env->curr_states[i].delay.inDelay || DelayClock::long_frozen(i);
            const int alt_h_now = DPFork::DistOracle::alt_h_agent(
                env, i, env->curr_states[i].location, trajLNS.tasks[i]);
            const GuideAdmission::Observation obs =
                guide_progress_tracker.observe(
                    i, trajLNS.tasks[i], alt_h_now, progress_excluded);
            if (obs.sampled) {
                ++guide_episode_progress.samples;
                if (obs.positive) {
                    guide_episode_progress.fleet_progress += obs.progress;
                    ++guide_episode_progress.gradient_carried;
                }
                if (obs.plateau) ++guide_episode_progress.plateau_agents;
            }
            // [TRACE] wait-attribution (MICROSCOPE_PLAN §2.3). Post-hoc read of
            // the committed per-agent progress observation -> one exclusive
            // WaitCode. Guarded by selected() so OFF builds no payload. (HEADON /
            // DEADHEAD / blocker-chain need occupancy and land in a later slice.)
            if (DPFork::Trace::selected(i, env->system_timestep)) {
                DPFork::Trace::WaitFeatures wf;
                wf.parked = DPFork::PlannerCap::is_static_parked(env, i);
                wf.self_delayed = progress_excluded;
                wf.no_task = env->goal_locations[i].empty();
                wf.progressed = obs.sampled && obs.positive;
                wf.in_queue = obs.sampled && obs.plateau;
                const DPFork::Trace::WaitCode code =
                    DPFork::Trace::classify_wait(wf);
                DPFork::Trace::emit(
                    env->system_timestep, i, "wait", "attrib",
                    std::string("\"code\":\"") +
                        DPFork::Trace::wait_code_name(code) + "\"" +
                    ",\"delayed\":" + (progress_excluded ? "1" : "0") +
                    ",\"plateau\":" +
                        ((obs.sampled && obs.plateau) ? "1" : "0") +
                    ",\"progress\":" +
                        ((obs.sampled && obs.positive) ? "1" : "0"));
            }
        }
    }

    static void trace_committed_guide_paths(const SharedEnvironment* env)
    {
        static const bool trace_active =
            DPFork::Trace::config_from_env().active;
        if (!trace_active) return;
        int count = env->num_of_agents;
        count = std::min(count, static_cast<int>(env->curr_states.size()));
        count = std::min(count, static_cast<int>(trajLNS.trajs.size()));
        count = std::min(count, static_cast<int>(trajLNS.tasks.size()));
        count = std::min(count, static_cast<int>(trajLNS.goal_nodes.size()));
        for (int agent = 0; agent < count; ++agent) {
            if (!DPFork::Trace::selected(agent, env->system_timestep)) continue;
            const std::vector<int>& path = trajLNS.trajs[agent];
            const int start = env->curr_states[agent].location;
            const int goal = trajLNS.tasks[agent];
            if (path.empty() || path.front() != start || path.back() != goal)
                continue;
            const s_node& node = trajLNS.goal_nodes[agent];
            DPFork::Trace::emit(
                env->system_timestep, agent, "guide", "path",
                DPFork::GuideTurnProbe::guide_path_data(
                    start, env->curr_states[agent].orientation, goal, node.g,
                    node.op_flow, node.all_vertex_flow, path));
        }
    }

    static void update_guide_paths_once_for_multistep(
        SharedEnvironment* env,
        TimePoint guide_astar_end_time,
        TimePoint fw_end_time,
        bool skip_frank_wolfe,
        bool minimum_guide_attempt,
        int flow_budget_ms,
        const std::vector<double>& local_priority)
    {
        // Routing-capacity diagnostic: how many agents NEED a fresh guide path
        // this cycle vs how many actually get one before the flow deadline. If
        // processed < required (deadline=1) the single-threaded guide-path build
        // is the per-cycle routing-throughput cap (the iron fixed-671 question).
        int gp_processed = 0;
        bool gp_deadline = false;
        int gp_attempted = 0;
        DPFork::GuideTaxonomy::BreakReason gp_break =
            DPFork::GuideTaxonomy::BreakReason::kCompleted;
        const bool use_deadline_guide_order =
            identify_map(env).deadline_guide_order;
        std::vector<int> guide_order;
        guide_order.reserve(env->num_of_agents);
        std::vector<GuideOrder::Agent> guide_agents;
        if (use_deadline_guide_order) {
            guide_agents.resize(env->num_of_agents);
        }
        for (int i = 0; i < env->num_of_agents; i++) {
            // [TRACE] guide layer (MICROSCOPE_PLAN §2.2). Guarded by selected()
            // so a trace-disabled run builds no payload -> byte-identical.
            // system_timestep is the executor wall tick (matches [GUIDE_BAKE]);
            // curr_timestep is episode-relative and reads 0 here.
            if (DPFork::Trace::selected(i, env->system_timestep)) {
                const double prio = i < static_cast<int>(local_priority.size())
                    ? local_priority[i] : 0.0;
                DPFork::Trace::emit(
                    env->system_timestep, i, "guide", "cycle",
                    "\"require\":" + std::to_string(require_guide_path[i] ? 1 : 0) +
                    ",\"has_goal\":" + std::to_string(env->goal_locations[i].empty() ? 0 : 1) +
                    ",\"has_traj\":" + std::to_string(trajLNS.trajs[i].empty() ? 0 : 1) +
                    ",\"prio\":" + std::to_string(prio));
            }
            if (require_guide_path[i]) {
                if (!use_deadline_guide_order) guide_order.push_back(i);
            }
            if (use_deadline_guide_order) {
                guide_agents[i] = {
                    require_guide_path[i],
                    !env->goal_locations[i].empty(),
                    !trajLNS.trajs[i].empty(),
                    i < static_cast<int>(local_priority.size())
                        ? local_priority[i]
                        : 0.0,
                };
            }
        }
        if (use_deadline_guide_order) {
            guide_order = GuideOrder::rank_agents(guide_agents);
        }
        if (DPFork::GuideAdmission::admit_fill_enabled(
                DPFork::StaticGuide::guide_share() >= 0)) {
            guide_order = DPFork::GuideAdmission::admission_order(
                guide_order, require_guide_path, /*fill_to_deadline=*/true);
        }
        if (DPFork::GuideAdmission::stuck_enabled()) {
            guide_order = DPFork::GuideAdmission::rank_stuck_first(
                guide_order, require_guide_path, guide_progress_tracker);
        }
        const DPFork::RoutingSupply::DemandStats demand_stats =
            DPFork::RoutingSupply::measure_demand(
                require_guide_path, trajLNS.tasks);
        const int gp_required = demand_stats.required;
        TimePoint guide_end_time = guide_astar_end_time;
        const int guide_ms = GuideBudget::guide_ms_cap();
        const int gp_valid = env->num_of_agents - gp_required;
        DPFork::RoutingSupply::AdmissionStats admission_stats;
        admission_stats.gradient_carried =
            guide_episode_progress.gradient_carried;
        auto mark_admitted = [&](int agent) {
            if (agent < 0) return;
            if (DPFork::GuideAdmission::stuck_enabled() &&
                guide_progress_tracker.score(agent) > 0) {
                ++admission_stats.admitted_stuck;
            } else {
                ++admission_stats.admitted_backlog;
            }
        };
        const bool guide_ms_active = GuideBudget::guide_ms_cap_active(
            guide_ms, gp_valid, env->num_of_agents);
        if (guide_ms_active) {
            guide_end_time = std::min(
                guide_end_time,
                std::chrono::steady_clock::now() +
                    std::chrono::milliseconds(guide_ms));
        }
        if (minimum_guide_attempt &&
            std::chrono::steady_clock::now() >= guide_end_time) {
            guide_end_time =
                std::chrono::steady_clock::now() + std::chrono::milliseconds(1);
        }
        // S1-M0-2 H0 probe: no guide A*, no FW — every agent runs on the ALT
        // gradient (alt_override implied) through causalPIBT. This measures
        // the S1 decision-loop lower bound inside the current architecture.
        if (DPFork::H0Probe::h0_enabled()) {
            LorrProf::inc(LorrProf::Counter::GuidePathsRequired, gp_required);
            SolverStats::inc(SolverStats::kGuidePathsRequired, gp_required);
            if (DPFork::RoutingSupply::log_enabled()) {
                DPFork::RoutingSupply::emit_log(
                    std::cerr, env->system_timestep, demand_stats,
                    /*processed=*/0, gp_valid, guide_ms_active,
                    /*deadline=*/false, /*h0=*/true, admission_stats);
            }
            if (DPFork::GuideAdmission::prog_log_enabled()) {
                DPFork::GuideAdmission::emit_prog(
                    std::cerr, env->system_timestep, guide_episode_progress);
            }
            return;
        }
        // Parallel guide-path build (LORR_GUIDE_PAR, large maps only): run the
        // per-agent astars across hw threads to lift the single-thread routing
        // cap that pins iron's fleet (GUIDELOG). Congestion maps keep the
        // sequential FW-coupled loop where the flow field matters.
        // TIMER1: this guide-build (parallel branch AND serial fallback) is the
        // PARALLEL region; frank_wolfe below is the SERIAL region. Splitting them
        // makes Amdahl s = FrankWolfe/(GuideAstar+FrankWolfe) measurable, and
        // GuideAstar+FrankWolfe == the outer GuidePath phase (conservation check).
        // Pure scoping + LORR_PROF-gated ScopedPhase => behavior-neutral when off.
        const bool bake_stats_on = DPFork::StaticGuide::bake_log_enabled() ||
                                   DPFork::StaticGuide::active() ||
                                   DPFork::StaticGuide::dump_path() != nullptr;
        const auto guide_phase_start = bake_stats_on
            ? std::chrono::steady_clock::now()
            : std::chrono::steady_clock::time_point();
        {
        LorrProf::ScopedPhase prof_ga(LorrProf::Phase::GuideAstar,
                                      env->system_timestep);
        if (DPFork::guide_par_allowed(env) &&
            DPFork::guide_par_dist_oracle_safe()) {
            gp_processed = DPFork::parallel_update_guide_paths(
                trajLNS, require_guide_path, guide_end_time, &guide_order);
            for (int j = 0; j < gp_processed &&
                 j < static_cast<int>(guide_order.size()); ++j) {
                mark_admitted(guide_order[static_cast<std::size_t>(j)]);
            }
            gp_deadline = gp_processed < gp_required;
            // The parallel path does not expose per-agent attempt outcomes, so
            // report what completed and attribute any shortfall to the budget.
            gp_attempted = gp_processed;
            gp_break = gp_deadline
                ? DPFork::GuideTaxonomy::BreakReason::kDeadline
                : DPFork::GuideTaxonomy::BreakReason::kCompleted;
        } else {
        // one-time guide-path update for goal-changed agents
        for (int i : guide_order)
        {
            if (std::chrono::steady_clock::now() > guide_end_time) {
                gp_deadline = true;
                gp_break = DPFork::GuideTaxonomy::BreakReason::kDeadline;
                break;
            }
            std::vector<int> old_traj = trajLNS.trajs[i];
            if (!trajLNS.trajs[i].empty())
                remove_traj(trajLNS, i);
            ++gp_attempted;
            if (!update_traj(trajLNS, i, &guide_end_time)){
                trajLNS.trajs[i] = old_traj;
                if (!old_traj.empty()){
                    add_traj(trajLNS, i);
                }
                gp_deadline = true;
                // A failed update_traj is an A* deadline abort when the wall is
                // already spent, otherwise a genuine no-path for this agent.
                gp_break = std::chrono::steady_clock::now() >= guide_end_time
                    ? DPFork::GuideTaxonomy::BreakReason::kDeadline
                    : DPFork::GuideTaxonomy::BreakReason::kSearchFailure;
                break;
            }
            ++gp_processed;
            mark_admitted(i);
        }
        }
        }  // TIMER1 GuideAstar phase
        const auto guide_phase_end = bake_stats_on
            ? std::chrono::steady_clock::now()
            : guide_phase_start;

        // one-time FW optimization in the flow allocation phase (SERIAL region)
        std::unordered_set<int> updated;
        const auto fw_phase_start = bake_stats_on
            ? std::chrono::steady_clock::now()
            : guide_phase_start;
        if (!skip_frank_wolfe) {
        LorrProf::ScopedPhase prof_fw(LorrProf::Phase::FrankWolfe,
                                      env->system_timestep);
            frank_wolfe(trajLNS, updated, fw_end_time);
        }
        const auto fw_phase_end = bake_stats_on
            ? std::chrono::steady_clock::now()
            : fw_phase_start;
        // TIMER1 FrankWolfe phase

        if (const char* dump_path = DPFork::StaticGuide::dump_path()) {
            if (!skip_frank_wolfe) {
                DPFork::StaticGuide::SaveResult saved =
                    DPFork::StaticGuide::dump_field(dump_path, *env, trajLNS.flow);
                std::cerr << "[GUIDE_BAKE] dump="
                          << (saved.ok ? "ok" : "fail")
                          << " active_bucket="
                          << DPFork::StaticGuide::active_bucket(*env);
                if (!saved.ok) std::cerr << " reason=" << saved.error;
                std::cerr << std::endl;
            } else {
                std::cerr << "[GUIDE_BAKE] dump=skip reason=static_guide"
                          << std::endl;
            }
        }

        const long long guide_ms_elapsed =
            std::chrono::duration_cast<std::chrono::milliseconds>(
                guide_phase_end - guide_phase_start).count();
        const long long fw_ms_elapsed =
            skip_frank_wolfe
                ? 0
                : std::chrono::duration_cast<std::chrono::milliseconds>(
                      fw_phase_end - fw_phase_start).count();
        if (bake_stats_on) {
            DPFork::StaticGuide::GuideBakeStats stats;
            stats.tick = env->system_timestep;
            stats.active_bucket = DPFork::StaticGuide::active_bucket(*env);
            stats.guide_astar_ms = guide_ms_elapsed;
            stats.frank_wolfe_ms = fw_ms_elapsed;
            stats.freed_budget_ms =
                skip_frank_wolfe ? std::max<long long>(
                    0, static_cast<long long>(flow_budget_ms) - guide_ms_elapsed)
                                  : 0;
            stats.flow_budget_ms = flow_budget_ms;
            stats.static_guide_active = DPFork::StaticGuide::active();
            stats.fw_skipped = skip_frank_wolfe;
            stats.live_pricing = DPFork::StaticGuide::live_pricing_enabled();
            DPFork::StaticGuide::emit_guide_bake_stats(std::cerr, stats);
        }

        LorrProf::inc(LorrProf::Counter::GuidePathsRequired, gp_required);
        LorrProf::inc(LorrProf::Counter::GuidePathsProcessed, gp_processed);
        SolverStats::inc(SolverStats::kGuidePathsRequired, gp_required);
        SolverStats::inc(SolverStats::kGuidePathsProcessed, gp_processed);

        static const bool gp_log = [] {
            const char* p = std::getenv("LORR_GUIDE_LOG");
            return p != nullptr &&
                   (std::strcmp(p, "on") == 0 || std::strcmp(p, "1") == 0);
        }();
        if (gp_log) {
            const DPFork::GuideTaxonomy::AttemptStats gp_taxo{
                gp_required, gp_attempted, gp_processed, gp_break};
            std::cerr << "[GUIDELOG] tick=" << env->system_timestep
                      << " required=" << gp_required
                      << " processed=" << gp_processed
                      << " attempted=" << gp_attempted
                      << " dropped=" << DPFork::GuideTaxonomy::dropped(gp_taxo)
                      << " failed=" << DPFork::GuideTaxonomy::failed(gp_taxo)
                      << " break="
                      << DPFork::GuideTaxonomy::reason_name(gp_break)
                      << " valid=" << gp_valid
                      << " cap_active=" << (guide_ms_active ? 1 : 0)
                      << " deadline=" << (gp_deadline ? 1 : 0) << std::endl;
        }
        if (DPFork::RoutingSupply::log_enabled()) {
            DPFork::RoutingSupply::emit_log(
                std::cerr, env->system_timestep, demand_stats, gp_processed,
                gp_valid, guide_ms_active, gp_deadline, /*h0=*/false,
                admission_stats);
        }
        if (DPFork::GuideAdmission::prog_log_enabled()) {
            DPFork::GuideAdmission::emit_prog(
                std::cerr, env->system_timestep, guide_episode_progress);
        }
        trace_committed_guide_paths(env);
    }

    // Per-step refresh, now operating on a per-rollout RolloutCtx (ctx.*)
    // instead of the file-static planner globals + env->start_states. The
    // rollout's CURRENT positions live in ctx.start_states (advanced by
    // append_actions_and_rollout_states), so env is read-only here. The
    // trajLNS.tasks WRITE that used to live here is GONE: tasks are set once by
    // setup_multistep_episode_state before the rollout loop and are constant
    // within an episode (goal_locations is fixed), so leaving them untouched is
    // a value no-op AND makes trajLNS.tasks read-only during the rollout (the
    // prerequisite for race-free parallel rollouts). The local_priority update
    // branches still need the goal-empty / dead-end checks, which read env
    // (read-only) and trajLNS.neighbors (read-only) — both shared-safe.
    static void refresh_portal_route_cursors(RolloutCtx& ctx) {
        if (ctx.portal_catalog == nullptr) return;
        const int agents = static_cast<int>(ctx.portal_selection.size());
        for (int agent = 0; agent < agents; ++agent) {
            const PortalRoutes::Route* route = PortalRoutes::selected_route(
                *ctx.portal_catalog, ctx.portal_selection, agent);
            if (route == nullptr || agent >= static_cast<int>(ctx.start_states.size())) {
                ctx.portal_cursor[agent] = -1;
                continue;
            }
            ctx.portal_cursor[agent] = PortalRoutes::advance_cursor(
                *route, ctx.portal_cursor[agent],
                ctx.start_states[agent].location);
        }
    }

    static void refresh_multistep_step_state(RolloutCtx& ctx,
                                             const SharedEnvironment* env,
                                             std::vector<double>& local_priority)
    {
        refresh_portal_route_cursors(ctx);
        std::fill(ctx.prev_decision.begin(), ctx.prev_decision.end(), -1);
        for(int i=0; i<env->num_of_agents; i++)
        {
            const bool has_goal = ctx.goal_activity_snapshot.empty()
                ? !env->goal_locations[i].empty()
                : ctx.goal_activity_snapshot[static_cast<std::size_t>(i)] != 0;
            if (!has_goal){
                local_priority[i] = p_copy[i];
            }
            else{
                local_priority[i] = local_priority[i] + 1;
            }

            assert(ctx.start_states[i].location >=0);
            ctx.prev_states[i] = ctx.start_states[i];
            ctx.next_states[i] = State();
            ctx.prev_decision[ctx.start_states[i].location] = i;

            if (ctx.prev_states[i].location == ctx.decided[i].loc){
                ctx.decided[i].state = DONE::DONE;
            }
            if (ctx.decided[i].state == DONE::NOT_DONE){
                ctx.decision.at(ctx.decided[i].loc) = i;
                ctx.next_states[i] = State(ctx.decided[i].loc,-1,-1);
            }

            if (has_goal &&
                trajLNS.neighbors[ctx.start_states[i].location].size() == 1){
                local_priority[i] = local_priority[i] + 10;
            }

            // P1 dynamic cap (LORR_DYN_FLEET): re-pin the parked band and
            // the self-cell steering override EVERY step -- the resets/+1
            // bumps above would otherwise erode the band, and the override
            // must track the rollout's current cell (override == own cell
            // makes W the best-ranked successor while staying pushable =
            // the weight-0 WAIT yield). OFF: parked() is always false.
            if (DPFork::DynFleet::enabled() && DPFork::DynFleet::parked(i)){
                local_priority[i] = p_copy[i] - 1e6;
                if (!ctx.task_override.empty())
                    ctx.task_override[i] = ctx.start_states[i].location;
            }
        }
    }

    // One PIBT pass, now on a per-rollout RolloutCtx (ctx.*) instead of the
    // file-static globals. causalPIBT receives ctx's working vectors + ctx.tb
    // (the deterministic per-rollout tie-break stream replacing the global
    // rand(), tiebreak_rng.h). getAction takes a non-const env*, so the const
    // env is cast for that framework call only (it does not mutate env).
    static void run_multistep_pibt_once(RolloutCtx& ctx,
                                        const SharedEnvironment* env,
                                        std::vector<double>& local_priority,
                                        std::vector<Action>& one_step_actions)
    {
        std::sort(ctx.ids.begin(), ctx.ids.end(), [&](int a, int b) {
                return local_priority.at(a) > local_priority.at(b);
            }
        );
        //clear reset occupied
        std::fill(ctx.occupied.begin(), ctx.occupied.end(), false);

        // ERRAND LOOK-THROUGH / DYN_FLEET: hand causalPIBT the per-rollout
        // steering override only when a consumer knob is on; nullptr
        // otherwise (byte-identical OFF path). DynFleet writes parked
        // agents' override = their current cell (weight-0 WAIT yield).
        const std::vector<int>* task_override =
            (DPFork::ErrandLookthrough::enabled() ||
             DPFork::DynFleet::enabled()) ? &ctx.task_override : nullptr;
        const PortalRoutes::Catalog* portal_catalog =
            ctx.portal_catalog != nullptr ? ctx.portal_catalog.get() : nullptr;
        const std::vector<int>* portal_selection =
            portal_catalog != nullptr ? &ctx.portal_selection : nullptr;
        const std::vector<int>* portal_cursor =
            portal_catalog != nullptr ? &ctx.portal_cursor : nullptr;

        for (int i : ctx.ids){
            if (ctx.decided[i].state == DONE::NOT_DONE){
                continue;
            }
            if (ctx.next_states[i].location==-1){
                assert(ctx.prev_states[i].location >=0 && ctx.prev_states[i].location < env->map.size());
                causalPIBT(i,-1,ctx.prev_states,ctx.next_states,
                    ctx.prev_decision,ctx.decision,
                    ctx.occupied, trajLNS, ctx.tb, task_override,
                    portal_catalog, portal_selection, portal_cursor);
            }
        }

        SharedEnvironment* env_mut = const_cast<SharedEnvironment*>(env);
        one_step_actions.resize(env->num_of_agents);
        for (int id : ctx.ids){
            if (ctx.next_states.at(id).location!= -1)
                ctx.decision.at(ctx.next_states.at(id).location) = -1;
            if (ctx.next_states.at(id).location >=0){
                ctx.decided.at(id) = DCR({ctx.next_states.at(id).location,DONE::NOT_DONE});
            }
            one_step_actions.at(id) = getAction(ctx.prev_states.at(id),ctx.decided.at(id).loc, env_mut);
            ctx.checked.at(id) = false;
        }

        for (int id=0;id < env->num_of_agents ; id++){
            if (!ctx.checked.at(id) && one_step_actions.at(id) == Action::FW){
                moveCheck(id,ctx.checked,ctx.decided,one_step_actions,ctx.prev_decision);
            }
        }

        ctx.prev_states = ctx.next_states;
    }

    // Append this step's actions to each agent's block and advance the
    // rollout's positions, now on ctx.start_states / ctx.curr_timestep instead
    // of mutating the SHARED env->start_states / curr_timestep — the change
    // that lets K rollouts advance independently (and lets the env stay
    // unmodified, so the old restore-after-rollout dance is no longer needed
    // for the env state). rollout_next_state takes a const env (read-only for
    // the map/cols it consults), so no cast is needed here.
    static void append_actions_and_rollout_states(RolloutCtx& ctx,
                                                   const SharedEnvironment* env,
                                                   std::vector<std::vector<Action>> & actions,
                                                   const std::vector<Action>& one_step_actions)
    {
        for (int aid = 0; aid < env->num_of_agents; aid++){
            actions[aid].push_back(one_step_actions[aid]);
        }

        std::vector<State> rolled_states(env->num_of_agents);
        for (int aid = 0; aid < env->num_of_agents; aid++){
            rolled_states[aid] = rollout_next_state(ctx.start_states[aid], one_step_actions[aid], env);
        }

        // ERRAND LOOK-THROUGH: after this step's positions are known, latch a
        // steering override for any agent that just rolled onto its front goal
        // and still has a next errand -- the remaining rollout steps then steer
        // toward that next errand instead of parking (single-level, v1). The
        // shared trajLNS.tasks is NOT mutated (dist_seal contract); only THIS
        // rollout's ctx.task_override is written, so racing rollouts stay
        // independent. OFF -> the vector is empty, so this whole scan is skipped
        // and the passthrough hands causalPIBT nullptr (byte-identical).
        //
        // The remaining errand chain lives on the Task, not goal_locations.
        // init_ctx_from_globals copied its boundary view into this RolloutCtx;
        // never reread the live TaskManager state from a candidate worker.
        if (DPFork::ErrandLookthrough::enabled() &&
            ctx.task_override.size() ==
                static_cast<std::size_t>(env->num_of_agents) &&
            ctx.task_chain_snapshot.size() ==
                static_cast<std::size_t>(env->num_of_agents)){
            for (int aid = 0; aid < env->num_of_agents; aid++){
                const int existing = ctx.task_override[aid];
                const ErrandLookthrough::TaskChainSnapshot& task_snapshot =
                    ctx.task_chain_snapshot[static_cast<std::size_t>(aid)];
                const int num_goals = task_snapshot.remaining;
                const int next_cell = task_snapshot.next_cell;
                if (ctx.record_errand_stats)
                    ++DPFork::ErrandLookthrough::scan_count();
                if (rolled_states[aid].location == trajLNS.tasks[aid]) {
                    if (ctx.record_errand_stats)
                        ++DPFork::ErrandLookthrough::at_goal_count();
                    if (ctx.record_errand_stats && num_goals >= 2)
                        ++DPFork::ErrandLookthrough::multi_at_goal_count();
                }
                const int latched =
                    DPFork::ErrandLookthrough::next_override_target(
                        rolled_states[aid].location, trajLNS.tasks[aid],
                        existing, num_goals, next_cell);
                if (ctx.record_errand_stats && existing < 0 && latched >= 0)
                    ++DPFork::ErrandLookthrough::fire_count();
                ctx.task_override[aid] = latched;
            }
        }

        /*CONG-HOOK*/ // Live congestion counter (LORR_CONG, R3 default
        // OFF): after this step's actions are decided, accumulate every
        // agent's chosen destination cell — the rolled state IS the cell
        // the agent occupies at step s+1 (waits/rotations re-count the
        // held cell: occupancy per timestep, the NCD-MIPT form). Shared
        // by the incumbent rollout AND every restart rollout, both of
        // which append through this function. NOTE: this touches the
        // process-wide Congestion singleton, so the parallel restart path
        // (LORR_RESTARTS_PAR) refuses to thread when cong is on (the gate
        // falls back to sequential) — per-ctx congestion is a later step.
        if (Congestion::cong_w() > 0){
            for (int aid = 0; aid < env->num_of_agents; aid++){
                Congestion::counter().add(rolled_states[aid].location);
            }
        }
        ctx.start_states = rolled_states;
        ctx.curr_timestep += 1;
    }

    // Seed a RolloutCtx with the per-rollout t0 state every rollout (incumbent
    // or restart) starts from. The 8 vectors mirror exactly what
    // setup_multistep_episode_state left in the file-static globals (decision /
    // prev_decision / prev_states / next_states are the post-setup step-0
    // state; decided is the post-setup `decided`; ids is the persistent
    // priority order), and start_states / curr_timestep are the episode's t0
    // snapshot. Both the sequential and parallel paths build their ctx through
    // THIS function so they start from byte-identical state.
    static bool init_ctx_canonical_scratch(
            RolloutCtx& ctx, const SharedEnvironment* env,
            const std::vector<DCR>& seed_decided,
            const std::vector<State>& seed_start_states) {
        if (seed_decided.size() != seed_start_states.size()) return false;
        std::vector<int> starts(seed_start_states.size(), -1);
        std::vector<int> decisions(seed_decided.size(), -1);
        std::vector<unsigned char> unfinished(seed_decided.size(), 0);
        for (std::size_t agent = 0; agent < seed_start_states.size(); ++agent) {
            starts[agent] = seed_start_states[agent].location;
            decisions[agent] = seed_decided[agent].loc;
            unfinished[agent] = static_cast<unsigned char>(
                seed_decided[agent].state == DONE::NOT_DONE);
        }
        const auto scratch = A0Oracle::canonical_rollout_scratch(
            static_cast<int>(env->map.size()), starts, decisions, unfinished);
        if (!scratch.has_value()) return false;
        ctx.decision = scratch->decision;
        ctx.prev_decision = scratch->previous_decision;
        ctx.prev_states = seed_start_states;
        ctx.next_states.assign(seed_start_states.size(), State());
        for (std::size_t agent = 0; agent < scratch->next_location.size();
             ++agent) {
            if (scratch->next_location[agent] >= 0) {
                ctx.next_states[agent] = State(
                    scratch->next_location[agent], -1, -1);
            }
        }
        ctx.occupied.assign(env->map.size(), false);
        ctx.decided = seed_decided;
        ctx.checked.assign(seed_start_states.size(), false);
        ctx.ids = scratch->agent_order;
        return true;
    }

    static void init_ctx_from_globals(
            RolloutCtx& ctx, const SharedEnvironment* env,
            const std::vector<DCR>& seed_decided,
            const std::vector<State>& seed_start_states, int seed_timestep,
            TiebreakSource tb_source,
            const std::vector<ErrandLookthrough::TaskChainSnapshot>&
                task_chain_snapshot,
            bool canonical_scratch = false) {
        ctx.resize(env->num_of_agents, env->map.size());
        const bool initialized = canonical_scratch &&
            init_ctx_canonical_scratch(
                ctx, env, seed_decided, seed_start_states);
        if (canonical_scratch && !initialized) {
            throw std::logic_error(
                "A0 canonical rollout scratch rejected planner snapshot");
        }
        if (!initialized) {
            ctx.decision = decision;
            ctx.prev_decision = prev_decision;
            ctx.prev_states = prev_states;
            ctx.next_states = next_states;
            ctx.occupied = occupied;
            ctx.decided = seed_decided;
            ctx.checked = checked;
            ctx.ids = ids;
        }
        ctx.start_states = seed_start_states;
        ctx.curr_timestep = seed_timestep;
        ctx.tb = tb_source;
        ctx.task_chain_snapshot = task_chain_snapshot;
        ctx.goal_activity_snapshot.clear();
        if (canonical_scratch) {
            std::vector<int> remaining;
            remaining.reserve(task_chain_snapshot.size());
            for (const auto& task : task_chain_snapshot) {
                remaining.push_back(task.remaining);
            }
            const auto activity = A0Oracle::canonical_goal_activity(
                env->num_of_agents, remaining);
            if (!activity.has_value()) {
                throw std::logic_error(
                    "A0 goal activity rejected task-chain snapshot");
            }
            ctx.goal_activity_snapshot = *activity;
        }
        ctx.clear_portal_guidance();
        // ERRAND LOOK-THROUGH: reset the per-rollout steering override to
        // "unlatched" for every fresh rollout (incumbent or restart). This
        // per-ctx reset is what keeps racing rollouts independent. Sized only
        // when the knob is on; left empty otherwise so the passthrough below
        // hands causalPIBT a nullptr = byte-identical OFF path.
        if (DPFork::ErrandLookthrough::enabled() || DPFork::DynFleet::enabled())
            ctx.task_override.assign(
                static_cast<std::size_t>(env->num_of_agents), -1);
    }

    // ---- Restart racing over PIBT rollouts (LORR_RESTARTS, R3 opt-in) ----
    // Fills the leftover episode budget after the FW cap (I4): re-runs the
    // FULL multi-step rollout with a class-preserving permuted priority
    // tie-break (see restart_racing.h for the mechanism and why ties — not
    // raw priorities — are what gets permuted), scores each block, emits the
    // best. Incumbent PIBT path only: the EPIBT branch returns before the
    // rollout loop and is untouched.

    // Score one staged action block in the SAME units the rollout ranks
    // with (R1): get_gp_h guide-path distance. h_end is evaluated by
    // replaying the block from the episode's original start states with
    // rollout_next_state — the exact transition the rollout itself used.
    // goal_reached counts once per agent (a task errand cannot complete
    // twice within one block).
    // Const env: scoring is pure-read (rollout_next_state takes a const env and
    // reads map/cols only; get_gp_h reads trajLNS — tasks set by setup,
    // heuristics sealed), so a worker thread can score its own candidate
    // race-free with no cast.
    static void evaluate_action_block(
        const SharedEnvironment* env,
        const std::vector<std::vector<Action>>& block,
        const std::vector<State>& original_states,
        std::vector<int>& h_end,
        std::vector<unsigned char>& goal_reached)
    {
        const int n = env->num_of_agents;
        h_end.assign(static_cast<std::size_t>(n), 0);
        goal_reached.assign(static_cast<std::size_t>(n), 0);
        for (int i = 0; i < n; i++){
            State s = original_states[i];
            const int goal = env->goal_locations[i].empty()
                ? -1 : env->goal_locations[i].front().first;
            for (Action a : block[i]){
                s = rollout_next_state(s, a, env);
                if (goal >= 0 && s.location == goal)
                    goal_reached[i] = 1;
            }
            h_end[i] = get_gp_h(trajLNS, i, s.location);
        }
    }

    static std::vector<int> action_block_h_end(
        const SharedEnvironment* env,
        const std::vector<std::vector<Action>>& block,
        const std::vector<State>& original_states)
    {
        std::vector<int> h_end;
        std::vector<unsigned char> reached;
        evaluate_action_block(env, block, original_states, h_end, reached);
        return h_end;
    }

    static long long score_action_block(const SharedEnvironment* env,
                                        const std::vector<std::vector<Action>>& block,
                                        const std::vector<State>& original_states,
                                        const std::vector<int>& h_start)
    {
        std::vector<int> h_end;
        std::vector<unsigned char> goal_reached;
        evaluate_action_block(env, block, original_states, h_end, goal_reached);
        // R3 diagnostic (LORR_TPUT_DIVERGE, default OFF): the throughput scorer
        // counts a completion only at h_end<=0, so an agent that touches its goal
        // mid-block but is pushed off (goal_reached=1 & h_end>0) is invisible to
        // the tput arm while block_score still rewards it (kGoalBonus). A high
        // pushed-out rate means the P1 tput arm fought with a degraded compass.
        if (std::getenv("LORR_TPUT_DIVERGE") != nullptr) {
            // Atomics: score_action_block is also called from par=on racing
            // workers, so plain statics would be a data race (UB).
            static std::atomic<long long> s_tot{0}, s_pushed{0}, s_calls{0};
            long long tot = 0, pushed = 0;
            const std::size_t eval_n = std::min(goal_reached.size(), h_end.size());
            for (std::size_t i = 0; i < eval_n; i++) {
                if (goal_reached[i] != 0) {
                    ++tot;
                    if (h_end[i] > 0) ++pushed;
                }
            }
            const long long g = s_tot.fetch_add(tot) + tot;
            const long long p = s_pushed.fetch_add(pushed) + pushed;
            const long long c = s_calls.fetch_add(1) + 1;
            // Dumps once per 500 scoring calls (cumulative). A short smoke
            // (<~300 ticks reaches only ~240 calls) emits nothing -- expected,
            // not a bug; use >=1000 ticks to see a line.
            if (c % 500 == 0) {
                std::fprintf(stderr,
                             "[TPUTDIV] calls=%lld goal_reached=%lld "
                             "pushed_out=%lld rate=%.4f\n",
                             c, g, p,
                             g > 0 ? static_cast<double>(p) /
                                         static_cast<double>(g)
                                   : 0.0);
            }
        }
        const int window = block.empty() ? 0 : static_cast<int>(block[0].size());
        return Restarts::candidate_score(h_start, h_end, goal_reached, window);
    }

    static bool is_complete_action_block(
            const std::vector<std::vector<Action>>& block, int robots,
            std::size_t expected_steps) {
        if (static_cast<int>(block.size()) != robots) return false;
        return std::all_of(block.begin(), block.end(), [expected_steps](
                const std::vector<Action>& row) {
            return row.size() == expected_steps;
        });
    }

    static std::vector<std::vector<int>> replay_action_cells(
            const SharedEnvironment* env,
            const std::vector<State>& original_states,
            const std::vector<std::vector<Action>>& block) {
        std::vector<std::vector<int>> cells(block.size());
        for (std::size_t robot = 0; robot < block.size(); ++robot) {
            State state = original_states[robot];
            cells[robot].reserve(block[robot].size() + 1);
            cells[robot].push_back(state.location);
            for (Action action : block[robot]) {
                state = rollout_next_state(state, action, env);
                cells[robot].push_back(state.location);
            }
        }
        return cells;
    }

    static DPFork::Op5::PrefixScore score_op5_prefix(
            const SharedEnvironment* env,
            const std::vector<std::vector<Action>>& block,
            const std::vector<State>& original_states,
            const std::vector<int>& h_start) {
        std::vector<int> h_end;
        std::vector<unsigned char> goal_reached;
        evaluate_action_block(
            env, block, original_states, h_end, goal_reached);
        const long long completed_errands = static_cast<long long>(std::count(
            goal_reached.begin(), goal_reached.end(),
            static_cast<unsigned char>(1)));
        const int window =
            block.empty() ? 0 : static_cast<int>(block.front().size());
        return {completed_errands, Restarts::candidate_score(
            h_start, h_end, goal_reached, window)};
    }

    static bool run_op5_refiner(
            SharedEnvironment* env, const TimePoint& episode_deadline,
            int num_steps, const std::vector<State>& original_states,
            std::vector<std::vector<Action>>& actions) {
        const int robots = env->num_of_agents;
        const std::size_t expected_steps =
            static_cast<std::size_t>(std::min(num_steps, DPFork::Op5::kOpLen));
        const MapConfig map = identify_map(env);
        if (!DPFork::Op5::race_supported_map(map.name) || expected_steps == 0 ||
            !is_complete_action_block(actions, robots, expected_steps)) {
            return false;
        }
        std::vector<int> h_start(static_cast<std::size_t>(robots), 0);
        for (int robot = 0; robot < robots; ++robot) {
            const State& state =
                original_states[static_cast<std::size_t>(robot)];
            h_start[static_cast<std::size_t>(robot)] = DPFork::get_gp_h(
                trajLNS, robot, state.location);
        }
        const DPFork::Op5::PrefixScore base_score =
            score_op5_prefix(env, actions, original_states, h_start);
        std::vector<std::vector<Action>> candidate;
        DPFork::Op5::Op5Funnel funnel;
        if (!DPFork::Op5::plan_candidate(
                candidate, funnel, env, num_steps, dummy_goals, &trajLNS,
                episode_deadline) ||
            !is_complete_action_block(candidate, robots, expected_steps)) {
            return false;
        }
        const bool feasible = DPFork::Refine::cells_conflict_free(
            replay_action_cells(env, original_states, candidate));
        const DPFork::Op5::PrefixScore candidate_score =
            score_op5_prefix(env, candidate, original_states, h_start);
        const std::vector<DPFork::Refine::RefineCandidate> candidates = {
            DPFork::Op5::make_refine_candidate(
                base_score, candidate_score, feasible)};
        const int selected = DPFork::Refine::pick_best(
            base_score.tie_break_score, candidates);
        if (selected != 0) return false;
        actions = std::move(candidate);
        DPFork::Op5::emit(funnel);
        return true;
    }

    // Result of one restart rollout: its full action block + the get_gp_h
    // block score + whether it ran to full length (deadline-truncated rollouts
    // are discarded by the caller). Returned by value so a worker thread can
    // produce it into its own slot with no shared mutable state.
    struct RestartResult {
        std::vector<std::vector<Action>> candidate;
        long long score = 0;
        bool full = false;
        // LORR_OPGEN_DUMP (OP1 producer): per-candidate objective forms +
        // 2-window realized proxy, filled by the worker into its OWN struct so
        // the main-thread reduce can emit [OPGEN] race-free.
        OpGenDump::Forms opgen;
        bool opgen_valid = false;
    };

    static bool extend_restart_rollout(
        RolloutCtx& ctx,
        const SharedEnvironment* env,
        int target_steps,
        const TimePoint& episode_deadline,
        std::vector<double>& local_priority,
        RestartResult& result)
    {
        const int completed_steps = result.candidate.empty()
            ? 0 : static_cast<int>(result.candidate.front().size());
        for (int step = completed_steps; step < target_steps; ++step) {
            if (std::chrono::steady_clock::now() >= episode_deadline) break;
            std::vector<Action> one_step_actions;
            refresh_multistep_step_state(ctx, env, local_priority);
            run_multistep_pibt_once(
                ctx, env, local_priority, one_step_actions);
            append_actions_and_rollout_states(
                ctx, env, result.candidate, one_step_actions);
        }
        result.full = !result.candidate.empty() &&
            static_cast<int>(result.candidate.front().size()) >= target_steps;
        return result.full;
    }

    // Run ONE plain restart rollout on a caller-owned RolloutCtx and score it.
    // Pure w.r.t. shared mutable state: it reads env / trajLNS (read-only —
    // tasks set once by setup, heuristics sealed) and writes only ctx and its
    // returned RestartResult. This is the unit the parallel path runs across
    // threads (one ctx per worker) and the sequential path runs in a loop.
    // `local_priority` is the proposal's jittered priority vector (computed by
    // the caller from the per-(episode,restart) seed). The tie-break stream is
    // seeded from the SAME (episode,restart) seed, so a restart's rollout is
    // identical whether it runs on the main thread or a worker (R5).
    static RestartResult run_one_restart(
        RolloutCtx& ctx,
        const SharedEnvironment* env,
        int num_steps,
        std::size_t block_len,
        const TimePoint& episode_deadline,
        const std::vector<DCR>& post_setup_decided,
        const std::vector<State>& original_states,
        int original_timestep,
        const std::vector<int>& h_start,
        std::vector<double>& local_priority,
        TiebreakSource tb_source,
        const std::vector<ErrandLookthrough::TaskChainSnapshot>&
            task_chain_snapshot,
        const std::shared_ptr<const PortalRoutes::Catalog>& portal_catalog = {},
        const std::vector<int>* portal_selection = nullptr,
        bool canonical_scratch = false)
    {
        const int n = env->num_of_agents;
        RestartResult r;
        DPFork::DistOracle::ScopedAltQRecording suppress_altq(false);
        r.candidate.assign(static_cast<std::size_t>(n), {});
        init_ctx_from_globals(ctx, env, post_setup_decided, original_states,
                              original_timestep, tb_source,
                              task_chain_snapshot,
                              canonical_scratch);
        if (portal_catalog != nullptr && portal_selection != nullptr) {
            ctx.set_portal_guidance(portal_catalog, *portal_selection);
        }
        ctx.record_errand_stats = false;
        extend_restart_rollout(
            ctx, env, num_steps, episode_deadline, local_priority, r);
        r.full = r.full && r.candidate[0].size() == block_len;
        if (r.full){
            r.score = score_action_block(env, r.candidate, original_states,
                                         h_start);
            if (OpGenDump::any_enabled()){
                // Recompute h_end / goal_reached (score_action_block discards
                // them). Gated: only measurement runs pay this second rollout.
                const int nn = env->num_of_agents;
                std::vector<int> h_end(static_cast<std::size_t>(nn), 0);
                std::vector<unsigned char> reached(
                    static_cast<std::size_t>(nn), 0);
                for (int i = 0; i < nn; i++){
                    State s = original_states[i];
                    const int goal = env->goal_locations[i].empty()
                        ? -1 : env->goal_locations[i].front().first;
                    for (Action a : r.candidate[i]){
                        s = rollout_next_state(s, a, env);
                        if (goal >= 0 && s.location == goal) reached[i] = 1;
                    }
                    h_end[i] = get_gp_h(trajLNS, i, s.location);
                }
                r.opgen = OpGenDump::compute(h_start, h_end, reached,
                                             static_cast<int>(block_len));
                r.opgen_valid = true;
            }
        }
        return r;
    }

    // LORR_REFINE: flow-aware DESTROY-REPAIR best-of-K refine over the committed
    // block. Where restart racing re-rolls the WHOLE fleet, each refine worker
    // perturbs only a seeded neighborhood's precedence (Refine::neighborhood_jitter)
    // and keeps the rest at their incumbent order -- the destroy-repair cell the
    // 2026-07-01 material gate left untested (the full-rollout refine measured
    // null on random, K8==K1 p=1.0). It reuses the proven rollout engine
    // (run_one_restart), the flow-aware score (score_action_block / get_gp_h), and
    // adds an EXPLICIT no-collision belt (Refine::cells_conflict_free on the
    // replayed cells) on top of the no-worse-than-base commit (Refine::pick_best):
    // a candidate replaces the incumbent only if it is BOTH conflict-free AND
    // strictly better, so the layer structurally cannot regress or emit an invalid
    // plan. OFF (eval box sets no env) => not called => byte-identical.
    static bool run_refine_racing(SharedEnvironment* env,
                                  const TimePoint& episode_deadline,
                                  int num_steps,
                                  const std::vector<State>& original_states,
                                  int original_timestep,
                                  const std::vector<DCR>& post_setup_decided,
                                  const std::vector<double>& post_setup_priority,
                                  const std::vector<
                                      ErrandLookthrough::TaskChainSnapshot>&
                                      task_chain_snapshot,
                                  std::vector<std::vector<Action>>& actions)
    {
        static long long episode_index = -1;
        static long long total_run = 0;
        static long long total_improved = 0;
        static long long total_infeasible = 0;
        episode_index++;

        const int n = env->num_of_agents;
        const std::size_t block_len = actions.empty() ? 0 : actions[0].size();
        if (block_len == 0) return false;
        bool accepted = false;

        const int K = Refine::refine_k();
        const int nbr = Refine::refine_neighbor_size();
        // B1 (review): LocalPhi's selection counter (note_selection off_path++) and
        // anti_osc's history are process-global singletons like Congestion, so
        // parallel rollouts would race on them. Exclude both from the parallel path.
        const bool par =
            Refine::refine_par_enabled() && Congestion::cong_w() == 0 &&
            !LocalPhi::enabled() && !H0Probe::anti_osc_enabled();
        const int n_threads = par ? Refine::refine_threads() : 1;

        std::vector<int> h_start(n, 0);
        for (int i = 0; i < n; i++)
            h_start[i] = get_gp_h(trajLNS, i, original_states[i].location);
        const long long base_score =
            score_action_block(env, actions, original_states, h_start);

        // Replay a candidate block into per-agent per-step cells for the
        // no-collision belt -- the SAME rollout_next_state transition the scorer
        // uses, so the cells match the plan that would execute.
        auto replay_cells = [&](const std::vector<std::vector<Action>>& block) {
            std::vector<std::vector<int>> cells(static_cast<std::size_t>(n));
            for (int i = 0; i < n; i++) {
                State s = original_states[i];
                cells[i].reserve(block[i].size() + 1);
                cells[i].push_back(s.location);
                for (Action a : block[i]) {
                    s = rollout_next_state(s, a, env);
                    cells[i].push_back(s.location);
                }
            }
            return cells;
        };

        std::vector<RestartResult> results(static_cast<std::size_t>(K));

        if (par) {
            // Mandatory seal before parallel get_gp_h (the dist/heuristic caches
            // are lazy; concurrent reads race without this -- the SAME seal
            // restart racing forces; parity-preserving, BFS distances are
            // deterministic so a sealed rollout == an unsealed one).
            DPFork::seal_traj_dists(trajLNS);
            DPFork::seal_heuristics(trajLNS);
            std::vector<std::vector<double>> proposals(
                static_cast<std::size_t>(K));
            for (int r = 0; r < K; r++)
                proposals[r] = Refine::neighborhood_jitter(
                    post_setup_priority, Restarts::seed_for(episode_index, r), nbr);
            auto worker = [&](int tid) {
                RolloutCtx ctx;
                for (int r = tid; r < K; r += n_threads) {
                    std::vector<double> lp = proposals[r];
                    results[r] = run_one_restart(
                        ctx, env, num_steps, block_len, episode_deadline,
                        post_setup_decided, original_states, original_timestep,
                        h_start, lp,
                        deterministic_tiebreak_source(
                            Restarts::seed_for(episode_index, r)),
                        task_chain_snapshot);
                }
            };
            std::vector<std::thread> pool;
            pool.reserve(static_cast<std::size_t>(n_threads - 1));
            for (int t = 1; t < n_threads; t++) pool.emplace_back(worker, t);
            worker(0);
            for (auto& th : pool) th.join();
        } else {
            RolloutCtx ctx;
            for (int r = 0; r < K; r++) {
                if (std::chrono::steady_clock::now() >= episode_deadline) break;
                std::vector<double> lp = Refine::neighborhood_jitter(
                    post_setup_priority, Restarts::seed_for(episode_index, r), nbr);
                results[r] = run_one_restart(
                    ctx, env, num_steps, block_len, episode_deadline,
                    post_setup_decided, original_states, original_timestep,
                    h_start, lp,
                    deterministic_tiebreak_source(
                        Restarts::seed_for(episode_index, r)),
                    task_chain_snapshot);
            }
        }

        // No-worse-than-base + no-collision reduce: score each full candidate
        // through the explicit feasibility belt, then commit only a feasible
        // strict improver (Refine::pick_best; lowest index breaks ties, R5).
        std::vector<Refine::RefineCandidate> cand(static_cast<std::size_t>(K));
        for (int r = 0; r < K; r++) {
            if (!results[r].full) { cand[r] = {0, false}; continue; }
            if (results[r].opgen_valid && OpGenDump::enabled())
                OpGenDump::emit(std::cerr, episode_index, r, results[r].opgen);
            if (results[r].opgen_valid && OpGenDump::score_enabled())
                OpGenDump::emit_score(std::cerr, episode_index, r,
                                      results[r].opgen);
            total_run++;
            const bool ok =
                Refine::cells_conflict_free(replay_cells(results[r].candidate));
            if (!ok) total_infeasible++;
            cand[r] = {results[r].score, ok};
        }
        const int best = Refine::pick_best(base_score, cand);
        if (best >= 0) {
            actions = results[static_cast<std::size_t>(best)].candidate;
            total_improved++;
            accepted = true;
        }

        // Cadence-50 stderr telemetry (inert in eval -- no env => not called).
        if (episode_index < 3 || (episode_index % 50) == 0) {
            std::fprintf(stderr,
                         "[Refine] ep=%lld K=%d nbr=%d par=%d threads=%d "
                         "run=%lld improved=%lld infeasible=%lld base=%lld "
                         "committed=%d score=%s\n",
                         episode_index, K, nbr, static_cast<int>(par), n_threads,
                         total_run, total_improved, total_infeasible, base_score,
                         best >= 0 ? 1 : 0, Restarts::score_mode_name());
        }
        return accepted;
    }

    static std::vector<std::vector<int>> snapshot_remaining_task_chains(
            const SharedEnvironment* env) {
        const int agents = env->num_of_agents;
        std::vector<std::vector<int>> chains(static_cast<std::size_t>(agents));
        const int scheduled = static_cast<int>(env->curr_task_schedule.size());
        for (int agent = 0; agent < agents; ++agent) {
            if (agent >= scheduled) continue;
            const int task_id = env->curr_task_schedule[agent];
            if (task_id < 0) continue;
            const auto task_it = env->task_pool.find(task_id);
            if (task_it == env->task_pool.end()) continue;
            chains[static_cast<std::size_t>(agent)] =
                AnnealExec::remaining_task_chain(
                    task_it->second.locations, task_it->second.idx_next_loc);
        }
        return chains;
    }

    static std::vector<ExecutorCausal::ExecutorSnapshot::TaskProgress>
    snapshot_all_task_progress(const SharedEnvironment* env) {
        std::vector<ExecutorCausal::ExecutorSnapshot::TaskProgress> snapshot;
        snapshot.reserve(env->task_pool.size());
        for (const auto& entry : env->task_pool) {
            snapshot.push_back({
                entry.first, entry.second.idx_next_loc,
                static_cast<int>(entry.second.locations.size())});
        }
        return snapshot;
    }

    struct A0OutcomeTracker {
        bool active = false;
        A0Oracle::Mode mode = A0Oracle::Mode::kOff;
        int target_timestep = -1;
        int candidate_id = -1;
        int evaluation_windows = 0;
        int trial_id = -1;
        int elapsed_windows = 0;
        int max_revealed_task_id = -1;
        int baseline_completed_tasks = 0;
        long long task_area = 0;
        long long errand_area = 0;
        std::uint64_t future_seed = 0;
        std::uint64_t expected_plan_generation = 0;
        std::uint64_t receipt_cursor = 0;
        bool exact_boundary = false;
        bool prefix_executed = false;
        std::uint64_t receipts_seen = 0;
        std::uint64_t expected_generation_seen = 0;
        std::uint64_t expected_go_seen = 0;
        std::uint64_t expected_physical_seen = 0;
        std::uint64_t minimum_generation_seen = 0;
        std::uint64_t maximum_generation_seen = 0;
        std::vector<ExecutorCausal::ExecutorSnapshot::TaskProgress> tracked;
        std::vector<double> shadow_priorities;
        std::uint64_t shadow_priority_before_digest = 0;
        std::uint64_t shadow_priority_flags_digest = 0;
        std::uint64_t shadow_priority_after_digest = 0;
        int shadow_priority_updates = 0;
    };

    struct A0ReplayState {
        bool initialized = false;
        bool valid = false;
        bool failed = false;
        int applied = 0;
        int stage_mismatches = 0;
        std::vector<A0Oracle::ReplayEntry<int>> history;
    };

    static A0OutcomeTracker& a0_outcome_tracker() {
        static A0OutcomeTracker tracker;
        return tracker;
    }

    static const A0Oracle::Config& a0_probe_config() {
        return A0Oracle::probe_config_from_env().config;
    }

    static TiebreakSource a0_closed_loop_tiebreak_source() {
        const A0OutcomeTracker& tracker = a0_outcome_tracker();
        if (!tracker.active) return legacy_tiebreak_source();
        const auto seed = A0Oracle::closed_loop_future_seed_for_window(
            a0_probe_config(), tracker.elapsed_windows);
        return seed.has_value()
            ? deterministic_tiebreak_source(*seed)
            : legacy_tiebreak_source();
    }

    static std::vector<A0Oracle::ReplayEntry<Action>>&
    a0_recorded_history() {
        static std::vector<A0Oracle::ReplayEntry<Action>> history;
        return history;
    }

    static A0ReplayState& a0_replay_state() {
        static A0ReplayState state;
        return state;
    }

    static bool is_a0_room(const SharedEnvironment* env) {
        return map_name_contains(env, "room") || has_room_wall_signature(env);
    }

    static void canonicalize_a0_goal_locations(SharedEnvironment* env) {
        std::vector<A0Oracle::ScheduledTaskGoal> task_goals;
        task_goals.reserve(env->task_pool.size());
        for (const auto& [task_id, task] : env->task_pool) {
            const int index = task.idx_next_loc;
            if (index < 0 ||
                index >= static_cast<int>(task.locations.size())) {
                continue;
            }
            task_goals.push_back(
                {task_id, task.locations[static_cast<std::size_t>(index)],
                 task.t_revealed});
        }
        const auto goals = A0Oracle::canonical_goal_locations(
            env->num_of_agents, env->curr_task_schedule, task_goals);
        if (!goals.has_value()) {
            throw std::logic_error(
                "A0 canonical goals rejected scheduler snapshot");
        }
        env->goal_locations = *goals;
    }

    static void initialize_a0_replay_state(
            const A0Oracle::Config& config) {
        A0ReplayState& state = a0_replay_state();
        if (state.initialized) return;
        state.initialized = true;
        const auto decoded = A0Oracle::decode_replay_history(
            config.replay_history_encoded);
        if (!decoded.has_value()) return;
        const bool timesteps_valid = std::all_of(
            decoded->begin(), decoded->end(), [&](const auto& entry) {
                return entry.timestep < config.target_timestep;
            });
        if (!timesteps_valid) return;
        state.history = *decoded;
        state.valid = true;
    }

    static bool assign_a0_actions(
            const std::vector<std::vector<int>>& decoded,
            int expected_agents, std::vector<std::vector<Action>>& actions) {
        if (decoded.size() != static_cast<std::size_t>(expected_agents)) {
            return false;
        }
        std::vector<std::vector<Action>> replacement(decoded.size());
        for (std::size_t agent = 0; agent < decoded.size(); ++agent) {
            replacement[agent].reserve(decoded[agent].size());
            for (int code : decoded[agent]) {
                replacement[agent].push_back(static_cast<Action>(code));
            }
        }
        actions = std::move(replacement);
        return true;
    }

    static void apply_a0_pretarget_replay_or_record(
            SharedEnvironment* env,
            std::vector<std::vector<Action>>& actions) {
        const A0Oracle::Config& config = a0_probe_config();
        const int timestep = env->system_timestep;
        if (!config.valid || !is_a0_room(env) ||
            timestep >= config.target_timestep) {
            return;
        }
        if (config.mode == A0Oracle::Mode::kRecord) {
            auto updated = a0_recorded_history();
            if (!updated.empty() && updated.back().timestep == timestep) {
                updated.back() = {timestep, actions};
            } else if (updated.empty() || updated.back().timestep < timestep) {
                updated.push_back({timestep, actions});
            } else {
                updated.clear();
            }
            a0_recorded_history() = std::move(updated);
            return;
        }
        if (config.mode != A0Oracle::Mode::kInject) return;
        initialize_a0_replay_state(config);
        A0ReplayState& state = a0_replay_state();
        if (!state.valid || state.applied >= static_cast<int>(state.history.size()) ||
            state.history[static_cast<std::size_t>(state.applied)].timestep !=
                timestep ||
            !assign_a0_actions(
                state.history[static_cast<std::size_t>(state.applied)].actions,
                env->num_of_agents, actions)) {
            state.failed = true;
            return;
        }
        ++state.applied;
    }

    static bool a0_pretarget_replay_ready(
            const A0Oracle::Config& config) {
        initialize_a0_replay_state(config);
        const A0ReplayState& state = a0_replay_state();
        return state.valid && !state.failed &&
            state.applied == static_cast<int>(state.history.size());
    }

    static int maximum_revealed_task_id(const SharedEnvironment* env) {
        int maximum = -1;
        for (const auto& entry : env->task_pool) {
            maximum = std::max(maximum, entry.first);
        }
        for (int task_id : env->new_tasks) {
            maximum = std::max(maximum, task_id);
        }
        return maximum;
    }

    static int inferred_cumulative_completed_tasks(
            int maximum_revealed, const SharedEnvironment* env) {
        const int revealed = std::max(0, maximum_revealed + 1);
        return std::max(0, revealed - static_cast<int>(env->task_pool.size()));
    }

    static void merge_new_task_progress(
            std::vector<ExecutorCausal::ExecutorSnapshot::TaskProgress>& tracked,
            const std::vector<ExecutorCausal::ExecutorSnapshot::TaskProgress>&
                current) {
        for (const auto& task : current) {
            const bool known = std::any_of(
                tracked.begin(), tracked.end(), [&](const auto& item) {
                    return item.task_id == task.task_id;
                });
            if (!known) tracked.push_back(task);
        }
    }

    static A0OutcomeTracker with_a0_prefix_receipts(
            const A0OutcomeTracker& current,
            const std::vector<ExecutorReceipt::ExecutionReceipt>& receipts) {
        A0OutcomeTracker result = current;
        std::vector<A0Oracle::ObservedPrefixAction> observed;
        observed.reserve(receipts.size());
        for (const auto& receipt : receipts) {
            observed.push_back({
                receipt.plan_generation, receipt.command_go,
                ExecutorReceipt::executed_forward(receipt),
                ExecutorReceipt::executed_turn(receipt),
                receipt.sequence});
        }
        const A0Oracle::PrefixReceiptState state =
            A0Oracle::with_prefix_execution_receipts(
                {current.expected_plan_generation, current.receipt_cursor,
                 current.prefix_executed, current.receipts_seen,
                 current.expected_generation_seen, current.expected_go_seen,
                 current.expected_physical_seen,
                 current.minimum_generation_seen,
                 current.maximum_generation_seen},
                observed);
        result.receipt_cursor = state.receipt_cursor;
        result.prefix_executed = state.prefix_executed;
        result.receipts_seen = state.receipts_seen;
        result.expected_generation_seen = state.expected_generation_seen;
        result.expected_go_seen = state.expected_go_seen;
        result.expected_physical_seen = state.expected_physical_seen;
        result.minimum_generation_seen = state.minimum_generation_seen;
        result.maximum_generation_seen = state.maximum_generation_seen;
        return result;
    }

    static A0OutcomeTracker with_a0_prefix_receipts(
            const A0OutcomeTracker& current) {
        const auto receipts = ExecutorReceipt::execution_receipt_mailbox()
            .after(current.receipt_cursor);
        return with_a0_prefix_receipts(current, receipts);
    }

    static A0OutcomeTracker observe_a0_outcome(
            SharedEnvironment* env, int timestep,
            const A0OutcomeTracker& prior) {
        A0OutcomeTracker tracker = with_a0_prefix_receipts(prior);
        if (!tracker.active || timestep <= tracker.target_timestep ||
            tracker.elapsed_windows >= tracker.evaluation_windows) {
            return tracker;
        }
        const auto progress = snapshot_all_task_progress(env);
        merge_new_task_progress(tracker.tracked, progress);
        tracker.max_revealed_task_id = std::max(
            tracker.max_revealed_task_id, maximum_revealed_task_id(env));
        const int completed = inferred_cumulative_completed_tasks(
            tracker.max_revealed_task_id, env);
        const int tasks = std::max(
            0, completed - tracker.baseline_completed_tasks);
        const auto observed = ExecutorCausal::observe_survival_progress(
            tracker.tracked, progress);
        ++tracker.elapsed_windows;
        tracker.task_area += tasks;
        tracker.errand_area += observed.value.errands_done;
        const bool final =
            tracker.elapsed_windows == tracker.evaluation_windows;
        std::fprintf(
            stderr,
            "[A0_OUTCOME] mode=%s target=%d candidate=%d window=%d/%d "
            "timestep=%d inferred_tasks=%d errands=%d "
            "inferred_task_area=%lld "
            "errand_area=%lld tracked=%d trial=%d future_seed=%016llx "
            "exact=%d prefix_executed=%d "
            "receipt_expected_gen=%llu receipt_seen=%llu "
            "receipt_gen_seen=%llu receipt_go_seen=%llu "
            "receipt_physical_seen=%llu receipt_gen_min=%llu "
            "receipt_gen_max=%llu final=%d valid=%d\n",
            A0Oracle::mode_name(tracker.mode), tracker.target_timestep,
            tracker.candidate_id, tracker.elapsed_windows,
            tracker.evaluation_windows, timestep, tasks,
            observed.value.errands_done, tracker.task_area,
            tracker.errand_area, observed.tracked_tasks,
            tracker.trial_id,
            static_cast<unsigned long long>(tracker.future_seed),
            static_cast<int>(tracker.exact_boundary),
            static_cast<int>(tracker.prefix_executed),
            static_cast<unsigned long long>(
                tracker.expected_plan_generation),
            static_cast<unsigned long long>(tracker.receipts_seen),
            static_cast<unsigned long long>(
                tracker.expected_generation_seen),
            static_cast<unsigned long long>(tracker.expected_go_seen),
            static_cast<unsigned long long>(tracker.expected_physical_seen),
            static_cast<unsigned long long>(tracker.minimum_generation_seen),
            static_cast<unsigned long long>(tracker.maximum_generation_seen),
            static_cast<int>(final),
            static_cast<int>(final && tracker.exact_boundary &&
                             tracker.prefix_executed));
        if (final) tracker.active = false;
        return tracker;
    }

    static std::uint64_t a0_double_bits(double value) {
        std::uint64_t bits = 0;
        static_assert(sizeof(bits) == sizeof(value));
        std::memcpy(&bits, &value, sizeof(bits));
        return bits;
    }

    static std::string encode_a0_priorities(
            const std::vector<double>& priorities) {
        std::vector<std::uint64_t> bits;
        bits.reserve(priorities.size());
        for (double priority : priorities) {
            bits.push_back(a0_double_bits(priority));
        }
        return A0Oracle::encode_word_vector(bits);
    }

    static std::optional<std::vector<double>> decode_a0_priorities(
            std::string_view encoded, std::size_t expected_size) {
        const auto bits = A0Oracle::decode_word_vector(encoded);
        if (!bits.has_value() || bits->size() != expected_size) {
            return std::nullopt;
        }
        std::vector<double> priorities(bits->size(), 0.0);
        for (std::size_t index = 0; index < bits->size(); ++index) {
            std::memcpy(&priorities[index], &bits->at(index),
                        sizeof(double));
        }
        return priorities;
    }

    static void append_a0_state_words(std::vector<std::uint64_t>& words,
                                      const State& state) {
        words.push_back(static_cast<std::uint64_t>(state.location));
        words.push_back(static_cast<std::uint64_t>(state.timestep));
        words.push_back(static_cast<std::uint64_t>(state.orientation));
        words.push_back(static_cast<std::uint64_t>(state.counter.count));
        words.push_back(static_cast<std::uint64_t>(state.counter.maxCount));
        words.push_back(static_cast<std::uint64_t>(state.delay.minDelay));
        words.push_back(static_cast<std::uint64_t>(state.delay.maxDelay));
        words.push_back(static_cast<std::uint64_t>(state.delay.inDelay));
        words.push_back(static_cast<std::uint64_t>(state.current_action));
    }

    static void append_a0_task_words(std::vector<std::uint64_t>& words,
                                     const SharedEnvironment* env) {
        std::vector<int> task_ids;
        task_ids.reserve(env->task_pool.size());
        for (const auto& entry : env->task_pool) task_ids.push_back(entry.first);
        std::sort(task_ids.begin(), task_ids.end());
        words.push_back(task_ids.size());
        for (int task_id : task_ids) {
            const Task& task = env->task_pool.at(task_id);
            words.push_back(static_cast<std::uint64_t>(task_id));
            words.push_back(static_cast<std::uint64_t>(task.idx_next_loc));
            words.push_back(task.locations.size());
            for (int location : task.locations) {
                words.push_back(static_cast<std::uint64_t>(location));
            }
        }
    }

    static std::uint64_t a0_assignment_digest(
            const SharedEnvironment* env) {
        std::vector<std::uint64_t> words{
            UINT64_C(0x413041535349474e),
            static_cast<std::uint64_t>(env->num_of_agents)};
        words.push_back(env->curr_task_schedule.size());
        for (int task_id : env->curr_task_schedule) {
            words.push_back(static_cast<std::uint64_t>(task_id));
        }
        words.push_back(env->goal_locations.size());
        for (const auto& goals : env->goal_locations) {
            words.push_back(goals.size());
            for (const auto& goal : goals) {
                words.push_back(static_cast<std::uint64_t>(goal.first));
                words.push_back(static_cast<std::uint64_t>(goal.second));
            }
        }
        return A0Oracle::digest_words(words);
    }

    static void append_a0_executor_words(
            std::vector<std::uint64_t>& words,
            const ExecutorCausal::ExecutorSnapshot* snapshot) {
        if (snapshot == nullptr) {
            words.push_back(0);
            return;
        }
        words.push_back(1);
        words.push_back(snapshot->generation);
        words.push_back(static_cast<std::uint64_t>(
            snapshot->system_timestep));
        std::vector<int> locations;
        locations.reserve(snapshot->stage_input.visit_order.size());
        for (const auto& entry : snapshot->stage_input.visit_order) {
            locations.push_back(entry.first);
        }
        std::sort(locations.begin(), locations.end());
        words.push_back(locations.size());
        for (int location : locations) {
            words.push_back(static_cast<std::uint64_t>(location));
            const auto& order = snapshot->stage_input.visit_order.at(location);
            words.push_back(order.size());
            for (int agent : order) {
                words.push_back(static_cast<std::uint64_t>(agent));
            }
        }
    }

    struct A0BoundaryDigest {
        std::uint64_t combined = 0;
        std::uint64_t physical = 0;
        std::uint64_t planner = 0;
        std::uint64_t decided = 0;
        std::uint64_t priority = 0;
        std::uint64_t states = 0;
        std::uint64_t tasks = 0;
        std::uint64_t assignment = 0;
        std::uint64_t executor = 0;
    };

    static A0BoundaryDigest a0_snapshot_digest(
            const SharedEnvironment* env,
            const std::vector<State>& original_states,
            const std::vector<DCR>& post_setup_decided,
            const std::vector<double>& post_setup_priority,
            const ExecutorCausal::ExecutorSnapshot* executor_snapshot) {
        std::vector<std::uint64_t> physical_words{
            UINT64_C(0x4130504859534943),
            static_cast<std::uint64_t>(env->system_timestep),
            static_cast<std::uint64_t>(env->rows),
            static_cast<std::uint64_t>(env->cols),
            static_cast<std::uint64_t>(env->max_counter)};
        physical_words.push_back(original_states.size());
        for (const State& state : original_states) {
            append_a0_state_words(physical_words, state);
        }
        append_a0_task_words(physical_words, env);

        std::vector<std::uint64_t> state_words{
            UINT64_C(0x4130535441544553), original_states.size()};
        for (const State& state : original_states) {
            append_a0_state_words(state_words, state);
        }
        std::vector<std::uint64_t> task_words{
            UINT64_C(0x41305441534b535f)};
        append_a0_task_words(task_words, env);

        std::vector<std::uint64_t> decided_words{
            UINT64_C(0x4130444543494445), post_setup_decided.size()};
        for (const DCR& decision : post_setup_decided) {
            decided_words.push_back(static_cast<std::uint64_t>(decision.loc));
            decided_words.push_back(static_cast<std::uint64_t>(decision.state));
        }
        std::vector<std::uint64_t> priority_words{
            UINT64_C(0x41305052494f5249), post_setup_priority.size()};
        for (double priority : post_setup_priority) {
            priority_words.push_back(a0_double_bits(priority));
        }
        std::vector<std::uint64_t> executor_words{
            UINT64_C(0x4130455845435554)};
        append_a0_executor_words(executor_words, executor_snapshot);

        A0BoundaryDigest digest;
        digest.states = A0Oracle::digest_words(state_words);
        digest.tasks = A0Oracle::digest_words(task_words);
        digest.assignment = a0_assignment_digest(env);
        physical_words.push_back(digest.assignment);
        digest.physical = A0Oracle::digest_words(physical_words);
        digest.decided = A0Oracle::digest_words(decided_words);
        digest.priority = A0Oracle::digest_words(priority_words);
        digest.planner = A0Oracle::digest_words({
            UINT64_C(0x4130504c414e4e52), digest.decided,
            digest.priority});
        digest.executor = A0Oracle::digest_words(executor_words);
        digest.combined = A0Oracle::digest_words({
            UINT64_C(0x41304f5241434c45), digest.physical,
            digest.planner, digest.executor});
        return digest;
    }

    static A0OutcomeTracker make_a0_outcome_tracker(
            const A0Oracle::Config& config,
            const SharedEnvironment* env,
            const std::vector<double>& initial_priorities) {
        A0OutcomeTracker tracker;
        tracker.active = true;
        tracker.mode = config.mode;
        tracker.target_timestep = config.target_timestep;
        tracker.candidate_id = config.candidate_id;
        tracker.evaluation_windows = config.evaluation_windows;
        tracker.trial_id = config.trial_id;
        tracker.future_seed = config.future_seed;
        tracker.expected_plan_generation =
            ExecutorReceipt::execution_receipt_mailbox()
                .latest_plan_generation() + 1;
        tracker.receipt_cursor = 0;
        tracker.exact_boundary = true;
        tracker.max_revealed_task_id = maximum_revealed_task_id(env);
        tracker.baseline_completed_tasks = inferred_cumulative_completed_tasks(
            tracker.max_revealed_task_id, env);
        tracker.tracked = snapshot_all_task_progress(env);
        tracker.shadow_priorities = initial_priorities;
        return tracker;
    }

    static void apply_a0_shadow_priorities(
            const SharedEnvironment* env,
            std::vector<double>& local_priorities) {
        A0OutcomeTracker& current = a0_outcome_tracker();
        if (!A0Oracle::use_deterministic_work_quota(
                a0_probe_config(), current.active)) {
            return;
        }
        const int agents = env->num_of_agents;
        std::vector<bool> has_goal(static_cast<std::size_t>(agents));
        std::vector<bool> is_dead_end(static_cast<std::size_t>(agents));
        for (int agent = 0; agent < agents; ++agent) {
            const std::size_t index = static_cast<std::size_t>(agent);
            has_goal[index] = !env->goal_locations[index].empty();
            const int location = env->start_states[index].location;
            is_dead_end[index] = location >= 0 &&
                location < static_cast<int>(trajLNS.neighbors.size()) &&
                trajLNS.neighbors[static_cast<std::size_t>(location)].size() == 1;
        }
        std::vector<std::uint64_t> before_words{
            UINT64_C(0x4130505249424546)};
        before_words.reserve(current.shadow_priorities.size() + 1);
        for (double priority : current.shadow_priorities) {
            before_words.push_back(a0_double_bits(priority));
        }
        std::vector<std::uint64_t> flag_words{
            UINT64_C(0x4130505249464c47)};
        flag_words.reserve(has_goal.size() + 1);
        for (std::size_t index = 0; index < has_goal.size(); ++index) {
            flag_words.push_back(
                static_cast<std::uint64_t>(has_goal[index]) |
                (static_cast<std::uint64_t>(is_dead_end[index]) << 1));
        }
        const auto advanced = A0Oracle::advance_shadow_priorities(
            current.shadow_priorities, p_copy, has_goal, is_dead_end);
        if (!advanced.has_value() ||
            advanced->size() != local_priorities.size()) {
            A0OutcomeTracker invalid = current;
            invalid.exact_boundary = false;
            current = std::move(invalid);
            return;
        }
        A0OutcomeTracker updated = current;
        std::vector<std::uint64_t> after_words{
            UINT64_C(0x4130505249414654)};
        after_words.reserve(advanced->size() + 1);
        for (double priority : *advanced) {
            after_words.push_back(a0_double_bits(priority));
        }
        updated.shadow_priorities = *advanced;
        updated.shadow_priority_before_digest =
            A0Oracle::digest_words(before_words);
        updated.shadow_priority_flags_digest =
            A0Oracle::digest_words(flag_words);
        updated.shadow_priority_after_digest =
            A0Oracle::digest_words(after_words);
        ++updated.shadow_priority_updates;
        current = std::move(updated);
        local_priorities = *advanced;
    }

    static void emit_a0_manifest(
            const A0Oracle::Config& config,
            const A0BoundaryDigest& boundary_digest,
            const std::vector<double>& priorities,
            const std::vector<std::vector<std::vector<Action>>>& candidates,
            const std::vector<std::vector<Action>>& production_prefix,
            bool boundary_ready) {
        const std::string history = A0Oracle::encode_replay_history(
            a0_recorded_history());
        const std::string priority_bits = encode_a0_priorities(priorities);
        std::vector<std::string> encoded_candidates;
        encoded_candidates.reserve(candidates.size());
        const std::string encoded_production =
            A0Oracle::encode_action_block(production_prefix);
        bool encodings_valid = !history.empty() && !priority_bits.empty() &&
            !encoded_production.empty();
        for (const auto& candidate : candidates) {
            std::string encoded = A0Oracle::encode_action_block(candidate);
            encodings_valid = encodings_valid && !encoded.empty();
            encoded_candidates.push_back(std::move(encoded));
        }
        const bool complete = boundary_ready && encodings_valid &&
            candidates.size() == A0Oracle::kCandidateCount;
        std::fprintf(
            stderr,
            "[A0_MANIFEST] mode=%s target=%d windows=%d trial=%d "
            "future_seed=%016llx status=%s "
            "snapshot=%016llx physical=%016llx planner=%016llx "
            "executor=%016llx candidates=%zu history_entries=%zu "
            "history=%s priority=%s production=%016llx:%s entries=",
            A0Oracle::mode_name(config.mode), config.target_timestep,
            config.evaluation_windows, config.trial_id,
            static_cast<unsigned long long>(config.future_seed),
            complete ? "ready" : "incomplete",
            static_cast<unsigned long long>(boundary_digest.combined),
            static_cast<unsigned long long>(boundary_digest.physical),
            static_cast<unsigned long long>(boundary_digest.planner),
            static_cast<unsigned long long>(boundary_digest.executor),
            candidates.size(), a0_recorded_history().size(), history.c_str(),
            priority_bits.c_str(),
            static_cast<unsigned long long>(
                A0Oracle::digest_action_block(production_prefix)),
            encoded_production.c_str());
        for (std::size_t candidate_id = 0;
             candidate_id < candidates.size(); ++candidate_id) {
            const std::uint64_t digest = A0Oracle::digest_action_block(
                candidates[candidate_id]);
            std::fprintf(
                stderr, "%s%zu:%016llx:%s",
                candidate_id == 0 ? "" : ",", candidate_id,
                static_cast<unsigned long long>(digest),
                encoded_candidates[candidate_id].c_str());
        }
        std::fprintf(stderr, "\n");
    }

    static std::vector<int> next_errand_distance_samples(
            const SharedEnvironment* env,
            const std::vector<std::vector<int>>& task_chains) {
        std::vector<int> distances;
        distances.reserve(static_cast<std::size_t>(env->num_of_agents));
        for (int agent = 0; agent < env->num_of_agents; ++agent) {
            const std::size_t index = static_cast<std::size_t>(agent);
            if (index >= task_chains.size() || task_chains[index].empty()) {
                continue;
            }
            const int start = env->start_states[index].location;
            const auto& chain = task_chains[index];
            auto goal_it = std::find_if(
                chain.begin(), chain.end(),
                [&](int goal) { return goal >= 0 && goal != start; });
            if (goal_it == chain.end()) continue;
            const int goal = *goal_it;

            int distance = 0;
            const bool front_goal = goal_it == chain.begin();
            const auto& guide = trajLNS.trajs[index];
            if (front_goal && !guide.empty() && guide.back() == goal) {
                const auto start_it = std::find(guide.begin(), guide.end(), start);
                if (start_it != guide.end()) {
                    distance = static_cast<int>(guide.end() - start_it - 1);
                }
            }
            if (distance <= 0 && env->cols > 0 && start >= 0 && goal >= 0) {
                distance = std::abs(start / env->cols - goal / env->cols) +
                           std::abs(start % env->cols - goal % env->cols);
            }
            if (distance > 0) distances.push_back(distance);
        }
        return distances;
    }

    struct PortalSnapshot {
        std::vector<unsigned char> door_mask;
        std::vector<int> zone_by_cell;
        std::vector<AnnealExec::PortalApproach> guide_approaches;
        std::shared_ptr<const PortalRoutes::Catalog> route_catalog;
        std::vector<int> base_selection;
        PortalRoutes::DoorLoadSnapshot door_load;
    };

    struct PersistentPortalGuidance {
        std::shared_ptr<const PortalRoutes::Catalog> catalog;
        std::vector<int> selection;
    };

    struct PortalCommitment {
        PortalRoutes::Route route;
        ExecutorCausal::LeaseState lease;
        std::uint64_t minimum_plan_generation = 0;
    };

    static std::vector<std::optional<PortalCommitment>>&
    portal_commitment_store() {
        static std::vector<std::optional<PortalCommitment>> commitments;
        return commitments;
    }

    static std::uint64_t a0_portal_commitment_digest() {
        std::vector<std::uint64_t> words;
        const auto& commitments = portal_commitment_store();
        words.reserve(commitments.size() * 16);
        for (std::size_t agent = 0; agent < commitments.size(); ++agent) {
            words.push_back(agent);
            words.push_back(commitments[agent].has_value());
            if (!commitments[agent].has_value()) continue;
            const PortalCommitment& commitment = *commitments[agent];
            const PortalRoutes::Route& route = commitment.route;
            const ExecutorCausal::LeaseState& lease = commitment.lease;
            words.insert(words.end(), {
                static_cast<std::uint64_t>(route.task_id),
                static_cast<std::uint64_t>(route.task_generation),
                static_cast<std::uint64_t>(route.base_portal),
                static_cast<std::uint64_t>(route.selected_portal),
                static_cast<std::uint64_t>(route.join_cell),
                static_cast<std::uint64_t>(route.from_zone),
                static_cast<std::uint64_t>(route.to_zone),
                static_cast<std::uint64_t>(lease.status),
                lease.proposed_generation, lease.last_generation,
                static_cast<std::uint64_t>(lease.proposed_timestep),
                static_cast<std::uint64_t>(lease.expires_timestep),
                commitment.minimum_plan_generation});
            words.push_back(route.cells.size());
            for (int cell : route.cells) {
                words.push_back(static_cast<std::uint64_t>(cell));
            }
        }
        return A0Oracle::digest_words(words);
    }

    static ExecutorCausal::LeaseTotals& portal_lease_totals() {
        static ExecutorCausal::LeaseTotals totals;
        return totals;
    }

    static ExecutorReceipt::ExecutionTotals&
    portal_actual_execution_totals() {
        static ExecutorReceipt::ExecutionTotals totals;
        return totals;
    }

    static std::uint64_t& portal_execution_receipt_cursor() {
        static std::uint64_t cursor = 0;
        return cursor;
    }

    static std::pair<int, int> current_task_identity(
            const SharedEnvironment* env, int agent) {
        if (agent < 0 ||
            agent >= static_cast<int>(env->curr_task_schedule.size())) {
            return {-1, -1};
        }
        const int task_id = env->curr_task_schedule[agent];
        const auto task = env->task_pool.find(task_id);
        return task == env->task_pool.end()
            ? std::make_pair(task_id, -1)
            : std::make_pair(task_id, task->second.idx_next_loc);
    }

    static bool route_portal_reached(
            const PortalRoutes::Route& route, int current_cell) {
        const auto portal = std::find(
            route.cells.begin(), route.cells.end(), route.selected_portal);
        const auto current = std::find(
            route.cells.begin(), route.cells.end(), current_cell);
        return portal != route.cells.end() && current != route.cells.end() &&
               current >= portal;
    }

    static bool receipt_advances_route(
            const PortalRoutes::Route& route,
            const ExecutorReceipt::ExecutionReceipt& receipt) {
        if (!ExecutorReceipt::executed_forward(receipt)) return false;
        const auto from = std::find(
            route.cells.begin(), route.cells.end(), receipt.before.location);
        return from != route.cells.end() && from + 1 != route.cells.end() &&
               *(from + 1) == receipt.after.location;
    }

    static bool receipt_engages_route(
            const PortalRoutes::Route& route,
            const ExecutorReceipt::ExecutionReceipt& receipt) {
        if (receipt_advances_route(route, receipt)) return true;
        return ExecutorReceipt::executed_turn(receipt) &&
               std::find(route.cells.begin(), route.cells.end(),
                         receipt.before.location) != route.cells.end();
    }

    struct CommitmentReceiptObservation {
        ExecutorReceipt::ExecutionTotals totals;
        int physical_route_actions = 0;
    };

    static CommitmentReceiptObservation observe_commitment_receipts(
            std::size_t agent,
            const PortalCommitment& commitment,
            const std::vector<ExecutorReceipt::ExecutionReceipt>& receipts,
            const ExecutorReceipt::ExecutionTotals& current_totals) {
        CommitmentReceiptObservation result{current_totals, 0};
        for (const ExecutorReceipt::ExecutionReceipt& receipt : receipts) {
            if (receipt.agent != static_cast<int>(agent) ||
                receipt.plan_generation <
                    commitment.minimum_plan_generation) {
                continue;
            }
            if (!ExecutorReceipt::matches_commitment(
                    receipt, static_cast<int>(agent),
                    commitment.lease.task_id,
                    commitment.lease.task_generation,
                    commitment.minimum_plan_generation)) {
                result.totals = ExecutorReceipt::with_identity_mismatch(
                    result.totals);
                continue;
            }
            const bool advances_route =
                receipt_advances_route(commitment.route, receipt);
            result.physical_route_actions +=
                receipt_engages_route(commitment.route, receipt);
            result.totals = ExecutorReceipt::with_matching_receipt(
                result.totals, receipt, advances_route);
        }
        return result;
    }

    static std::vector<ExecutorReceipt::ExecutionReceipt>
    take_execution_receipts() {
        auto& mailbox = ExecutorReceipt::execution_receipt_mailbox();
        const auto receipts = mailbox.after(
            portal_execution_receipt_cursor());
        if (receipts.empty()) return receipts;
        a0_outcome_tracker() = with_a0_prefix_receipts(
            a0_outcome_tracker(), receipts);
        portal_execution_receipt_cursor() = receipts.back().sequence;
        mailbox.discard_through(portal_execution_receipt_cursor());
        return receipts;
    }

    static ExecutorStage::KernelResult preview_staged_executor_queue(
            const std::shared_ptr<const ExecutorCausal::ExecutorSnapshot>&
                snapshot) {
        if (snapshot == nullptr) return {};
        ExecutorStage::KernelInput input = snapshot->stage_input;
        input.plan_action_codes.assign(input.system_states.size(), {});
        return ExecutorStage::stage_plan(std::move(input));
    }

    static ExecutorStage::KernelInput next_install_executor_input(
            const ExecutorCausal::ExecutorSnapshot& snapshot,
            const std::vector<State>& boundary_states) {
        std::vector<ExecutorStage::AgentState> states;
        states.reserve(boundary_states.size());
        for (const State& state : boundary_states) {
            states.push_back({state.location, state.orientation});
        }
        return ExecutorStage::next_install_input(
            snapshot.stage_input, std::move(states));
    }

    static ExecutorCausal::LeaseObservation portal_lease_observation(
            const SharedEnvironment* env,
            const std::vector<State>& states,
            std::size_t agent,
            const PortalCommitment& commitment,
            const std::shared_ptr<const ExecutorCausal::ExecutorSnapshot>&
                snapshot,
            const ExecutorStage::KernelResult& queued_preview,
            int physical_route_actions) {
        const auto identity = current_task_identity(
            env, static_cast<int>(agent));
        const auto leased_task = env->task_pool.find(
            commitment.lease.task_id);
        const bool leased_task_present = leased_task != env->task_pool.end();
        const int total_errands = leased_task_present
            ? static_cast<int>(leased_task->second.locations.size())
            : commitment.lease.task_generation;
        const int leased_task_generation = leased_task_present
            ? leased_task->second.idx_next_loc
            : commitment.lease.task_generation;
        const ExecutorCausal::ObservedLeaseTaskProgress task_progress =
            ExecutorCausal::observed_lease_task_progress(
                commitment.lease.task_id,
                commitment.lease.task_generation,
                identity.first, identity.second,
                leased_task_present, total_errands,
                leased_task_generation);
        int staged_route_actions = 0;
        if (queued_preview.valid &&
            agent < queued_preview.executed_locations.size()) {
            staged_route_actions = ExecutorCausal::staged_route_progress(
                commitment.route.cells,
                queued_preview.executed_locations[agent]);
        }
        const int current_cell = agent < states.size()
            ? states[agent].location : -1;
        const bool portal_reached =
            route_portal_reached(commitment.route, current_cell);
        return {
            snapshot == nullptr ? commitment.lease.last_generation + 1
                                : snapshot->generation,
            env->system_timestep,
            identity.first,
            identity.second,
            portal_reached
                ? commitment.route.selected_portal : current_cell,
            staged_route_actions,
            task_progress.tasks_completed,
            task_progress.errands_completed,
            true,
            physical_route_actions};
    }

    static void refresh_portal_commitments(
            const SharedEnvironment* env,
            const std::vector<State>& states) {
        const std::vector<ExecutorReceipt::ExecutionReceipt> receipts =
            take_execution_receipts();
        const auto snapshot =
            ExecutorCausal::executor_snapshot_mailbox().latest();
        const ExecutorStage::KernelResult queued_preview =
            preview_staged_executor_queue(snapshot);
        const auto& current = portal_commitment_store();
        std::vector<std::optional<PortalCommitment>> next(current.size());
        ExecutorCausal::LeaseTotals totals = portal_lease_totals();
        ExecutorReceipt::ExecutionTotals actual_totals =
            portal_actual_execution_totals();
        for (std::size_t agent = 0; agent < current.size(); ++agent) {
            if (!current[agent].has_value()) continue;
            const PortalCommitment& commitment = *current[agent];
            if (!ExecutorCausal::lease_is_live(commitment.lease)) {
                const auto identity = current_task_identity(
                    env, static_cast<int>(agent));
                if (ExecutorCausal::lease_guidance_can_persist(
                        commitment.lease) &&
                    PortalRoutes::commitment_is_live(
                        commitment.route, identity.first, identity.second,
                        agent < states.size() ? states[agent].location : -1)) {
                    next[agent] = commitment;
                }
                continue;
            }
            const CommitmentReceiptObservation receipt_observation =
                observe_commitment_receipts(
                    agent, commitment, receipts, actual_totals);
            actual_totals = receipt_observation.totals;
            const ExecutorCausal::LeaseState observed =
                ExecutorCausal::observe_lease(
                    commitment.lease,
                    portal_lease_observation(
                        env, states, agent, commitment,
                        snapshot, queued_preview,
                        receipt_observation.physical_route_actions));
            totals = ExecutorCausal::with_lease_transition(
                totals, commitment.lease, observed);
            if (ExecutorCausal::lease_is_live(observed)) {
                next[agent] = PortalCommitment{
                    commitment.route, observed,
                    commitment.minimum_plan_generation};
            }
        }
        portal_commitment_store() = std::move(next);
        portal_lease_totals() = totals;
        portal_actual_execution_totals() = actual_totals;
    }

    static PersistentPortalGuidance snapshot_persistent_portal_guidance(
            const SharedEnvironment* env,
            const std::vector<State>& states) {
        refresh_portal_commitments(env, states);
        auto& commitments = portal_commitment_store();
        commitments.resize(states.size());
        PortalRoutes::Catalog catalog;
        catalog.by_agent.resize(states.size());
        std::vector<int> selection(states.size(), -1);
        for (std::size_t agent = 0; agent < states.size(); ++agent) {
            if (!commitments[agent].has_value()) continue;
            const auto suffix = PortalRoutes::rebase_committed_suffix(
                commitments[agent]->route, states[agent].location);
            if (suffix.has_value()) {
                commitments[agent] = PortalCommitment{
                    *suffix, commitments[agent]->lease,
                    commitments[agent]->minimum_plan_generation};
            }
            catalog.by_agent[agent].push_back(commitments[agent]->route);
            selection[agent] = 0;
        }
        if (!PortalRoutes::catalog_has_routes(catalog)) return {};
        return {std::make_shared<const PortalRoutes::Catalog>(
                    std::move(catalog)), std::move(selection)};
    }

    static void merge_persistent_portal_guidance(
            const PersistentPortalGuidance& persistent,
            PortalRoutes::Catalog& catalog,
            std::vector<int>& base_selection) {
        base_selection.assign(catalog.by_agent.size(), -1);
        if (persistent.catalog == nullptr) return;
        const auto& current_commitments = portal_commitment_store();
        std::vector<std::optional<PortalCommitment>> next_commitments =
            current_commitments;
        next_commitments.resize(catalog.by_agent.size());
        const std::size_t agents = std::min(
            catalog.by_agent.size(), persistent.catalog->by_agent.size());
        for (std::size_t agent = 0; agent < agents; ++agent) {
            const PortalRoutes::Route* committed = PortalRoutes::selected_route(
                *persistent.catalog, persistent.selection,
                static_cast<int>(agent));
            if (committed == nullptr) continue;
            const auto rebased = PortalRoutes::find_rebased_route(
                catalog, static_cast<int>(agent), *committed);
            if (!rebased.has_value()) {
                // Once an agent leaves the incumbent guide for the leased
                // detour, rebuilding alternatives from that guide may produce
                // no matching route.  The lease owns an immutable, task-bound
                // remaining suffix; preserve it instead of silently dropping
                // the commitment mid-route.
                catalog.by_agent[agent].push_back(*committed);
            }
            const PortalRoutes::Route& selected_route = rebased.has_value()
                ? *rebased : *committed;
            const auto& routes = catalog.by_agent[agent];
            const auto selected = std::find_if(
                routes.begin(), routes.end(), [&](const PortalRoutes::Route& route) {
                    return route.cells == selected_route.cells &&
                           route.selected_portal ==
                               selected_route.selected_portal;
                });
            if (selected == routes.end()) {
                next_commitments[agent].reset();
                continue;
            }
            base_selection[agent] = static_cast<int>(selected - routes.begin());
            if (agent < current_commitments.size() &&
                current_commitments[agent].has_value()) {
                next_commitments[agent] = PortalCommitment{
                    selected_route, current_commitments[agent]->lease,
                    current_commitments[agent]->minimum_plan_generation};
            }
        }
        portal_commitment_store() = std::move(next_commitments);
    }

    static void persist_portal_selection(
            const PortalRoutes::Catalog& catalog,
            const std::vector<int>& selection) {
        auto& commitments = portal_commitment_store();
        commitments.resize(catalog.by_agent.size());
        for (std::size_t agent = 0; agent < catalog.by_agent.size(); ++agent) {
            const PortalRoutes::Route* route = PortalRoutes::selected_route(
                catalog, selection, static_cast<int>(agent));
            if (route == nullptr) continue;
            const bool same_live_lease = commitments[agent].has_value() &&
                ExecutorCausal::lease_is_live(commitments[agent]->lease) &&
                commitments[agent]->route.task_id == route->task_id &&
                commitments[agent]->route.task_generation ==
                    route->task_generation &&
                commitments[agent]->route.selected_portal ==
                    route->selected_portal;
            if (!same_live_lease) {
                commitments[agent] = PortalCommitment{*route, {}, 0};
            }
        }
    }

    static int deferred_route_change_count(
            const PortalRoutes::Catalog& catalog,
            const std::vector<int>& candidate,
            const std::vector<int>& incumbent) {
        const std::size_t agents = std::min(
            catalog.by_agent.size(), candidate.size());
        const auto& commitments = portal_commitment_store();
        std::vector<ExecutorCausal::LeaseState> leases;
        leases.reserve(commitments.size());
        for (const auto& commitment : commitments) {
            if (commitment.has_value()) leases.push_back(commitment->lease);
        }
        if (!ExecutorCausal::fleet_can_propose_lease(leases)) return 0;
        int changes = 0;
        for (std::size_t agent = 0; agent < agents; ++agent) {
            const int base = agent < incumbent.size() ? incumbent[agent] : -1;
            if (candidate[agent] == base) continue;
            if (agent < commitments.size() &&
                commitments[agent].has_value() &&
                ExecutorCausal::lease_is_live(
                    commitments[agent]->lease)) {
                return 0;
            }
            if (PortalRoutes::selected_route(
                    catalog, candidate, static_cast<int>(agent)) == nullptr) {
                return 0;
            }
            ++changes;
        }
        return changes;
    }

    static int persist_deferred_portal_selection(
            const PortalRoutes::Catalog& catalog,
            const std::vector<int>& selection,
            const std::vector<int>& incumbent,
            std::uint64_t generation,
            int timestep,
            int predicted_service_completion_steps,
            int ticks_per_step,
            int safety_margin_ticks,
            int maximum_horizon_ticks) {
        const auto& current = portal_commitment_store();
        std::vector<std::optional<PortalCommitment>> next = current;
        next.resize(catalog.by_agent.size());
        ExecutorCausal::LeaseTotals totals = portal_lease_totals();
        int proposed = 0;
        for (std::size_t agent = 0; agent < catalog.by_agent.size(); ++agent) {
            const int base = agent < incumbent.size() ? incumbent[agent] : -1;
            const int selected = agent < selection.size() ? selection[agent] : -1;
            if (selected == base) continue;
            const PortalRoutes::Route* route = PortalRoutes::selected_route(
                catalog, selection, static_cast<int>(agent));
            if (route == nullptr) continue;
            const int horizon_ticks =
                ExecutorCausal::bounded_predicted_service_horizon_ticks(
                    predicted_service_completion_steps, ticks_per_step,
                    safety_margin_ticks, maximum_horizon_ticks);
            if (horizon_ticks <= 0) continue;
            const ExecutorCausal::LeaseState lease =
                ExecutorCausal::propose_lease(
                    {}, {generation, timestep, horizon_ticks,
                         route->task_id, route->task_generation,
                         route->selected_portal});
            if (!ExecutorCausal::lease_is_live(lease)) continue;
            totals = ExecutorCausal::with_lease_transition(
                totals, {}, lease);
            const std::uint64_t minimum_plan_generation =
                ExecutorReceipt::execution_receipt_mailbox()
                    .latest_plan_generation() + 1;
            next[agent] = PortalCommitment{
                *route, lease, minimum_plan_generation};
            ++proposed;
        }
        portal_commitment_store() = std::move(next);
        portal_lease_totals() = totals;
        return proposed;
    }

    static PortalSnapshot snapshot_portal_context(
            const SharedEnvironment* env,
            const std::vector<State>& original_states,
            const PersistentPortalGuidance& persistent,
            int load_horizon_steps) {
        if (anneal_strategy != AnytimeStrategy::kPortalPhase ||
            !RoomZones::instance().built()) {
            return {};
        }
        PortalSnapshot snapshot;
        const std::size_t cells = env->map.size();
        snapshot.door_mask.assign(cells, 0);
        snapshot.zone_by_cell.assign(cells, -1);
        for (std::size_t cell = 0; cell < cells; ++cell) {
            const int location = static_cast<int>(cell);
            snapshot.door_mask[cell] = static_cast<unsigned char>(
                RoomZones::instance().is_door(location));
            snapshot.zone_by_cell[cell] =
                RoomZones::instance().zone_of(location);
        }
        std::vector<std::vector<int>> guide_suffixes(original_states.size());
        for (std::size_t agent = 0; agent < original_states.size(); ++agent) {
            if (agent >= trajLNS.trajs.size()) continue;
            const std::vector<int>& guide = trajLNS.trajs[agent];
            const auto start = std::find(
                guide.begin(), guide.end(), original_states[agent].location);
            if (start == guide.end()) continue;
            guide_suffixes[agent] = std::vector<int>(start, guide.end());
        }
        snapshot.guide_approaches = AnnealExec::first_portal_approaches(
            guide_suffixes, snapshot.door_mask, snapshot.zone_by_cell);
        // Repair-plan §4.6 gate: guide_approaches (portal-phase rank input +
        // portal_drift_l1 telemetry) stay unconditional; only the reseed route
        // catalog below is armed. Default OFF keeps the measured portal-phase
        // baseline intact, so an A/B attributes tasks movement to the
        // reseed alone. A null catalog leaves every downstream consumer
        // (selection, commitments, rollout guidance) inert.
        if (!portal_reseed_active(portal_reseed_requested(),
                                  live_guidance_mode())) {
            return snapshot;
        }
        PortalRoutes::Grid route_grid;
        route_grid.rows = env->rows;
        route_grid.cols = env->cols;
        route_grid.door = snapshot.door_mask;
        route_grid.zone = snapshot.zone_by_cell;
        route_grid.walk.resize(cells);
        for (std::size_t cell = 0; cell < cells; ++cell) {
            route_grid.walk[cell] = static_cast<unsigned char>(env->map[cell] == 0);
        }
        std::vector<int> starts(original_states.size(), -1);
        std::vector<int> task_ids(original_states.size(), -1);
        std::vector<int> task_generations(original_states.size(), -1);
        std::vector<PortalRoutes::Approach> route_approaches;
        route_approaches.reserve(snapshot.guide_approaches.size());
        for (std::size_t agent = 0; agent < original_states.size(); ++agent) {
            starts[agent] = original_states[agent].location;
            if (agent < env->curr_task_schedule.size()) {
                task_ids[agent] = env->curr_task_schedule[agent];
                const auto task = env->task_pool.find(task_ids[agent]);
                if (task != env->task_pool.end()) {
                    task_generations[agent] = task->second.idx_next_loc;
                }
            }
        }
        for (const AnnealExec::PortalApproach& approach :
             snapshot.guide_approaches) {
            route_approaches.push_back({approach.agent, approach.portal,
                                        approach.from_zone, approach.to_zone,
                                        approach.distance});
        }
        PortalRoutes::Catalog catalog = PortalRoutes::build_catalog(
            route_grid, starts, task_ids, task_generations,
            guide_suffixes, route_approaches,
            PortalRoutes::kMaxAlternatives,
            PortalRoutes::kExpansionLimit);
        merge_persistent_portal_guidance(
            persistent, catalog, snapshot.base_selection);
        snapshot.door_load = PortalRoutes::build_door_load_snapshot(
            route_approaches, catalog, load_horizon_steps);
        snapshot.route_catalog = std::make_shared<const PortalRoutes::Catalog>(
            std::move(catalog));
        return snapshot;
    }

    static std::vector<AnnealExec::PortalApproach>
    snapshot_block_portal_approaches(
            const SharedEnvironment* env,
            const std::vector<State>& original_states,
            const std::vector<std::vector<Action>>& block,
            const PortalSnapshot& portal_snapshot) {
        if (portal_snapshot.door_mask.empty()) return {};
        std::vector<std::vector<int>> paths(original_states.size());
        for (std::size_t agent = 0; agent < original_states.size(); ++agent) {
            State state = original_states[agent];
            paths[agent].push_back(state.location);
            if (agent >= block.size()) continue;
            for (Action action : block[agent]) {
                const State next = rollout_next_state(state, action, env);
                if (next.location != state.location) {
                    paths[agent].push_back(next.location);
                }
                state = next;
            }
        }
        return AnnealExec::first_portal_approaches(
            paths, portal_snapshot.door_mask, portal_snapshot.zone_by_cell);
    }

    // AE-1 (docs/ANNEAL_EXEC_PLAN.md §2, LORR_ANNEAL_EXEC): single-chain
    // realized-domain annealing over the planner block. Proposal generation is
    // per-map: the conservative default is a stuck-targeted perturbation, while
    // room additionally phases first-portal approach directions. Both remain
    // priority-space destroy-repair inputs to run_one_restart.
    // The arena replay remains proposal diagnostics only. Writeback compares
    // base/candidate against one immutable executor snapshot through the same
    // TPG staging kernel used by the gate-ON production executor, and requires
    // a strict executor-reachable task/errand completion-curve gain. p90/final
    // values and worker p95 are never admission evidence.
    static bool run_anneal_exec(SharedEnvironment* env,
                                const TimePoint& episode_deadline,
                                int num_steps,
                                const AnnealExec::ProgressiveHorizons& horizons,
                                const std::vector<State>& original_states,
                                int original_timestep,
                                const std::vector<DCR>& post_setup_decided,
                                std::vector<double>& post_setup_priority,
                                const std::vector<std::vector<int>>&
                                    task_chains,
                                std::vector<std::vector<Action>>& actions)
    {
        static long long episode_index = -1;
        static long long total_proposals = 0;
        static long long total_accepted = 0;
        static long long total_infeasible = 0;
        static long long total_replay_us = 0;
        static long long total_walk_gain = 0;
        static long long total_writebacks = 0;
        static ExecutorCausal::PendingSurvivalPrediction survival_pending;
        static ExecutorCausal::SurvivalTotals survival_totals;
        const A0Oracle::Config& a0_config = a0_probe_config();
        episode_index++;

        const int n = env->num_of_agents;
        const auto task_chain_snapshot =
            ErrandLookthrough::snapshot_task_chains(task_chains);
        const int boundary_system_timestep = env->system_timestep;
        A0OutcomeTracker& outcome_tracker = a0_outcome_tracker();
        outcome_tracker = observe_a0_outcome(
            env, boundary_system_timestep, outcome_tracker);
        const bool a0_requested = a0_config.valid &&
            a0_config.mode != A0Oracle::Mode::kOff;
        const bool a0_room = a0_requested && is_a0_room(env);
        const bool a0_target = a0_room &&
            boundary_system_timestep == a0_config.target_timestep;
        const bool a0_fixed_work =
            A0Oracle::use_deterministic_candidate_quota(a0_config);
        const bool a0_suppress_production_adoption =
            A0Oracle::suppress_production_adoption(
                a0_config, a0_target);
        if (a0_target && a0_config.mode == A0Oracle::Mode::kInject) {
            const auto restored = decode_a0_priorities(
                a0_config.priority_bits_encoded,
                static_cast<std::size_t>(n));
            if (restored.has_value()) {
                post_setup_priority = *restored;
                p = *restored;
            } else {
                a0_replay_state().failed = true;
            }
        }
        const std::size_t block_len = actions.empty() ? 0 : actions[0].size();
        if (block_len == 0) return false;
        const bool survival_enabled = LorrProf::enabled();
        if (survival_enabled) {
            survival_totals = ExecutorCausal::with_survival_observation(
                survival_totals, survival_pending,
                snapshot_all_task_progress(env));
        }

        // Arena world, built once (the map and fleet size are run-immutable).
        static const arena::Grid grid = [&] {
            arena::Grid g;
            g.rows = env->rows;
            g.cols = env->cols;
            g.walk = AnnealExec::walk_from_map(env->map);
            return g;
        }();
        const int M = env->max_counter;
        const int commit_steps = AnnealExec::resolve_commit_depth(
            static_cast<int>(block_len),
            env->min_planner_communication_time, env->action_time, M,
            AnnealExec::commit_depth_override());
        const int commit_ticks = commit_steps * M;
        const int final_steps = horizons.steps.empty()
            ? num_steps : horizons.steps.back();
        const int p90_steps = horizons.p90_distance > 0
            ? std::min(final_steps, horizons.p90_distance)
            : final_steps;
        const int p90_ticks = p90_steps * M;
        const AnnealExec::EvalHorizonMode eval_horizon_mode =
            AnnealExec::eval_horizon_mode();
        const AnnealExec::AdmissionRankMode admission_rank_mode =
            AnnealExec::admission_rank_mode();
        const int eval_steps = AnnealExec::resolve_eval_horizon_steps(
            eval_horizon_mode, commit_steps, p90_steps, final_steps);
        const int final_ticks = eval_steps * M;

        std::vector<arena::AgentState> arena_starts(
            static_cast<std::size_t>(n));
        // Phase 3.2 (P0-3): the incumbent replay resets every agent to a
        // clean action boundary, erasing in-flight rotations/steps and
        // delay flags. With the knob on, the replay resumes the executor's
        // actual staging (framework State carries counter/current_action/
        // delay.inDelay). Guarded: a counter outside [1, M) or an NA op
        // falls back to the reset world for that agent.
        const bool replay_inflight = anneal_replay_inflight();
        for (int i = 0; i < n; i++) {
            arena_starts[static_cast<std::size_t>(i)].loc =
                original_states[i].location;
            arena_starts[static_cast<std::size_t>(i)].ori =
                original_states[i].orientation;
            if (replay_inflight) {
                const int in_flight_count = original_states[i].counter.count;
                if (in_flight_count > 0 && in_flight_count < M &&
                    original_states[i].current_action != Action::NA) {
                    arena_starts[static_cast<std::size_t>(i)].counter =
                        in_flight_count;
                    arena_starts[static_cast<std::size_t>(i)].current_action =
                        AnnealExec::to_arena_action(static_cast<int>(
                            original_states[i].current_action));
                }
                arena_starts[static_cast<std::size_t>(i)].delay_remaining =
                    original_states[i].delay.inDelay ? 1 : 0;
            }
        }
        const PersistentPortalGuidance persistent_portal_guidance =
            snapshot_persistent_portal_guidance(env, original_states);
        const PortalSnapshot portal_snapshot = snapshot_portal_context(
            env, original_states, persistent_portal_guidance, final_steps);
        const std::vector<AnnealExec::PortalApproach>& portal_approaches =
            portal_snapshot.guide_approaches;
        const std::shared_ptr<const PortalRoutes::Catalog>& route_catalog =
            portal_snapshot.route_catalog;
        const bool route_catalog_active = route_catalog != nullptr &&
            PortalRoutes::catalog_has_routes(*route_catalog);
        const std::vector<AnnealExec::PortalApproach> base_portal_assignments =
            snapshot_block_portal_approaches(
                env, original_states, actions, portal_snapshot);
        long long total_remaining_errands = 0;
        for (const auto& chain : task_chains) {
            total_remaining_errands += static_cast<long long>(chain.size());
        }
        auto to_arena_block =
            [&](const std::vector<std::vector<Action>>& block) {
                std::vector<std::vector<arena::Action>> out(
                    static_cast<std::size_t>(n));
                for (int i = 0; i < n; i++) {
                    out[i].reserve(block[i].size());
                    for (Action a : block[i])
                        out[i].push_back(AnnealExec::to_arena_action(
                            static_cast<int>(a)));
                }
                return out;
            };
        // Reconstruct the exact action-step cell stream produced by the
        // candidate. Unlike the route catalog, this retains priority-induced
        // waits and arrival shifts, so door admission prices what the
        // candidate would execute rather than only its selected route ids.
        auto replay_cells = [&](const std::vector<std::vector<Action>>& block) {
            std::vector<std::vector<int>> cells(static_cast<std::size_t>(n));
            for (int i = 0; i < n; i++) {
                State state = original_states[i];
                cells[i].reserve(block[i].size() + 1);
                cells[i].push_back(state.location);
                for (Action action : block[i]) {
                    state = rollout_next_state(state, action, env);
                    cells[i].push_back(state.location);
                }
            }
            return cells;
        };
        auto evaluate = [&](const std::vector<std::vector<Action>>& block,
                            std::vector<long long>* stuck,
                            long long* replay_us,
                            AnnealExec::TaskChainReplaySummary* summary_out) {
            const auto t0 = std::chrono::steady_clock::now();
            const std::vector<std::vector<arena::Action>> arena_block =
                to_arena_block(block);
            const int block_steps = block.empty()
                ? 0 : static_cast<int>(block.front().size());
            const int block_ticks = block_steps * M;
            // Phase 3.1 (P0-3): candidate replays price the room-measured
            // delay floor instead of a zero-delay optimistic world. Default
            // 0 keeps the incumbent byte-identical; the episode_index seed
            // keeps a nonzero setting deterministic per window and identical
            // across the episode's candidates, so ranking stays comparable.
            const arena::RunTrace trace = ae::replay_candidate_chains(
                grid, arena_starts, arena_block, task_chains, M,
                block_ticks, static_cast<std::uint64_t>(episode_index),
                anneal_replay_delay_p());
            if (stuck != nullptr) {
                const arena::RunTrace prefix_trace =
                    block_ticks == commit_ticks
                        ? trace
                        : ae::replay_candidate_chains(
                              grid, arena_starts, arena_block, task_chains, M,
                              commit_ticks,
                              static_cast<std::uint64_t>(episode_index),
                              anneal_replay_delay_p());
                stuck->assign(prefix_trace.max_stuck_streak.begin(),
                              prefix_trace.max_stuck_streak.end());
            }
            if (summary_out != nullptr) {
                *summary_out = AnnealExec::summarize_task_chain_replay(
                    trace, task_chains);
            }
            AnnealExec::AnytimeValue value =
                AnnealExec::completion_curve_value(
                    trace, task_chains, block_ticks, commit_ticks,
                    p90_ticks, final_ticks);
            if (route_catalog_active) {
                const PortalRoutes::DoorCapacityValue door_value =
                    PortalRoutes::evaluate_realized_door_capacity(
                        trace.location_paths, portal_snapshot.door_mask,
                        portal_snapshot.zone_by_cell, block_ticks,
                        trace.waiting_ticks);
                value.door_overload_area = door_value.overload_area;
                value.door_opposing_area = door_value.opposing_area;
                value.door_occupancy_area =
                    door_value.door_occupancy_area;
                value.door_wait_area = door_value.door_wait_area;
                value.door_queue_hold_area = door_value.queue_hold_area;
                value.door_demand_square = door_value.demand_square;
                value.door_peak_queue = door_value.peak_queue;
            }
            if (replay_us != nullptr) {
                *replay_us =
                    std::chrono::duration_cast<std::chrono::microseconds>(
                        std::chrono::steady_clock::now() - t0).count();
            }
            return value;
        };

        // run_one_restart uses block_score only to construct one proposal.
        // Proposal-to-proposal ranking below is bounded to the executor's
        // install prefix; the deep arena replay remains diagnostic.
        std::vector<int> h_start(n, 0);
        for (int i = 0; i < n; i++)
            h_start[i] = get_gp_h(trajLNS, i, original_states[i].location);

        std::vector<long long> stuck;
        long long base_replay_us = 0;
        const AnnealExec::AnytimeValue base_value =
            evaluate(actions, &stuck, &base_replay_us, nullptr);
        total_replay_us += base_replay_us;
        const auto search_executor_snapshot =
            ExecutorCausal::executor_snapshot_mailbox().latest();
        ExecutorStage::KernelInput search_boundary_input;
        ExecutorStage::KernelResult search_base_preview;
        ExecutorCausal::PreviewReceipt search_base_receipt;
        bool search_executor_prefix_available = false;
        auto to_search_executor_codes = [&] (
                const std::vector<std::vector<Action>>& block) {
            std::vector<std::vector<int>> codes(block.size());
            for (std::size_t agent = 0; agent < block.size(); ++agent) {
                const std::size_t steps = std::min(
                    block[agent].size(),
                    static_cast<std::size_t>(std::max(0, commit_steps)));
                codes[agent].reserve(steps);
                for (std::size_t step = 0; step < steps; ++step) {
                    codes[agent].push_back(
                        static_cast<int>(block[agent][step]));
                }
            }
            return codes;
        };
        auto terminal_goal_distances = [&] (
                const ExecutorStage::KernelResult& preview) {
            if (!preview.valid || preview.predicted_states.size() !=
                    static_cast<std::size_t>(n)) {
                return std::vector<int>{};
            }
            std::vector<int> distances(static_cast<std::size_t>(n), 0);
            for (int agent = 0; agent < n; ++agent) {
                const std::size_t index = static_cast<std::size_t>(agent);
                if (index >= task_chains.size() ||
                    task_chains[index].empty()) {
                    continue;
                }
                distances[index] = std::max(
                    0, get_gp_h(trajLNS, agent,
                                preview.predicted_states[index].location));
            }
            return distances;
        };
        auto terminal_chain_distances = [&] (
                const ExecutorStage::KernelResult& preview) {
            if (!preview.valid) return std::vector<int>{};
            return AnnealExec::remaining_chain_steps(
                preview.executed_locations, task_chains,
                [&](int from, int to) {
                    return DistOracle::dist(env, from, to);
                });
        };
        auto dense_executor_value = [&] (
                const ExecutorStage::KernelResult& preview,
                int changed_actions) {
            if (admission_rank_mode ==
                    AnnealExec::AdmissionRankMode::kChainEta) {
                return AnnealExec::chain_eta_prefix_value(
                    preview, task_chains,
                    terminal_chain_distances(preview), changed_actions, M);
            }
            return AnnealExec::dense_prefix_value(
                preview, task_chains, terminal_goal_distances(preview),
                changed_actions);
        };
        AnnealExec::DensePrefixValue search_base_dense_value;
        if (search_executor_snapshot != nullptr &&
            search_executor_snapshot->system_timestep >=
                boundary_system_timestep) {
            search_boundary_input = next_install_executor_input(
                *search_executor_snapshot, original_states);
            ExecutorStage::KernelInput base_search_input =
                search_boundary_input;
            base_search_input.plan_action_codes =
                to_search_executor_codes(actions);
            search_base_preview =
                ExecutorStage::stage_plan(std::move(base_search_input));
            if (search_base_preview.valid) {
                search_base_receipt = ExecutorCausal::milestone_receipt(
                    search_base_preview.executed_locations, task_chains, 0);
                search_base_dense_value = dense_executor_value(
                    search_base_preview, 0);
                search_executor_prefix_available = true;
            }
        }
        auto search_prefix_energy = [&] (
                const std::vector<std::vector<Action>>& block,
                const AnnealExec::AnytimeValue& fallback,
                bool* exact_preview_valid) {
            if (!search_executor_prefix_available) {
                *exact_preview_valid = true;
                return AnnealExec::encode_installed_prefix_value(
                    fallback, total_remaining_errands);
            }
            ExecutorStage::KernelInput candidate_input = search_boundary_input;
            candidate_input.plan_action_codes =
                to_search_executor_codes(block);
            const ExecutorStage::KernelResult candidate_preview =
                ExecutorStage::stage_plan(std::move(candidate_input));
            *exact_preview_valid = candidate_preview.valid;
            if (!candidate_preview.valid) return 0LL;
            const ExecutorCausal::PreviewReceipt receipt =
                ExecutorCausal::milestone_receipt(
                    candidate_preview.executed_locations, task_chains, 0);
            if (admission_rank_mode ==
                    AnnealExec::AdmissionRankMode::kChainEta) {
                const AnnealExec::DensePrefixValue value =
                    dense_executor_value(candidate_preview, 0);
                return AnnealExec::encode_chain_eta_prefix_value(
                    value, n, total_remaining_errands,
                    search_boundary_input.window_steps);
            }
            return ExecutorCausal::encode_installed_prefix_value(
                receipt.value, n, total_remaining_errands,
                search_boundary_input.window_steps);
        };
        long long e_inc = search_executor_prefix_available
            ? (admission_rank_mode ==
                       AnnealExec::AdmissionRankMode::kChainEta
                ? AnnealExec::encode_chain_eta_prefix_value(
                      search_base_dense_value, n, total_remaining_errands,
                      search_boundary_input.window_steps)
                : ExecutorCausal::encode_installed_prefix_value(
                      search_base_receipt.value, n, total_remaining_errands,
                      search_boundary_input.window_steps))
            : AnnealExec::encode_installed_prefix_value(
                  base_value, total_remaining_errands);
        const long long e_first = e_inc;
        std::vector<int> inc_perm =
            Restarts::identity_perm(post_setup_priority);
        const double sa_t0 = Restarts::sa_initial_temperature(
            std::max<long long>(1, e_inc));

        std::vector<AnnealExec::AnytimeValue> candidate_values;
        std::vector<std::vector<std::vector<Action>>> candidate_blocks;
        std::vector<std::vector<std::vector<Action>>> a0_candidate_blocks;
        std::vector<std::vector<Action>> a0_current_production_prefix;
        int a0_production_selected_index = -1;
        std::vector<std::vector<int>> candidate_portal_selections;
        std::vector<unsigned char> candidate_route_only;
        std::vector<std::vector<std::vector<Action>>>
            candidate_counterfactual_prefixes;
        std::vector<int> candidate_changed_route_agents;
        std::vector<unsigned char> candidate_counterfactual_valid;
        candidate_values.reserve(static_cast<std::size_t>(AnnealExec::max_iters()));
        candidate_blocks.reserve(static_cast<std::size_t>(AnnealExec::max_iters()));
        candidate_portal_selections.reserve(
            static_cast<std::size_t>(AnnealExec::max_iters()));
        candidate_route_only.reserve(
            static_cast<std::size_t>(AnnealExec::max_iters()));
        candidate_counterfactual_prefixes.reserve(
            static_cast<std::size_t>(AnnealExec::max_iters()));
        candidate_changed_route_agents.reserve(
            static_cast<std::size_t>(AnnealExec::max_iters()));
        candidate_counterfactual_valid.reserve(
            static_cast<std::size_t>(AnnealExec::max_iters()));
        int iters_run = 0;
        const int iters = AnnealExec::max_iters();
        auto select_portal_candidate = [&](int candidate_id,
                                           std::uint32_t seed) {
            if (!route_catalog_active) return std::vector<int>{};
            if (AnnealExec::portal_route_only_candidate(candidate_id)) {
                return PortalRoutes::select_single_route(
                    *route_catalog, seed, portal_snapshot.base_selection,
                    portal_snapshot.door_load);
            }
            return PortalRoutes::select_routes(
                *route_catalog, seed, portal_snapshot.base_selection,
                portal_snapshot.door_load);
        };
        const bool par = Restarts::restarts_par_enabled() &&
                         Congestion::cong_w() == 0 &&
                         !LocalPhi::enabled() &&
                         !H0Probe::anti_osc_enabled();
        const bool progressive =
            par && anneal_strategy == AnytimeStrategy::kPortalPhase &&
            AnnealExec::progressive_requested(iters);
        const int n_threads = par
            ? std::min(iters, Restarts::restarts_thread_count())
            : 1;
        long long par_seal_us = 0;
        long long par_proposal_us = 0;
        long long par_wall_us = 0;
        long long par_rollout_us = 0;
        long long par_feasibility_us = 0;
        long long par_replay_us = 0;
        int par_full = 0;
        int par_feasible = 0;
        std::size_t par_unique = 0;
        std::size_t par_objective_unique = 0;
        AnnealExec::ParallelTimeSummary par_times;
        int progressive_waves = 0;
        int progressive_final_full = 0;
        int progressive_pruned = 0;
        int progressive_stage0 = -1;
        int progressive_stage1 = -1;
        int progressive_stage2 = -1;
        int progressive_prefix_ranked = 0;
        int progressive_prefix_rank_pruned = 0;
        bool progressive_deadline_stop = false;

        struct ParallelCandidate {
            RestartResult restart;
            AnnealExec::AnytimeValue value;
            AnnealExec::TaskChainReplaySummary replay_summary;
            std::vector<std::vector<Action>> counterfactual_prefix;
            bool feasible = false;
            bool counterfactual_valid = false;
            std::uint64_t block_hash = 0;
            long long rollout_us = 0;
            long long feasibility_us = 0;
            long long replay_us = 0;
            std::vector<int> portal_selection;
            int changed_route_agent = -1;
            bool route_only = false;
        };

        struct ProgressiveCandidate {
            int candidate_id = -1;
            RolloutCtx context;
            std::vector<double> priority;
            RestartResult restart;
        };

        if (par && progressive) {
            const auto seal_t0 = std::chrono::steady_clock::now();
            DPFork::seal_traj_dists(trajLNS);
            DPFork::seal_heuristics(trajLNS);
            par_seal_us =
                std::chrono::duration_cast<std::chrono::microseconds>(
                    std::chrono::steady_clock::now() - seal_t0).count();

            // Build the deep candidate suffix incrementally, but never use an
            // arena score to decide which candidate ids survive. The fixed
            // work ladder keeps route identity deterministic; executor-causal
            // preview below is the only adoption ranker.
            const std::vector<int> stages =
                AnnealExec::progressive_stage_steps(horizons);
            if (!stages.empty()) progressive_stage0 = stages[0];
            if (stages.size() > 1) progressive_stage1 = stages[1];
            if (stages.size() > 2) progressive_stage2 = stages[2];
            const int requested_initial_count =
                AnnealExec::progressive_candidate_limit(
                /*stage_index=*/0, static_cast<int>(stages.size()), iters);
            const int initial_count =
                A0Oracle::deterministic_candidate_limit(
                    a0_config, a0_target, requested_initial_count);
            const std::vector<int> base_ranking =
                AnnealExec::stuck_ranking(stuck);
            const TimePoint search_deadline = a0_fixed_work
                ? TimePoint::max()
                : episode_deadline - std::chrono::microseconds(
                      AnnealExec::kProgressiveReserveUs);
            std::vector<std::uint64_t> hashes;
            std::vector<std::uint64_t> objective_hashes;
            std::vector<long long> worker_samples;
            std::vector<ProgressiveCandidate> candidates(
                static_cast<std::size_t>(initial_count));

            const auto proposal_t0 = std::chrono::steady_clock::now();
            for (int index = 0; index < initial_count; ++index) {
                ProgressiveCandidate& candidate =
                    candidates[static_cast<std::size_t>(index)];
                candidate.candidate_id = index;
                const std::uint32_t seed =
                    Restarts::seed_for(episode_index, index) ^ 0xAE100000u;
                std::mt19937 rng(seed);
                std::vector<int> proposal_perm = inc_perm;
                if (!(route_catalog_active &&
                      AnnealExec::portal_route_only_candidate(index))) {
                    proposal_perm = AnnealExec::targeted_perturb(
                        inc_perm, base_ranking,
                        Restarts::sa_swap_count(static_cast<std::size_t>(n)),
                        rng);
                }
                if (anneal_strategy == AnytimeStrategy::kPortalPhase) {
                    if (!route_catalog_active) {
                        proposal_perm = AnnealExec::portal_phase_perm(
                            proposal_perm, portal_approaches, seed);
                    }
                }
                candidate.priority = Restarts::apply_perm(
                    post_setup_priority, proposal_perm);
                candidate.restart.candidate.assign(
                    static_cast<std::size_t>(n), {});
                init_ctx_from_globals(
                    candidate.context, env, post_setup_decided,
                    original_states, original_timestep,
                    deterministic_tiebreak_source(seed), task_chain_snapshot,
                    a0_fixed_work);
                if (route_catalog_active) {
                    candidate.context.set_portal_guidance(
                        route_catalog,
                        select_portal_candidate(index, seed));
                }
                candidate.context.record_errand_stats = false;
            }
            par_proposal_us =
                std::chrono::duration_cast<std::chrono::microseconds>(
                    std::chrono::steady_clock::now() - proposal_t0).count();

            auto dense_prefix_survivors = [&] (
                    const std::vector<int>& active,
                    int limit) -> std::vector<int> {
                if (admission_rank_mode ==
                        AnnealExec::AdmissionRankMode::kP90 ||
                    !search_executor_prefix_available) {
                    return std::vector<int>{};
                }
                std::vector<AnnealExec::DensePrefixValue> values;
                values.reserve(active.size());
                for (int candidate_id : active) {
                    const auto& block = candidates[
                        static_cast<std::size_t>(candidate_id)]
                                            .restart.candidate;
                    ExecutorStage::KernelInput input = search_boundary_input;
                    input.plan_action_codes = to_search_executor_codes(block);
                    const ExecutorStage::KernelResult preview =
                        ExecutorStage::stage_plan(std::move(input));
                    const int changed = preview.valid
                        ? ExecutorCausal::changed_reachable_actions(
                              search_base_preview.staged_action_codes,
                              preview.staged_action_codes)
                        : 0;
                    values.push_back(dense_executor_value(preview, changed));
                }
                const int valid = static_cast<int>(std::count_if(
                    values.begin(), values.end(), [](const auto& value) {
                        return value.valid;
                    }));
                if (valid != static_cast<int>(active.size())) return {};
                progressive_prefix_ranked += valid;
                return AnnealExec::dense_prefix_survivors(
                    active, values, limit, admission_rank_mode);
            };

            auto extend_stage = [&](const std::vector<int>& active,
                                    int target_steps) {
                std::vector<unsigned char> full(active.size(), 0);
                std::vector<long long> item_us(active.size(), 0);
                const std::vector<std::vector<int>> shards =
                    AnnealExec::strided_shards(
                        static_cast<int>(active.size()), n_threads);
                std::vector<long long> worker_us(shards.size(), 0);
                auto worker = [&](int tid) {
                    DPFork::DistOracle::ScopedAltQRecording suppress_altq(false);
                    const auto worker_t0 = std::chrono::steady_clock::now();
                    for (int local : shards[static_cast<std::size_t>(tid)]) {
                        if (std::chrono::steady_clock::now() >=
                            search_deadline) {
                            break;
                        }
                        const std::size_t item =
                            static_cast<std::size_t>(local);
                        ProgressiveCandidate& candidate = candidates[
                            static_cast<std::size_t>(active[item])];
                        const auto rollout_t0 =
                            std::chrono::steady_clock::now();
                        full[item] = static_cast<unsigned char>(
                            extend_restart_rollout(
                                candidate.context, env, target_steps,
                                search_deadline, candidate.priority,
                                candidate.restart));
                        item_us[item] =
                            std::chrono::duration_cast<
                                std::chrono::microseconds>(
                                std::chrono::steady_clock::now() -
                                rollout_t0).count();
                    }
                    worker_us[static_cast<std::size_t>(tid)] =
                        std::chrono::duration_cast<std::chrono::microseconds>(
                            std::chrono::steady_clock::now() - worker_t0)
                            .count();
                };

                const auto wall_t0 = std::chrono::steady_clock::now();
                std::vector<std::thread> pool;
                pool.reserve(shards.empty() ? 0 : shards.size() - 1);
                for (std::size_t tid = 1; tid < shards.size(); ++tid) {
                    pool.emplace_back(worker, static_cast<int>(tid));
                }
                if (!shards.empty()) worker(0);
                for (std::thread& thread : pool) thread.join();
                const long long wall_us =
                    std::chrono::duration_cast<std::chrono::microseconds>(
                        std::chrono::steady_clock::now() - wall_t0).count();
                par_wall_us += wall_us;
                worker_samples.insert(
                    worker_samples.end(), worker_us.begin(), worker_us.end());

                std::vector<int> completed;
                for (std::size_t item = 0; item < active.size(); ++item) {
                    par_rollout_us += item_us[item];
                    if (full[item] == 0) continue;
                    completed.push_back(active[item]);
                    ++par_full;
                    if (!stages.empty() && target_steps == stages.front()) {
                        ++total_proposals;
                    }
                }
                return std::make_pair(std::move(completed), wall_us);
            };

            auto evaluate_stage = [&](const std::vector<int>& active,
                                      int stage_steps) {
                std::vector<ParallelCandidate> results(active.size());
                const std::vector<std::vector<int>> shards =
                    AnnealExec::strided_shards(
                        static_cast<int>(active.size()), n_threads);
                std::vector<long long> worker_us(shards.size(), 0);
                auto worker = [&](int tid) {
                    const auto worker_t0 = std::chrono::steady_clock::now();
                    for (int local : shards[static_cast<std::size_t>(tid)]) {
                        if (!a0_fixed_work) {
                            const long long remaining_us =
                                std::chrono::duration_cast<
                                    std::chrono::microseconds>(
                                    episode_deadline -
                                    std::chrono::steady_clock::now()).count();
                            if (!AnnealExec::should_start_progressive_stage(
                                    remaining_us, /*previous_stage_us=*/0,
                                    AnnealExec::kProgressiveReserveUs)) {
                                break;
                            }
                        }
                        const std::size_t item =
                            static_cast<std::size_t>(local);
                        const ProgressiveCandidate& candidate = candidates[
                            static_cast<std::size_t>(active[item])];
                        ParallelCandidate& result = results[item];
                        if (candidate.restart.candidate.empty() ||
                            static_cast<int>(
                                candidate.restart.candidate.front().size()) <
                                stage_steps) {
                            continue;
                        }
                        result.restart.candidate =
                            candidate.restart.candidate;
                        result.portal_selection =
                            candidate.context.portal_selection;
                        result.route_only = route_catalog_active &&
                            AnnealExec::portal_route_only_candidate(
                                candidate.candidate_id);
                        result.changed_route_agent = result.route_only
                            ? PortalRoutes::single_changed_agent(
                                  result.portal_selection,
                                  portal_snapshot.base_selection)
                            : -1;
                        for (auto& row : result.restart.candidate) {
                            row.resize(static_cast<std::size_t>(stage_steps));
                        }
                        result.restart.full = true;
                        const auto feasibility_t0 =
                            std::chrono::steady_clock::now();
                        result.feasible = Refine::cells_conflict_free(
                            replay_cells(result.restart.candidate));
                        result.feasibility_us =
                            std::chrono::duration_cast<
                                std::chrono::microseconds>(
                                std::chrono::steady_clock::now() -
                                feasibility_t0).count();
                        if (!result.feasible) continue;
                        result.value = evaluate(
                            result.restart.candidate, nullptr,
                            &result.replay_us, &result.replay_summary);
                        result.block_hash =
                            AnnealExec::candidate_block_hash(
                                result.restart.candidate);
                        if (!result.route_only ||
                            result.changed_route_agent < 0) {
                            continue;
                        }
                        if (stages.empty() || stage_steps != stages.back()) {
                            continue;
                        }

                        RolloutCtx counterfactual_context;
                        RestartResult counterfactual;
                        counterfactual.candidate.assign(
                            static_cast<std::size_t>(n), {});
                        const std::uint32_t seed = Restarts::seed_for(
                            episode_index, candidate.candidate_id) ^
                            0xAE100000u;
                        init_ctx_from_globals(
                            counterfactual_context, env, post_setup_decided,
                            original_states, original_timestep,
                            deterministic_tiebreak_source(seed),
                            task_chain_snapshot,
                            a0_fixed_work);
                        counterfactual_context.set_portal_guidance(
                            route_catalog, portal_snapshot.base_selection);
                        counterfactual_context.record_errand_stats = false;
                        std::vector<double> counterfactual_priority =
                            candidate.priority;
                        const auto counterfactual_rollout_t0 =
                            std::chrono::steady_clock::now();
                        counterfactual.full = extend_restart_rollout(
                            counterfactual_context, env, stage_steps,
                            search_deadline, counterfactual_priority,
                            counterfactual);
                        result.rollout_us +=
                            std::chrono::duration_cast<
                                std::chrono::microseconds>(
                                std::chrono::steady_clock::now() -
                                counterfactual_rollout_t0).count();
                        if (!counterfactual.full) continue;
                        result.counterfactual_prefix =
                            std::move(counterfactual.candidate);
                        result.counterfactual_valid = true;
                    }
                    worker_us[static_cast<std::size_t>(tid)] =
                        std::chrono::duration_cast<std::chrono::microseconds>(
                            std::chrono::steady_clock::now() - worker_t0)
                            .count();
                };

                const auto wall_t0 = std::chrono::steady_clock::now();
                std::vector<std::thread> pool;
                pool.reserve(shards.empty() ? 0 : shards.size() - 1);
                for (std::size_t tid = 1; tid < shards.size(); ++tid) {
                    pool.emplace_back(worker, static_cast<int>(tid));
                }
                if (!shards.empty()) worker(0);
                for (std::thread& thread : pool) thread.join();
                const long long wall_us =
                    std::chrono::duration_cast<std::chrono::microseconds>(
                        std::chrono::steady_clock::now() - wall_t0).count();
                par_wall_us += wall_us;
                worker_samples.insert(
                    worker_samples.end(), worker_us.begin(), worker_us.end());
                for (const ParallelCandidate& result : results) {
                    par_rollout_us += result.rollout_us;
                    par_feasibility_us += result.feasibility_us;
                    par_replay_us += result.replay_us;
                    if (!result.restart.full) continue;
                    if (!result.feasible) {
                        ++total_infeasible;
                        continue;
                    }
                    ++par_feasible;
                }
                return std::make_pair(std::move(results), wall_us);
            };

            auto publish_stage = [&](std::vector<ParallelCandidate>& results,
                                     int,
                                     bool final_stage) {
                int published = 0;
                for (ParallelCandidate& result : results) {
                    if (!result.restart.full || !result.feasible) continue;
                    if (final_stage) ++progressive_final_full;
                    hashes.push_back(result.block_hash);
                    objective_hashes.push_back(
                        AnnealExec::anytime_value_hash(result.value));
                    if (!final_stage) continue;
                    if (route_catalog_active &&
                        PortalRoutes::selection_diff_count(
                            result.portal_selection,
                            portal_snapshot.base_selection) == 0) {
                        continue;
                    }
                    candidate_values.push_back(result.value);
                    candidate_blocks.push_back(
                        std::move(result.restart.candidate));
                    candidate_portal_selections.push_back(
                        std::move(result.portal_selection));
                    candidate_route_only.push_back(
                        static_cast<unsigned char>(result.route_only));
                    candidate_counterfactual_prefixes.push_back(
                        std::move(result.counterfactual_prefix));
                    candidate_changed_route_agents.push_back(
                        result.changed_route_agent);
                    candidate_counterfactual_valid.push_back(
                        static_cast<unsigned char>(
                            result.counterfactual_valid));
                    ++published;
                }
                return published;
            };

            if (!stages.empty() && initial_count > 0) {
                ++progressive_waves;
                iters_run = initial_count;
                std::vector<int> initial =
                    AnnealExec::candidate_ids(0, initial_count);
                auto first_extension =
                    extend_stage(initial, stages.front());
                std::vector<int> first_full =
                    std::move(first_extension.first);
                bool first_batch_complete =
                    AnnealExec::progressive_batch_complete(
                        initial_count, static_cast<int>(first_full.size()));
                if (a0_target &&
                    first_batch_complete &&
                    initial_count == A0Oracle::kCandidateCount) {
                    std::vector<unsigned char> seen(
                        A0Oracle::kCandidateCount, 0);
                    a0_candidate_blocks.resize(A0Oracle::kCandidateCount);
                    for (int candidate_id : first_full) {
                        const bool in_range = candidate_id >= 0 &&
                            candidate_id < A0Oracle::kCandidateCount;
                        if (!in_range || seen[static_cast<std::size_t>(
                                             candidate_id)] != 0) {
                            a0_candidate_blocks.clear();
                            break;
                        }
                        seen[static_cast<std::size_t>(candidate_id)] = 1;
                        const auto& candidate = candidates[
                            static_cast<std::size_t>(candidate_id)]
                                                    .restart.candidate;
                        if (candidate.size() != static_cast<std::size_t>(n) ||
                            candidate.empty() ||
                            static_cast<int>(candidate.front().size()) <
                                stages.front()) {
                            a0_candidate_blocks.clear();
                            break;
                        }
                        a0_candidate_blocks[static_cast<std::size_t>(
                            candidate_id)] = AnnealExec::committed_prefix(
                                candidate, static_cast<int>(block_len));
                    }
                    // Stage receipt: separates membership / order / content
                    // so a pool-regeneration mismatch (5/192 under load) can
                    // be bisected from logs without rerunning the campaign.
                    const A0Oracle::IdSequenceDigests a0_stage_ids =
                        A0Oracle::digest_id_sequence(first_full);
                    std::fprintf(
                        stderr,
                        "[A0_STAGE] t=%d full_n=%zu ids_seq=%016llx "
                        "ids_set=%016llx rows=%016llx pool_n=%zu\n",
                        boundary_system_timestep, first_full.size(),
                        static_cast<unsigned long long>(a0_stage_ids.sequence),
                        static_cast<unsigned long long>(a0_stage_ids.members),
                        static_cast<unsigned long long>(
                            A0Oracle::digest_candidate_rows(
                                a0_candidate_blocks)),
                        a0_candidate_blocks.size());
                } else if (a0_target) {
                    // Fail-reason receipt: a silent incomplete pool is the
                    // load-failure mode the campaign must see in its logs.
                    std::fprintf(
                        stderr,
                        "[A0_STAGE] t=%d incomplete=1 init_n=%d full_n=%zu\n",
                        boundary_system_timestep, initial_count,
                        first_full.size());
                }
                const bool first_is_final = stages.size() == 1;
                std::vector<ParallelCandidate> first_results;
                if (first_batch_complete && first_is_final) {
                    auto first_evaluation =
                        evaluate_stage(first_full, stages.front());
                    first_results = std::move(first_evaluation.first);
                    const int evaluated = static_cast<int>(std::count_if(
                        first_results.begin(), first_results.end(),
                        [](const ParallelCandidate& result) {
                            return result.restart.full;
                        }));
                    first_batch_complete =
                        AnnealExec::progressive_batch_complete(
                            static_cast<int>(first_full.size()), evaluated);
                }
                int first_published = 0;
                std::vector<int> active;
                if (!first_batch_complete) {
                    progressive_deadline_stop = true;
                    first_full.clear();
                    first_results.clear();
                } else if (first_is_final) {
                    first_published = publish_stage(
                        first_results, stages.front(),
                        /*final_stage=*/true);
                } else {
                    active = first_full;
                }
                if (first_is_final) {
                    progressive_pruned += initial_count - first_published;
                }

                bool final_published = first_is_final && first_published > 0;
                for (std::size_t stage_index = 1;
                     stage_index < stages.size() && !active.empty();
                     ++stage_index) {
                    const int stage_limit =
                        AnnealExec::progressive_candidate_limit(
                            static_cast<int>(stage_index),
                            static_cast<int>(stages.size()),
                            static_cast<int>(active.size()));
                    if (stage_limit < static_cast<int>(active.size())) {
                        progressive_pruned +=
                            static_cast<int>(active.size()) - stage_limit;
                        std::vector<int> ranked = dense_prefix_survivors(
                            active, stage_limit);
                        if (static_cast<int>(ranked.size()) == stage_limit) {
                            progressive_prefix_rank_pruned +=
                                static_cast<int>(active.size()) - stage_limit;
                            active = std::move(ranked);
                        } else {
                            active.resize(
                                static_cast<std::size_t>(stage_limit));
                        }
                    }
                    if (std::chrono::steady_clock::now() >= search_deadline) {
                        progressive_deadline_stop = true;
                        active.clear();
                        break;
                    }
                    const int stage_steps = stages[stage_index];
                    const std::size_t before = active.size();
                    auto extension = extend_stage(active, stage_steps);
                    std::vector<int> completed = std::move(extension.first);
                    if (!AnnealExec::progressive_batch_complete(
                            static_cast<int>(before),
                            static_cast<int>(completed.size()))) {
                        progressive_deadline_stop = true;
                        active.clear();
                        break;
                    }
                    active = std::move(completed);
                    const bool final_stage =
                        stage_index + 1 == stages.size();
                    if (!final_stage) continue;
                    auto evaluation =
                        evaluate_stage(active, stage_steps);
                    const int evaluated = static_cast<int>(std::count_if(
                        evaluation.first.begin(), evaluation.first.end(),
                        [](const ParallelCandidate& result) {
                            return result.restart.full;
                        }));
                    if (!AnnealExec::progressive_batch_complete(
                            static_cast<int>(active.size()), evaluated)) {
                        progressive_deadline_stop = true;
                        active.clear();
                        break;
                    }
                    final_published = publish_stage(
                        evaluation.first, stage_steps,
                        /*final_stage=*/true) > 0;
                }
                static_cast<void>(final_published);
            }
            par_times = AnnealExec::summarize_parallel_times(
                worker_samples, par_wall_us);
            par_unique = AnnealExec::unique_hash_count(hashes);
            par_objective_unique =
                AnnealExec::unique_hash_count(objective_hashes);
            total_replay_us += par_replay_us;
        } else if (par) {
            // Independent best-of-K, not a parallelized Metropolis chain:
            // every candidate perturbs the SAME incumbent. Candidate r owns a
            // fixed seed and reduction stays index-ordered, so threads=1 and
            // threads=N generate and select the identical candidate set.
            const auto seal_t0 = std::chrono::steady_clock::now();
            DPFork::seal_traj_dists(trajLNS);
            DPFork::seal_heuristics(trajLNS);
            par_seal_us =
                std::chrono::duration_cast<std::chrono::microseconds>(
                    std::chrono::steady_clock::now() - seal_t0).count();

            const auto proposal_t0 = std::chrono::steady_clock::now();
            const std::vector<int> base_ranking =
                AnnealExec::stuck_ranking(stuck);
            std::vector<std::vector<double>> proposals(
                static_cast<std::size_t>(iters));
            std::vector<std::vector<int>> portal_selections(
                static_cast<std::size_t>(iters));
            for (int it = 0; it < iters; ++it) {
                const std::uint32_t seed =
                    Restarts::seed_for(episode_index, it) ^ 0xAE100000u;
                std::mt19937 rng(seed);
                std::vector<int> proposal_perm = inc_perm;
                if (!(route_catalog_active &&
                      AnnealExec::portal_route_only_candidate(it))) {
                    proposal_perm = AnnealExec::targeted_perturb(
                        inc_perm, base_ranking,
                        Restarts::sa_swap_count(static_cast<std::size_t>(n)),
                        rng);
                }
                if (anneal_strategy == AnytimeStrategy::kPortalPhase) {
                    if (route_catalog_active) {
                        portal_selections[static_cast<std::size_t>(it)] =
                            select_portal_candidate(it, seed);
                    } else {
                        proposal_perm = AnnealExec::portal_phase_perm(
                            proposal_perm, portal_approaches, seed);
                    }
                }
                proposals[static_cast<std::size_t>(it)] =
                    Restarts::apply_perm(post_setup_priority, proposal_perm);
            }
            par_proposal_us =
                std::chrono::duration_cast<std::chrono::microseconds>(
                    std::chrono::steady_clock::now() - proposal_t0).count();

            std::vector<ParallelCandidate> results(
                static_cast<std::size_t>(iters));
            const std::vector<std::vector<int>> shards =
                AnnealExec::strided_shards(iters, n_threads);
            std::vector<long long> worker_us(shards.size(), 0);

            auto worker = [&](int tid) {
                const auto worker_t0 = std::chrono::steady_clock::now();
                RolloutCtx ctx;
                for (int it : shards[static_cast<std::size_t>(tid)]) {
                    ParallelCandidate& result =
                        results[static_cast<std::size_t>(it)];
                    result.route_only = route_catalog_active &&
                        AnnealExec::portal_route_only_candidate(it);
                    std::vector<double> lp =
                        proposals[static_cast<std::size_t>(it)];
                    const std::uint32_t seed =
                        Restarts::seed_for(episode_index, it) ^ 0xAE100000u;
                    const auto rollout_t0 = std::chrono::steady_clock::now();
                    result.restart = run_one_restart(
                        ctx, env, num_steps, block_len, episode_deadline,
                        post_setup_decided, original_states,
                        original_timestep, h_start, lp,
                        deterministic_tiebreak_source(seed),
                        task_chain_snapshot, route_catalog,
                        route_catalog_active
                            ? &portal_selections[static_cast<std::size_t>(it)]
                            : nullptr,
                        a0_fixed_work);
                    if (route_catalog_active) {
                        result.portal_selection =
                            portal_selections[static_cast<std::size_t>(it)];
                    }
                    result.rollout_us =
                        std::chrono::duration_cast<std::chrono::microseconds>(
                            std::chrono::steady_clock::now() - rollout_t0)
                            .count();
                    if (!result.restart.full) continue;

                    const auto feasibility_t0 =
                        std::chrono::steady_clock::now();
                    result.feasible = Refine::cells_conflict_free(
                        replay_cells(result.restart.candidate));
                    result.feasibility_us =
                        std::chrono::duration_cast<std::chrono::microseconds>(
                            std::chrono::steady_clock::now() - feasibility_t0)
                            .count();
                    if (!result.feasible) continue;

                    result.value = evaluate(
                        result.restart.candidate, nullptr,
                        &result.replay_us, nullptr);
                    result.block_hash = AnnealExec::candidate_block_hash(
                        result.restart.candidate);
                }
                worker_us[static_cast<std::size_t>(tid)] =
                    std::chrono::duration_cast<std::chrono::microseconds>(
                        std::chrono::steady_clock::now() - worker_t0).count();
            };

            const auto wall_t0 = std::chrono::steady_clock::now();
            std::vector<std::thread> pool;
            pool.reserve(shards.size() > 0 ? shards.size() - 1 : 0);
            for (std::size_t tid = 1; tid < shards.size(); ++tid)
                pool.emplace_back(worker, static_cast<int>(tid));
            worker(0);
            for (std::thread& thread : pool) thread.join();
            par_wall_us =
                std::chrono::duration_cast<std::chrono::microseconds>(
                    std::chrono::steady_clock::now() - wall_t0).count();
            par_times = AnnealExec::summarize_parallel_times(
                worker_us, par_wall_us);
            iters_run = iters;

            std::vector<std::uint64_t> hashes;
            std::vector<std::uint64_t> objective_hashes;
            hashes.reserve(static_cast<std::size_t>(iters));
            objective_hashes.reserve(static_cast<std::size_t>(iters));
            for (ParallelCandidate& result : results) {
                par_rollout_us += result.rollout_us;
                par_feasibility_us += result.feasibility_us;
                par_replay_us += result.replay_us;
                if (!result.restart.full) continue;
                ++par_full;
                ++total_proposals;
                if (!result.feasible) {
                    ++total_infeasible;
                    continue;
                }
                ++par_feasible;
                hashes.push_back(result.block_hash);
                objective_hashes.push_back(
                    AnnealExec::anytime_value_hash(result.value));
                if (route_catalog_active &&
                    PortalRoutes::selection_diff_count(
                        result.portal_selection,
                        portal_snapshot.base_selection) == 0) {
                    continue;
                }
                candidate_values.push_back(result.value);
                candidate_blocks.push_back(
                    std::move(result.restart.candidate));
                candidate_portal_selections.push_back(
                    std::move(result.portal_selection));
                candidate_route_only.push_back(
                    static_cast<unsigned char>(result.route_only));
                candidate_counterfactual_prefixes.push_back({});
                candidate_changed_route_agents.push_back(-1);
                candidate_counterfactual_valid.push_back(0);
            }
            par_unique = AnnealExec::unique_hash_count(hashes);
            par_objective_unique =
                AnnealExec::unique_hash_count(objective_hashes);
            total_replay_us += par_replay_us;
        } else {
            // Original dependency-carrying SA path. It stays sequential because
            // iteration i proposes from the accepted state of iteration i-1.
            RolloutCtx ctx;
            for (int it = 0; it < iters; it++) {
                const long long remaining_ms =
                    std::chrono::duration_cast<std::chrono::milliseconds>(
                        episode_deadline - std::chrono::steady_clock::now())
                        .count();
                if (remaining_ms <= Restarts::margin_ms(remaining_ms)) break;
                iters_run++;

                const std::uint32_t seed =
                    Restarts::seed_for(episode_index, it) ^ 0xAE100000u;
                std::mt19937 rng(seed);
                std::vector<int> prop_perm = inc_perm;
                if (!(route_catalog_active &&
                      AnnealExec::portal_route_only_candidate(it))) {
                    prop_perm = AnnealExec::targeted_perturb(
                        inc_perm, AnnealExec::stuck_ranking(stuck),
                        Restarts::sa_swap_count(static_cast<std::size_t>(n)),
                        rng);
                }
                if (anneal_strategy == AnytimeStrategy::kPortalPhase) {
                    if (!route_catalog_active) {
                        prop_perm = AnnealExec::portal_phase_perm(
                            prop_perm, portal_approaches, seed);
                    }
                }
                const std::vector<int> portal_selection = route_catalog_active
                    ? select_portal_candidate(it, seed)
                    : std::vector<int>();
                std::vector<double> lp =
                    Restarts::apply_perm(post_setup_priority, prop_perm);
                RestartResult rr = run_one_restart(
                    ctx, env, num_steps, block_len, episode_deadline,
                    post_setup_decided, original_states, original_timestep,
                    h_start, lp,
                    deterministic_tiebreak_source(seed),
                    task_chain_snapshot, route_catalog,
                    route_catalog_active ? &portal_selection : nullptr,
                    a0_fixed_work);
                if (!rr.full) break;
                total_proposals++;
                if (!Refine::cells_conflict_free(replay_cells(rr.candidate))) {
                    total_infeasible++;
                    continue;
                }
                std::vector<long long> cand_stuck;
                long long candidate_replay_us = 0;
                const AnnealExec::AnytimeValue cand_value = evaluate(
                    rr.candidate, &cand_stuck, &candidate_replay_us,
                    nullptr);
                total_replay_us += candidate_replay_us;
                bool candidate_search_preview_valid = false;
                const long long e_cand = search_prefix_energy(
                    rr.candidate, cand_value,
                    &candidate_search_preview_valid);
                if (!route_catalog_active ||
                    PortalRoutes::selection_diff_count(
                        portal_selection,
                        portal_snapshot.base_selection) > 0) {
                    candidate_values.push_back(cand_value);
                    candidate_blocks.push_back(rr.candidate);
                    candidate_portal_selections.push_back(portal_selection);
                    // The sequential SA chain inherits the previously
                    // accepted priority permutation, so an even iteration is
                    // not an isolated route-only counterfactual. Deferred
                    // leases require the independent parallel candidate rail.
                    candidate_route_only.push_back(0);
                    candidate_counterfactual_prefixes.push_back({});
                    candidate_changed_route_agents.push_back(-1);
                    candidate_counterfactual_valid.push_back(0);
                }
                if (candidate_search_preview_valid && Restarts::sa_accept(
                        e_cand, e_inc,
                        Restarts::sa_temperature(sa_t0, it),
                        Restarts::u01(rng))) {
                    e_inc = e_cand;
                    inc_perm = std::move(prop_perm);
                    stuck = std::move(cand_stuck);
                    total_accepted++;
                }
            }
        }
        total_walk_gain += e_inc - e_first;

        const std::vector<std::vector<Action>> base_actions = actions;
        const auto executor_snapshot =
            ExecutorCausal::executor_snapshot_mailbox().latest();
        const A0BoundaryDigest a0_boundary_digest =
            (a0_target || a0_fixed_work)
            ? a0_snapshot_digest(
                  env, original_states, post_setup_decided,
                  post_setup_priority, executor_snapshot.get())
            : A0BoundaryDigest{};
        std::uint64_t executor_generation = 0;
        int executor_timestep = -1;
        int best_index = -1;
        bool a0_injected = false;
        int deferred_index = -1;
        int deferred_proposals = 0;
        long long deferred_service_gain = 0;
        AnnealExec::AnytimeValue selected_value = base_value;
        ExecutorCausal::PreviewReceipt executor_base_receipt;
        ExecutorCausal::PreviewReceipt executor_selected_receipt;
        AnnealExec::DensePrefixValue executor_base_dense_value;
        bool executor_prefix_preview_valid = false;
        std::vector<ExecutorCausal::PreviewReceipt> executor_receipts;
        std::vector<AnnealExec::DensePrefixValue> executor_dense_values;
        std::vector<ExecutorCausal::PreviewReceipt>
            executor_deferred_receipts;
        std::vector<ExecutorCausal::PreviewReceipt>
            executor_counterfactual_receipts;
        std::vector<ExecutorCausal::RoutePotentialReceipt>
            executor_route_potentials;
        int executor_prefix_changed_candidates = 0;
        int executor_route_reached_candidates = 0;
        int executor_counterfactual_candidates = 0;
        int executor_counterfactual_changed_candidates = 0;
        int executor_candidate_route_progress_candidates = 0;
        int executor_candidate_portal_reached_candidates = 0;
        int executor_candidate_service_improved_candidates = 0;
        int executor_paired_nonworse_candidates = 0;

        auto to_executor_codes = [&](
                const std::vector<std::vector<Action>>& block,
                int max_steps) {
            std::vector<std::vector<int>> codes(block.size());
            for (std::size_t agent = 0; agent < block.size(); ++agent) {
                const std::size_t steps = std::min(
                    block[agent].size(),
                    static_cast<std::size_t>(std::max(0, max_steps)));
                codes[agent].reserve(steps);
                for (std::size_t step = 0; step < steps; ++step) {
                    codes[agent].push_back(
                        static_cast<int>(block[agent][step]));
                }
            }
            return codes;
        };

        if (executor_snapshot != nullptr &&
            executor_snapshot->system_timestep >= boundary_system_timestep) {
            executor_generation = executor_snapshot->generation;
            executor_timestep = executor_snapshot->system_timestep;
            // The mailbox was published when the in-flight communication
            // window was installed.  `original_states` is the planner's
            // predicted next-install boundary.  Replaying the published
            // staged queue here would consume the entire four-step preview
            // before any newly proposed action can arrive.
            const auto& boundary_task_chains = task_chains;
            const ExecutorStage::KernelInput boundary_input =
                next_install_executor_input(
                    *executor_snapshot, original_states);
            ExecutorStage::KernelInput base_prefix_input = boundary_input;
            base_prefix_input.plan_action_codes =
                to_executor_codes(base_actions, commit_steps);
            const ExecutorStage::KernelResult base_prefix_preview =
                ExecutorStage::stage_plan(std::move(base_prefix_input));

            if (base_prefix_preview.valid) {
                executor_prefix_preview_valid = true;
                executor_base_receipt = ExecutorCausal::milestone_receipt(
                    base_prefix_preview.executed_locations,
                    boundary_task_chains, 0);
                executor_base_dense_value = dense_executor_value(
                    base_prefix_preview, 0);
                executor_receipts.reserve(candidate_blocks.size());
                executor_dense_values.reserve(candidate_blocks.size());
                executor_deferred_receipts.reserve(candidate_blocks.size());
                executor_counterfactual_receipts.reserve(
                    candidate_blocks.size());
                executor_route_potentials.reserve(candidate_blocks.size());
                for (std::size_t index = 0;
                     index < candidate_blocks.size(); ++index) {
                    const auto& candidate = candidate_blocks[index];
                    ExecutorStage::KernelInput candidate_prefix_input =
                        boundary_input;
                    candidate_prefix_input.plan_action_codes =
                        to_executor_codes(candidate, commit_steps);
                    const ExecutorStage::KernelResult candidate_prefix =
                        ExecutorStage::stage_plan(
                            std::move(candidate_prefix_input));
                    const int changed = candidate_prefix.valid
                        ? ExecutorCausal::changed_reachable_actions(
                              base_prefix_preview.staged_action_codes,
                              candidate_prefix.staged_action_codes)
                        : 0;
                    const ExecutorCausal::PreviewReceipt receipt =
                        candidate_prefix.valid
                            ? ExecutorCausal::milestone_receipt(
                                  candidate_prefix.executed_locations,
                                  boundary_task_chains, changed)
                            : ExecutorCausal::PreviewReceipt{};
                    executor_dense_values.push_back(
                        dense_executor_value(candidate_prefix, changed));
                    if (receipt.changed_reachable_actions > 0) {
                        ++executor_prefix_changed_candidates;
                    }

                    ExecutorCausal::PreviewReceipt deferred_receipt;
                    ExecutorCausal::PreviewReceipt counterfactual_receipt;
                    ExecutorCausal::RoutePotentialReceipt route_potential;
                    const bool has_counterfactual =
                        index < candidate_route_only.size() &&
                        candidate_route_only[index] != 0 &&
                        index < candidate_counterfactual_prefixes.size() &&
                        index < candidate_changed_route_agents.size() &&
                        index < candidate_portal_selections.size() &&
                        index < candidate_counterfactual_valid.size() &&
                        candidate_counterfactual_valid[index] != 0;
                    if (candidate_prefix.valid && has_counterfactual) {
                        const auto& counterfactual_block =
                            candidate_counterfactual_prefixes[index];
                        const int available_steps =
                            candidate.empty() || counterfactual_block.empty()
                                ? 0
                                : static_cast<int>(std::min(
                                      candidate.front().size(),
                                      counterfactual_block.front().size()));
                        const int service_eval_steps =
                            AnnealExec::executor_service_eval_steps(
                                commit_steps, final_steps, available_steps);
                        ExecutorStage::KernelInput deferred_candidate_input =
                            boundary_input;
                        deferred_candidate_input.window_steps =
                            service_eval_steps;
                        deferred_candidate_input.plan_action_codes =
                            to_executor_codes(candidate, service_eval_steps);
                        const ExecutorStage::KernelResult deferred_candidate =
                            ExecutorStage::stage_plan(
                                std::move(deferred_candidate_input));
                        ExecutorStage::KernelInput counterfactual_input =
                            boundary_input;
                        counterfactual_input.window_steps = service_eval_steps;
                        counterfactual_input.plan_action_codes =
                            to_executor_codes(
                                counterfactual_block, service_eval_steps);
                        const ExecutorStage::KernelResult counterfactual =
                            ExecutorStage::stage_plan(
                                std::move(counterfactual_input));
                        if (deferred_candidate.valid && counterfactual.valid) {
                            ++executor_counterfactual_candidates;
                            const int deferred_changed =
                                ExecutorCausal::changed_reachable_actions(
                                    counterfactual.staged_action_codes,
                                    deferred_candidate.staged_action_codes);
                            deferred_receipt =
                                ExecutorCausal::milestone_receipt(
                                    deferred_candidate.executed_locations,
                                    boundary_task_chains, deferred_changed);
                            counterfactual_receipt =
                                ExecutorCausal::milestone_receipt(
                                    counterfactual.executed_locations,
                                    boundary_task_chains, 0);
                            const PortalRoutes::Route* route =
                                PortalRoutes::selected_route(
                                    *route_catalog,
                                    candidate_portal_selections[index],
                                    candidate_changed_route_agents[index]);
                            if (route != nullptr) {
                                route_potential =
                                    ExecutorCausal::route_potential_receipt(
                                        deferred_candidate, counterfactual,
                                        route->cells,
                                        route->selected_portal,
                                        candidate_changed_route_agents[index],
                                        boundary_task_chains);
                            }
                        }
                    }
                    if (route_potential.valid &&
                        route_potential.changed_reachable_actions > 0) {
                        ++executor_counterfactual_changed_candidates;
                    }
                    if (route_potential.valid &&
                        route_potential.candidate_progress > 0) {
                        ++executor_candidate_route_progress_candidates;
                    }
                    if (route_potential.valid &&
                        route_potential.candidate_portal_reached) {
                        ++executor_candidate_portal_reached_candidates;
                    }
                    if (ExecutorCausal::paired_service_completion_better(
                            route_potential)) {
                        ++executor_candidate_service_improved_candidates;
                    }
                    if (route_potential.valid &&
                        route_potential.changed_reachable_actions > 0) {
                        ++executor_route_reached_candidates;
                    }
                    if (route_potential.valid &&
                        !ExecutorCausal::milestone_better(
                            counterfactual_receipt.value,
                            deferred_receipt.value)) {
                        ++executor_paired_nonworse_candidates;
                    }
                    executor_receipts.push_back(receipt);
                    executor_deferred_receipts.push_back(deferred_receipt);
                    executor_counterfactual_receipts.push_back(
                        counterfactual_receipt);
                    executor_route_potentials.push_back(route_potential);
                }
                best_index = admission_rank_mode !=
                        AnnealExec::AdmissionRankMode::kP90
                    ? AnnealExec::select_dense_prefix_candidate(
                          executor_base_dense_value, executor_dense_values,
                          admission_rank_mode)
                    : ExecutorCausal::select_preview_candidate(
                          executor_base_receipt, executor_receipts);
            }
        }
        if (a0_target) {
            a0_production_selected_index = best_index;
            a0_current_production_prefix = actions;
            if (best_index >= 0) {
                const std::size_t selected =
                    static_cast<std::size_t>(best_index);
                if (selected < candidate_blocks.size()) {
                    a0_current_production_prefix =
                        AnnealExec::executor_admitted_block(
                            candidate_blocks[selected], base_actions,
                            commit_steps);
                } else {
                    a0_current_production_prefix.clear();
                }
            }
        }
        if (a0_suppress_production_adoption) best_index = -1;
        executor_selected_receipt = executor_base_receipt;
        if (best_index >= 0) {
            const std::size_t selected = static_cast<std::size_t>(best_index);
            actions = AnnealExec::executor_admitted_block(
                candidate_blocks[selected], base_actions, commit_steps);
            long long selected_replay_us = 0;
            selected_value = evaluate(
                actions, nullptr, &selected_replay_us, nullptr);
            total_replay_us += selected_replay_us;
            executor_selected_receipt = executor_receipts[selected];
            if (route_catalog_active &&
                selected < candidate_portal_selections.size() &&
                ExecutorCausal::opens_portal_commitment(
                    ExecutorCausal::AdoptionKind::kDirectActionWriteback)) {
                persist_portal_selection(
                    *route_catalog, candidate_portal_selections[selected]);
            }
            ++total_writebacks;
        } else if (route_catalog_active &&
                   !a0_suppress_production_adoption) {
            const PortalRoutes::DoorCapacityValue deferred_base_door =
                PortalRoutes::evaluate_door_capacity(
                    portal_snapshot.door_load, *route_catalog,
                    portal_snapshot.base_selection);
            ExecutorCausal::RoutePotentialReceipt deferred_best_route;
            PortalRoutes::DoorCapacityValue deferred_best_door;
            long long deferred_best_service_gain = 0;
            for (std::size_t index = 0;
                 index < candidate_values.size(); ++index) {
                if (index >= candidate_route_only.size() ||
                    candidate_route_only[index] == 0 ||
                    index >= candidate_portal_selections.size() ||
                    index >= executor_receipts.size() ||
                    index >= executor_deferred_receipts.size() ||
                    index >= executor_counterfactual_receipts.size() ||
                    index >= executor_route_potentials.size() ||
                    index >= candidate_changed_route_agents.size() ||
                    index >= candidate_counterfactual_valid.size() ||
                    candidate_counterfactual_valid[index] == 0) {
                    continue;
                }
                const int route_changes = deferred_route_change_count(
                    *route_catalog, candidate_portal_selections[index],
                    portal_snapshot.base_selection);
                const PortalRoutes::DoorCapacityValue candidate_door =
                    PortalRoutes::evaluate_door_capacity(
                        portal_snapshot.door_load, *route_catalog,
                        candidate_portal_selections[index]);
                const int changed_agent =
                    candidate_changed_route_agents[index];
                const PortalRoutes::Route* candidate_route =
                    PortalRoutes::selected_route(
                        *route_catalog,
                        candidate_portal_selections[index], changed_agent);
                const auto base_approach = std::find_if(
                    portal_snapshot.guide_approaches.begin(),
                    portal_snapshot.guide_approaches.end(),
                    [&](const AnnealExec::PortalApproach& approach) {
                        return approach.agent == changed_agent;
                    });
                const int candidate_route_steps = candidate_route == nullptr
                    ? -1
                    : PortalRoutes::route_steps_to_portal(*candidate_route);
                const int incumbent_route_steps =
                    base_approach == portal_snapshot.guide_approaches.end()
                    ? -1 : base_approach->distance;
                const bool door_congestion_non_worse =
                    PortalRoutes::door_capacity_not_worse(
                        candidate_door, deferred_base_door);
                if (!ExecutorCausal::deferred_candidate_admissible(
                        executor_base_receipt,
                        executor_receipts[index],
                        executor_base_receipt,
                        executor_route_potentials[index], route_changes,
                        door_congestion_non_worse)) {
                    continue;
                }
                const long long candidate_service_gain =
                    PortalRoutes::estimated_door_service_time(
                        deferred_base_door, incumbent_route_steps) -
                    PortalRoutes::estimated_door_service_time(
                        candidate_door, candidate_route_steps);
                const bool first = deferred_index < 0;
                bool candidate_better = first;
                if (!first &&
                    ExecutorCausal::service_completion_receipt_better(
                        executor_route_potentials[index],
                        deferred_best_route)) {
                    candidate_better = true;
                } else if (!first &&
                           ExecutorCausal::service_completion_receipt_equal(
                               executor_route_potentials[index],
                               deferred_best_route)) {
                    if (candidate_service_gain > deferred_best_service_gain) {
                        candidate_better = true;
                    } else if (candidate_service_gain ==
                               deferred_best_service_gain) {
                        if (PortalRoutes::door_capacity_better(
                                candidate_door, deferred_best_door)) {
                            candidate_better = true;
                        } else if (PortalRoutes::door_capacity_equal(
                                       candidate_door,
                                       deferred_best_door) &&
                                   ExecutorCausal::route_potential_better(
                                       executor_route_potentials[index],
                                       deferred_best_route)) {
                            candidate_better = true;
                        }
                    }
                }
                if (!candidate_better) continue;
                deferred_best_route = executor_route_potentials[index];
                deferred_best_door = candidate_door;
                deferred_best_service_gain = candidate_service_gain;
                deferred_index = static_cast<int>(index);
            }
            if (deferred_index >= 0) {
                const std::size_t selected =
                    static_cast<std::size_t>(deferred_index);
                const int changed_agent =
                    candidate_changed_route_agents[selected];
                const int maximum_delay_ticks =
                    changed_agent >= 0 &&
                    changed_agent < static_cast<int>(original_states.size())
                        ? original_states[static_cast<std::size_t>(
                              changed_agent)].delay.maxDelay
                        : 0;
                const int lease_safety_margin_ticks =
                    ExecutorCausal::service_delay_safety_margin_ticks(
                        commit_ticks, maximum_delay_ticks);
                const int lease_horizon_cap_ticks =
                    ExecutorCausal::service_eval_horizon_cap_ticks(
                        final_steps, M, lease_safety_margin_ticks);
                if (ExecutorCausal::opens_portal_commitment(
                        ExecutorCausal::AdoptionKind::kPairedDeferredRoute)) {
                    deferred_proposals = persist_deferred_portal_selection(
                        *route_catalog,
                        candidate_portal_selections[selected],
                        portal_snapshot.base_selection,
                        executor_generation,
                        boundary_system_timestep,
                        executor_route_potentials[selected]
                            .candidate_service_completion_step,
                        M, lease_safety_margin_ticks,
                        lease_horizon_cap_ticks);
                }
                if (deferred_proposals == 0) deferred_index = -1;
                if (deferred_index >= 0) {
                    deferred_service_gain = deferred_best_service_gain;
                }
            }
        }
        if (a0_requested && !a0_target && executor_snapshot != nullptr) {
            ExecutorStage::KernelInput replay_input =
                next_install_executor_input(
                    *executor_snapshot, original_states);
            if (a0_config.mode == A0Oracle::Mode::kRecord) {
                replay_input.plan_action_codes =
                    to_executor_codes(actions, commit_steps);
                const ExecutorStage::KernelResult staged =
                    ExecutorStage::stage_plan(std::move(replay_input));
                if (staged.valid) {
                    auto admitted_input = actions;
                    apply_a0_pretarget_replay_or_record(
                        env, admitted_input);
                }
            } else if (a0_config.mode == A0Oracle::Mode::kInject) {
                std::vector<std::vector<Action>> replay_actions;
                apply_a0_pretarget_replay_or_record(
                    env, replay_actions);
                A0ReplayState& replay = a0_replay_state();
                if (!replay.failed) {
                    replay_input.plan_action_codes =
                        to_executor_codes(replay_actions, commit_steps);
                    const ExecutorStage::KernelResult staged =
                        ExecutorStage::stage_plan(std::move(replay_input));
                    replay.stage_mismatches += staged.valid ? 0 : 1;
                    if (staged.valid) actions = std::move(replay_actions);
                }
            }
        }
        if (a0_target && a0_config.mode == A0Oracle::Mode::kRecord) {
            const bool boundary_ready = executor_snapshot != nullptr;
            emit_a0_manifest(
                a0_config, a0_boundary_digest, post_setup_priority,
                a0_candidate_blocks, actions,
                boundary_ready);
            if (boundary_ready &&
                a0_candidate_blocks.size() == A0Oracle::kCandidateCount) {
                outcome_tracker = make_a0_outcome_tracker(
                    a0_config, env, post_setup_priority);
            }
        }
        if (a0_target && a0_config.mode == A0Oracle::Mode::kInject) {
            const auto decoded_candidate = A0Oracle::decode_action_block(
                a0_config.candidate_prefix_encoded);
            std::vector<std::vector<Action>> encoded_candidate;
            const bool encoded_candidate_available =
                decoded_candidate.has_value() &&
                assign_a0_actions(
                    *decoded_candidate, n, encoded_candidate) &&
                std::all_of(
                    encoded_candidate.begin(), encoded_candidate.end(),
                    [&](const auto& row) {
                        return row.size() == block_len;
                    });
            const std::uint64_t encoded_candidate_digest =
                encoded_candidate_available
                ? A0Oracle::digest_action_block(encoded_candidate)
                : 0;
            const std::vector<std::vector<Action>>* current_candidate = nullptr;
            if (a0_config.candidate_id >= 0 &&
                a0_config.candidate_id < A0Oracle::kCandidateCount &&
                a0_candidate_blocks.size() == A0Oracle::kCandidateCount) {
                current_candidate = &a0_candidate_blocks[
                    static_cast<std::size_t>(a0_config.candidate_id)];
            } else if (a0_config.candidate_id ==
                           A0Oracle::kProductionCandidateId &&
                       !a0_current_production_prefix.empty()) {
                current_candidate = &a0_current_production_prefix;
            }
            const bool current_candidate_available =
                current_candidate != nullptr &&
                current_candidate->size() == static_cast<std::size_t>(n) &&
                std::all_of(
                    current_candidate->begin(), current_candidate->end(),
                    [&](const auto& row) {
                        return row.size() == block_len;
                    });
            const std::uint64_t current_candidate_digest =
                current_candidate_available
                ? A0Oracle::digest_action_block(*current_candidate)
                : 0;
            const bool candidate_byte_match =
                encoded_candidate_available && current_candidate_available &&
                encoded_candidate == *current_candidate;
            const bool replay_ready = a0_pretarget_replay_ready(a0_config);
            const bool pool_ready =
                a0_candidate_blocks.size() == A0Oracle::kCandidateCount;
            const A0Oracle::MatchInput match{
                boundary_system_timestep, a0_room,
                replay_ready && pool_ready
                    ? A0Oracle::kCandidateCount : 0,
                a0_boundary_digest.combined, current_candidate_digest};
            const bool digest_match = candidate_byte_match &&
                encoded_candidate_digest ==
                    a0_config.expected_candidate_digest &&
                A0Oracle::can_inject(a0_config, match);
            bool stage_valid = false;
            int raw_changed_actions = 0;
            if (digest_match && executor_snapshot != nullptr) {
                ExecutorStage::KernelInput input =
                    next_install_executor_input(
                        *executor_snapshot, original_states);
                input.plan_action_codes =
                    to_executor_codes(encoded_candidate, commit_steps);
                const ExecutorStage::KernelResult preview =
                    ExecutorStage::stage_plan(std::move(input));
                const auto admitted = AnnealExec::executor_admitted_block(
                    encoded_candidate, base_actions, commit_steps);
                const auto expected = AnnealExec::committed_prefix(
                    encoded_candidate, commit_steps);
                stage_valid = preview.valid && admitted == expected;
                if (stage_valid) {
                    raw_changed_actions =
                        ExecutorCausal::changed_reachable_actions(
                            to_executor_codes(actions, commit_steps),
                            to_executor_codes(admitted, commit_steps));
                    actions = admitted;
                    executor_selected_receipt =
                        ExecutorCausal::milestone_receipt(
                            preview.executed_locations, task_chains,
                            raw_changed_actions);
                    a0_injected = true;
                    outcome_tracker = make_a0_outcome_tracker(
                        a0_config, env, post_setup_priority);
                }
            }
            const char* status = a0_injected
                ? "accepted"
                : (!encoded_candidate_available
                    ? "invalid_prefix"
                    : (!current_candidate_available
                        ? "current_pool_incomplete"
                    : (!replay_ready
                        ? "replay_mismatch"
                        : (!digest_match ? "digest_mismatch"
                                         : "stage_invalid"))));
            const A0ReplayState& replay = a0_replay_state();
            std::fprintf(
                stderr,
                "[A0_INJECT] target=%d candidate=%d trial=%d "
                "future_seed=%016llx status=%s "
                "snapshot=%016llx expected_snapshot=%016llx "
                "physical=%016llx states=%016llx tasks=%016llx "
                "assignment=%016llx planner=%016llx executor=%016llx "
                "current_candidate=%016llx encoded_candidate=%016llx "
                "expected_candidate=%016llx candidate_bytes=%d "
                "production_selected=%d "
                "replay=%d/%zu replay_stage_mismatch=%d "
                "prefix_changed=%d production_suppressed=%d\n",
                a0_config.target_timestep, a0_config.candidate_id,
                a0_config.trial_id,
                static_cast<unsigned long long>(a0_config.future_seed),
                status,
                static_cast<unsigned long long>(a0_boundary_digest.combined),
                static_cast<unsigned long long>(
                    a0_config.expected_snapshot_digest),
                static_cast<unsigned long long>(a0_boundary_digest.physical),
                static_cast<unsigned long long>(a0_boundary_digest.states),
                static_cast<unsigned long long>(a0_boundary_digest.tasks),
                static_cast<unsigned long long>(
                    a0_boundary_digest.assignment),
                static_cast<unsigned long long>(a0_boundary_digest.planner),
                static_cast<unsigned long long>(a0_boundary_digest.executor),
                static_cast<unsigned long long>(current_candidate_digest),
                static_cast<unsigned long long>(encoded_candidate_digest),
                static_cast<unsigned long long>(
                    a0_config.expected_candidate_digest),
                static_cast<int>(candidate_byte_match),
                a0_production_selected_index,
                replay.applied, replay.history.size(),
                replay.stage_mismatches, raw_changed_actions,
                static_cast<int>(a0_suppress_production_adoption));
        }
        const int previewed_candidates =
            static_cast<int>(executor_receipts.size());
        const AnnealExec::DensePrefixValue executor_selected_dense =
            best_index >= 0 &&
                    static_cast<std::size_t>(best_index) <
                        executor_dense_values.size()
                ? executor_dense_values[static_cast<std::size_t>(best_index)]
                : executor_base_dense_value;
        const long long selected_e = executor_prefix_preview_valid
            ? (admission_rank_mode ==
                       AnnealExec::AdmissionRankMode::kChainEta
                ? AnnealExec::encode_chain_eta_prefix_value(
                      executor_selected_dense, n, total_remaining_errands,
                      commit_steps)
                : ExecutorCausal::encode_installed_prefix_value(
                      executor_selected_receipt.value, n,
                      total_remaining_errands, commit_steps))
            : AnnealExec::encode_installed_prefix_value(
                  selected_value, total_remaining_errands);
        const int selected_steps = actions.empty()
            ? 0 : static_cast<int>(actions.front().size());
        const std::vector<AnnealExec::PortalApproach>
            selected_portal_assignments = best_index >= 0 || a0_injected
                ? snapshot_block_portal_approaches(
                    env, original_states, actions, portal_snapshot)
                : base_portal_assignments;
        // DRIFT, not engagement: rank permutation alone moves this L1 by 2-7
        // (measured 2026-07-18 with the reseed knob OFF), so the field is
        // named for what it is and must never be read as reseed evidence.
        // Engagement receipts are portal_routes= (stitched alternatives in
        // this window's catalog) and portal_sel= (route ids the WINNING
        // candidate changed relative to the incumbent). Counting every
        // non-negative id falsely reports persistent commitments as new
        // selections, including capacity-equal priority-only writebacks.
        const long long portal_drift_l1 = AnnealExec::portal_assignment_l1(
            base_portal_assignments, selected_portal_assignments);
        int portal_route_count = 0;
        int portal_selected_count = 0;
        if (route_catalog_active) {
            for (const auto& routes : route_catalog->by_agent) {
                portal_route_count += static_cast<int>(routes.size());
            }
            if (best_index >= 0 &&
                static_cast<std::size_t>(best_index) <
                    candidate_portal_selections.size()) {
                const std::vector<int>& selected =
                    candidate_portal_selections[
                        static_cast<std::size_t>(best_index)];
                const std::size_t agents = std::min(
                    selected.size(), portal_snapshot.base_selection.size());
                for (std::size_t agent = 0; agent < agents; ++agent) {
                    if (selected[agent] !=
                        portal_snapshot.base_selection[agent]) {
                        ++portal_selected_count;
                    }
                }
            }
        }

        if (survival_enabled) {
            survival_pending = executor_snapshot == nullptr ||
                    executor_snapshot->task_progress.empty()
                ? ExecutorCausal::PendingSurvivalPrediction{}
                : ExecutorCausal::PendingSurvivalPrediction{
                      true, executor_selected_receipt.value,
                      executor_snapshot->task_progress};
        }

        int live_leases = 0;
        int pending_leases = 0;
        int activated_leases = 0;
        for (const auto& commitment : portal_commitment_store()) {
            if (!commitment.has_value() ||
                !ExecutorCausal::lease_is_live(commitment->lease)) {
                continue;
            }
            ++live_leases;
            pending_leases += commitment->lease.status ==
                ExecutorCausal::LeaseStatus::kPending;
            activated_leases += commitment->lease.status ==
                ExecutorCausal::LeaseStatus::kActivated;
        }
        const ExecutorCausal::LeaseTotals lease_totals =
            portal_lease_totals();

        if (episode_index < 3 || episode_index % 50 == 0) {
            std::fprintf(
                stderr,
                "[ANNEAL_EXECUTOR] ep=%lld snapshot=%llu timestep=%d "
                "lag=%d candidates=%d prefix_changed=%d route_reached=%d "
                "paired=%d paired_changed=%d route_progress=%d "
                "portal_reached=%d service_better=%d "
                "paired_nonworse=%d selected=%d "
                "rank=%s chain_ticks=%lld->%lld travel_ticks=%lld->%lld "
                "expected_delay_ticks=%lld->%lld "
                "observed_delay_ticks=%lld->%lld remaining_errands=%d->%d "
                "lease_candidate=%d "
                "lease_proposed=%d door_proxy_gain=%lld changed=%d "
                "base=%d/%d/%lld/%lld chosen=%d/%d/%lld/%lld\n",
                episode_index,
                static_cast<unsigned long long>(executor_generation),
                executor_timestep,
                executor_timestep >= 0
                    ? executor_timestep - boundary_system_timestep : -1,
                previewed_candidates, executor_prefix_changed_candidates,
                executor_route_reached_candidates,
                executor_counterfactual_candidates,
                executor_counterfactual_changed_candidates,
                executor_candidate_route_progress_candidates,
                executor_candidate_portal_reached_candidates,
                executor_candidate_service_improved_candidates,
                executor_paired_nonworse_candidates, best_index,
                AnnealExec::admission_rank_mode_name(admission_rank_mode),
                executor_base_dense_value.expected_chain_ticks,
                executor_selected_dense.expected_chain_ticks,
                executor_base_dense_value.remaining_chain_travel_ticks,
                executor_selected_dense.remaining_chain_travel_ticks,
                executor_base_dense_value.expected_delay_ticks,
                executor_selected_dense.expected_delay_ticks,
                executor_base_dense_value.realized_delay_ticks,
                executor_selected_dense.realized_delay_ticks,
                executor_base_dense_value.remaining_errands,
                executor_selected_dense.remaining_errands,
                deferred_index, deferred_proposals,
                deferred_service_gain,
                executor_selected_receipt.changed_reachable_actions,
                executor_base_receipt.value.tasks_done,
                executor_base_receipt.value.errands_done,
                executor_base_receipt.value.task_area,
                executor_base_receipt.value.errand_area,
                executor_selected_receipt.value.tasks_done,
                executor_selected_receipt.value.errands_done,
                executor_selected_receipt.value.task_area,
                executor_selected_receipt.value.errand_area);
            std::fprintf(
                stderr,
                "[ANNEAL_LEASE] ep=%lld live=%d pending=%d activated=%d "
                "proposed=%lld staged_actions=%lld realized=%lld "
                "expired=%lld cancelled=%lld actual_tasks=%lld "
                "actual_errands=%lld actual_go=%lld actual_stop=%lld "
                "physical_fw=%lld physical_turn=%lld physical_route=%lld "
                "physical_commitment=%lld "
                "identity_mismatch=%lld\n",
                episode_index, live_leases, pending_leases,
                activated_leases, lease_totals.proposed,
                lease_totals.staged_route_actions,
                lease_totals.realized, lease_totals.expired,
                lease_totals.cancelled, lease_totals.tasks_completed,
                lease_totals.errands_completed,
                portal_actual_execution_totals().go_ticks,
                portal_actual_execution_totals().stop_ticks,
                portal_actual_execution_totals().physical_forward_steps,
                portal_actual_execution_totals().physical_turns,
                portal_actual_execution_totals().physical_route_steps,
                lease_totals.physical_route_actions,
                portal_actual_execution_totals().identity_mismatches);
            if (survival_enabled) {
                const double task_mae = survival_totals.windows > 0
                    ? static_cast<double>(survival_totals.task_abs_error) /
                          survival_totals.windows
                    : 0.0;
                const double errand_mae = survival_totals.windows > 0
                    ? static_cast<double>(survival_totals.errand_abs_error) /
                          survival_totals.windows
                    : 0.0;
                std::fprintf(
                    stderr,
                    "[ANNEAL_SURVIVAL] ep=%lld windows=%lld invalid=%lld "
                    "pred_tasks=%lld actual_tasks=%lld task_mae=%.6g "
                    "pred_errands=%lld actual_errands=%lld "
                    "errand_mae=%.6g\n",
                    episode_index, survival_totals.windows,
                    survival_totals.invalid_windows,
                    survival_totals.predicted_tasks,
                    survival_totals.actual_tasks, task_mae,
                    survival_totals.predicted_errands,
                    survival_totals.actual_errands, errand_mae);
            }
        }

        if (a0_fixed_work) {
            std::vector<std::uint64_t> candidate_hashes;
            candidate_hashes.reserve(candidate_blocks.size());
            for (const auto& candidate : candidate_blocks) {
                candidate_hashes.push_back(
                    A0Oracle::digest_action_block(candidate));
            }
            const std::uint64_t candidate_pool_digest =
                A0Oracle::digest_words(candidate_hashes);
            std::vector<std::uint64_t> raw_candidate_hashes;
            raw_candidate_hashes.reserve(a0_candidate_blocks.size());
            for (const auto& candidate : a0_candidate_blocks) {
                raw_candidate_hashes.push_back(
                    A0Oracle::digest_action_block(candidate));
            }
            const std::uint64_t raw_candidate_pool_digest =
                A0Oracle::digest_words(raw_candidate_hashes);
            const std::uint64_t selected_action_digest =
                A0Oracle::digest_action_block(actions);
            const std::uint64_t portal_commitment_digest =
                a0_portal_commitment_digest();
            std::fprintf(
                stderr,
                "[A0_WORK] target=%d window=%d fixed=1 generated=%d "
                "full=%d final_full=%d deadline_stop=%d "
                "boundary=%016llx physical=%016llx planner=%016llx "
                "decided=%016llx priority=%016llx "
                "states=%016llx tasks=%016llx assignment=%016llx "
                "shadow_before=%016llx "
                "shadow_flags=%016llx shadow_after=%016llx "
                "shadow_updates=%d "
                "executor=%016llx pool=%016llx raw_pool=%016llx "
                "selected=%d production_selected=%d "
                "actions=%016llx portal=%016llx\n",
                a0_config.target_timestep, boundary_system_timestep,
                iters_run, par_full, progressive_final_full,
                static_cast<int>(progressive_deadline_stop),
                static_cast<unsigned long long>(a0_boundary_digest.combined),
                static_cast<unsigned long long>(a0_boundary_digest.physical),
                static_cast<unsigned long long>(a0_boundary_digest.planner),
                static_cast<unsigned long long>(a0_boundary_digest.decided),
                static_cast<unsigned long long>(a0_boundary_digest.priority),
                static_cast<unsigned long long>(a0_boundary_digest.states),
                static_cast<unsigned long long>(a0_boundary_digest.tasks),
                static_cast<unsigned long long>(
                    a0_boundary_digest.assignment),
                static_cast<unsigned long long>(
                    outcome_tracker.shadow_priority_before_digest),
                static_cast<unsigned long long>(
                    outcome_tracker.shadow_priority_flags_digest),
                static_cast<unsigned long long>(
                    outcome_tracker.shadow_priority_after_digest),
                outcome_tracker.shadow_priority_updates,
                static_cast<unsigned long long>(a0_boundary_digest.executor),
                static_cast<unsigned long long>(candidate_pool_digest),
                static_cast<unsigned long long>(raw_candidate_pool_digest),
                best_index, a0_production_selected_index,
                static_cast<unsigned long long>(selected_action_digest),
                static_cast<unsigned long long>(portal_commitment_digest));
        }

        if (par && (episode_index < 3 || (episode_index % 50) == 0)) {
            std::fprintf(
                stderr,
                "[ANNEAL_PAR] ep=%lld steps=%d commit_steps=%d k=%d "
                "generated=%d threads=%d strategy=%s progressive=%d rail=%d "
                "p90=%d score_p90=%d "
                "final_steps=%d diagnostic_eval=%s eval_steps=%d rank=executor "
                "causal=staged "
                "stages=%d/%d/%d "
                "waves=%d final_full=%d pruned=%d "
                "prefix_ranked=%d rank_pruned=%d deadline_stop=%d "
                "full=%d feasible=%d action_unique=%zu "
                "objective_unique=%zu previewed=%d prefix_changed=%d "
                "route_reached=%d lease_candidate=%d lease_proposed=%d "
                "door_proxy_gain=%lld writeback=%d "
                "portal_writeback=%d "
                "selected_steps=%d reachable_changed=%d "
                "portal_drift_l1=%lld "
                "portal_routes=%d portal_sel=%d "
                "door_overload=%lld->%lld door_opp=%lld->%lld "
                "door_occ=%lld->%lld "
                "door_wait=%lld->%lld "
                "door_hold=%lld->%lld "
                "door_sq=%lld->%lld door_peak=%d->%d "
                "seal_us=%lld proposal_us=%lld batch_wall_us=%lld "
                "worker_us=%lld cores=%.2f rollout_us=%lld "
                "feasibility_us=%lld replay_us=%lld base_replay_us=%lld "
                "worker_min_us=%lld worker_p50_us=%lld worker_p95_us=%lld "
                "worker_max_us=%lld\n",
                episode_index, num_steps, commit_steps, iters, iters_run,
                n_threads,
                anytime_strategy_name(anneal_strategy),
                static_cast<int>(progressive),
                AnnealExec::kProgressiveIncumbentHorizon,
                horizons.p90_distance, p90_steps, final_steps,
                AnnealExec::eval_horizon_mode_name(eval_horizon_mode),
                eval_steps,
                progressive_stage0, progressive_stage1,
                progressive_stage2, progressive_waves,
                progressive_final_full, progressive_pruned,
                progressive_prefix_ranked,
                progressive_prefix_rank_pruned,
                static_cast<int>(progressive_deadline_stop),
                par_full, par_feasible, par_unique, par_objective_unique,
                previewed_candidates, executor_prefix_changed_candidates,
                executor_route_reached_candidates,
                deferred_index, deferred_proposals,
                deferred_service_gain,
                static_cast<int>(best_index >= 0),
                static_cast<int>(portal_selected_count > 0),
                selected_steps,
                executor_selected_receipt.changed_reachable_actions,
                portal_drift_l1,
                portal_route_count, portal_selected_count,
                base_value.door_overload_area,
                selected_value.door_overload_area,
                base_value.door_opposing_area,
                selected_value.door_opposing_area,
                base_value.door_occupancy_area,
                selected_value.door_occupancy_area,
                base_value.door_wait_area,
                selected_value.door_wait_area,
                base_value.door_queue_hold_area,
                selected_value.door_queue_hold_area,
                base_value.door_demand_square,
                selected_value.door_demand_square,
                base_value.door_peak_queue,
                selected_value.door_peak_queue,
                par_seal_us,
                par_proposal_us, par_wall_us, par_times.worker_total_us,
                par_times.effective_cores, par_rollout_us,
                par_feasibility_us, par_replay_us, base_replay_us,
                par_times.worker_min_us, par_times.worker_p50_us,
                par_times.worker_p95_us, par_times.worker_max_us);
        }

        // Cadence stderr rail (inert in eval -- gate off => not called).
        if (episode_index < 3 || (episode_index % 50) == 0) {
            std::fprintf(stderr,
                         "[ANNEAL] ep=%lld steps=%d commit_steps=%d "
                         "diagnostic_eval=%s eval_steps=%d "
                         "rank=executor causal=staged "
                         "par=%d threads=%d action_unique=%zu "
                         "objective_unique=%zu previewed=%d "
                         "prefix_changed=%d route_reached=%d "
                         "lease_candidate=%d lease_proposed=%d "
                         "door_proxy_gain=%lld "
                         "iters=%d/%d proposals=%lld accepted=%lld "
                         "writebacks=%lld infeasible=%lld "
                         "prefix_walk_e=%lld->%lld prefix_selected_e=%lld "
                         "reachable_changed=%d "
                         "prefix=%lld/%lld->%lld/%lld "
                         "portal_drift_l1=%lld "
                         "door_overload=%lld->%lld "
                         "door_opp=%lld->%lld door_sq=%lld->%lld "
                         "door_occ=%lld->%lld "
                         "door_wait=%lld->%lld "
                         "door_hold=%lld->%lld "
                         "door_peak=%d->%d "
                         "near=%lld/%lld->%lld/%lld "
                         "near_area=%lld/%lld->%lld/%lld "
                         "p90=%lld/%lld->%lld/%lld "
                         "p90_area=%lld/%lld->%lld/%lld "
                         "final=%lld/%lld->%lld/%lld "
                         "walk_gain_total=%lld replay_us_total=%lld\n",
                         episode_index, num_steps, commit_steps,
                         AnnealExec::eval_horizon_mode_name(eval_horizon_mode),
                         eval_steps,
                         static_cast<int>(par), n_threads, par_unique,
                         par_objective_unique, previewed_candidates,
                         executor_prefix_changed_candidates,
                         executor_route_reached_candidates,
                         deferred_index, deferred_proposals,
                         deferred_service_gain,
                         iters_run, iters, total_proposals, total_accepted,
                         total_writebacks, total_infeasible, e_first, e_inc,
                         selected_e,
                         executor_selected_receipt.changed_reachable_actions,
                         base_value.committed.tasks_done,
                         base_value.committed.errands_done,
                         selected_value.committed.tasks_done,
                         selected_value.committed.errands_done,
                         portal_drift_l1,
                         base_value.door_overload_area,
                         selected_value.door_overload_area,
                         base_value.door_opposing_area,
                         selected_value.door_opposing_area,
                         base_value.door_demand_square,
                         selected_value.door_demand_square,
                         base_value.door_occupancy_area,
                         selected_value.door_occupancy_area,
                         base_value.door_wait_area,
                         selected_value.door_wait_area,
                         base_value.door_queue_hold_area,
                         selected_value.door_queue_hold_area,
                         base_value.door_peak_queue,
                         selected_value.door_peak_queue,
                         base_value.near_commit.tasks_done,
                         base_value.near_commit.errands_done,
                         selected_value.near_commit.tasks_done,
                         selected_value.near_commit.errands_done,
                         base_value.task_area_near_commit,
                         base_value.errand_area_near_commit,
                         selected_value.task_area_near_commit,
                         selected_value.errand_area_near_commit,
                         base_value.p90.tasks_done,
                         base_value.p90.errands_done,
                         selected_value.p90.tasks_done,
                         selected_value.p90.errands_done,
                         base_value.task_area_p90,
                         base_value.errand_area_p90,
                         selected_value.task_area_p90,
                         selected_value.errand_area_p90,
                         base_value.horizon.tasks_done,
                         base_value.horizon.errands_done,
                         selected_value.horizon.tasks_done,
                         selected_value.horizon.errands_done,
                         total_walk_gain, total_replay_us);
        }
        return best_index >= 0 || a0_injected;
    }

    // Race up to kMaxRestarts permuted rollouts against the staged block.
    // Caller guarantees: env already restored to (original_states,
    // original_timestep); `decided` still holds the last rollout's state and
    // is re-seeded from the post-setup snapshot before every restart.
    // R5: the only clock reads are the deadline/margin checks; every
    // decision input (seeds, permutations, scores, acceptance draws) is
    // deterministic.
    //
    // Two proposal/acceptance modes share the SAME loop, budget margin and
    // scoring (restart_racing.h documents the L4 evidence):
    //   plain  fresh independent permutation per restart, keep the best.
    //   sa     (LORR_SA / MapConfig.sa_anneal) local perturbation of the
    //          best-so-far permutation, seeded from the first rollout's
    //          identity permutation (the greedy seed), with Metropolis
    //          acceptance on a cooled temperature driving the walk
    //          baseline. Best-so-far block retention is unconditional in
    //          BOTH modes — the emitted block never loses to the first
    //          rollout.
    static bool run_restart_racing(SharedEnvironment* env,
                                   const TimePoint& episode_deadline,
                                   int num_steps,
                                   const std::vector<State>& original_states,
                                   int original_timestep,
                                   const std::vector<DCR>& post_setup_decided,
                                   const std::vector<double>& post_setup_priority,
                                   const std::vector<
                                       ErrandLookthrough::TaskChainSnapshot>&
                                       task_chain_snapshot,
                                   std::vector<std::vector<Action>>& actions)
    {
        // Episode index for seed derivation + the periodic stderr summary.
        // Call-order derived, never wall clock (R5).
        static long long episode_index = -1;
        static long long total_run = 0;
        static long long total_improved = 0;
        static long long total_sa_accepted = 0;
        // Diversity/selection instrumentation (restart-only stderr, inert in
        // eval): total_spread = sum over episodes of (max-min) candidate
        // block_score = how QUALITY-DIVERSE the K rollouts are; total_gain =
        // sum of (best-first) = how much the SELECT improves on the 1st rollout.
        static long long total_spread = 0;
        static long long total_gain = 0;
        static long long total_ep_run = 0;
        episode_index++;

        // SA mode: env override first, else the per-map default (the map
        // never changes within a run, so resolve once). L4 evidence lives
        // with the sa_anneal member in map_config.h.
        static const bool sa_mode =
            Restarts::sa_enabled(identify_map(env).sa_anneal);

        const int n = env->num_of_agents;
        const std::size_t block_len = actions.empty() ? 0 : actions[0].size();
        bool accepted = false;

        // Restart count K (STEP 6: LORR_RESTARTS_K, default kMaxRestarts=8).
        const int K = Restarts::restarts_k();

        // Parallelism decision (R5: no thread id in any DECISION — threads only
        // change WHO runs a restart, never the seeds/scores). PLAIN mode only:
        // SA's proposal depends on prior acceptances (sequential walk), and
        // congestion uses a process-wide singleton, so both force the
        // sequential path. The thread count is fixed per process.
        // B1 (review): LocalPhi + anti_osc are also process-global singletons
        // (selection counters / history), so exclude them from the parallel path
        // too -- else par workers race on them (phi is map-pinned ON for random).
        const bool par = Restarts::restarts_par_enabled() && !sa_mode &&
                         Congestion::cong_w() == 0 &&
                         !LocalPhi::enabled() && !H0Probe::anti_osc_enabled();
        const int hw_threads =
            static_cast<int>(std::thread::hardware_concurrency());
        const int n_threads = par ? Restarts::restarts_thread_count() : 1;

        if (block_len > 0){
            // h(start) once per episode: trajLNS tasks/guide paths are
            // stable across rollouts within the episode.
            std::vector<int> h_start(n, 0);
            for (int i = 0; i < n; i++){
                h_start[i] = get_gp_h(trajLNS, i, original_states[i].location);
            }
            long long best_score =
                score_action_block(env, actions, original_states, h_start);
            const long long first_score = best_score;     // 1st rollout, pre-restart
            long long ep_lo = best_score, ep_hi = best_score;  // candidate score range
            bool ep_any = false;
            // SA state. Greedy seed (L4: mandatory): best_perm starts as
            // the identity permutation of the first rollout's tie-break,
            // so iteration 0 proposes a LOCAL move off the incumbent.
            // T0 rides the same score units the loop ranks with (R1).
            long long current_score = best_score;
            const double sa_t0 = Restarts::sa_initial_temperature(best_score);
            std::vector<int> best_perm;
            if (sa_mode){
                best_perm = Restarts::identity_perm(post_setup_priority);
            }

            if (par){
                // ---- PARALLEL plain best-of-K -------------------------------
                // READ-ONLY HEURISTIC DISCIPLINE (readonly_h.h) instead of the
                // old eager cache seal. dist_seal's full-map drains were a
                // measured catastrophe on orz (~1M cells x 1800 agents): RSS
                // 2.0 -> 16.3 GB and an unbounded, deadline-unguarded
                // single-threaded stall that blew the planner window every
                // episode — the framework logs "planner timeout" WITHOUT any
                // error counter and keeps simulating on no new plan, so the
                // fleet froze at ~0 tasks while every parallel rollout found
                // the deadline already spent (ran=0). Workers now run under
                // HReadonly::Guard: get_gp_h answers from the frozen caches
                // with find()-only probes (labeled hit = exact lazy value) and
                // falls back to the ALT/Manhattan bound on a miss — no insert,
                // no drain, no shared-state race (the main thread is joined
                // while workers read, so there are no writers).
                // Run all K restarts across n_threads, each on its OWN
                // RolloutCtx (no shared mutable state: env/trajLNS read-only,
                // tasks set once by setup, dist caches sealed above). The
                // proposal priority for each restart is computed up front from
                // its (episode,restart) seed — the same value the sequential
                // path would compute — so the result is independent of HOW the
                // work is distributed (R5 determinism).
                std::vector<std::vector<double>> proposals(K);
                for (int r = 0; r < K; r++){
                    proposals[r] = Restarts::jittered_priorities(
                        post_setup_priority, Restarts::seed_for(episode_index, r));
                }
                std::vector<RestartResult> results(K);
                // Per-worker CPU-time accumulator: summed worker wall time /
                // total wall time ~= the number of cores actually used (the
                // spawn-vs-run proof; a prior parallel attempt got zero cores).
                std::vector<long long> worker_us(
                    static_cast<std::size_t>(n_threads), 0);

                auto worker = [&](int tid){
                    const auto t0 = std::chrono::steady_clock::now();
                    // Freeze the shared lazy heuristic caches for this worker:
                    // every get_gp_h inside the rollout becomes a pure read
                    // (probe-or-ALT-fallback), which is what makes lock-free
                    // parallel rollouts safe without dist_seal's drains.
                    DPFork::HReadonly::Guard readonly_guard;
                    RolloutCtx ctx;  // per-worker, reused across this worker's restarts
                    for (int r = tid; r < K; r += n_threads){
                        std::vector<double> lp = proposals[r];
                        results[r] = run_one_restart(
                            ctx, env, num_steps, block_len, episode_deadline,
                            post_setup_decided, original_states, original_timestep,
                            h_start, lp,
                            deterministic_tiebreak_source(
                                Restarts::seed_for(episode_index, r)),
                            task_chain_snapshot);
                    }
                    worker_us[static_cast<std::size_t>(tid)] =
                        std::chrono::duration_cast<std::chrono::microseconds>(
                            std::chrono::steady_clock::now() - t0).count();
                };

                const auto wall_t0 = std::chrono::steady_clock::now();
                std::vector<std::thread> pool;
                pool.reserve(static_cast<std::size_t>(n_threads - 1));
                for (int t = 1; t < n_threads; t++) pool.emplace_back(worker, t);
                worker(0);
                for (auto& th : pool) th.join();
                const long long wall_us =
                    std::chrono::duration_cast<std::chrono::microseconds>(
                        std::chrono::steady_clock::now() - wall_t0).count();

                // Sequential reduce (R5: deterministic — lowest index wins
                // ties). Worker scores were computed under the read-only
                // heuristic view, where a cache MISS falls back to the ALT
                // lower bound: that UNDERESTIMATES h_end and so systematically
                // INFLATES candidate scores relative to the incumbent's lazily
                // scored baseline. Adopting on the worker score alone would
                // bias toward proxy-inflated candidates, so the reduce picks a
                // provisional winner by worker score and then RESCORES that one
                // block on this (main) thread with the exact lazy heuristic;
                // adoption requires a strict exact-vs-exact win over the
                // incumbent. One extra block scoring per episode, bias gone.
                int provisional_winner = -1;
                long long provisional_score = best_score;
                for (int r = 0; r < K; r++){
                    const RestartResult& rr = results[r];
                    if (!rr.full) continue;  // deadline-truncated rollout
                    if (rr.opgen_valid && OpGenDump::enabled())
                        OpGenDump::emit(std::cerr, episode_index, r, rr.opgen);
                    if (rr.opgen_valid && OpGenDump::score_enabled())
                        OpGenDump::emit_score(std::cerr, episode_index, r,
                                              rr.opgen);
                    total_run++;
                    SolverStats::inc(SolverStats::kRestartsRun);
                    ep_any = true;
                    if (rr.score < ep_lo) ep_lo = rr.score;
                    if (rr.score > ep_hi) ep_hi = rr.score;
                    if (rr.score > provisional_score){
                        provisional_score = rr.score;
                        provisional_winner = r;
                    }
                }
                if (provisional_winner >= 0){
                    const long long exact_score = score_action_block(
                        env, results[provisional_winner].candidate,
                        original_states, h_start);
                    if (exact_score > best_score){
                        best_score = exact_score;
                        actions = results[provisional_winner].candidate;
                        total_improved++;
                        accepted = true;
                        SolverStats::inc(SolverStats::kRestartsImproved);
                    }
                }

                // Parallelism proof: cpu_us = sum of worker wall times; the
                // ratio cpu/wall ~ active cores (1.0 == fully serialized).
                long long cpu_us = 0;
                for (long long u : worker_us) cpu_us += u;
                const double speedup =
                    wall_us > 0 ? static_cast<double>(cpu_us) /
                                      static_cast<double>(wall_us)
                                : 0.0;
                // Per-episode parallelism field (cadence-gated below shares the
                // [Restarts] summary; this one proves threads RAN, not spawned).
                static long long s_par_log = 0;
                if (s_par_log < 3 || (s_par_log % 50) == 0){
                    std::fprintf(stderr,
                                 "[RestartsPar] ep=%lld hw_threads=%d threads=%d "
                                 "k=%d wall_us=%lld cpu_us=%lld speedup=%.2f "
                                 "ran=%d\n",
                                 episode_index, hw_threads, n_threads, K, wall_us,
                                 cpu_us, speedup, (int)ep_any);
                }
                ++s_par_log;
            } else {
                // ---- SEQUENTIAL (plain or SA) -------------------------------
                RolloutCtx ctx;  // reused across this episode's restarts
                for (int restart = 0; restart < K; restart++){
                    const long long remaining_ms =
                        std::chrono::duration_cast<std::chrono::milliseconds>(
                            episode_deadline - std::chrono::steady_clock::now()).count();
                    if (remaining_ms <= Restarts::margin_ms(remaining_ms))
                        break;

                    /*CONG-HOOK*/ // Counter rebuilt per rollout (composability):
                    // env->start_states is the episode snapshot, so this
                    // restart's seed + accumulation start from exactly the state
                    // the first rollout saw (restart composability —
                    // congestion.h).
                    if (Congestion::cong_w() > 0){
                        Congestion::counter().begin_episode(env);
                    }
                    // Proposal (R5: one seeded stream per (episode, restart) —
                    // sa consumes swap draws now + the acceptance draw after the
                    // rollout; plain reproduces the a689256 permutation
                    // byte-for-byte via the same seed).
                    std::mt19937 rng(Restarts::seed_for(episode_index, restart));
                    std::vector<int> proposal_perm;
                    std::vector<double> local_priority;
                    if (sa_mode){
                        proposal_perm = Restarts::perturbed_perm(
                            best_perm, Restarts::sa_swap_count(n), rng);
                        local_priority = Restarts::apply_perm(post_setup_priority,
                                                              proposal_perm);
                    } else {
                        local_priority = Restarts::jittered_priorities(
                            post_setup_priority,
                            Restarts::seed_for(episode_index, restart));
                    }

                    RestartResult rr = run_one_restart(
                        ctx, env, num_steps, block_len, episode_deadline,
                        post_setup_decided, original_states, original_timestep,
                        h_start, local_priority, legacy_tiebreak_source(),
                        task_chain_snapshot);

                    if (!rr.full){
                        // Deadline truncated this rollout: discard (R4 — the
                        // emitted block keeps the first rollout's shape) and
                        // stop; later restarts can only be shorter.
                        break;
                    }
                    if (rr.opgen_valid && OpGenDump::enabled())
                        OpGenDump::emit(std::cerr, episode_index, restart, rr.opgen);
                    if (rr.opgen_valid && OpGenDump::score_enabled())
                        OpGenDump::emit_score(std::cerr, episode_index, restart,
                                              rr.opgen);
                    total_run++;
                    SolverStats::inc(SolverStats::kRestartsRun);
                    ep_any = true;
                    if (rr.score < ep_lo) ep_lo = rr.score;  // diversity range
                    if (rr.score > ep_hi) ep_hi = rr.score;
                    if (sa_mode){
                        // Metropolis drives only the walk baseline; the
                        // emitted block comes from the unconditional
                        // best-so-far update below (never lost — L4).
                        if (Restarts::sa_accept(
                                rr.score, current_score,
                                Restarts::sa_temperature(sa_t0, restart),
                                Restarts::u01(rng))){
                            current_score = rr.score;
                            total_sa_accepted++;
                        }
                    }
                    if (rr.score > best_score){
                        best_score = rr.score;
                        if (sa_mode) best_perm = proposal_perm;
                        actions = rr.candidate;
                        total_improved++;
                        accepted = true;
                        SolverStats::inc(SolverStats::kRestartsImproved);
                    }
                }
            }

            // Per-episode diversity + gain (over the rollouts that ran).
            if (ep_any){
                total_spread += (ep_hi - ep_lo);            // candidate quality spread
                total_gain += (best_score - first_score);   // selection improvement
                total_ep_run++;
            }
        }

        // Cadence 50 (was 100): a 600-tick bench run spans ~60 episodes,
        // so totals now surface mid-run without an instrumented build.
        // spread_avg / gain_avg answer the diversity + selection questions;
        // par / threads / k prove the parallel width (RESMON-style).
        if (episode_index % 50 == 0){
            std::cerr << "[Restarts] ep=" << episode_index
                      << " run=" << total_run
                      << " improved=" << total_improved
                      << " par=" << (par ? "on" : "off")
                      << " hw_threads=" << hw_threads
                      << " threads=" << n_threads
                      << " k=" << K
                      << " spread_avg=" << (total_ep_run ? total_spread / total_ep_run : 0)
                      << " gain_avg=" << (total_ep_run ? total_gain / total_ep_run : 0)
                      << " score=" << Restarts::score_mode_name()
                      << " sa=" << (sa_mode ? "on" : "off");
            if (sa_mode){
                std::cerr << " accepted=" << total_sa_accepted;
            }
            std::cerr << std::endl;
        }
        return accepted;
    }

    /**
     * @brief Default planner initialization
     *
     * @param preprocess_time_limit time limit for preprocessing in milliseconds
     * @param env shared environment object
     * 
     * The initialization function initializes the default planner data structures and heuristics tables.
     */
    void initialize(int preprocess_time_limit, SharedEnvironment* env){
            portal_commitment_store().clear();
            portal_lease_totals() = {};
            portal_actual_execution_totals() = {};
            portal_execution_receipt_cursor() = 0;
            a0_outcome_tracker() = {};
        if (is_large_map(env) && DistOracle::enabled() && !DistOracle::st().ready) {
            DistOracle::init_full(env);
        }
        {
            MapConfig mc = identify_map(env);
            anneal_strategy = mc.anytime_strategy;
            live_guidance_mode() = mc.guidance_mode;
            DPFork::EpibtProbe::map_ref() = mc.epibt_probe;  // user probe pin
            DPFork::StaticGuide::static_pin() = {mc.static_guide_w,
                mc.static_guide_lambda, mc.static_guide_fwkeep};  // GGO ship pin
            Guidance::set_active(mc.crisscross);
            Guidance::set_penalty(mc.guide_p);
            fw_map_default() = mc.fw;
            fw_jacobi_map_default() = mc.fw_jacobi;
            fw_ms_map_default() = mc.fw_ms_cap;
            fw_replan_cap_map_default() = mc.fw_replan_cap;
            Restarts::map_default() = mc.restarts;
            Restarts::restarts_par_map_default() = mc.restarts_par;
            Restarts::restarts_k_map_default() = mc.restarts_k;
            DelayState::rot_rank_map_default() = mc.rot_rank;
            TurnPenalty::map_default_w() = mc.turn_w;
            guide_par_map_default() = mc.guide_par;
            guide_par_batch_map_default() = mc.guide_par_batch;
            guide_par_below_large_gate_map_default() = mc.guide_par_below_large_gate;
            StaticGuide::guide_share_map_default() = mc.guide_share;
            GuideAdmission::admit_fill_map_default() = mc.guide_admit_fill;
            std::cerr << "[MapConfig] " << mc.name << " guidance="
                      << (Guidance::active() ? "on" : "off")
                      << " fw_jacobi=" << (mc.fw_jacobi ? "on" : "off")
                      << " fw=" << (mc.fw ? "on" : "off")
                      << " restarts=" << (mc.restarts ? "on" : "off")
                      << " restarts_par=" << (mc.restarts_par ? "on" : "off")
                      << " restarts_k=" << mc.restarts_k
                      << " guidance_mode="
                      << guidance_mode_name(live_guidance_mode())
                      << " replay_delay_p=" << anneal_replay_delay_p()
                      << " replay_inflight="
                      << (anneal_replay_inflight() ? "on" : "off")
                      << std::endl;
            // Directed lane fields (LORR_LANES, R3 default OFF — gate
            // checked here so OFF costs nothing). Entry::initialize runs
            // the scheduler first, whose [Knobs] block already built the
            // field; the built() guard makes this init order-independent
            // without a second deterministic build.
            if (LaneField::enabled() && !LaneField::instance().built()) {
                LaneField::instance().init(env, mc);
            }
            // Lightweight Traffic Map (LORR_LTM, R3 default OFF): the DYNAMIC,
            // FW-free successor to the static lane field. Sized to the grid here
            // (built() guard keeps it order-independent); populated online from
            // committed moves at the end of each plan() episode (record + step).
            if (LtmField::enabled() && !LtmField::instance().built()) {
                LtmField::instance().init(static_cast<int>(env->map.size()));
            }
            // Static occupancy field (LORR_OCC, default OFF): the FW
            // all_vertex_flow term baked offline; built once here (gate
            // checked inside so OFF costs nothing). Feeds the guide-path A*.
            if (OccupancyField::enabled() &&
                !OccupancyField::instance().built()) {
                OccupancyField::instance().init(env);
            }
            // Orientation-aware exact h (LORR_ORIENT, R3 default OFF):
            // init() is the cheap remap + LRU budget only — per-goal
            // tables stay lazy (warm nothing), mirroring DistOracle.
            // Runs AFTER DistOracle::init above so the walkable remap is
            // shared. mc.lanes / mc.orient (all false) are the declared
            // per-map ship vehicle; consumers read the env gates only
            // until a validated change set flips a map (see map_config.h).
            if (OrientH::enabled()) {
                OrientH::init(env);
            }
            // Live congestion counter (LORR_CONG, R3 default OFF): apply
            // the per-map default weight. Idempotent with the scheduler's
            // pre-banner registration in TaskScheduler.cpp (Entry runs the
            // scheduler first; setting here too keeps the planner correct
            // in scheduler-less harnesses).
            Congestion::map_default_w() = mc.cong_w;
            // Per-map SM2(b) local guidance (local_phi.h, LORR_PHI). Pinned
            // tie-mode on rand only (key_mode() maps a pin to Tie). Env
            // LORR_PHI=off overrides. Idempotent with the scheduler-side set.
            LocalPhi::map_default() = mc.local_phi ? 1 : 0;
            // Per-map idle-agent dwell dispersal (idle_dwell.h, LORR_IDLE_DWELL,
            // R3 default OFF): apply the per-map default before dummy_goals are
            // assigned at t=0 (initialize_dummy_goals_if_needed). Ships false on
            // every map; the env gate is the experiment lever.
            IdleDwell::map_default() = mc.idle_dwell;
            // Per-map door-wait penalty (room_zones.h, LORR_DOOR_WAIT, R3 default
            // OFF). Set the pin so door_wait_enabled()/the banner read the
            // EFFECTIVE state, then build the room-zone door map once (idempotent)
            // when the gate is on, so causalPIBT's near_door() lookup is ready
            // before the first plan(). Room-signature pin only; env overrides.
            RoomZones::door_wait_map_default() = mc.door_wait;
            RoomZones::door_rot_map_default() = mc.door_rot;
            DoorDetour::map_default() = mc.door_detour;
            if ((RoomZones::door_wait_enabled() ||
                 RoomZones::door_rot_enabled() ||
                 (DoorDetour::enabled() && has_room_wall_signature(env)) ||
                 (AnnealExec::enabled() &&
                  anneal_strategy == AnytimeStrategy::kPortalPhase)) &&
                !RoomZones::instance().built()) {
                RoomZones::instance().build(env->rows, env->cols, env->map);
                if (RoomZones::door_wait_enabled())
                    std::cerr << "[DOORWAIT] enabled doors="
                              << RoomZones::instance().num_doors() << " near_cells="
                              << RoomZones::instance().near_door_cells()
                              << " w=" << RoomZones::door_wait_w() << std::endl;
                if (RoomZones::door_rot_enabled())
                    std::cerr << "[DOORROT] enabled doors="
                              << RoomZones::instance().num_doors() << " scope="
                              << (RoomZones::door_rot_scope_mouth() ? "mouth" : "door")
                              << " w=" << RoomZones::door_rot_w() << std::endl;
            }
        }
            //initialise all required data structures
            assert(env->num_of_agents != 0);
            p.resize(env->num_of_agents);
            decision.resize(env->map.size(), -1);
            prev_states.resize(env->num_of_agents);
            next_states.resize(env->num_of_agents);
            decided.resize(env->num_of_agents,DCR({-1,DONE::DONE}));
            occupied.resize(env->map.size(),false);
            checked.resize(env->num_of_agents,false);
            ids.resize(env->num_of_agents);
            require_guide_path.resize(env->num_of_agents,false);
            for (int i = 0; i < ids.size();i++){
                ids[i] = i;
            }

            // initialise the heuristics tables containers
            init_heuristics(env);
            const std::uint32_t base_seed = Restarts::initial_base_seed();
            mt1.seed(base_seed);
            srand(base_seed);

            new (&trajLNS) TrajLNS(env, global_heuristictable, global_neighbors);
            trajLNS.init_mem();
            guide_progress_tracker.resize(env->num_of_agents);
            DPFork::StaticGuide::set_active(false);
            DPFork::StaticGuide::base_flow_store().clear();
            if (DPFork::StaticGuide::requested()) {
                const char* static_path = std::getenv("LORR_STATIC_GUIDE_FILE");
                if ((static_path == nullptr || *static_path == '\0') &&
                    DPFork::StaticGuide::static_pin().path != nullptr) {
                    static_path = DPFork::StaticGuide::static_pin().path;  // GGO pin
                }
                if (static_path != nullptr && *static_path != '\0') {
                    DPFork::StaticGuide::LoadResult load =
                        DPFork::StaticGuide::load_artifact(static_path, *env);
                    if (load.ok) {
                        DPFork::StaticGuide::base_flow_store() = std::move(load.field);
                        DPFork::StaticGuide::set_active(true);
                        std::cerr << "[GUIDE_BAKE] load=ok bucket="
                                  << load.active_bucket << std::endl;
                    } else {
                        std::cerr << "[GUIDE_BAKE] load=fail reason="
                                  << load.error << std::endl;
                    }
                } else {
                    std::cerr << "[GUIDE_BAKE] load=fail reason=no_file"
                              << std::endl;
                }
            }

            //assign intial priority to each agent
            std::shuffle(ids.begin(), ids.end(), mt1);
            for (int i = 0; i < ids.size();i++){
                p[ids[i]] = ((double)(ids.size() - i))/((double)(ids.size()+1));
            }
            p_copy = p;
            return;
    };

    /**
     * @brief Default planner plan function
     * 
     * @param time_limit time limit for planning in milliseconds
     * @param actions vector of actions to be populated by the planner
     * @param env shared environment object
     * @param num_steps number of steps to plan
     * 
     * The plan function is the main function of the default planner. 
     * It computes the actions for the agents based on the current state of the environment.
     * The function first checks assignments/goal location changes and perform the necessary updates.
     * It then computes and optimises traffic flow optimised guide paths for the agents.
     * Finally, it computes the actions for the agents using PIBT that follows the guide path heuristics and returns the actions.
     * Note that the default planner ignores the turning action costs, and post-processes turning actions as additional delays on top of original plan.
     */
    void plan(int time_limit, std::vector<std::vector<Action>> & actions,
                         SharedEnvironment* env, int num_steps){
        actions.clear();
        //cout<<"num of steps to plan "<<num_steps<<endl;
        if (env == nullptr || env->num_of_agents <= 0){
            return;
        }
        const bool a0_deterministic_planner =
            A0Oracle::use_deterministic_planner_quota(
                a0_probe_config(), is_a0_room(env));
        if (a0_deterministic_planner) {
            canonicalize_a0_goal_locations(env);
        }
        const int prof_tick = env->system_timestep;
        LorrProf::ScopedPhase prof_planner(
            LorrProf::Phase::Planner, prof_tick);
        // O1C v3 background BFS prefetch (goal_bfs_prefetch.h, default OFF):
        // this guard brackets the ENTIRE plan() call so every one of its exit
        // points (see the RAII comment on PlannerActiveGuard) blocks prefetch
        // workers from starting a NEW build while the planner is active,
        // without needing to touch each return statement by hand.
        DPFork::GoalBfsPrefetch::PlannerActiveGuard goal_bfs_prefetch_guard;
        DPFork::GoalBfsPrefetch::ensure_started(env);
        DPFork::GoalBfsPrefetch::emit_log_if_due(prof_tick);

        actions.resize(env->num_of_agents);
        // [STALL] DEV diagnostic (LORR_STALL_WIN="lo:hi", default OFF, prod-inert):
        // per-tick stalled agents + their cells from the exact live positions.
        StallProbe::tick(env);
        if (num_steps <= 0){
            return;
        }

        // Reset the T-iron per-step exact-field build budget so a single plan
        // step can never spend more than LORR_GPU_DIST_STEP_MS building fields
        // (else dozens of ~394ms iron GPU builds starve the planner -> the
        // measured 334->2 collapse). No-op while the tier is dormant.
        DPFork::DistOracle::begin_step();

        // DIAGNOSTIC (LORR_GPU_DIST_DEBUG, default OFF): periodic counter dump
        // so the iron GPU-on regression is observable per planning step. Pure
        // read of accumulators; no behavioural effect when the flag is unset.
        if (DPFork::DistOracle::debug_on()) {
            static int dbg_step = 0;
            if ((dbg_step % 10) == 0) {
                std::cerr << "[GPUDIST_DBG step=" << dbg_step
                          << " t=" << env->curr_timestep
                          << " agents=" << env->num_of_agents << "]" << std::endl;
                DPFork::DistOracle::dbg_dump("step");
            }
            ++dbg_step;
        }

        const auto episode_start = std::chrono::steady_clock::now();
        const TimePoint episode_deadline = a0_deterministic_planner
            ? TimePoint::max()
            : episode_start + std::chrono::milliseconds(
                  std::max(0, time_limit));
        int pibt_time = PIBT_RUNTIME_PER_100_AGENTS * env->num_of_agents/100;
        if (pibt_time <= 0){
            pibt_time = 1;
        }
        int flow_budget_ms = std::max(0, time_limit - std::max(MIN_PIBT_TIME, pibt_time * num_steps) - TRAFFIC_FLOW_ASSIGNMENT_END_TIME_TOLERANCE);
        // Review #6: the default budget reserves only a PIBT-rollout slice after
        // the flow/guide setup, so with FW=on the frank_wolfe + 2500-agent guide
        // paths consume the whole episode and the winner-LNS gate (which runs
        // AFTER setup) gets remain<0 and skips improve entirely. When raw WGate
        // is on we cap the setup to a FRACTION (LORR_WLNS_FLOWCAP %, default 35)
        // so the LNS gets a real anytime budget. The EPIBT-init adapter is
        // different: the init itself depends on the full guide/flow quality, and
        // measured 35% cap -> 737 vs 100% cap -> 1067, so default it to 100.
        if (DPFork::WGate::enabled()){
            const char* fc = std::getenv("LORR_WLNS_FLOWCAP");
            const int pct = fc ? std::atoi(fc)
                               : (DPFork::WGate::epibt_init_enabled() ? 100 : 35);
            flow_budget_ms = std::min(flow_budget_ms,
                                      std::max(0, time_limit * pct / 100));
        }
        const DPFork::StaticGuide::DeadlinePolicy static_policy =
            DPFork::StaticGuide::deadline_policy(
                episode_start, flow_budget_ms, DPFork::StaticGuide::active(),
                DPFork::StaticGuide::fw_keep());
        const bool skip_frank_wolfe =
            static_policy.skip_frank_wolfe || DPFork::FWRealloc::enabled();
        const TimePoint guide_astar_end_time = a0_deterministic_planner
            ? TimePoint::max()
            : static_policy.guide_astar_end_time;
        const TimePoint fw_end_time = a0_deterministic_planner
            ? TimePoint::max()
            : static_policy.fw_end_time;
        if (DPFork::TrajMetrics::enabled()) {
            DPFork::TrajMetrics::store().reset_episode();
            DPFork::TrajMetrics::store().observe_heuristic_entries(trajLNS.heuristics.size());
        }

        std::vector<double> local_priority = p;

        const std::vector<State> original_states = env->start_states;
        const int original_timestep = env->curr_timestep;
        const std::vector<DCR> original_decided = decided;

        // Fresh execution tracking for each multi-step planning episode:
        // no ongoing orientation-compensation actions are carried across episodes.
        decided.assign(env->num_of_agents, DCR({-1, DONE::DONE}));

        // --- One-time setup for this planning episode ---
        {
            LorrProf::ScopedPhase prof_setup(
                LorrProf::Phase::PlannerSetup, prof_tick);
            initialize_dummy_goals_if_needed(env);
            setup_multistep_episode_state(env, guide_astar_end_time,
                                          local_priority);
        }
        {
            LorrProf::ScopedPhase prof_guide(
                LorrProf::Phase::GuidePath, prof_tick);
            update_guide_paths_once_for_multistep(
                env, guide_astar_end_time,
                fw_end_time,
                skip_frank_wolfe,
                static_policy.minimum_guide_attempt,
                flow_budget_ms,
                local_priority);
        }

        // EAGER-SEAL (LORR_PRACE prep): drain the lazy dist-to-path caches so
        // the upcoming rollout's get_gp_h queries are READ-ONLY, the
        // prerequisite for lock-free parallel racing (dist_seal.h). Measured +
        // gated so the seal cost and its parity are observable before the
        // parallel harness exists. Single-threaded build phase, here only.
        {
            static const bool seal_on = [] {
                const char* p = std::getenv("LORR_PRACE");
                return p != nullptr && (std::strcmp(p, "on") == 0 ||
                                        std::strcmp(p, "1") == 0);
            }();
            static const bool seal_log = std::getenv("LORR_PRACE_LOG") != nullptr;
            if (seal_on){
                LorrProf::ScopedPhase prof_seal(
                    LorrProf::Phase::Seal, prof_tick);
                const auto t0 = std::chrono::steady_clock::now();
                const int drained = DPFork::seal_traj_dists(trajLNS);
                if (seal_log){
                    const auto us = std::chrono::duration_cast<
                        std::chrono::microseconds>(
                        std::chrono::steady_clock::now() - t0).count();
                    std::fprintf(stderr,
                                 "[SEAL n=%d drained=%d us=%lld]\n",
                                 env->num_of_agents, drained,
                                 static_cast<long long>(us));
                }
            }
        }

        const auto after_setup = std::chrono::steady_clock::now();
        const auto setup_elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(after_setup - episode_start).count();
        run_opgen_shadow_if_enabled(env, episode_deadline);
        // A0's deterministic twin must not inherit the wall-clock-dependent
        // guide rebuild result through require_guide_path priority resets.
        // Advance from the recorded target priorities using only the current
        // closed-loop goal/dead-end state. Normal production planning never
        // enters this branch.
        apply_a0_shadow_priorities(env, local_priority);
        // commit only cross-episode priority update (internal rollout keeps using local_priority only)
        p = local_priority;

        // ---- EPIBT integration point (LORR_EPIBT=on, opt-in per R3) -----
        // EPIBT sits ON TOP of the guidance machinery: phases (1) setup_
        // multistep_episode_state and (2) update_guide_paths_once_for_
        // multistep above ran EXACTLY as in the PIBT path — same
        // flow_end_time budget split — and only the per-step rollout loop
        // below (run_multistep_pibt_once x num_steps + append_actions_and_
        // rollout_states) is replaced. (E0 measured 2026-06-11: the earlier
        // wiring that skipped setup + guide-path/flow and ranked on direct
        // h cost -44% throughput on warehouse.) EPIBT receives the
        // remaining episode budget — the share the per-step loop would
        // have consumed (the loop runs until episode_deadline) — and ranks
        // length-3 ops with the SAME guide-path distance the incumbent
        // PIBT ranks with (get_gp_h via trajLNS; direct-h fallback only
        // for agents without a guide path — see epibt_core.h h_of).
        // Output contract (R4): identical `actions` staging to the loop
        // below — equal-length per-agent vectors, <= num_steps only when
        // the budget runs out — and env is never mutated by EPIBT.
        // Cross-episode bookkeeping parity with the PIBT path:
        //   * p: committed right above (p = local_priority), exactly where
        //     the PIBT path commits it; the rollout loop only ever touches
        //     the local copy, never p.
        //   * p_copy: untouched by plan() in either mode.
        //   * decided: reset + setup above, restored to the pre-episode
        //     snapshot here — the same net effect as the PIBT path's
        //     restore after the loop.
        //   * trajLNS: mutated only by the shared setup/guide/flow phases;
        //     the rollout loop's refresh re-writes tasks with identical
        //     values (goal_locations is fixed within an episode).
        //   * decision: stays all -1 — after the fresh `decided` reset
        //     above, setup's NOT_DONE branch (the only decision write
        //     outside the loop) can never fire.
        //   * prev_states / next_states / prev_decision / occupied /
        //     checked: per-episode scratch, fully rewritten by the next
        //     episode's setup before any read.
        // ---- Anytime-LNS-over-EPIBT gate (LORR_LNS / MapConfig, default OFF) -
        // The winning LMAPF architecture: EPIBT's strong one-shot init refined
        // by an anytime windowed-LNS for the rest of the episode budget. Sits
        // in front of the EPIBT gate (it CALLS EPIBT for the init) and shares
        // the same env-restore contract. The gate keeps EPIBT's already-valid
        // actions if the LNS-improved plan is ever not collision/action-legal
        // (the 34e1bff invalid-action safety net), so it can only ever help.
        // ARCHITECTURE-B winner LNS (LORR_WLNS, default OFF). Self-contained,
        // flow-independent: complete space-time paths to goal + soft collisions
        // + sum-of-path-cost (winner_gate.h). Measured with LORR_FW=off (the FW
        // budget reinvested in this anytime LNS) and against LORR_FW=on.
        // OP5 no longer replaces this incumbent rollout. Its default-OFF random
        // refiner runs after the environment is restored and keeps this block
        // unless the OP5 candidate is feasible and strictly improves it.
        if (DPFork::WGate::enabled()){
            LorrProf::ScopedPhase prof_wlns(
                LorrProf::Phase::Wlns, prof_tick);
            DPFork::WGate::plan(actions, env, num_steps, dummy_goals,
                                &trajLNS, episode_deadline);
            {
                LorrProf::ScopedPhase prof_restore(
                    LorrProf::Phase::EnvRestore, prof_tick);
                decided = original_decided;
            }
            apply_committed_actions_if_enabled(env, actions);
            emit_accept_followups_if_enabled(env, actions);
            emit_trajlns_log_if_enabled(env);
            return;
        }
        if (DPFork::Lns::enabled()){
            LorrProf::ScopedPhase prof_lns(
                LorrProf::Phase::Lns, prof_tick);
            const auto now = std::chrono::steady_clock::now();
            int lns_budget_ms = static_cast<int>(
                std::chrono::duration_cast<std::chrono::milliseconds>(
                    episode_deadline - now).count());
            if (lns_budget_ms < 0) lns_budget_ms = 0;
            DPFork::Lns::plan(lns_budget_ms, actions, env, num_steps,
                              dummy_goals, &trajLNS, episode_deadline);
            {
                LorrProf::ScopedPhase prof_restore(
                    LorrProf::Phase::EnvRestore, prof_tick);
                decided = original_decided;
            }
            apply_committed_actions_if_enabled(env, actions);
            emit_accept_followups_if_enabled(env, actions);
            emit_trajlns_log_if_enabled(env);
            return;
        }
        if (EPIBT::enabled()){
            LorrProf::ScopedPhase prof_epibt(
                LorrProf::Phase::Epibt, prof_tick);
            const auto now = std::chrono::steady_clock::now();
            int epibt_budget_ms = static_cast<int>(
                std::chrono::duration_cast<std::chrono::milliseconds>(
                    episode_deadline - now).count());
            if (epibt_budget_ms < 0) epibt_budget_ms = 0;
            bool epibt_race_accepted = false;
            const bool epibt_race_requested = DPFork::EpibtRace::enabled();
            const bool epibt_race_supported = !EPIBT::age_enabled();
            if (epibt_race_requested && epibt_race_supported) {
                const int requested_k = DPFork::EpibtRace::race_k();
                const int race_k = DPFork::EpibtRace::effective_k(requested_k);
                const DPFork::EpibtRace::ParallelSafety parallel_safety =
                    DPFork::EpibtRace::parallel_safety(env->num_of_agents);
                const char* parallel_guard = "ok";
                const bool parallel_ok =
                    race_k > 1 && Congestion::cong_w() == 0 &&
                    parallel_safety.safe;
                if (race_k <= 1) {
                    parallel_guard = "k1";
                } else if (Congestion::cong_w() != 0) {
                    parallel_guard = "congestion";
                } else if (!parallel_safety.safe) {
                    parallel_guard = parallel_safety.reason;
                }
                if (parallel_ok) {
                    DPFork::seal_traj_dists(trajLNS);
                    DPFork::seal_heuristics(trajLNS);
                }
                std::vector<int> h_start(env->num_of_agents, 0);
                for (int i = 0; i < env->num_of_agents; ++i) {
                    h_start[i] = get_gp_h(trajLNS, i,
                                          original_states[i].location);
                }
                DPFork::EpibtRace::PlanRequest request;
                request.time_limit_ms = epibt_budget_ms;
                request.num_steps = num_steps;
                request.k = race_k;
                request.parallel = parallel_ok;
                request.lns = &trajLNS;
                request.dummy_goals = dummy_goals;
                request.score =
                    [&](const std::vector<std::vector<Action>>& block) {
                        return score_action_block(env, block, original_states,
                                                  h_start);
                    };
                const DPFork::EpibtRace::PlanResult race =
                    DPFork::EpibtRace::plan(env, request);
                actions = race.actions;
                int worker_budget_sum = 0;
                for (int budget : race.worker_budget_ms) {
                    worker_budget_sum += budget;
                }
                if (!race.scores.empty()) {
                    epibt_race_accepted =
                        race.best_index > 0 &&
                        race.scores[static_cast<std::size_t>(race.best_index)] >
                            race.scores[0];
                }
                std::cerr << "[RACE] kind=epibt"
                          << " workers=" << race.workers
                          << " parallel=" << (race.parallel ? 1 : 0)
                          << " parallel_guard=" << parallel_guard
                          << " flips_per_worker=" << race.flips_per_worker
                          << " worker_budget_sum_ms=" << worker_budget_sum
                          << " score_spread=" << race.score_spread
                          << " accepted=" << (epibt_race_accepted ? 1 : 0)
                          << " wall_us=" << race.wall_us
                          << " cpu_us=" << race.cpu_us
                          << " speedup="
                          << (race.wall_us > 0
                                  ? static_cast<double>(race.cpu_us) /
                                        static_cast<double>(race.wall_us)
                                  : 0.0)
                          << " shared_hash_before=0x" << std::hex
                          << race.shared_hash_before
                          << " shared_hash_after=0x" << race.shared_hash_after
                          << std::dec << "\n";
                if (DPFork::EpibtRace::mem_log_enabled()) {
                    const DPFork::EpibtRace::MemoryEstimate mem =
                        DPFork::EpibtRace::estimate_memory(
                            env->map.size(), num_steps + 1,
                            env->num_of_agents, race.workers);
                    std::cerr << "[RACE_MEM] shared_bytes=" << mem.shared_bytes
                              << " worker_bytes=" << mem.worker_bytes
                              << " workers=" << race.workers
                              << " worker_model=core_clone"
                              << " sharedro_workerstate=0"
                              << " total_bytes=" << mem.total_bytes << "\n";
                }
                if (epibt_race_accepted && DPFork::RaceAcceptLog::enabled()) {
                    const std::vector<int> before_h =
                        action_block_h_end(env, race.first_actions,
                                           original_states);
                    const std::vector<int> after_h =
                        action_block_h_end(env, actions, original_states);
                    DPFork::RaceAcceptLog::Summary summary =
                        DPFork::RaceAcceptLog::summarize(
                            race.first_actions, actions, before_h, after_h,
                            race.scores.empty() ? 0 : race.scores[0],
                            race.scores[static_cast<std::size_t>(
                                race.best_index)]);
                    summary.episode = env->system_timestep;
                    record_accept_if_enabled(summary, actions);
                }
                if (epibt_race_accepted &&
                    DPFork::RaceWriteback::traj_enabled()) {
                    const DPFork::RaceWriteback::ApplyStats wb =
                        DPFork::RaceWriteback::apply_traj_writeback(
                            trajLNS, env, original_states, actions);
                    std::cerr << "[WB] mode=traj"
                              << " written=" << wb.written
                              << " skipped_goal=" << wb.skipped_goal
                              << " skipped_join=" << wb.skipped_join
                              << " skipped_invalid=" << wb.skipped_invalid
                              << " skipped_threshold=" << wb.skipped_threshold
                              << " d2p_rebuilt=" << wb.d2p_rebuilt
                              << " soc_delta=" << wb.soc_delta << "\n";
                } else if (epibt_race_accepted &&
                           DPFork::RaceWriteback::commit_enabled()) {
                    const DPFork::RaceWriteback::CommitStats wb =
                        DPFork::RaceWriteback::apply_commit_writeback(
                            env, original_states, actions);
                    emit_commit_stats("commit_store", wb);
                }
            } else {
                if (epibt_race_requested && !epibt_race_supported) {
                    std::cerr << "[RACE] kind=epibt skipped=epibt_age\n";
                }
                EPIBT::core().plan(epibt_budget_ms, actions, env, num_steps,
                                   dummy_goals, &trajLNS);
            }
            if (!epibt_race_accepted) {
                apply_committed_actions_if_enabled(env, actions);
            }
            // EPIBT never touches env->start_states / curr_timestep (R4),
            // so only `decided` needs the PIBT path's restore.
            {
                LorrProf::ScopedPhase prof_restore(
                    LorrProf::Phase::EnvRestore, prof_tick);
                decided = original_decided;
            }
            emit_accept_followups_if_enabled(env, actions);
            emit_trajlns_log_if_enabled(env);
            return;
        }

        // P1 dynamic priority cap (LORR_DYN_FLEET, NMS-2024 port): refresh
        // the closest-to-completing active mask once per episode, then drop
        // parked agents into a deep-negative priority band (the weight-0
        // WAIT yield analog; base priorities live in (0,1) with +1/step and
        // +10 dead-end bumps, so p_copy-1e6 cannot be crossed back). The
        // per-step refresh re-pins the band and the self-cell steering
        // override. Placed AFTER `p = local_priority` (episode-local, never
        // pollutes cross-episode priorities) and BEFORE the post-setup
        // snapshot (racing/refine/anneal rollouts inherit the band). OFF =>
        // empty mask parks nobody => byte-identical.
        if (DPFork::DynFleet::enabled()){
            const int dyn_n = env->num_of_agents;
            std::vector<long long> remaining(dyn_n, 0);
            std::vector<char> has_goal(dyn_n, 0);
            for (int i = 0; i < dyn_n; i++){
                if (env->goal_locations[i].empty()) continue;
                has_goal[i] = 1;
                remaining[i] =
                    get_gp_h(trajLNS, i, original_states[i].location);
            }
            const int dyn_k = DPFork::DynFleet::budget(
                dyn_n, DPFork::PlannerCap::effective_cap(env),
                DPFork::DynFleet::alpha());
            DPFork::DynFleet::refresh_active_mask(
                DPFork::DynFleet::select_active(dyn_n, dyn_k, remaining,
                                                has_goal));
            for (int i = 0; i < dyn_n; i++){
                if (DPFork::DynFleet::parked(i))
                    local_priority[i] = p_copy[i] - 1e6;
            }
        }

        // Restart-racing snapshots (LORR_RESTARTS, R3 default OFF — the
        // gate guards the copies so OFF pays nothing). The post-setup state
        // is t0 for every restart rollout: `decided` as setup left it and
        // the committed local_priority BEFORE the per-step refreshes
        // mutate it.
        std::vector<DCR> post_setup_decided;
        std::vector<double> post_setup_priority;
        // The snapshot (t0 for every restart/refine rollout) is guarded so OFF
        // pays nothing. Refine reuses the SAME post-setup snapshot as restart
        // racing (its workers call run_one_restart), so it must request the copy
        // too -- else run_refine_racing would jitter an EMPTY priority vector and
        // index out of bounds (the LORR_REFINE=on-only segfault this guards).
        if (Restarts::planner_enabled() || Refine::enabled() ||
            AnnealExec::enabled()){
            post_setup_decided = decided;
            post_setup_priority = local_priority;
        }

        /*CONG-HOOK*/ // Live congestion counter (LORR_CONG, R3 default
        // OFF — one cached-int check when off): rebuild at the rollout
        // start — reset, then seed with every agent's current cell
        // (env->start_states == this episode's t0 positions here). The
        // per-step accumulation lives in append_actions_and_rollout_
        // states; causalPIBT consumes level() in its successor ranking.
        if (Congestion::cong_w() > 0){
            Congestion::counter().begin_episode(env);
        }

        // SM2(b) local guidance (LORR_PHI, default OFF — docs/SMALLMAP_PLAN.md
        // §5). Rebuild the per-agent reference paths + step-indexed SoftCT from
        // the t0 positions each tick; causalPIBT consumes chi() in its ranking.
        // The heuristic is get_gp_h, so the lanes/flow guide distances (the
        // banked assets) are inherited into the reference-path cost. OFF pays a
        // single cached gate check. [PHI] fields are reset here so the emit
        // below reports this tick's build + rollout counters.
        if (LocalPhi::enabled() && env->num_of_agents > 0){
            const int N = env->num_of_agents;
            std::vector<int> phi_starts(N), phi_goals(N), phi_realized(N, 0);
            for (int i = 0; i < N; ++i){
                phi_starts[i] = env->start_states[i].location;
                const int g = trajLNS.tasks.at(i);
                phi_goals[i] = (g >= 0 && g < static_cast<int>(env->map.size()))
                                   ? g
                                   : phi_starts[i];
            }
            LocalPhi::BuildParams pp;
            pp.alpha = LocalPhi::alpha();
            pp.m = LocalPhi::m_iters();
            pp.horizon = LocalPhi::horizon();
            pp.frozen_ct = LocalPhi::frozen_ct();
            LocalPhi::reset_fields();
            LocalPhi::build_episode(
                env, phi_starts, phi_goals,
                [&](int a, int c) { return get_gp_h(trajLNS, a, c); },
                phi_realized, pp);
        }

        const bool task_chain_snapshot_needed =
            ErrandLookthrough::enabled() || AnnealExec::enabled();
        const std::vector<std::vector<int>> rollout_task_chains =
            task_chain_snapshot_needed
                ? snapshot_remaining_task_chains(env)
                : std::vector<std::vector<int>>{};
        const auto rollout_task_chain_snapshot =
            ErrandLookthrough::snapshot_task_chains(rollout_task_chains);
        const bool progressive_anneal =
            anneal_strategy == AnytimeStrategy::kPortalPhase &&
            AnnealExec::enabled() &&
            Restarts::restarts_par_enabled() &&
            AnnealExec::progressive_requested(AnnealExec::max_iters()) &&
            Congestion::cong_w() == 0 && !LocalPhi::enabled() &&
            !H0Probe::anti_osc_enabled();
        AnnealExec::ProgressiveHorizons anneal_horizons;
        if (progressive_anneal) {
            anneal_horizons = AnnealExec::p90_progressive_horizons(
                next_errand_distance_samples(env, rollout_task_chains),
                AnnealExec::deep_search_horizon_cap(num_steps));
        } else {
            anneal_horizons.steps.push_back(num_steps);
        }
        const int rollout_steps = progressive_anneal
            ? AnnealExec::incumbent_rollout_steps(num_steps, anneal_horizons)
            : (anneal_horizons.steps.empty()
                   ? num_steps : anneal_horizons.steps.back());
        const int anneal_search_steps = anneal_horizons.steps.empty()
            ? num_steps : anneal_horizons.steps.back();
        const PersistentPortalGuidance incumbent_portal_guidance =
            AnnealExec::enabled() &&
                    anneal_strategy == AnytimeStrategy::kPortalPhase
                ? snapshot_persistent_portal_guidance(env, original_states)
                : PersistentPortalGuidance{};

        {
            LorrProf::ScopedPhase prof_rollout(
                LorrProf::Phase::PibtRollout, prof_tick);
            // The incumbent rollout now runs on a per-rollout RolloutCtx seeded
            // from the post-setup globals (init_ctx_from_globals), so env is
            // never mutated and the rollout is self-contained — byte-identical
            // to the in-place version (same step-0-no-refresh shape, same
            // legacy rand() tie-break stream).
            RolloutCtx ctx;
            init_ctx_from_globals(ctx, env, decided, original_states,
                                  original_timestep,
                                  a0_closed_loop_tiebreak_source(),
                                  rollout_task_chain_snapshot,
                                  A0Oracle::use_deterministic_candidate_quota(
                                      a0_probe_config()));
            if (incumbent_portal_guidance.catalog != nullptr) {
                ctx.set_portal_guidance(
                    incumbent_portal_guidance.catalog,
                    incumbent_portal_guidance.selection);
            }
            for (int step = 0; step < rollout_steps; step++){
                if (std::chrono::steady_clock::now() >= episode_deadline){
                    break;
                }
                std::vector<Action> one_step_actions;
                // After step 0, only run PIBT + rollout (no guide path recompute and no FW)
                if (step > 0){
                    refresh_multistep_step_state(ctx, env, local_priority);
                }
                run_multistep_pibt_once(ctx, env, local_priority, one_step_actions);
                append_actions_and_rollout_states(ctx, env, actions, one_step_actions);
            }
        }
        if (DPFork::GuideAdmission::prog_log_enabled()) {
            DPFork::DistOracle::emit_altq_log(
                std::cerr, env->system_timestep);
        }
        // [PHI] per-tick counters for the SM2(b) gate (chi_hits/off_path are
        // exact in this single-threaded main rollout; best-effort if combined
        // with parallel racing, which only reads the SoftCT). The R4 kill
        // criterion watches whether these move rot%/deadhead in the A/B.
        if (LocalPhi::enabled()){
            const LocalPhi::Fields& pf = LocalPhi::fields();
            std::cerr << "[PHI] t=" << env->system_timestep
                      << " built=" << pf.built << " refined=" << pf.refined
                      << " chi_hits=" << pf.chi_hits
                      << " off_path=" << pf.off_path << "\n";
        }
        // [DOORWAIT] cumulative engagement: how many times the wait-at-door
        // penalty fired (per feedback_assert_engagement_not_env). A flat 0 with
        // the gate on means the mechanism never engaged — a null for the wrong
        // reason; a rising count is the proof the penalty reached PIBT.
        if (RoomZones::door_wait_enabled() && RoomZones::instance().built()){
            std::cerr << "[DOORWAIT] t=" << env->system_timestep
                      << " hits=" << RoomZones::instance().door_wait_count()
                      << " w=" << RoomZones::door_wait_w() << "\n";
        }
        if (RoomZones::door_rot_enabled() && RoomZones::instance().built()){
            std::cerr << "[DOORROT] t=" << env->system_timestep
                      << " hits=" << RoomZones::instance().door_rot_count()
                      << " w=" << RoomZones::door_rot_w() << "\n";
        }

        // restore env state after internal rollout simulation
        {
            LorrProf::ScopedPhase prof_restore(
                LorrProf::Phase::EnvRestore, prof_tick);
            env->start_states = original_states;
            env->curr_timestep = original_timestep;
        }
        apply_committed_actions_if_enabled(env, actions);

        // Restart racing (opt-in): race permuted rollouts against the
        // staged block within the leftover episode budget and keep the
        // best. If no restart fits the budget, `actions` is exactly the
        // incumbent block — behavior identical to today.
        bool race_accepted = false;
        std::vector<std::vector<Action>> race_before_actions;
        if (DPFork::RaceAcceptLog::enabled() &&
            (DPFork::Op5::enabled() || Restarts::planner_enabled() ||
             Refine::enabled())) {
            race_before_actions = actions;
        }
        if (DPFork::Op5::enabled()) {
            LorrProf::ScopedPhase prof_op5_refiner(
                LorrProf::Phase::RestartRacing, prof_tick);
            race_accepted = run_op5_refiner(
                env, episode_deadline, num_steps, original_states, actions);
        }
        if (Restarts::planner_enabled()){
            LorrProf::ScopedPhase prof_restarts(
                LorrProf::Phase::RestartRacing, prof_tick);
            race_accepted = run_restart_racing(
                env, episode_deadline, num_steps, original_states,
                original_timestep, post_setup_decided, post_setup_priority,
                rollout_task_chain_snapshot, actions);
        }

        // Refine racing (opt-in, LORR_REFINE): flow-aware destroy-repair
        // best-of-K over the committed block, no-worse-than-base + no-collision.
        // Runs on whatever episode budget is left (after restart racing if both
        // are on). OFF (the eval box sets no env) => not called => the committed
        // block is exactly the incumbent, byte-identical to today.
        if (Refine::enabled()){
            LorrProf::ScopedPhase prof_refine(
                LorrProf::Phase::RestartRacing, prof_tick);
            race_accepted = run_refine_racing(
                env, episode_deadline, num_steps, original_states,
                original_timestep, post_setup_decided, post_setup_priority,
                rollout_task_chain_snapshot, actions) || race_accepted;
        }

        // AE-1 realized-domain annealing (opt-in, LORR_ANNEAL_EXEC): a
        // Metropolis walk proposes alternatives. Writeback is allowed only
        // when the shared executor staging kernel predicts a strict milestone
        // gain from executor-reachable actions; arena replay is diagnostic.
        // OFF (the eval box sets no env) => not called => byte-identical.
        if (AnnealExec::enabled()){
            LorrProf::ScopedPhase prof_anneal(
                LorrProf::Phase::RestartRacing, prof_tick);
            const TimePoint anneal_deadline = progressive_anneal
                ? std::min(
                      episode_deadline,
                      episode_start + std::chrono::microseconds(
                          AnnealExec::progressive_window_budget_us(time_limit)))
                : episode_deadline;
            race_accepted = run_anneal_exec(
                env, anneal_deadline, anneal_search_steps, anneal_horizons,
                original_states,
                original_timestep, post_setup_decided, post_setup_priority,
                rollout_task_chains, actions) || race_accepted;
        }

        if (race_accepted && DPFork::RaceAcceptLog::enabled() &&
            !race_before_actions.empty()) {
            std::vector<int> h_start(env->num_of_agents, 0);
            for (int i = 0; i < env->num_of_agents; ++i) {
                h_start[i] = get_gp_h(trajLNS, i, original_states[i].location);
            }
            const long long before_score =
                score_action_block(env, race_before_actions, original_states,
                                   h_start);
            const long long after_score =
                score_action_block(env, actions, original_states, h_start);
            DPFork::RaceAcceptLog::Summary summary =
                DPFork::RaceAcceptLog::summarize(
                    race_before_actions, actions,
                    action_block_h_end(env, race_before_actions,
                                       original_states),
                    action_block_h_end(env, actions, original_states),
                    before_score, after_score);
            summary.episode = env->system_timestep;
            record_accept_if_enabled(summary, actions);
        }

        if (race_accepted && DPFork::RaceWriteback::traj_enabled()){
            const DPFork::RaceWriteback::ApplyStats wb =
                DPFork::RaceWriteback::apply_traj_writeback(
                    trajLNS, env, original_states, actions);
            std::cerr << "[WB] mode=traj"
                      << " written=" << wb.written
                      << " skipped_goal=" << wb.skipped_goal
                      << " skipped_join=" << wb.skipped_join
                      << " skipped_invalid=" << wb.skipped_invalid
                      << " skipped_threshold=" << wb.skipped_threshold
                      << " d2p_rebuilt=" << wb.d2p_rebuilt
                      << " soc_delta=" << wb.soc_delta << "\n";
        } else if (race_accepted && DPFork::RaceWriteback::commit_enabled()){
            const DPFork::RaceWriteback::CommitStats wb =
                DPFork::RaceWriteback::apply_commit_writeback(
                    env, original_states, actions);
            emit_commit_stats("commit_store", wb);
        }

        // Deep anytime search is internal evidence, not an executor contract.
        // Return only the framework-requested prefix; otherwise a 128-step
        // candidate survives across future replans with stale tasks/traffic.
        if (rollout_steps > num_steps) {
            actions = AnnealExec::committed_prefix(actions, num_steps);
        }

        // ---- Rescue valve (LORR_RESCUE, opt-in, default OFF) -------------
        // Stall-triggered LaCAM deadlock rescue (rescue_valve.h,
        // NOVEL_ARCHITECTURE_PROPOSALS 5.1). After the committed block exists,
        // detect a small wait-blocked dependency cycle and, on a HARD node
        // budget, solve just that subset with the rest of the fleet walled off,
        // overriding only the FIRST step of the rescued agents. When the gate is
        // OFF the streak tracker never advances and no override is applied, so
        // the committed block is byte-identical to today. The static map grid is
        // built once (the occupancy never changes across ticks).
        if (Rescue::enabled() && env->num_of_agents > 1) {
            static Rescue::StreakTracker rescue_streaks;
            static Lacam::Grid rescue_grid;
            static bool rescue_grid_ready = false;
            if (!rescue_grid_ready) {
                rescue_grid = Lacam::grid_from_env(env);
                rescue_grid_ready = true;
            }
            const int n = env->num_of_agents;
            std::vector<int> locs(n);
            std::vector<Lacam::State> poses(n);
            std::vector<int> goal(n);
            std::vector<int> committed_next(n);
            std::vector<std::uint8_t> wait_committed(n, 1);
            for (int i = 0; i < n; ++i) {
                const int loc = env->curr_states[i].location;
                int ori = env->curr_states[i].orientation;
                if (ori < 0 || ori > 3) ori = 0;
                locs[i] = loc;
                poses[i] = Lacam::State{loc, ori};
                goal[i] = env->goal_locations[i].empty()
                              ? loc
                              : env->goal_locations[i].front().first;
                int nxt = loc;
                if (!actions[i].empty() && actions[i][0] == FW) {
                    const int fc = rescue_grid.forward_cell(loc, ori);
                    if (fc >= 0) nxt = fc;
                }
                committed_next[i] = nxt;
                wait_committed[i] = (nxt == loc) ? 1 : 0;
            }
            const std::vector<int>& streak = rescue_streaks.update(locs);
            Lacam::ensure_lns_orient_ready(env);
            const Lacam::CostToGo h = Lacam::lns_orient_cost_to_go(env);
            std::vector<int> S = Rescue::detect_cycle(
                rescue_grid, poses, goal, streak, wait_committed,
                Rescue::min_stuck(), Rescue::max_subset(), h);
            if (static_cast<int>(S.size()) >= 2) {
                std::vector<std::uint8_t> in_S(n, 0);
                for (const int a : S) in_S[a] = 1;
                std::vector<int> obstacle_cells;
                obstacle_cells.reserve(2 * n);
                for (int j = 0; j < n; ++j) {
                    if (in_S[j]) continue;
                    obstacle_cells.push_back(locs[j]);
                    if (committed_next[j] != locs[j])
                        obstacle_cells.push_back(committed_next[j]);
                }
                Rescue::Moves mv = Rescue::solve_subset(
                    rescue_grid, S, poses, goal, obstacle_cells,
                    Rescue::budget(), Rescue::window(),
                    static_cast<std::uint32_t>(prof_tick), h);
                if (mv.solved) {
                    const std::size_t bl =
                        actions[0].empty() ? std::size_t{1} : actions[0].size();
                    for (std::size_t k = 0; k < mv.agents.size(); ++k) {
                        const int a = mv.agents[k];
                        actions[a].assign(bl, W);
                        actions[a][0] = static_cast<Action>(mv.actions[k]);
                    }
                    std::cerr << "[RESCUE] t=" << prof_tick
                              << " subset=" << mv.agents.size()
                              << " expansions=" << mv.expansions << std::endl;
                }
            }
        }

        // ---- Junction reservation scheduling (LORR_JUNC_RESERVE, opt-in) --
        // Space-time tile reservation at degree>=3 junctions
        // (junction_reservation.h, NOVEL_ARCHITECTURE_PROPOSALS 5.2). After the
        // committed block exists, order junction entries by planner priority and
        // HOLD (WAIT) the lower-priority agent of any junction contention. This
        // never REORDERS a committed plan (the BTPG -74.8% failure mode) -- a
        // held agent only waits, always collision-safe, and the executor's
        // vertex/edge/swap board is the final guarantee. OFF => no hold applied,
        // byte-identical. The junction map is built once (occupancy is static).
        if (JuncReserve::enabled() && env->num_of_agents > 1) {
            static std::vector<std::uint8_t> junc_is;
            static bool junc_ready = false;
            if (!junc_ready) {
                std::vector<std::uint8_t> walk(env->map.size());
                for (std::size_t i = 0; i < env->map.size(); ++i)
                    walk[i] = (env->map[i] == 0) ? 1 : 0;
                junc_is = JuncReserve::junction_cells(env->rows, env->cols, walk);
                junc_ready = true;
            }
            const int n = env->num_of_agents;
            const int H = JuncReserve::horizon();
            std::vector<std::vector<int>> paths(n);
            for (int i = 0; i < n; ++i) {
                int loc = env->curr_states[i].location;
                int ori = env->curr_states[i].orientation;
                if (ori < 0 || ori > 3) ori = 0;
                paths[i].push_back(loc);
                const int steps = actions[i].empty()
                                      ? 0
                                      : std::min<int>(H, static_cast<int>(actions[i].size()));
                for (int t = 0; t < steps; ++t) {
                    const Action a = actions[i][t];
                    if (a == FW) {
                        const int r = loc / env->cols, c = loc % env->cols;
                        int nr = r, nc = c;
                        if (ori == 0) nc = c + 1; else if (ori == 1) nr = r + 1;
                        else if (ori == 2) nc = c - 1; else nr = r - 1;
                        if (nr >= 0 && nr < env->rows && nc >= 0 && nc < env->cols) {
                            const int nl = nr * env->cols + nc;
                            if (env->map[nl] == 0) loc = nl;  // else blocked, stay
                        }
                    } else if (a == CR) {
                        ori = (ori + 1) & 3;
                    } else if (a == CCR) {
                        ori = (ori + 3) & 3;
                    }
                    paths[i].push_back(loc);
                }
            }
            std::vector<int> order(n);
            for (int i = 0; i < n; ++i) order[i] = i;
            std::stable_sort(order.begin(), order.end(),
                             [&](int a, int b) { return p[a] > p[b]; });
            JuncReserve::Decision d =
                JuncReserve::schedule(junc_is, paths, order, H);
            if (d.held > 0) {
                const std::size_t bl =
                    actions[0].empty() ? std::size_t{1} : actions[0].size();
                for (int i = 0; i < n; ++i)
                    if (d.hold[i]) actions[i].assign(bl, W);
                std::cerr << "[JUNCRES] t=" << prof_tick
                          << " entries=" << d.junction_entries
                          << " held=" << d.held << std::endl;
            }
        }

        // Deep, executor-causal door recovery. LORR_DOOR_DETOUR now owns this
        // room-default mechanism with an explicit env kill switch.
        // Door-direction leases survive the
        // short executor blocks, while each boundary re-plans from the actual
        // state with a 512-step, all-logical-core WinnerLns search. The
        // lease reverses only on physical side-change receipts; no alternate
        // door is required.
        if (DoorDetour::enabled() && has_room_wall_signature(env) &&
            RoomZones::instance().built()) {
            static Lacam::Grid service_grid;
            static DoorJam::ServiceWiringState service_state;
            if (service_grid.cells() != static_cast<int>(env->map.size())) {
                service_grid = Lacam::grid_from_env(env);
            }
            const long long remaining_us =
                std::chrono::duration_cast<std::chrono::microseconds>(
                    episode_deadline - std::chrono::steady_clock::now()).count();
            const auto service_start = std::chrono::steady_clock::now();
            DoorJam::EnvironmentServiceResult service =
                DoorJam::evaluate_environment_service_recovery(
                    service_state, env, service_grid,
                    RoomZones::instance().door_cells(), original_states, actions,
                    num_steps, remaining_us,
                    static_cast<std::uint32_t>(prof_tick) * 2654435761u + 41u);
            const long long service_us =
                std::chrono::duration_cast<std::chrono::microseconds>(
                    std::chrono::steady_clock::now() - service_start).count();
            const bool emitted = service.actions.size() == actions.size() &&
                                 !service.actions.empty();
            if (DoorJam::should_log_service(service, prof_tick)) {
                DoorJam::log_service_result(
                    std::cerr, service, env->system_timestep, service_us);
            }
            if (emitted) actions = std::move(service.actions);
            service_state = std::move(service.state);
        }

        // LORR_LTM: learn the Lightweight Traffic Map from THIS episode's
        // committed first move per agent, then decay + renormalise so the NEXT
        // episode's guide-path A* (search.cpp) routes off the observed
        // congestion. Forward -> a directed edge in the agent's orientation
        // (== get_d of the move, see pibt.cpp rot); a wait off-goal -> vertex
        // congestion spread to outgoing edges; rotations traverse no edge.
        // Gate OFF costs nothing.
        if (LtmField::enabled() && LtmField::instance().built()) {
            LtmField& ltm = LtmField::instance();
            for (int i = 0; i < env->num_of_agents; ++i) {
                if (actions[i].empty()) continue;
                const int loc = env->curr_states[i].location;
                const int ori = env->curr_states[i].orientation;
                if (actions[i][0] == FW) {
                    ltm.record_move(loc, ori);
                } else if (actions[i][0] == W) {
                    const bool at_goal =
                        !env->goal_locations[i].empty() &&
                        loc == env->goal_locations[i][0].first;
                    ltm.record_wait(loc, at_goal);
                }
            }
            ltm.step();
            // R2: low-rate engagement proof (works without LORR_WLNS_LOG) --
            // recorded grows, nonzero/maxw show the map actually penalises edges.
            static int s_ltmlog = 0;
            if (s_ltmlog < 3 || (s_ltmlog % 100) == 0)
                std::fprintf(stderr,
                             "[LTM ep=%d recorded=%lld nonzero=%d maxw=%d "
                             "pmax=%d]\n",
                             s_ltmlog, ltm.recorded(), ltm.nonzero_penalties(),
                             ltm.max_penalty(), LtmField::pmax());
            ++s_ltmlog;
        }

        decided = original_decided;
        emit_accept_followups_if_enabled(env, actions);
        emit_trajlns_log_if_enabled(env);
    }
}
