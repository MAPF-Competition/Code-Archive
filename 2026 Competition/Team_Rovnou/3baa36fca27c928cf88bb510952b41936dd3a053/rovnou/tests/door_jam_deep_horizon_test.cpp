// RED-first feasibility contract for persistent door congestion.
//
// Detection is deliberately multi-tick and executor-causal: it observes actual
// states across planner boundaries and measures physical door service. Recovery
// evaluates an adaptive 96-256 step queue-clearance plan, so a one-step/local
// penalty cannot satisfy this contract.

#include <cassert>
#include <cstddef>
#include <set>
#include <vector>

#include "../../src/dp_fork/door_jam_horizon.h"
#include "../../src/dp_fork/door_jam_recovery.h"
#include "../../src/dp_fork/door_recovery_merge.h"
#include "../../src/dp_fork/door_service_controller.h"
#include "../../src/dp_fork/door_service_runtime.h"
#include "../../src/dp_fork/lacam_lns.h"
#include "../../src/dp_fork/winner_lns.h"

namespace {

using DPFork::DoorJam::AgentFrame;
using DPFork::DoorJam::DetectorConfig;
using DPFork::DoorJam::Frame;
using DPFork::DoorJam::Trace;
using namespace DPFork::Lacam;

using AgentPaths = std::vector<DPFork::WLns::Path>;

bool legal_transition(const Grid& grid, const State& from, const State& to) {
    if (from == to) return true;
    if (from.loc == to.loc &&
        (to.ori == rotate_cw(from.ori) ||
         to.ori == rotate_ccw(from.ori))) {
        return true;
    }
    return to.ori == from.ori &&
           to.loc == grid.forward_cell(from.loc, from.ori);
}

bool conflict_free_plan(const Grid& grid, const Config& starts,
                        const Plan& plan) {
    if (plan.empty() || plan.front() != starts) return false;
    const int agents = static_cast<int>(starts.size());
    for (std::size_t tick = 1; tick < plan.size(); ++tick) {
        std::set<int> occupied;
        for (int agent = 0; agent < agents; ++agent) {
            if (!legal_transition(grid, plan[tick - 1][agent],
                                  plan[tick][agent])) {
                return false;
            }
            if (!occupied.insert(plan[tick][agent].loc).second) return false;
        }
        for (int lhs = 0; lhs < agents; ++lhs) {
            for (int rhs = lhs + 1; rhs < agents; ++rhs) {
                const bool swapped =
                    plan[tick - 1][lhs].loc == plan[tick][rhs].loc &&
                    plan[tick - 1][rhs].loc == plan[tick][lhs].loc &&
                    plan[tick - 1][lhs].loc != plan[tick][lhs].loc;
                if (swapped) return false;
            }
        }
    }
    return true;
}

int final_goal_hits(const Plan& plan, const std::vector<int>& goals) {
    if (plan.empty()) return 0;
    int hits = 0;
    for (std::size_t agent = 0; agent < goals.size(); ++agent) {
        if (plan.back()[agent].loc == goals[agent]) ++hits;
    }
    return hits;
}

double active_no_progress_ratio(const Plan& plan,
                                const std::vector<int>& goals) {
    long long active_steps = 0;
    long long held_steps = 0;
    for (std::size_t tick = 1; tick < plan.size(); ++tick) {
        for (std::size_t agent = 0; agent < goals.size(); ++agent) {
            if (plan[tick - 1][agent].loc == goals[agent]) continue;
            ++active_steps;
            if (plan[tick][agent].loc == plan[tick - 1][agent].loc) {
                ++held_steps;
            }
        }
    }
    return active_steps == 0
        ? 0.0
        : static_cast<double>(held_steps) / active_steps;
}

bool conflict_free_paths(const Grid& grid, const Config& starts,
                         const AgentPaths& paths) {
    if (paths.size() != starts.size() || paths.empty()) return false;
    const std::size_t ticks = paths.front().size();
    if (ticks == 0) return false;
    for (std::size_t agent = 0; agent < paths.size(); ++agent) {
        if (paths[agent].size() != ticks || paths[agent].front() != starts[agent]) {
            return false;
        }
    }
    for (std::size_t tick = 1; tick < ticks; ++tick) {
        std::set<int> occupied;
        for (std::size_t agent = 0; agent < paths.size(); ++agent) {
            if (!legal_transition(grid, paths[agent][tick - 1],
                                  paths[agent][tick])) {
                return false;
            }
            if (!occupied.insert(paths[agent][tick].loc).second) return false;
        }
        for (std::size_t lhs = 0; lhs < paths.size(); ++lhs) {
            for (std::size_t rhs = lhs + 1; rhs < paths.size(); ++rhs) {
                const bool swapped =
                    paths[lhs][tick - 1].loc == paths[rhs][tick].loc &&
                    paths[rhs][tick - 1].loc == paths[lhs][tick].loc &&
                    paths[lhs][tick - 1].loc != paths[lhs][tick].loc;
                if (swapped) return false;
            }
        }
    }
    return true;
}

int final_agent_path_goal_hits(const AgentPaths& paths,
                               const std::vector<int>& goals) {
    int hits = 0;
    for (std::size_t agent = 0; agent < goals.size(); ++agent) {
        if (!paths[agent].empty() && paths[agent].back().loc == goals[agent]) {
            ++hits;
        }
    }
    return hits;
}

int queued_near_door(const Grid& grid, const AgentPaths& paths,
                     const std::vector<int>& agents, int door, int radius,
                     const std::vector<int>& goals) {
    int queued = 0;
    const int door_row = door / grid.cols;
    const int door_col = door % grid.cols;
    for (int agent : agents) {
        const int location = paths[agent].back().loc;
        if (location == goals[agent]) continue;
        const int row = location / grid.cols;
        const int col = location % grid.cols;
        if (std::abs(row - door_row) + std::abs(col - door_col) <= radius) {
            ++queued;
        }
    }
    return queued;
}

Grid make_two_chokepoint_grid() {
    Grid grid = Grid::open(5, 5);
    for (int col = 0; col < 5; ++col) {
        if (col != 2) grid.set_wall(col);
        grid.set_wall(10 + col);
        if (col != 2) grid.set_wall(15 + col);
    }
    return grid;
}

Trace make_persistent_trace(bool assigned, bool externally_delayed,
                            int transitions) {
    Trace trace;
    trace.reserve(static_cast<std::size_t>(transitions + 1));
    for (int tick = 0; tick <= transitions; ++tick) {
        trace.push_back(Frame{
            AgentFrame{/*location=*/9, /*requested_location=*/10,
                       /*remaining_cost=*/8, assigned, externally_delayed},
            AgentFrame{/*location=*/10, /*requested_location=*/9,
                       /*remaining_cost=*/8, assigned, externally_delayed},
        });
    }
    return trace;
}

Grid make_single_door_grid() {
    Grid grid = Grid::open(5, 11);
    for (int row = 0; row < grid.rows; ++row) {
        if (row != 3) grid.set_wall(row * grid.cols + 5);
    }
    return grid;
}

Trace make_bidirectional_door_queue(int transitions) {
    const Frame stalled = {
        AgentFrame{37, 38, 12, true, false},
        AgentFrame{36, 37, 13, true, false},
        AgentFrame{35, 36, 14, true, false},
        AgentFrame{38, 37, 12, true, false},
        AgentFrame{39, 38, 13, true, false},
        AgentFrame{40, 39, 14, true, false},
    };
    return Trace(static_cast<std::size_t>(transitions + 1), stalled);
}

Trace make_empty_door_service_stall(int transitions) {
    const Frame stalled = {
        AgentFrame{37, 37, 12, true, false, 39},
        AgentFrame{36, 36, 13, true, false, 40},
        AgentFrame{35, 35, 14, true, false, 41},
        AgentFrame{39, 39, 12, true, false, 37},
        AgentFrame{40, 40, 13, true, false, 36},
        AgentFrame{41, 41, 14, true, false, 35},
    };
    return Trace(static_cast<std::size_t>(transitions + 1), stalled);
}

Trace make_delay_blocked_door(int transitions) {
    const Frame stalled = {
        AgentFrame{37, 37, 12, true, false, 39},
        AgentFrame{36, 36, 13, true, false, 40},
        AgentFrame{35, 35, 14, true, false, 41},
        AgentFrame{38, 38, 12, true, true, 36},
        AgentFrame{39, 39, 13, true, false, 35},
        AgentFrame{40, 40, 14, true, false, 34},
    };
    return Trace(static_cast<std::size_t>(transitions + 1), stalled);
}

AgentPaths make_winner_baseline(const Grid& grid, const Config& starts,
                                const std::vector<int>& goals, int horizon) {
    const std::vector<std::uint8_t> frozen(starts.size(), 0);
    DPFork::WLns::WLnsConfig config;
    config.window = horizon;
    config.neighbor = static_cast<int>(starts.size());
    DPFork::WLns::WinnerLns planner(grid, goals, grid.make_self_heuristic(),
                                    frozen, /*seed=*/19, config);
    planner.init(starts);
    return planner.paths();
}

void test_detector_requires_persistent_active_executor_blocking() {
    const Grid grid = Grid::open(3, 7);
    const std::vector<int> doors = {10};
    DetectorConfig config;
    config.history_transitions = 16;
    config.minimum_blocked_transitions = 12;
    config.minimum_near_door_transitions = 12;
    config.minimum_jammed_agents = 2;
    config.door_radius = 2;
    config.minimum_recovery_horizon = 20;
    config.maximum_recovery_horizon = 40;

    const auto persistent = DPFork::DoorJam::detect(
        grid, doors, make_persistent_trace(true, false, 16), config);
    assert(persistent.detected);
    assert(persistent.agent_ids.size() == 2);
    assert(persistent.observed_transitions == 16);
    assert(persistent.recommended_horizon >= 20);
    assert(persistent.recommended_horizon > 5);

    const auto too_short = DPFork::DoorJam::detect(
        grid, doors, make_persistent_trace(true, false, 5), config);
    assert(!too_short.detected);

    const auto parked = DPFork::DoorJam::detect(
        grid, doors, make_persistent_trace(false, false, 16), config);
    assert(!parked.detected);

    const auto delayed = DPFork::DoorJam::detect(
        grid, doors, make_persistent_trace(true, true, 16), config);
    assert(!delayed.detected);
}

void test_deep_window_clears_chokepoint_that_five_steps_cannot() {
    const Grid grid = make_two_chokepoint_grid();
    const Config starts = {
        State{5, 0}, State{9, 2}, State{20, 0}, State{24, 2},
    };
    const std::vector<int> goals = {9, 5, 24, 20};
    const std::vector<uint8_t> frozen(4, 0);
    LnsConfig config;
    config.pibt.deferred_vacate = true;
    config.pibt.swap = false;
    config.priority_mode = LnsPriorityMode::StepStuckBoost;

    auto rollout = [&](int horizon) {
        WindowedLns lns(grid, goals, grid.make_self_heuristic(), frozen,
                        /*seed=*/11, config);
        return lns.init_plan(starts, horizon);
    };

    const Plan shallow = rollout(5);
    const Plan deep = rollout(20);
    assert(conflict_free_plan(grid, starts, shallow));
    assert(conflict_free_plan(grid, starts, deep));
    assert(final_goal_hits(shallow, goals) == 0);
    assert(final_goal_hits(deep, goals) == 4);
    assert(active_no_progress_ratio(deep, goals) <
           active_no_progress_ratio(shallow, goals));
}

void test_recovery_identifies_one_door_and_clears_its_queue() {
    const Grid grid = make_single_door_grid();
    const std::vector<int> doors = {38};
    Grid sealed = grid;
    sealed.set_wall(38);
    assert(sealed.goal_dist(39)[37 * 4] < 0);
    const Config starts = {
        State{37, 0}, State{36, 0}, State{35, 0},
        State{38, 2}, State{39, 2}, State{40, 2},
    };
    const std::vector<int> goals = {39, 40, 41, 36, 35, 34};
    const std::vector<std::uint8_t> frozen(starts.size(), 0);
    DetectorConfig detector;
    detector.history_transitions = 16;
    detector.minimum_blocked_transitions = 12;
    detector.minimum_near_door_transitions = 12;
    detector.minimum_jammed_agents = 4;
    detector.door_radius = 4;
    detector.minimum_recovery_horizon = 32;
    detector.maximum_recovery_horizon = 64;

    DPFork::DoorJam::RecoveryConfig recovery;
    recovery.minimum_horizon = 64;
    recovery.maximum_horizon = 64;
    const auto recovered = DPFork::DoorJam::recover(
        grid, doors, make_bidirectional_door_queue(16), starts, goals, frozen,
        /*seed=*/19, detector, recovery);
    assert(recovered.applied);
    assert(recovered.report.door_cell == 38);
    assert(recovered.report.has_wait_cycle);
    assert(recovered.horizon == 64);
    assert(recovered.phase_count == 3);
    assert(!recovered.staged_agent_ids.empty());
    assert(recovered.initial_queue == 6);
    assert(recovered.remaining_queue == 0);
    assert(conflict_free_paths(grid, starts, recovered.paths));

    const AgentPaths baseline = make_winner_baseline(
        grid, starts, goals, /*horizon=*/16);
    const int baseline_hits = final_agent_path_goal_hits(baseline, goals);
    const int recovered_hits =
        final_agent_path_goal_hits(recovered.paths, goals);
    assert(recovered_hits >= 4);
    assert(recovered_hits >= 2 * std::max(1, baseline_hits));

    const int baseline_queue = queued_near_door(
        grid, baseline, recovered.report.agent_ids,
        recovered.report.door_cell, detector.door_radius, goals);
    const int recovered_queue = queued_near_door(
        grid, recovered.paths, recovered.report.agent_ids,
        recovered.report.door_cell, detector.door_radius, goals);
    assert(baseline_queue >= 4);
    assert(recovered_queue * 2 <= baseline_queue);
}

void test_service_stall_does_not_require_head_on_or_an_alternate_door() {
    const Grid grid = make_single_door_grid();
    const std::vector<int> doors = {38};
    DetectorConfig detector;
    detector.history_transitions = 8;
    detector.minimum_service_stall_transitions = 6;
    detector.maximum_service_transitions = 0;
    detector.minimum_jammed_agents = 4;
    detector.door_radius = 4;

    const auto stalled = DPFork::DoorJam::detect_service_stall(
        grid, doors, make_empty_door_service_stall(8), detector);
    assert(stalled.detected);
    assert(stalled.service_stalled);
    assert(!stalled.has_wait_cycle);
    assert(stalled.door_cell == 38);
    assert(stalled.agent_ids.size() == 6);
    assert(stalled.service_transitions == 0);
    assert(stalled.demand_agent_transitions >= 6 * 8);

    const auto delayed = DPFork::DoorJam::detect_service_stall(
        grid, doors, make_delay_blocked_door(8), detector);
    assert(!delayed.detected);
    assert(delayed.delay_blocked_transitions == 8);
}

void test_service_stall_recovery_is_executor_causal_and_deep() {
    const Grid grid = make_single_door_grid();
    const std::vector<int> doors = {38};
    const Config starts = {
        State{37, 0}, State{36, 0}, State{35, 0},
        State{39, 2}, State{40, 2}, State{41, 2},
    };
    const std::vector<int> goals = {39, 40, 41, 37, 36, 35};
    const std::vector<std::uint8_t> frozen(starts.size(), 0);
    DetectorConfig detector;
    detector.history_transitions = 8;
    detector.minimum_service_stall_transitions = 6;
    detector.maximum_service_transitions = 0;
    detector.minimum_jammed_agents = 4;
    detector.door_radius = 4;
    DPFork::DoorJam::RecoveryConfig recovery;
    recovery.minimum_horizon = 64;
    recovery.maximum_horizon = 64;

    const auto recovered = DPFork::DoorJam::recover_service_stall(
        grid, doors, make_empty_door_service_stall(8), starts, goals, frozen,
        /*seed=*/23, detector, recovery);
    assert(recovered.applied);
    assert(recovered.report.service_stalled);
    assert(recovered.horizon == 64);
    assert(recovered.phase_count == 3);
    assert(recovered.initial_queue == 6);
    assert(recovered.remaining_queue <= 3);
    assert(conflict_free_paths(grid, starts, recovered.paths));
}

void test_runtime_history_is_bounded_and_resets_between_episodes() {
    using DPFork::DoorJam::RuntimeAgent;
    using DPFork::DoorJam::RuntimeState;
    const std::vector<RuntimeAgent> agents = {
        RuntimeAgent{37, 39, 2, true, false},
        RuntimeAgent{39, 37, 2, true, false},
    };
    RuntimeState state;
    for (int tick = 0; tick < 12; ++tick) {
        state = DPFork::DoorJam::observe_runtime(
            state, agents, tick, /*maximum_frames=*/9);
    }
    assert(state.trace.size() == 9);
    assert(state.last_timestep == 11);
    assert(state.trace.back()[0].goal_location == 39);

    const RuntimeState restarted = DPFork::DoorJam::observe_runtime(
        state, agents, /*timestep=*/0, /*maximum_frames=*/9);
    assert(restarted.trace.size() == 1);
    assert(restarted.last_timestep == 0);
}

void test_service_geometry_is_reused_by_the_detector() {
    const Grid grid = make_single_door_grid();
    const std::vector<int> doors = {38};
    const DPFork::DoorJam::ServiceGeometry geometry =
        DPFork::DoorJam::build_service_geometry(grid, doors);
    assert(geometry.cells == grid.cells());
    assert(geometry.doors == doors);

    DPFork::DoorJam::DetectorConfig config;
    config.history_transitions = 8;
    config.minimum_service_stall_transitions = 6;
    config.maximum_service_transitions = 0;
    config.minimum_jammed_agents = 4;
    config.door_radius = 4;
    const auto report = DPFork::DoorJam::detect_service_stall(
        grid, geometry, make_empty_door_service_stall(8), config);
    assert(report.detected);
    assert(report.door_cell == 38);
}

void test_controller_reuses_geometry_and_respects_the_budget_gate() {
    using DPFork::DoorJam::RuntimeAgent;
    const Grid grid = make_single_door_grid();
    const std::vector<int> doors = {38};
    const std::vector<RuntimeAgent> agents = {
        {37, 39, 2, true, false}, {36, 40, 4, true, false},
        {35, 41, 6, true, false}, {39, 37, 2, true, false},
        {40, 36, 4, true, false}, {41, 35, 6, true, false},
    };
    DetectorConfig detector;
    detector.history_transitions = 8;
    detector.minimum_service_stall_transitions = 6;
    detector.maximum_service_transitions = 0;
    detector.minimum_jammed_agents = 4;
    detector.door_radius = 4;

    DPFork::DoorJam::ServiceControllerState state;
    const DPFork::DoorJam::ServiceGeometry* first_geometry = nullptr;
    for (int tick = 0; tick <= 8; ++tick) {
        state = DPFork::DoorJam::observe_service_controller(
            state, grid, doors, agents, tick, detector);
        if (tick == 0) first_geometry = state.geometry.get();
    }
    assert(state.geometry.get() == first_geometry);
    assert(state.report.detected);

    const Config starts = {
        State{37, 0}, State{36, 0}, State{35, 0},
        State{39, 2}, State{40, 2}, State{41, 2},
    };
    const std::vector<int> goals = {39, 40, 41, 37, 36, 35};
    const std::vector<std::uint8_t> frozen(starts.size(), 0);
    const auto starved = DPFork::DoorJam::attempt_service_recovery(
        state, grid, starts, goals, frozen, /*seed=*/29,
        /*remaining_budget_us=*/1000, detector);
    assert(!starved.budget_eligible);
    assert(!starved.recovery.applied);

    const auto funded = DPFork::DoorJam::attempt_service_recovery(
        state, grid, starts, goals, frozen, /*seed=*/29,
        /*remaining_budget_us=*/500000, detector);
    assert(funded.budget_eligible);
    assert(funded.recovery.applied);
    assert(funded.recovery.horizon >= 48);
    const auto committed = DPFork::DoorJam::committed_recovery_actions(
        funded.recovery, /*steps=*/4);
    assert(committed.size() == starts.size());
    for (const auto& actions : committed) assert(actions.size() == 4);
}

void test_committed_recovery_preserves_history_for_the_active_lease() {
    DPFork::DoorJam::ServiceControllerState observed;
    observed.geometry = std::make_shared<const DPFork::DoorJam::ServiceGeometry>();
    observed.runtime.trace.push_back(Frame{});
    observed.report.detected = true;
    observed.report.service_stalled = true;

    const auto consumed = DPFork::DoorJam::consume_recovery_evidence(
        observed, /*recovery_committed=*/true);

    assert(consumed.geometry == observed.geometry);
    assert(consumed.runtime.trace.size() == observed.runtime.trace.size());
    assert(consumed.report.detected);
    assert(consumed.report.service_stalled);
}

void test_recovery_merge_closes_incumbent_conflict_chain() {
    const Grid grid = Grid::open(2, 4);
    const Config starts = {
        State{0, 0}, State{1, 0}, State{2, 0}, State{4, 0}};
    const std::vector<std::vector<DPFork::Lacam::Action>> incumbent = {
        {DPFork::Lacam::W}, {DPFork::Lacam::W}, {DPFork::Lacam::W},
        {DPFork::Lacam::CR}};
    const std::vector<std::vector<DPFork::Lacam::Action>> recovery = {
        {DPFork::Lacam::FW}, {DPFork::Lacam::FW}, {DPFork::Lacam::FW},
        {DPFork::Lacam::W}};

    const auto merged = DPFork::DoorJam::merge_recovery_actions(
        grid, starts, incumbent, recovery, std::vector<int>{0},
        /*steps=*/1);

    assert(merged.size() == starts.size());
    assert(merged[0] == recovery[0]);
    assert(merged[1] == recovery[1]);
    assert(merged[2] == recovery[2]);
    assert(merged[3] == incumbent[3]);
}

void test_recovery_merge_accepts_a_full_door_queue_closure() {
    constexpr int kDoorQueueAgents = 24;
    const Grid grid = Grid::open(1, kDoorQueueAgents + 1);
    Config starts;
    std::vector<std::vector<DPFork::Lacam::Action>> incumbent;
    std::vector<std::vector<DPFork::Lacam::Action>> recovery;
    for (int agent = 0; agent < kDoorQueueAgents; ++agent) {
        starts.push_back(State{agent, 0});
        incumbent.push_back({DPFork::Lacam::W});
        recovery.push_back({DPFork::Lacam::FW});
    }

    const auto merged = DPFork::DoorJam::merge_recovery_actions(
        grid, starts, incumbent, recovery, std::vector<int>{0},
        /*steps=*/1);

    assert(merged.size() == starts.size());
}

void test_recovery_merge_fails_closed_above_the_lease_bound() {
    constexpr int kClosureOverflowAgents = 65;
    const Grid grid = Grid::open(1, kClosureOverflowAgents + 1);
    Config starts;
    std::vector<std::vector<DPFork::Lacam::Action>> incumbent;
    std::vector<std::vector<DPFork::Lacam::Action>> recovery;
    for (int agent = 0; agent < kClosureOverflowAgents; ++agent) {
        starts.push_back(State{agent, 0});
        incumbent.push_back({DPFork::Lacam::W});
        recovery.push_back({DPFork::Lacam::FW});
    }
    const auto merged = DPFork::DoorJam::merge_recovery_actions(
        grid, starts, incumbent, recovery, std::vector<int>{0}, 1);
    assert(merged.empty());
}

void test_recovery_merge_rejects_an_invalid_start_state() {
    const Grid grid = Grid::open(2, 2);
    const Config starts = {State{-1, 0}};
    const std::vector<std::vector<DPFork::Lacam::Action>> actions = {
        {DPFork::Lacam::W}};

    const auto merged = DPFork::DoorJam::merge_recovery_actions(
        grid, starts, actions, actions, std::vector<int>{0},
        /*steps=*/1);

    assert(merged.empty());
}

void test_door_capacity_evidence_survives_queue_turnover() {
    const Grid grid = make_single_door_grid();
    Trace trace;
    for (int tick = 0; tick <= 8; ++tick) {
        Frame frame;
        for (int agent = 0; agent < 8; ++agent) {
            const bool has_demand = tick < 7 ? agent < 4 : agent >= 4;
            frame.push_back(AgentFrame{
                37, 37, 2, true, false, has_demand ? 39 : 37});
        }
        trace.push_back(frame);
    }
    DetectorConfig detector;
    detector.history_transitions = 8;
    detector.minimum_service_stall_transitions = 6;
    detector.maximum_service_transitions = 0;
    detector.minimum_jammed_agents = 4;
    detector.door_radius = 4;
    const auto report = DPFork::DoorJam::detect_service_stall(
        grid, std::vector<int>{38}, trace, detector);
    assert(report.detected);
    assert(report.service_stalled);
}

void test_production_detector_ignores_small_contention_but_covers_dense_queue() {
    const Grid grid = make_single_door_grid();
    const std::vector<DPFork::DoorJam::RuntimeAgent> small_queue = {
        {35, 41, 6, true, false},
        {41, 35, 6, true, false},
    };
    const auto detector =
        DPFork::DoorJam::production_service_detector_config();
    const auto recovery =
        DPFork::DoorJam::production_service_recovery_config();
    DPFork::DoorJam::RuntimeState small_runtime;
    for (int tick = 0; tick <= detector.history_transitions; ++tick) {
        small_runtime = DPFork::DoorJam::observe_runtime(
            small_runtime, small_queue, tick,
            static_cast<std::size_t>(detector.history_transitions + 1));
    }
    const auto small_report = DPFork::DoorJam::detect_service_stall(
        grid, std::vector<int>{38}, small_runtime.trace, detector);
    assert(detector.door_radius >= 6);
    assert(detector.minimum_jammed_agents >= 6);
    assert(recovery.minimum_queue_agents >= 6);
    assert(!small_report.detected);

    const std::vector<DPFork::DoorJam::RuntimeAgent> dense_queue = {
        {35, 41, 6, true, false}, {36, 40, 4, true, false},
        {37, 39, 2, true, false}, {39, 37, 2, true, false},
        {40, 36, 4, true, false}, {41, 35, 6, true, false},
    };
    DPFork::DoorJam::RuntimeState dense_runtime;
    for (int tick = 0; tick <= detector.history_transitions; ++tick) {
        dense_runtime = DPFork::DoorJam::observe_runtime(
            dense_runtime, dense_queue, tick,
            static_cast<std::size_t>(detector.history_transitions + 1));
    }
    const auto dense_report = DPFork::DoorJam::detect_service_stall(
        grid, std::vector<int>{38}, dense_runtime.trace, detector);
    assert(dense_report.detected);
    assert(dense_report.agent_ids.size() == dense_queue.size());
}

void test_flowing_door_cannot_hide_a_stalled_door() {
    Grid grid = Grid::open(20, 11);
    for (int row = 0; row < grid.rows; ++row) {
        if (row != 3 && row != 16) grid.set_wall(row * grid.cols + 5);
    }
    const int flowing_door = 3 * grid.cols + 5;
    const int stalled_door = 16 * grid.cols + 5;
    Trace trace;
    for (int tick = 0; tick <= 8; ++tick) {
        Frame frame;
        for (int agent = 0; agent < 4; ++agent) {
            const bool left = ((tick + agent) % 2) == 0;
            frame.push_back(AgentFrame{
                left ? flowing_door - 1 : flowing_door + 1,
                left ? flowing_door - 1 : flowing_door + 1,
                2, true, false,
                left ? flowing_door + 1 : flowing_door - 1});
        }
        for (int agent = 0; agent < 6; ++agent) {
            const bool left = agent < 3;
            frame.push_back(AgentFrame{
                left ? stalled_door - 1 : stalled_door + 1,
                left ? stalled_door - 1 : stalled_door + 1,
                2, true, false,
                left ? stalled_door + 1 : stalled_door - 1});
        }
        trace.push_back(frame);
    }
    const auto report = DPFork::DoorJam::detect_service_stall(
        grid, std::vector<int>{flowing_door, stalled_door}, trace,
        DPFork::DoorJam::production_service_detector_config());
    assert(report.detected);
    assert(report.door_cell == stalled_door);
}

}  // namespace

int main() {
    test_detector_requires_persistent_active_executor_blocking();
    test_deep_window_clears_chokepoint_that_five_steps_cannot();
    test_recovery_identifies_one_door_and_clears_its_queue();
    test_service_stall_does_not_require_head_on_or_an_alternate_door();
    test_service_stall_recovery_is_executor_causal_and_deep();
    test_runtime_history_is_bounded_and_resets_between_episodes();
    test_service_geometry_is_reused_by_the_detector();
    test_controller_reuses_geometry_and_respects_the_budget_gate();
    test_committed_recovery_preserves_history_for_the_active_lease();
    test_recovery_merge_closes_incumbent_conflict_chain();
    test_recovery_merge_accepts_a_full_door_queue_closure();
    test_recovery_merge_fails_closed_above_the_lease_bound();
    test_recovery_merge_rejects_an_invalid_start_state();
    test_door_capacity_evidence_survives_queue_turnover();
    test_production_detector_ignores_small_contention_but_covers_dense_queue();
    test_flowing_door_cannot_hide_a_stalled_door();
    return 0;
}
