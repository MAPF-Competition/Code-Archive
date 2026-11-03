// Persistent door-service lease contract.
//
// A deep recovery is useful only when its direction decision survives the
// executor's short commit blocks.  These tests pin the pure lease state
// machine, aggregate door detection, adaptive clearance horizon, and actual
// fork-join WinnerLns search engagement.

#include <algorithm>
#include <cassert>
#include <string>
#include <vector>

#include "../../src/dp_fork/door_jam_recovery.h"
#include "../../src/dp_fork/door_service_controller.h"
#include "../../src/dp_fork/door_service_lease.h"
#include "../../src/dp_fork/door_service_stall.h"

namespace {

using DPFork::DoorJam::AgentFrame;
using DPFork::DoorJam::DetectorConfig;
using DPFork::DoorJam::DoorLeaseConfig;
using DPFork::DoorJam::Frame;
using DPFork::DoorJam::JamReport;
using DPFork::DoorJam::LeaseObservation;
using DPFork::DoorJam::LeasePhase;
using DPFork::DoorJam::Trace;
using namespace DPFork::Lacam;

Grid make_single_door_grid() {
    Grid grid = Grid::open(7, 11);
    for (int row = 0; row < grid.rows; ++row) {
        if (row != 3) grid.set_wall(row * grid.cols + 5);
    }
    return grid;
}

void test_clearance_horizon_scales_to_full_room_queue_depth() {
    const Grid grid = make_single_door_grid();
    Config starts;
    for (int cell = 0; cell < grid.cells() && starts.size() < 64; ++cell) {
        if (grid.is_free(cell) && cell != 38) starts.push_back(State{cell, 0});
    }
    assert(starts.size() == 64);
    JamReport report;
    report.detected = true;
    report.service_stalled = true;
    report.door_cell = 38;
    for (std::size_t agent = 0; agent < starts.size(); ++agent) {
        report.agent_ids.push_back(static_cast<int>(agent));
    }

    DoorLeaseConfig config;
    config.minimum_clearance_horizon = 48;
    config.maximum_clearance_horizon = 512;
    config.clearance_padding_steps = 12;
    config.service_steps_per_agent = 4;

    const int horizon = DPFork::DoorJam::adaptive_clearance_horizon(
        grid, starts, report, config);

    assert(horizon > 320);
    assert(horizon == config.maximum_clearance_horizon);
}

void test_lease_survives_short_commits_and_reverses_on_receipts() {
    DoorLeaseConfig config;
    config.minimum_phase_services = 2;
    config.maximum_idle_windows = 8;
    auto lease = DPFork::DoorJam::start_service_lease(
        /*door=*/38, /*first_approach=*/37, /*second_approach=*/39,
        /*horizon=*/112, /*timestep=*/80, config);

    for (int window = 1; window <= 3; ++window) {
        lease = DPFork::DoorJam::advance_service_lease(
            lease, LeaseObservation{80 + window * 4, 3, 3, 0, 0}, config);
        assert(lease.active);
        assert(lease.phase == LeasePhase::kServeFirst);
        assert(lease.planned_horizon == 112);
    }

    lease = DPFork::DoorJam::advance_service_lease(
        lease, LeaseObservation{96, 2, 3, 1, 0}, config);
    assert(lease.phase == LeasePhase::kServeFirst);
    lease = DPFork::DoorJam::advance_service_lease(
        lease, LeaseObservation{100, 1, 3, 1, 0}, config);
    assert(lease.active);
    assert(lease.phase == LeasePhase::kServeFirst);
    lease = DPFork::DoorJam::advance_service_lease(
        lease, LeaseObservation{104, 1, 3, 1, 0}, config);
    assert(lease.active);
    assert(lease.phase == LeasePhase::kServeSecond);
    assert(lease.favored_approach == 39);

    lease = DPFork::DoorJam::advance_service_lease(
        lease, LeaseObservation{108, 1, 2, 0, 2}, config);
    assert(lease.active);
    assert(lease.phase == LeasePhase::kServeFirst);
    assert(lease.phase_switches == 2);

    lease = DPFork::DoorJam::advance_service_lease(
        lease, LeaseObservation{112, 0, 0, 0, 0}, config);
    assert(!lease.active);
    assert(lease.phase == LeasePhase::kComplete);
}

void test_adaptive_batch_does_not_flip_after_two_services_under_pressure() {
    DoorLeaseConfig config;
    config.minimum_phase_services = 2;
    config.maximum_phase_services = 8;
    config.maximum_opposing_wait_windows = 8;
    auto lease = DPFork::DoorJam::start_service_lease(
        /*door=*/38, /*first_approach=*/37, /*second_approach=*/39,
        /*horizon=*/112, /*timestep=*/80, config);

    lease = DPFork::DoorJam::advance_service_lease(
        lease, LeaseObservation{84, 10, 3, 2, 0}, config);

    assert(lease.active);
    assert(lease.phase == LeasePhase::kServeFirst);
    assert(lease.phase_services == 2);
    assert(lease.phase_service_target == 8);
}

void test_invalid_adaptive_service_limits_fail_closed() {
    DoorLeaseConfig config;
    config.minimum_phase_services = 2;
    config.maximum_phase_services = 1;
    assert(!DPFork::DoorJam::valid_door_lease_config(config));

    config.maximum_phase_services = 8;
    config.maximum_opposing_wait_windows = 0;
    assert(!DPFork::DoorJam::valid_door_lease_config(config));
}

void test_opposing_starvation_forces_a_fair_phase_switch() {
    DoorLeaseConfig config;
    config.minimum_phase_services = 2;
    config.maximum_phase_services = 8;
    config.maximum_opposing_wait_windows = 3;
    config.maximum_idle_windows = 20;
    auto lease = DPFork::DoorJam::start_service_lease(
        /*door=*/38, /*first_approach=*/37, /*second_approach=*/39,
        /*horizon=*/112, /*timestep=*/80, config);

    lease = DPFork::DoorJam::advance_service_lease(
        lease, LeaseObservation{84, 10, 4, 2, 0}, config);
    lease = DPFork::DoorJam::advance_service_lease(
        lease, LeaseObservation{88, 8, 4, 0, 0}, config);
    lease = DPFork::DoorJam::advance_service_lease(
        lease, LeaseObservation{92, 8, 4, 0, 0}, config);

    assert(lease.active);
    assert(lease.phase == LeasePhase::kServeSecond);
    assert(lease.favored_approach == 39);
    assert(lease.phase_switches == 1);
}

void test_occupied_door_is_drained_before_queue_pressure_wins() {
    const Grid grid = make_single_door_grid();
    const Config starts = {
        State{38, 0}, State{37, 0}, State{36, 0}, State{39, 2},
        State{40, 2}, State{41, 2}, State{42, 2},
    };
    const std::vector<int> goals = {39, 39, 40, 37, 36, 35, 34};
    JamReport report;
    report.detected = true;
    report.service_stalled = true;
    report.door_cell = 38;
    report.agent_ids = {0, 1, 2, 3, 4, 5, 6};
    DoorLeaseConfig config;
    config.minimum_queue_agents = 2;
    config.minimum_clearance_horizon = 48;
    config.maximum_clearance_horizon = 256;

    const auto lease = DPFork::DoorJam::start_service_lease_from_report(
        grid, starts, goals, report, /*timestep=*/80, config);

    assert(lease.active);
    assert(lease.favored_approach == 39);
}

void test_lease_admission_stages_only_the_non_reserved_direction() {
    const Grid grid = make_single_door_grid();
    const Config starts = {
        State{37, 0}, State{36, 0}, State{39, 2}, State{40, 2}};
    const std::vector<int> goals = {39, 40, 37, 36};
    JamReport report;
    report.detected = true;
    report.service_stalled = true;
    report.door_cell = 38;
    report.agent_ids = {0, 1, 2, 3};
    const auto field = DPFork::DoorJam::detail::build_door_field(
        grid, std::vector<int>{38});

    const auto admission =
        DPFork::DoorJam::recovery_detail::lease_phase_admission(
            field, goals, report, /*favored_approach=*/39);

    assert(admission.valid);
    assert(admission.admitted_agents == std::vector<int>({0, 1}));
    assert(admission.staged_agents == std::vector<int>({2, 3}));
}

void test_invalid_lease_admission_fails_closed() {
    const Grid grid = make_single_door_grid();
    const std::vector<int> goals = {39};
    JamReport report;
    report.door_cell = 38;
    report.agent_ids = {1};
    const auto field = DPFork::DoorJam::detail::build_door_field(
        grid, std::vector<int>{38});

    const auto admission =
        DPFork::DoorJam::recovery_detail::lease_phase_admission(
            field, goals, report, /*favored_approach=*/39);

    assert(!admission.valid);
    assert(admission.admitted_agents.empty());
    assert(admission.staged_agents.empty());
}

void test_non_reserved_direction_stays_in_upstream_side_pockets() {
    const Grid grid = make_single_door_grid();
    const Config starts = {
        State{37, 0}, State{36, 0}, State{39, 2}, State{40, 2}};
    const std::vector<int> goals = {39, 40, 37, 36};
    JamReport report;
    report.detected = true;
    report.service_stalled = true;
    report.door_cell = 38;
    report.agent_ids = {0, 1, 2, 3};
    const auto field = DPFork::DoorJam::detail::build_door_field(
        grid, std::vector<int>{38});
    DPFork::DoorJam::RecoveryConfig recovery;
    recovery.minimum_staging_distance = 3;
    const auto admission =
        DPFork::DoorJam::recovery_detail::lease_phase_admission(
            field, goals, report, /*favored_approach=*/39);

    const auto staging = DPFork::DoorJam::recovery_detail::make_staging_goals(
        grid, field, starts, goals, admission.staged_agents,
        report.door_cell, recovery);

    assert(staging.valid);
    for (int agent : admission.staged_agents) {
        const int stage = staging.goals[agent];
        assert(stage != report.door_cell);
        assert(field.approach_cells[stage] ==
               field.approach_cells[starts[agent].loc]);
        assert(field.distances[stage] >= recovery.minimum_staging_distance);
    }
}

void test_adaptive_service_policy_is_executor_visible_in_logs() {
    DoorLeaseConfig config;
    auto lease = DPFork::DoorJam::start_service_lease(
        /*door=*/38, /*first_approach=*/37, /*second_approach=*/39,
        /*horizon=*/112, /*timestep=*/80, config);
    lease = DPFork::DoorJam::advance_service_lease(
        lease, LeaseObservation{84, 10, 3, 1, 0}, config);

    const std::string log = DPFork::DoorJam::lease_policy_summary(lease);
    assert(log.find("phase_target=8") != std::string::npos);
    assert(log.find("wait_first=0") != std::string::npos);
    assert(log.find("wait_second=1") != std::string::npos);
}

void test_sustainable_two_way_arrivals_are_served_without_micro_switching() {
    DoorLeaseConfig config;
    config.minimum_phase_services = 2;
    config.maximum_phase_services = 6;
    config.maximum_opposing_wait_windows = 6;
    config.maximum_idle_windows = 12;
    auto lease = DPFork::DoorJam::start_service_lease(
        /*door=*/38, /*first_approach=*/37, /*second_approach=*/39,
        /*horizon=*/160, /*timestep=*/0, config);
    int first_demand = 10;
    int second_demand = 10;
    int first_services = 0;
    int second_services = 0;

    for (int window = 1; window <= 30 && lease.active; ++window) {
        if ((window % 5) == 0) {
            ++first_demand;
            ++second_demand;
        }
        const bool serve_first = lease.phase == LeasePhase::kServeFirst;
        const int first_receipt = serve_first && first_demand > 0 ? 1 : 0;
        const int second_receipt = !serve_first && second_demand > 0 ? 1 : 0;
        lease = DPFork::DoorJam::advance_service_lease(
            lease, LeaseObservation{window * 4, first_demand, second_demand,
                                    first_receipt, second_receipt}, config);
        first_demand -= first_receipt;
        second_demand -= second_receipt;
        first_services += first_receipt;
        second_services += second_receipt;
    }

    assert(first_services >= 10);
    assert(second_services >= 10);
    assert(first_demand + second_demand <= 4);
    assert(lease.phase_switches < first_services + second_services);
}

Trace make_two_door_stall_trace(int transitions) {
    Trace trace;
    for (int tick = 0; tick <= transitions; ++tick) {
        trace.push_back(Frame{
            AgentFrame{37, 37, 2, true, false, 39},
            AgentFrame{39, 39, 2, true, false, 37},
            AgentFrame{70, 70, 2, true, false, 72},
            AgentFrame{72, 72, 2, true, false, 70},
        });
    }
    return trace;
}

void test_detector_returns_every_stalled_door() {
    Grid grid = Grid::open(10, 11);
    for (int row = 0; row < grid.rows; ++row) {
        if (row != 3 && row != 6) grid.set_wall(row * grid.cols + 5);
    }
    DetectorConfig detector;
    detector.history_transitions = 8;
    detector.minimum_service_stall_transitions = 6;
    detector.maximum_service_transitions = 0;
    detector.minimum_jammed_agents = 2;
    detector.door_radius = 4;

    const auto reports = DPFork::DoorJam::detect_service_stalls(
        grid, std::vector<int>{38, 71}, make_two_door_stall_trace(8), detector);

    assert(reports.size() == 2);
    assert(reports[0].door_cell == 38);
    assert(reports[1].door_cell == 71);
}

void test_queue_turnover_does_not_hide_door_capacity_failure() {
    const Grid grid = make_single_door_grid();
    Trace trace;
    for (int tick = 0; tick <= 8; ++tick) {
        Frame frame;
        for (int agent = 0; agent < 4; ++agent) {
            const bool queued = ((tick / 2) & 1) == (agent / 2);
            frame.push_back(AgentFrame{
                agent < 2 ? 37 : 39, agent < 2 ? 37 : 39, 2,
                true, false,
                queued ? (agent < 2 ? 39 : 37)
                       : (agent < 2 ? 37 : 39)});
        }
        trace.push_back(std::move(frame));
    }
    DetectorConfig detector;
    detector.history_transitions = 8;
    detector.minimum_service_stall_transitions = 6;
    detector.maximum_service_transitions = 0;
    detector.minimum_jammed_agents = 2;
    detector.door_radius = 4;

    const auto reports = DPFork::DoorJam::detect_service_stalls(
        grid, std::vector<int>{38}, trace, detector);

    assert(reports.size() == 1);
    assert(reports.front().service_stalled);
}

void test_phase_planner_uses_all_requested_workers_and_improves() {
    const Grid grid = Grid::open(3, 5);
    const Config starts = {State{0, 0}, State{4, 2}};
    const std::vector<int> goals = {4, 0};
    const std::vector<std::uint8_t> frozen(starts.size(), 0);

    const auto planned = DPFork::DoorJam::recovery_detail::plan_phase(
        grid, starts, goals, frozen, /*seed=*/91, /*horizon=*/20,
        /*neighbor_size=*/2, /*budget_us=*/5000, /*requested_workers=*/32,
        /*maximum_iterations_per_worker=*/1);

    assert(planned.paths.size() == starts.size());
    assert(planned.search_workers == 32);
    assert(planned.search_iterations == 32);
    assert(DPFork::DoorJam::resolve_service_search_workers(
               /*requested=*/0, /*hardware_threads=*/32) == 32);
    assert(DPFork::DoorJam::resolve_service_search_workers(
               /*requested=*/0, /*hardware_threads=*/12) == 12);
}

void test_phase_planner_uses_residual_budget_for_anytime_iterations() {
    const Grid grid = Grid::open(2, 3);
    const Config starts = {State{0, 0}};
    const std::vector<int> goals = {5};
    const std::vector<std::uint8_t> frozen(starts.size(), 0);

    const auto planned = DPFork::DoorJam::recovery_detail::plan_phase(
        grid, starts, goals, frozen, /*seed=*/97, /*horizon=*/8,
        /*neighbor_size=*/1, /*budget_us=*/10000, /*requested_workers=*/4,
        /*maximum_iterations_per_worker=*/0);

    assert(planned.paths.size() == starts.size());
    assert(planned.search_workers == 4);
    assert(planned.search_iterations > planned.search_workers);
}

void test_phase_candidate_does_not_search_after_shared_deadline() {
    const Grid grid = Grid::open(2, 3);
    const Config starts = {State{0, 0}};
    const std::vector<int> goals = {5};
    const std::vector<std::uint8_t> frozen(starts.size(), 0);
    const auto expired_deadline = std::chrono::steady_clock::now() -
        std::chrono::microseconds(1);

    const auto candidate =
        DPFork::DoorJam::recovery_detail::search_phase_candidate_until(
            grid, starts, goals, frozen, /*seed=*/101, /*horizon=*/8,
            /*neighbor_size=*/1, expired_deadline,
            /*maximum_iterations=*/0);

    assert(candidate.valid);
    assert(candidate.result.iters == 0);
    assert(candidate.result.paths.size() == starts.size());
}

void test_parallel_phase_reuses_one_deep_initial_plan() {
    const Grid grid = Grid::open(2, 3);
    const Config starts = {State{0, 0}, State{5, 2}};
    const std::vector<int> goals = {5, 0};
    const std::vector<std::uint8_t> frozen(starts.size(), 0);
    const DPFork::WLns::SealedHeuristic sealed(grid, goals);
    const auto heuristic = sealed.cost_to_go();
    const auto shared_initial =
        DPFork::DoorJam::recovery_detail::build_phase_seed_paths(
            grid, starts, goals, frozen, /*seed=*/103, /*horizon=*/16,
            /*neighbor_size=*/2, heuristic);

    assert(shared_initial.size() == starts.size());
    for (const auto& path : shared_initial) assert(path.size() == 17);
    const auto candidate =
        DPFork::DoorJam::recovery_detail::search_phase_candidate_until(
            grid, starts, goals, frozen, /*seed=*/107, /*horizon=*/16,
            /*neighbor_size=*/2,
            std::chrono::steady_clock::now() + std::chrono::milliseconds(10),
            /*maximum_iterations=*/1, {}, heuristic, &shared_initial);
    assert(candidate.valid);
    assert(candidate.result.paths.size() == starts.size());
}

DPFork::WLns::Path make_door_service_path(int wait_steps) {
    DPFork::WLns::Path path(
        static_cast<std::size_t>(wait_steps + 3), State{37, 0});
    path[static_cast<std::size_t>(wait_steps + 1)] = State{38, 0};
    path[static_cast<std::size_t>(wait_steps + 2)] = State{39, 0};
    return path;
}

void test_phase_candidate_prefers_service_inside_the_executor_prefix() {
    const Grid grid = make_single_door_grid();
    const auto field = DPFork::DoorJam::detail::build_door_field(
        grid, std::vector<int>{38});
    const std::vector<int> service_agents = {0};
    const std::vector<DPFork::WLns::Path> delayed = {
        make_door_service_path(/*wait_steps=*/10)};
    const std::vector<DPFork::WLns::Path> immediate = {
        make_door_service_path(/*wait_steps=*/0)};

    DPFork::DoorJam::recovery_detail::PhaseCandidate cheaper_delayed;
    cheaper_delayed.valid = true;
    cheaper_delayed.result.paths = delayed;
    cheaper_delayed.result.best_conf = 0;
    cheaper_delayed.result.best_cost = 10;
    cheaper_delayed.progress =
        DPFork::DoorJam::recovery_detail::measure_service_progress(
            field, /*door=*/38, /*destination=*/39, service_agents,
            delayed, /*committed_steps=*/4);

    DPFork::DoorJam::recovery_detail::PhaseCandidate immediate_service;
    immediate_service.valid = true;
    immediate_service.result.paths = immediate;
    immediate_service.result.best_conf = 0;
    immediate_service.result.best_cost = 20;
    immediate_service.progress =
        DPFork::DoorJam::recovery_detail::measure_service_progress(
            field, /*door=*/38, /*destination=*/39, service_agents,
            immediate, /*committed_steps=*/4);

    assert(cheaper_delayed.progress.committed_services == 0);
    assert(immediate_service.progress.committed_services == 1);
    assert(DPFork::DoorJam::recovery_detail::better_phase_candidate(
        immediate_service, cheaper_delayed));
}

void test_executor_prefix_requires_observable_door_progress() {
    using DPFork::DoorJam::executor_progress_certified;
    assert(!executor_progress_certified(
        /*committed_services=*/0, /*queue_improved=*/false));
    assert(executor_progress_certified(
        /*committed_services=*/1, /*queue_improved=*/false));
    assert(executor_progress_certified(
        /*committed_services=*/0, /*queue_improved=*/true));
}

void test_parallel_phase_workers_share_a_read_only_heuristic() {
    const Grid grid = Grid::open(3, 5);
    const std::vector<int> goals = {14};
    const DPFork::WLns::SealedHeuristic sealed(grid, goals);
    const auto heuristic = sealed.cost_to_go();
    std::vector<int> distances(8, -1);
    std::vector<std::thread> workers;
    for (int worker = 0; worker < 8; ++worker) {
        workers.emplace_back([&, worker] {
            distances[static_cast<std::size_t>(worker)] =
                heuristic(/*goal_loc=*/14, /*loc=*/0, /*ori=*/0);
        });
    }
    for (std::thread& worker : workers) worker.join();
    for (int distance : distances) assert(distance == distances.front());
}

void test_deep_search_is_restricted_to_the_door_component() {
    const Grid grid = make_single_door_grid();
    const Config starts = {
        State{37, 0}, State{39, 2}, State{36, 0}, State{0, 0}};
    const std::vector<int> goals = {39, 37, 40, 1};
    const std::vector<std::uint8_t> frozen(starts.size(), 0);
    JamReport report;
    report.detected = true;
    report.service_stalled = true;
    report.door_cell = 38;
    report.agent_ids = {0, 1};
    DoorLeaseConfig config;
    config.local_agent_radius = 4;
    config.clearance_exit_distance = 2;
    config.maximum_local_agents = 8;

    const auto local = DPFork::DoorJam::recovery_detail::build_local_problem(
        grid, starts, goals, frozen, report, config);

    assert(local.valid);
    assert(local.global_agents == std::vector<int>({0, 1, 2}));
    assert(local.starts.size() == 3);
    assert(local.goals.size() == 3);
}

void test_clearance_waypoint_advances_toward_the_assigned_goal() {
    const Grid grid = make_single_door_grid();
    const auto field = DPFork::DoorJam::detail::build_door_field(
        grid, std::vector<int>{38});
    const auto from_start =
        DPFork::DoorJam::recovery_detail::cell_distances(grid, 37);
    const auto to_task_goal =
        DPFork::DoorJam::recovery_detail::cell_distances(grid, 10);
    const std::vector<std::uint8_t> reserved(grid.cells(), 0);
    DoorLeaseConfig config;
    config.local_agent_radius = 4;
    config.clearance_exit_distance = 2;

    const int waypoint =
        DPFork::DoorJam::recovery_detail::choose_clearance_cell(
            grid, field, from_start, reserved, /*favored_approach=*/39,
            /*task_goal=*/10, config);

    assert(waypoint >= 0);
    assert(field.approach_cells[waypoint] == 39);
    assert(to_task_goal[waypoint] < to_task_goal[40]);
}

void test_production_uses_the_full_room_depth_and_machine() {
    const auto detector =
        DPFork::DoorJam::production_service_detector_config();
    const auto recovery =
        DPFork::DoorJam::production_service_recovery_config();
    const auto lease = DPFork::DoorJam::production_door_lease_config();

    assert(detector.minimum_jammed_agents >= 6);
    assert(recovery.minimum_queue_agents >= 6);
    assert(recovery.minimum_horizon == 512);
    assert(recovery.maximum_horizon == 512);
    assert(lease.minimum_queue_agents >= 6);
    assert(lease.maximum_active_leases == 1);
    assert(lease.minimum_clearance_horizon == 512);
    assert(lease.maximum_clearance_horizon == 512);
    assert(lease.maximum_lns_iterations_per_worker == 0);
    assert(DPFork::DoorJam::production_service_search_workers(0) == 1);
    assert(DPFork::DoorJam::production_service_search_workers(8) == 8);
    assert(DPFork::DoorJam::production_service_search_workers(16) == 16);
    assert(DPFork::DoorJam::production_service_search_workers(24) == 24);
    assert(DPFork::DoorJam::production_service_search_workers(32) == 32);
    assert(DPFork::DoorJam::production_service_search_budget_us(1000000) ==
           750000);
    assert(DPFork::DoorJam::production_service_search_budget_us(250000) == 0);
    assert(lease.search_workers > 0);
    assert(DPFork::DoorJam::valid_door_lease_config(lease));
}

void test_controller_keeps_the_same_lease_across_commit_boundaries() {
    using DPFork::DoorJam::RuntimeAgent;
    const Grid grid = make_single_door_grid();
    const std::vector<int> doors = {38};
    const Config starts = {
        State{37, 0}, State{36, 0}, State{39, 2}, State{40, 2}};
    const std::vector<int> goals = {39, 40, 37, 36};
    std::vector<RuntimeAgent> agents = {
        {37, 39, 2, true, false}, {36, 40, 4, true, false},
        {39, 37, 2, true, false}, {40, 36, 4, true, false}};
    DetectorConfig detector;
    detector.history_transitions = 8;
    detector.minimum_service_stall_transitions = 6;
    detector.maximum_service_transitions = 0;
    detector.minimum_jammed_agents = 2;
    detector.door_radius = 4;
    DoorLeaseConfig lease_config;
    lease_config.minimum_phase_services = 2;
    lease_config.minimum_clearance_horizon = 512;
    lease_config.maximum_clearance_horizon = 512;

    DPFork::DoorJam::ServiceControllerState state;
    for (int tick = 0; tick <= 8; ++tick) {
        state = DPFork::DoorJam::observe_service_controller(
            state, grid, doors, agents, tick, detector, lease_config);
    }
    state = DPFork::DoorJam::activate_detected_service_leases(
        state, grid, starts, goals, /*timestep=*/8, lease_config);
    assert(state.leases.size() == 1);
    const int favored = state.leases.front().favored_approach;
    assert(state.leases.front().planned_horizon == 512);

    for (int tick : std::vector<int>{12, 16}) {
        state = DPFork::DoorJam::observe_service_controller(
            state, grid, doors, agents, tick, detector, lease_config);
        assert(state.leases.size() == 1);
        assert(state.leases.front().favored_approach == favored);
    }

    const bool first_is_left = favored == 37;
    agents[first_is_left ? 2 : 0].location = favored;
    agents[first_is_left ? 3 : 1].location = favored;
    state = DPFork::DoorJam::observe_service_controller(
        state, grid, doors, agents, /*timestep=*/20, detector, lease_config);
    assert(state.leases.size() == 1);
    assert(state.leases.front().favored_approach != favored);
    assert(state.physical_services >= 2);
}

}  // namespace

int main() {
    test_clearance_horizon_scales_to_full_room_queue_depth();
    test_lease_survives_short_commits_and_reverses_on_receipts();
    test_adaptive_batch_does_not_flip_after_two_services_under_pressure();
    test_invalid_adaptive_service_limits_fail_closed();
    test_opposing_starvation_forces_a_fair_phase_switch();
    test_occupied_door_is_drained_before_queue_pressure_wins();
    test_lease_admission_stages_only_the_non_reserved_direction();
    test_invalid_lease_admission_fails_closed();
    test_non_reserved_direction_stays_in_upstream_side_pockets();
    test_adaptive_service_policy_is_executor_visible_in_logs();
    test_sustainable_two_way_arrivals_are_served_without_micro_switching();
    test_detector_returns_every_stalled_door();
    test_queue_turnover_does_not_hide_door_capacity_failure();
    test_phase_planner_uses_all_requested_workers_and_improves();
    test_phase_planner_uses_residual_budget_for_anytime_iterations();
    test_phase_candidate_does_not_search_after_shared_deadline();
    test_parallel_phase_reuses_one_deep_initial_plan();
    test_phase_candidate_prefers_service_inside_the_executor_prefix();
    test_executor_prefix_requires_observable_door_progress();
    test_parallel_phase_workers_share_a_read_only_heuristic();
    test_deep_search_is_restricted_to_the_door_component();
    test_clearance_waypoint_advances_toward_the_assigned_goal();
    test_production_uses_the_full_room_depth_and_machine();
    test_controller_keeps_the_same_lease_across_commit_boundaries();
    return 0;
}
