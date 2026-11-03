// The LORR_DOOR_DETOUR gate now owns executor-causal deep door recovery.
// Its legacy successor-ranking penalty must be inert so the A/B isolates the
// phased recovery instead of composing it with the rejected additive detour.
#include <cassert>
#include <vector>

#include "../src/dp_fork/door_detour.h"
#include "../src/dp_fork/door_service_wiring.h"

using DPFork::DoorDetour::penalty;
using DPFork::DoorDetour::legacy_penalty_enabled;

static void test_gate_resolves_room_default_and_explicit_overrides() {
    using DPFork::DoorDetour::parse_override;
    using DPFork::DoorDetour::resolve;

    assert(resolve(parse_override(nullptr), true));
    assert(!resolve(parse_override(nullptr), false));
    assert(resolve(parse_override("on"), false));
    assert(resolve(parse_override("1"), false));
    assert(!resolve(parse_override("off"), true));
    assert(!resolve(parse_override("0"), true));
    assert(resolve(parse_override("invalid"), true));
}

static void test_enabled_uses_room_default_with_a_kill_switch() {
    assert(unsetenv("LORR_DOOR_DETOUR") == 0);
    DPFork::DoorDetour::map_default() = false;
    assert(!DPFork::DoorDetour::enabled());
    DPFork::DoorDetour::map_default() = true;
    assert(DPFork::DoorDetour::enabled());

    assert(setenv("LORR_DOOR_DETOUR", "off", 1) == 0);
    assert(!DPFork::DoorDetour::enabled());
    assert(setenv("LORR_DOOR_DETOUR", "on", 1) == 0);
    assert(DPFork::DoorDetour::enabled());

    assert(unsetenv("LORR_DOOR_DETOUR") == 0);
    DPFork::DoorDetour::map_default() = false;
}

static void test_legacy_additive_penalty_is_inert() {
    assert(!legacy_penalty_enabled());
    assert(penalty(false, 3, 10, 2) == 0);
    assert(penalty(true, 1, 10, 2) == 0);
    assert(penalty(true, 3, 0, 2) == 0);
    assert(penalty(true, 3, 10, 2) == 0);
    assert(penalty(true, 8, 100, 4) == 0);
}

static void test_service_wiring_rejects_incomplete_goal_input() {
    SharedEnvironment environment;
    environment.num_of_agents = 1;
    const std::vector<State> planning_states = {State{7, 0}};

    const auto problem = DPFork::DoorJam::make_service_problem(
        &environment, planning_states);

    assert(problem.starts.empty());
    assert(problem.goals.empty());
    assert(problem.frozen.empty());
}

static void test_recovery_merge_preserves_unaffected_incumbent_actions() {
    const DPFork::Lacam::Grid grid = DPFork::Lacam::Grid::open(3, 3);
    const DPFork::Lacam::Config starts = {
        DPFork::Lacam::State{0, 0}, DPFork::Lacam::State{6, 0}};
    const std::vector<std::vector<Action>> incumbent = {
        {Action::FW}, {Action::FW}};
    const std::vector<std::vector<Action>> recovery = {
        {Action::W}, {Action::W}};

    const auto merged = DPFork::DoorJam::merge_recovery_actions(
        grid, starts, incumbent, recovery, std::vector<int>{0}, 1);

    assert(merged.size() == starts.size());
    assert(merged[0] == std::vector<Action>{Action::W});
    assert(merged[1] == incumbent[1]);
}

static void test_recovery_merge_closes_a_new_collision() {
    const DPFork::Lacam::Grid grid = DPFork::Lacam::Grid::open(3, 3);
    const DPFork::Lacam::Config starts = {
        DPFork::Lacam::State{0, 0}, DPFork::Lacam::State{2, 2}};
    const std::vector<std::vector<Action>> incumbent = {
        {Action::W}, {Action::FW}};
    const std::vector<std::vector<Action>> recovery = {
        {Action::FW}, {Action::W}};

    const auto merged = DPFork::DoorJam::merge_recovery_actions(
        grid, starts, incumbent, recovery, std::vector<int>{0}, 1);

    assert(merged.size() == starts.size());
    assert(merged[0] == recovery[0]);
    assert(merged[1] == recovery[1]);
}

static void test_recovery_commit_must_not_worsen_the_queue() {
    DPFork::Lacam::Grid grid = DPFork::Lacam::Grid::open(5, 5);
    for (int row : std::vector<int>{0, 1, 3, 4}) {
        grid.set_wall(row * grid.cols + 2);
    }
    const DPFork::Lacam::Config starts = {
        DPFork::Lacam::State{11, 0}};
    const std::vector<int> goals = {13};
    DPFork::DoorJam::JamReport report;
    report.door_cell = 12;
    report.agent_ids = {0};
    const std::vector<std::vector<Action>> waiting = {
        {Action::W, Action::W}};
    const std::vector<DPFork::WLns::Path> clearing = {{
        DPFork::Lacam::State{11, 0}, DPFork::Lacam::State{12, 0},
        DPFork::Lacam::State{13, 0}}};

    const auto improved = DPFork::DoorJam::compare_committed_queue(
        grid, starts, waiting, clearing, goals, report,
        /*door_radius=*/4, /*steps=*/2);
    const auto already_clearing = DPFork::DoorJam::compare_committed_queue(
        grid, starts,
        std::vector<std::vector<Action>>{{Action::FW, Action::FW}},
        clearing, goals, report, /*door_radius=*/4, /*steps=*/2);

    assert(improved.incumbent_queue == 1);
    assert(improved.recovery_queue == 0);
    assert(improved.improved);
    assert(improved.safe);
    assert(!already_clearing.improved);
    assert(already_clearing.safe);
}

static void test_executor_service_counter_reads_the_emitted_actions() {
    DPFork::Lacam::Grid grid = DPFork::Lacam::Grid::open(7, 11);
    for (int row = 0; row < grid.rows; ++row) {
        if (row != 3) grid.set_wall(row * grid.cols + 5);
    }
    const DPFork::Lacam::Config starts = {
        DPFork::Lacam::State{37, 0}};
    DPFork::DoorJam::JamReport report;
    report.door_cell = 38;
    report.agent_ids = {0};

    const auto crossing = DPFork::DoorJam::measure_action_service_progress(
        grid, starts, std::vector<std::vector<Action>>{{Action::FW, Action::FW}},
        report, /*destination=*/39, /*steps=*/2);
    const auto waiting = DPFork::DoorJam::measure_action_service_progress(
        grid, starts, std::vector<std::vector<Action>>{{Action::W, Action::W}},
        report, /*destination=*/39, /*steps=*/2);

    assert(crossing.committed_services == 1);
    assert(waiting.committed_services == 0);
}

static void test_service_telemetry_stays_within_the_line_budget() {
    DPFork::DoorJam::EnvironmentServiceResult result;
    int emitted_lines = 0;
    for (int tick = 0; tick < 3000; tick += 10) {
        if (DPFork::DoorJam::should_log_service(result, tick)) ++emitted_lines;
    }
    assert(emitted_lines <= 20);
}

int main() {
    test_gate_resolves_room_default_and_explicit_overrides();
    test_enabled_uses_room_default_with_a_kill_switch();
    test_legacy_additive_penalty_is_inert();
    test_service_wiring_rejects_incomplete_goal_input();
    test_recovery_merge_preserves_unaffected_incumbent_actions();
    test_recovery_merge_closes_a_new_collision();
    test_recovery_commit_must_not_worsen_the_queue();
    test_executor_service_counter_reads_the_emitted_actions();
    test_service_telemetry_stays_within_the_line_budget();
    return 0;
}
