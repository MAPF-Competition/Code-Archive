#include <cassert>
#include <string>
#include <vector>

#include "../adapters/env_snapshot.h"
#include "../adapters/executor_bridge.h"
#include "../adapters/planner_bridge.h"
#include "../adapters/rovnou_entry.h"
#include "../adapters/scheduler_bridge.h"
#include "../static/static_data.h"

using namespace rovnou;

struct FakeState {
    int location = 0;
    int orientation = 0;
};

struct FakeEnv {
    int num_of_agents = 0;
    int rows = 0;
    int cols = 0;
    std::vector<int> map;
    std::vector<FakeState> curr_states;
    std::vector<std::vector<std::pair<int, int>>> goal_locations;
};

static void test_env_snapshot() {
    FakeEnv env;
    env.num_of_agents = 2;
    env.rows = 2;
    env.cols = 3;
    env.map = {0, 1, 0, 0, 0, 0};
    env.curr_states = {FakeState{0, 1}, FakeState{5, 3}};
    env.goal_locations = {{{4, 0}}, {{2, 0}}};

    const EnvSnapshot snapshot = EnvSnapshot::from_env_like(env);
    assert(snapshot.grid.rows == 2 && snapshot.grid.cols == 3);
    assert(snapshot.grid.walkable(0));
    assert(!snapshot.grid.walkable(1));
    assert(snapshot.fleet.K == 2);
    assert(snapshot.fleet.loc[0] == 0);
    assert(snapshot.fleet.goal_cell[1] == 2);
}

static void test_runtime_default_off_shadow_output() {
    EpisodeConfig config;
    config.enabled = false;
    config.mode = EpisodeMode::kLive;
    config.enable_ori_h = true;
    config.enable_deadline = true;
    config.flow_threads = 8;
    config.flow_batch = 128;
    RovnouRuntime runtime(config);
    assert(!runtime.live_enabled());
    assert(runtime.banner().find("rovnou=off") != std::string::npos);
    assert(runtime.banner().find("ori_h=on") != std::string::npos);
    assert(runtime.banner().find("deadline=on") != std::string::npos);
    assert(runtime.banner().find("flow_threads=8") != std::string::npos);
    assert(runtime.banner().find("deadline_units_per_ms=20000") !=
           std::string::npos);
    assert(runtime.banner().find("flow_batch=128") != std::string::npos);

    const FleetState fleet = FleetState::from_positions({0, 1, 2});
    const RovnouPlanOutput output = runtime.shadow_plan(fleet);
    assert(output.next_cells == fleet.loc);
    assert(output.ledger.required == 3);
    assert(output.ledger.processed == 3);
    assert(output.counters.value("supply_required") == 3);
}

static void test_runtime_shadow_static_pipeline() {
    Grid grid;
    assert(Grid::parse("type o\nheight 1\nwidth 4\nmap\n....\n", grid));
    PreprocessOptions options;
    options.exact_all_pairs = true;
    const StaticData data = StaticData::build(grid, options);

    EpisodeConfig config;
    config.enabled = true;
    config.mode = EpisodeMode::kShadow;
    config.burst_threads = 8;
    config.staged_depth_max = 2;
    config.ticks_per_plan = 5;
    RovnouRuntime runtime(config);

    FleetState fleet = FleetState::from_positions({grid.at(0, 0), grid.at(0, 3)});
    fleet.goal_cell = {grid.at(0, 3), grid.at(0, 0)};

    const RovnouPlanOutput output = runtime.shadow_plan_with_static(data, fleet);

    assert(!runtime.live_enabled());
    assert(output.ledger.required == 2);
    assert(output.ledger.processed == 2);
    assert(output.next_cells[0] == grid.at(0, 1));
    assert(output.next_cells[1] == grid.at(0, 2));
    assert(output.counters.value("admitted_actions") == 4);
    assert(output.counters.value("empty_agents") == 0);
}

// X-1b: the deadline spends the FIELD phase, not PIBT. PIBT's bound is a
// reserve that a tightened budget must never touch, or the planner answers a
// short call by planning less rather than by pricing less.
static void test_runtime_live_deadline_budgets_the_field_phase() {
    Grid grid;
    assert(Grid::parse("type o\nheight 1\nwidth 4\nmap\n....\n", grid));
    FleetState fleet = FleetState::from_positions({grid.at(0, 0), grid.at(0, 3)});
    fleet.goal_cell = {grid.at(0, 3), grid.at(0, 0)};

    EpisodeConfig tight_config;
    tight_config.enabled = true;
    tight_config.mode = EpisodeMode::kLive;
    tight_config.plan_budget_ms = 250;
    tight_config.pibt_work_limit = 4000;
    tight_config.deadline_units_per_ms = 20000;
    tight_config.enable_deadline = true;
    RovnouRuntime tight_runtime(tight_config);
    GoalHeuristic tight_heur(grid);

    const RovnouLiveOutput tight =
        tight_runtime.live_plan(grid, tight_heur, fleet, 1);

    assert(tight.active == 2);
    assert(tight.deadline_budget_ms == 250);
    assert(tight.deadline_base_work == 4000);
    assert(tight.deadline_work_limit == 4000);  // reserve, never cut
    assert(tight.deadline_field_budget == 250LL * 20000 - 4000);
    assert(tight.deadline_cut == 1);            // a short call, recorded
    assert(tight.deadline_fires == 0);          // but nothing degraded
    // Two distinct goals, four walkable cells: two unpriced fields.
    assert(tight.deadline_field_builds == 2);
    assert(tight.deadline_field_units == 8);
    assert(tight.deadline_degraded_goals == 0);

    EpisodeConfig off_config = tight_config;
    off_config.enable_deadline = false;
    RovnouRuntime off_runtime(off_config);
    GoalHeuristic off_heur(grid);

    const RovnouLiveOutput off =
        off_runtime.live_plan(grid, off_heur, fleet, 1);

    assert(off.deadline_base_work == 4000);
    assert(off.deadline_work_limit == 4000);
    assert(off.deadline_cut == 0);
    assert(off.deadline_fires == 0);
    // Deadline off installs no meter at all: the heuristic is not even charged.
    assert(off.deadline_field_builds == 0);
    assert(off.deadline_field_budget == 0);  // 0 == unlimited
}

static void test_bridges_keep_framework_types_outside_core() {
    Grid grid;
    assert(Grid::parse("type o\nheight 2\nwidth 4\nmap\n"
                       "....\n"
                       "....\n",
                       grid));
    PreprocessOptions options;
    options.exact_all_pairs = true;
    options.open_tile_side = 2;
    const StaticData data = StaticData::build(grid, options);

    const DemandShape shape = SchedulerBridge::shape_tasks(
        data,
        {TaskChain{{grid.at(0, 0), grid.at(1, 3)}},
         TaskChain{{grid.at(1, 0), grid.at(0, 3)}}},
        1);
    assert(shape.selected.size() == 1);
    assert(shape.region_quota.size() == 2);

    EpisodeConfig config;
    config.enabled = true;
    config.mode = EpisodeMode::kShadow;
    config.staged_depth_max = 1;
    FleetState fleet = FleetState::from_positions({grid.at(0, 0), grid.at(1, 3)});
    fleet.goal_cell = {grid.at(0, 3), grid.at(1, 0)};

    const RovnouPlanOutput plan =
        PlannerBridge::plan_shadow(config, data, fleet);
    assert(plan.next_cells[0] == grid.at(0, 1));
    assert(plan.next_cells[1] == grid.at(1, 2));

    fleet.delay_ticks_left[1] = 2;
    const GoStopMask mask = ExecutorBridge::arbitrate(fleet, plan.next_cells);
    assert(mask.go[0]);
    assert(!mask.go[1]);
    assert(mask.reason[1] == StopReason::kDelay);
}

int main() {
    test_env_snapshot();
    test_runtime_default_off_shadow_output();
    test_runtime_shadow_static_pipeline();
    test_runtime_live_deadline_budgets_the_field_phase();
    test_bridges_keep_framework_types_outside_core();
    return 0;
}
