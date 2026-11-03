// F5 --- the FRAMEWORK FACADE: turns a SharedEnvironment planning window into a
// framework-free engine call and bridges the committed 5-slot ops back into the
// planner's `actions`. This is the ONLY op5 TU that includes framework/boost
// headers; the engine core (op5_engine.cpp) stays framework-free.
//
// Contract (mirrors WGate::plan, planner.cpp swap point ~2118):
//   * setup + guide/FW ran BEFORE this gate (the E0 receipt: skipping the guide
//     phase = -44% on warehouse) -- we RANK via get_gp_h, never on raw h.
//   * env is READ-ONLY here; the swap contract restores `decided` at the call
//     site.
//   * output = equal-length per-agent `actions` (one entry per committed action,
//     <= num_steps). COMPLETE-OR-REFUSE, never a 1-step PIBT fallthrough.

#include "op5_engine_facade.h"

#include <algorithm>
#include <chrono>
#include <functional>
#include <limits>
#include <vector>

#include "SharedEnv.h"
#include "map_config.h"
#include "pibt.h"  // DPFork::get_gp_h(TrajLNS&, ai, target) + DefaultPlanner::TrajLNS
#include "op5_race.h"
#include "op5_task_distance.h"

namespace DPFork {
namespace Op5 {

namespace {

constexpr int kRaceDeadlineReserveMs = 50;
constexpr int kMissingHeuristic = std::numeric_limits<int>::max() / 8;

GridView make_grid(const SharedEnvironment& env) {
    return GridView{env.rows, env.cols, &env.map};
}

struct TaskProfile {
    std::int64_t distance = 0;
    bool active = false;
};

TaskProfile task_profile(SharedEnvironment& env, int robot, int location) {
    if (robot >= static_cast<int>(env.curr_task_schedule.size())) return {};
    const int task_id = env.curr_task_schedule[static_cast<std::size_t>(robot)];
    const auto task = env.task_pool.find(task_id);
    if (task == env.task_pool.end()) return {};
    const int next = task->second.idx_next_loc;
    if (next < 0 || next >= static_cast<int>(task->second.locations.size())) {
        return {};
    }
    const CellDistance distance = [&env](int from, int to) {
        return DefaultPlanner::get_h(&env, from, to);
    };
    return TaskProfile{remaining_task_distance(
                           location, task->second.locations, next, distance),
                       true};
}

RobotState snapshot_robot(SharedEnvironment& env, int robot,
                          const std::vector<int>& dummy_goals,
                          bool nms_random) {
    int orientation = env.start_states[static_cast<std::size_t>(robot)].orientation;
    if (orientation < 0 || orientation > 3) orientation = 0;
    const int location = env.start_states[static_cast<std::size_t>(robot)].location;
    const bool has_goal =
        robot < static_cast<int>(env.goal_locations.size()) &&
        !env.goal_locations[static_cast<std::size_t>(robot)].empty();
    int goal = has_goal
        ? env.goal_locations[static_cast<std::size_t>(robot)].front().first
        : (robot < static_cast<int>(dummy_goals.size())
               ? dummy_goals[static_cast<std::size_t>(robot)] : location);
    const int cells = env.rows * env.cols;
    if (goal < 0 || goal >= cells || env.map[static_cast<std::size_t>(goal)] != 0) {
        goal = location;
    }
    const TaskProfile profile = nms_random
        ? task_profile(env, robot, location)
        : TaskProfile{0, true};
    return RobotState{
        location, orientation, goal, profile.distance, profile.active};
}

std::vector<RobotState> snapshot_robots(
        SharedEnvironment& env, const std::vector<int>& dummy_goals,
        bool nms_random) {
    std::vector<RobotState> robots(static_cast<std::size_t>(env.num_of_agents));
    for (int robot = 0; robot < env.num_of_agents; ++robot) {
        robots[static_cast<std::size_t>(robot)] =
            snapshot_robot(env, robot, dummy_goals, nms_random);
    }
    return robots;
}

struct LocalHeuristicTable {
    int cells = 0;
    std::vector<int> values;

    int get(int robot, int cell) const {
        if (robot < 0 || cell < 0 || cell >= cells) return kMissingHeuristic;
        const std::size_t index =
            static_cast<std::size_t>(robot) * cells + cell;
        return index < values.size() ? values[index] : kMissingHeuristic;
    }
};

LocalHeuristicTable build_local_heuristics(
        const GridView& grid, const std::vector<RobotState>& robots,
        DefaultPlanner::TrajLNS& traj_lns) {
    LocalHeuristicTable table;
    table.cells = grid.cells();
    table.values.assign(robots.size() * static_cast<std::size_t>(table.cells),
                        kMissingHeuristic);
    for (std::size_t robot = 0; robot < robots.size(); ++robot) {
        const int start_row = robots[robot].cell / grid.cols;
        const int start_col = robots[robot].cell % grid.cols;
        for (int row = std::max(0, start_row - kOpLen);
             row <= std::min(grid.rows - 1, start_row + kOpLen); ++row) {
            for (int col = std::max(0, start_col - kOpLen);
                 col <= std::min(grid.cols - 1, start_col + kOpLen); ++col) {
                const int cell = row * grid.cols + col;
                if (!grid.is_free(cell)) continue;
                table.values[
                    robot * static_cast<std::size_t>(table.cells) + cell] =
                    DPFork::get_gp_h(
                        traj_lns, static_cast<int>(robot), cell);
            }
        }
    }
    return table;
}

EngineResult run_rand_race(
        const GridView& grid, const std::vector<RobotState>& robots,
        DefaultPlanner::TrajLNS& traj_lns, const EngineConfig& config,
        const std::chrono::steady_clock::time_point& episode_deadline) {
    const LocalHeuristicTable table =
        build_local_heuristics(grid, robots, traj_lns);
    const Heuristic heuristic = [&table](int robot, int cell) {
        return table.get(robot, cell);
    };
    const auto race_deadline = episode_deadline -
        std::chrono::milliseconds(kRaceDeadlineReserveMs);
    if (std::chrono::steady_clock::now() >= race_deadline) {
        return run(grid, heuristic, robots, config);
    }
    const RaceResult race = run_deadline_race(
        grid, heuristic, robots, visible_cpu_worker_count(), config.seed,
        race_deadline);
    EngineResult result = commit_assignment(race.best, robots, config);
    attach_race_receipt(race, result);
    return result;
}

void write_actions(const EngineResult& result,
                   std::vector<std::vector<::Action>>& actions) {
    for (std::size_t robot = 0; robot < result.actions.size(); ++robot) {
        std::vector<::Action>& out = actions[robot];
        out.reserve(result.actions[robot].size());
        for (Action action : result.actions[robot]) {
            out.push_back(static_cast<::Action>(action));
        }
        if (out.empty()) out.push_back(::W);
    }
}

EngineResult build_result(
        SharedEnvironment& env, int num_steps,
        const std::vector<int>& dummy_goals,
        DefaultPlanner::TrajLNS* traj_lns,
        const std::chrono::steady_clock::time_point& episode_deadline) {
    const GridView grid = make_grid(env);
    EngineConfig config;
    config.num_steps = num_steps;
    config.seed = static_cast<std::uint64_t>(env.system_timestep);
    config.deadline_expired =
        std::chrono::steady_clock::now() >= episode_deadline;
    const MapConfig map = identify_map(&env);
    const bool nms_random =
        race_supported_map(map.name) && traj_lns != nullptr;
    const std::vector<RobotState> robots =
        snapshot_robots(env, dummy_goals, nms_random);
    if (nms_random) {
        return run_rand_race(
            grid, robots, *traj_lns, config, episode_deadline);
    }
    return run(grid, [traj_lns](int robot, int cell) {
        return traj_lns != nullptr
            ? DPFork::get_gp_h(*traj_lns, robot, cell) : 0;
    }, robots, config);
}

}  // namespace

// The one-line VALUE-PRESERVING bridge Op5::Action -> ::Action (the core stays
// framework-free; this static_assert pins the mapping the mandate rides on).
static_assert(static_cast<int>(DPFork::Op5::FW) == static_cast<int>(::FW) &&
                  static_cast<int>(DPFork::Op5::CR) == static_cast<int>(::CR) &&
                  static_cast<int>(DPFork::Op5::CCR) == static_cast<int>(::CCR) &&
                  static_cast<int>(DPFork::Op5::W) == static_cast<int>(::W),
              "Op5::Action integer values must equal ::Action (inc/common.h)");

bool plan_candidate(
        std::vector<std::vector<::Action>>& candidate, Op5Funnel& funnel,
        SharedEnvironment* env, int num_steps,
        const std::vector<int>& dummy_goals,
        DefaultPlanner::TrajLNS* traj_lns,
        const std::chrono::steady_clock::time_point& episode_deadline) {
    candidate.clear();
    funnel.reset();
    if (env == nullptr || env->num_of_agents <= 0 || num_steps <= 0) {
        return false;
    }
    candidate.resize(static_cast<std::size_t>(env->num_of_agents));
    const EngineResult result = build_result(
        *env, num_steps, dummy_goals, traj_lns, episode_deadline);
    write_actions(result, candidate);
    funnel = result.funnel;
    return true;
}

void plan(std::vector<std::vector<::Action>>& actions, SharedEnvironment* env,
          int num_steps, const std::vector<int>& dummy_goals,
          DefaultPlanner::TrajLNS* traj_lns,
          const std::chrono::steady_clock::time_point& episode_deadline) {
    std::vector<std::vector<::Action>> candidate;
    Op5Funnel funnel;
    if (!plan_candidate(candidate, funnel, env, num_steps, dummy_goals,
                        traj_lns, episode_deadline)) {
        return;
    }
    actions = std::move(candidate);
    emit(funnel);
}

}  // namespace Op5
}  // namespace DPFork
