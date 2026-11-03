#include <cassert>
#include <iostream>
#include <limits>
#include <vector>

#include "combined_track_cuda.h"
#include "combined_track_guidance.h"

namespace {

int expected_next(
    const SharedEnvironment& env,
    int location,
    int goal)
{
    const int current = CombinedTrackGuidance::shortest_path_cost(env, location, goal);
    if (current <= 0 || current >= std::numeric_limits<int>::max() / 8)
        return location;

    int best_next = location;
    int best_total = current;
    const int row = location / env.cols;
    const int col = location % env.cols;
    const int deltas[4] = {-env.cols, env.cols, -1, 1};
    for (int direction = 0; direction < 4; ++direction)
    {
        const int next = location + deltas[direction];
        if (direction == 0 && row == 0)
            continue;
        if (direction == 1 && row + 1 >= env.rows)
            continue;
        if (direction == 2 && col == 0)
            continue;
        if (direction == 3 && col + 1 >= env.cols)
            continue;
        if (env.map[next] != 0)
            continue;

        const int neighbor = CombinedTrackGuidance::shortest_path_cost(env, next, goal);
        if (neighbor >= std::numeric_limits<int>::max() / 8)
            continue;
        const int total =
            1 + CombinedTrackGuidance::transition_penalty(location, next) + neighbor;
        if (total < best_total || (total == best_total && next < best_next))
        {
            best_total = total;
            best_next = next;
        }
    }
    return best_next;
}

} // namespace

int main()
{
    if (!CombinedTrackCuda::runtime_available())
    {
        std::cout << "combined_cuda_guided_planner_test skipped: no CUDA device" << std::endl;
        return 0;
    }

    SharedEnvironment env;
    env.num_of_agents = 3;
    env.rows = 1;
    env.cols = 5;
    env.map_name = "guided_planner_test.map";
    env.map = {0, 0, 0, 0, 0};

    CombinedTrackGuidance::reset_for_testing();
    CombinedTrackGuidance::initialize(env);
    CombinedTrackCuda::initialize_runtime(env);

    std::vector<int> agent_locations = {0, 4, 2};
    std::vector<int> goal_locations = {4, 0};
    std::vector<int> agent_goal_indices = {0, 1, 0};

    CombinedTrackCuda::PlannerPathBatch batch =
        CombinedTrackCuda::batch_plan_guided_paths(
            env, agent_locations, goal_locations, agent_goal_indices);

    assert(batch.num_agents == 3);
    assert(batch.num_goals == 2);
    assert(batch.exact_distances.size() == 3);
    assert(batch.next_locations.size() == 3);

    std::vector<int> expected_distances = {
        CombinedTrackGuidance::shortest_path_cost(env, 0, 4),
        CombinedTrackGuidance::shortest_path_cost(env, 4, 0),
        CombinedTrackGuidance::shortest_path_cost(env, 2, 4),
    };
    std::vector<int> expected_next_locations = {
        expected_next(env, 0, 4),
        expected_next(env, 4, 0),
        expected_next(env, 2, 4),
    };

    assert(batch.exact_distances == expected_distances);
    assert(batch.next_locations == expected_next_locations);
    CombinedTrackCuda::RelaxDiagnostics batch_diagnostics =
        CombinedTrackCuda::take_relax_diagnostics_delta();
    assert(
        batch_diagnostics.fused_kernel_launches +
            batch_diagnostics.fallback_kernel_launches >
        0);

    CombinedTrackCuda::PlannerPathBatch cached_batch;
    assert(
        CombinedTrackCuda::get_cached_guided_path_batch(
            agent_locations, goal_locations, agent_goal_indices, cached_batch));
    assert(cached_batch.exact_distances == expected_distances);
    assert(cached_batch.next_locations == expected_next_locations);

    env.curr_states = {{0, 0, 0}, {4, 0, 0}, {2, 0, 0}};
    env.goal_locations = {{{4, 0}}, {{0, 0}}, {{4, 0}}};
    CombinedTrackCuda::score_planner_frontier(env, 100, 1);
    CombinedTrackCuda::PlannerPathBatch prewarmed_batch;
    assert(
        CombinedTrackCuda::get_cached_guided_path_batch(
            agent_locations, goal_locations, agent_goal_indices, prewarmed_batch));
    assert(prewarmed_batch.exact_distances == expected_distances);
    assert(prewarmed_batch.next_locations == expected_next_locations);
    CombinedTrackCuda::RelaxDiagnostics prewarm_diagnostics =
        CombinedTrackCuda::take_relax_diagnostics_delta();
    assert(
        prewarm_diagnostics.fused_kernel_launches +
            prewarm_diagnostics.fallback_kernel_launches >
        0);

    std::cout << "combined_cuda_guided_planner_test passed" << std::endl;
    return 0;
}
