#include <cassert>
#include <iostream>
#include <vector>

#include "combined_track_cuda.h"

int main()
{
    if (!CombinedTrackCuda::runtime_available())
    {
        std::cout << "combined_cuda_static_path_test skipped: no CUDA device" << std::endl;
        return 0;
    }

    SharedEnvironment env;
    env.num_of_agents = 3;
    env.rows = 1;
    env.cols = 5;
    env.map = {0, 0, 0, 0, 0};

    CombinedTrackCuda::initialize_runtime(env);

    std::vector<int> agent_locations = {0, 4, 2};
    std::vector<int> goal_locations = {4, 0};
    std::vector<int> agent_goal_indices = {0, 1, 0};

    CombinedTrackCuda::PlannerPathBatch batch = CombinedTrackCuda::batch_plan_static_paths(
        env, agent_locations, goal_locations, agent_goal_indices);

    assert(batch.num_agents == 3);
    assert(batch.num_goals == 2);
    assert((batch.exact_distances == std::vector<int>{4, 4, 2}));
    assert((batch.next_locations == std::vector<int>{1, 3, 3}));

    std::cout << "combined_cuda_static_path_test passed" << std::endl;
    return 0;
}
