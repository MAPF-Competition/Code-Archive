#include <cassert>
#include <iostream>
#include <vector>

#include "combined_track_cuda.h"
#include "combined_track_guidance.h"

int main()
{
    if (!CombinedTrackCuda::runtime_available())
    {
        std::cout << "combined_cuda_guided_scheduler_test skipped: no CUDA device" << std::endl;
        return 0;
    }

    SharedEnvironment env;
    env.num_of_agents = 2;
    env.rows = 3;
    env.cols = 3;
    env.map_name = "guided_scheduler_test.map";
    env.map = {
        1, 0, 1,
        0, 0, 0,
        1, 0, 1,
    };

    CombinedTrackGuidance::reset_for_testing();
    CombinedTrackGuidance::initialize(env);
    CombinedTrackCuda::initialize_runtime(env);

    std::vector<int> agent_locations = {3, 1};
    std::vector<int> target_locations = {5, 7};

    CombinedTrackCuda::SchedulerTargetCosts batch =
        CombinedTrackCuda::batch_plan_scheduler_targets_guided(
            env, agent_locations, target_locations);

    assert(batch.num_agents == 2);
    assert(batch.num_targets == 2);
    assert(batch.costs.size() == 4);

    std::vector<int> expected = {
        CombinedTrackGuidance::shortest_path_cost(env, 3, 5),
        CombinedTrackGuidance::shortest_path_cost(env, 3, 7),
        CombinedTrackGuidance::shortest_path_cost(env, 1, 5),
        CombinedTrackGuidance::shortest_path_cost(env, 1, 7),
    };

    assert(batch.costs == expected);

    std::cout << "combined_cuda_guided_scheduler_test passed" << std::endl;
    return 0;
}
