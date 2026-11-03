#include <cassert>
#include <iostream>
#include <limits>
#include <vector>

#include "SharedEnv.h"
#include "combined_track_guidance.h"

int main()
{
    SharedEnvironment env;
    env.rows = 2;
    env.cols = 3;
    env.map_name = "disconnected_test.map";
    env.map = {
        0, 1, 0,
        0, 1, 0,
    };

    CombinedTrackGuidance::reset_for_testing();
    CombinedTrackGuidance::initialize(env);

    const int inf_threshold = std::numeric_limits<int>::max() / 8;

    assert(CombinedTrackGuidance::available());
    assert(CombinedTrackGuidance::shortest_path_cost(env, 0, 2) >= inf_threshold);
    assert(CombinedTrackGuidance::cached_goal_distance(env, 0, 2) >= inf_threshold);
    assert(CombinedTrackGuidance::sequence_cost(env, std::vector<int>{0, 2}) >= inf_threshold);

    std::cout << "astar_unreachable_regression test passed" << std::endl;
    return 0;
}
