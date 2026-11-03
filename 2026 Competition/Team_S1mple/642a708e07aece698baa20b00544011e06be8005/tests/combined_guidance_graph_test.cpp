#include <cassert>
#include <iostream>
#include <vector>

#include "SharedEnv.h"
#include "combined_track_guidance.h"

int main()
{
    SharedEnvironment env;
    env.rows = 3;
    env.cols = 3;
    env.map_name = "guidance_test.map";
    env.map = {
        1, 0, 1,
        0, 0, 0,
        1, 0, 1,
    };

    CombinedTrackGuidance::reset_for_testing();
    CombinedTrackGuidance::initialize(env);

    assert(CombinedTrackGuidance::available());
    assert(!CombinedTrackGuidance::loaded_from_asset());
    assert(CombinedTrackGuidance::source_description() == "topology-only");

    const int center = 4;
    const int left = 3;
    const int right = 5;
    const int up = 1;

    assert(CombinedTrackGuidance::transition_penalty(left, center) > 0);
    assert(CombinedTrackGuidance::transition_penalty(center, right) > 0);
    assert(CombinedTrackGuidance::shortest_path_cost(env, left, right) == 4);
    assert(CombinedTrackGuidance::sequence_cost(env, std::vector<int>{left, center, up}) == 4);

    std::cout << "combined_guidance_graph test passed" << std::endl;
    return 0;
}
