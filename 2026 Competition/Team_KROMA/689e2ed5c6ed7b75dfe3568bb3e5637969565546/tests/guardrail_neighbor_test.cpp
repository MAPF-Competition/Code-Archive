#include <algorithm>
#include <iostream>
#include <vector>

#include "SharedEnv.h"
#include "TrajLNS.h"
#include "guardrail.h"
#include "heuristics.h"
#include "utils.h"

namespace {
int failures = 0;

void check(bool condition, const char* message)
{
    if (!condition)
    {
        std::cerr << message << std::endl;
        failures++;
    }
}

bool contains(const std::vector<int>& values, int needle)
{
    return std::find(values.begin(), values.end(), needle) != values.end();
}
} // namespace

int main()
{
    SharedEnvironment env;
    env.rows = 2;
    env.cols = 3;
    env.map_name = "unit-grid.map";
    env.map = {
        0, 0, 0,
        0, 0, 0,
    };

    std::vector<uint8_t> masks(6, 0);
    masks[0] = 0x1; // block East from cell 0 only
    DefaultPlanner::Guardrail::instance().set_masks_for_tests(env, masks);

    DefaultPlanner::init_neighbor(&env);

    check(!contains(DefaultPlanner::global_neighbors[0], 1),
          "expected East neighbor 0->1 to be pruned");
    check(contains(DefaultPlanner::global_neighbors[1], 0),
          "expected reverse West neighbor 1->0 to remain");
    check(!DefaultPlanner::validateMove(0, 1, &env),
          "expected validateMove to reject guardrailed 0->1");
    check(DefaultPlanner::validateMove(1, 0, &env),
          "expected validateMove to allow reverse 1->0");

    DefaultPlanner::HeuristicTable ht;
    DefaultPlanner::init_heuristic(ht, &env, 1);
    check(DefaultPlanner::get_heuristic(ht, &env, 0, &DefaultPlanner::global_neighbors) == 3,
          "expected directed heuristic 0->1 to use reverse BFS and return detour distance 3");

    DefaultPlanner::Traj path_to_one = {1};
    DefaultPlanner::Dist2Path dp;
    DefaultPlanner::init_dist_2_path(dp, &env, path_to_one);
    check(DefaultPlanner::get_dist_2_path(dp, &env, 0, &DefaultPlanner::global_neighbors) == 3,
          "expected directed Dist2Path 0->path{1} to use reverse BFS and return detour distance 3");

    DefaultPlanner::Guardrail::instance().reset_for_tests();

    if (failures != 0) return 1;
    std::cout << "guardrail_neighbor test passed" << std::endl;
    return 0;
}
