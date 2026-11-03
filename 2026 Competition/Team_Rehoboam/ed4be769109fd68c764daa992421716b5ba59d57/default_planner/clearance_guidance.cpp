#include "clearance_guidance.h"

#include "utils.h"

#include <algorithm>
#include <cstdlib>
#include <queue>

namespace DefaultPlanner {
namespace {

constexpr int kInfDistance = 1000000000;
constexpr int kClearanceTarget = 4;
constexpr int kNarrowPenaltyCap = 4;

int boundary_clearance(const SharedEnvironment* env, int location)
{
    const int row = location / env->cols;
    const int col = location % env->cols;
    return std::min(std::min(row + 1, col + 1),
                    std::min(env->rows - row, env->cols - col));
}

} // namespace

std::vector<int> build_clearance_penalty(const SharedEnvironment* env)
{
    if (env == nullptr || env->rows <= 0 || env->cols <= 0)
        return {};

    const int num_cells = env->rows * env->cols;
    std::vector<int> distance(num_cells, kInfDistance);
    std::queue<int> queue;

    for (int loc = 0; loc < num_cells; loc++)
    {
        if (loc >= static_cast<int>(env->map.size()) || env->map[loc] != 0)
        {
            distance[loc] = 0;
            queue.push(loc);
        }
    }

    while (!queue.empty())
    {
        const int loc = queue.front();
        queue.pop();

        const int candidates[4] = {
            loc + 1,
            loc + env->cols,
            loc - 1,
            loc - env->cols
        };
        for (int next : candidates)
        {
            if (next < 0 || next >= num_cells)
                continue;
            const int loc_row = loc / env->cols;
            const int loc_col = loc % env->cols;
            const int next_row = next / env->cols;
            const int next_col = next % env->cols;
            if (std::abs(loc_row - next_row) + std::abs(loc_col - next_col) != 1)
                continue;
            if (distance[loc] != 0 && !validateMove(loc, next, env))
                continue;
            if (distance[next] <= distance[loc] + 1)
                continue;
            distance[next] = distance[loc] + 1;
            queue.push(next);
        }
    }

    // Scale with agentCounter: higher counter = each step costs more ticks,
    // so guide paths should more aggressively avoid narrow passages.
    const int counter = env->max_counter > 0 ? env->max_counter : 10;
    const int clearance_target = counter >= 8 ? 5 : 4;
    const int narrow_cap = counter >= 6 ? 6 : 4;

    std::vector<int> penalty(num_cells, 0);
    for (int loc = 0; loc < num_cells; loc++)
    {
        if (loc >= static_cast<int>(env->map.size()) || env->map[loc] != 0)
            continue;

        const int obstacle_clearance =
            distance[loc] == kInfDistance ? clearance_target : distance[loc];
        const int clearance = std::min(obstacle_clearance,
                                       boundary_clearance(env, loc));
        const int deficit = std::max(0, clearance_target - clearance);
        penalty[loc] = std::min(narrow_cap, deficit);
    }
    return penalty;
}

} // namespace DefaultPlanner

