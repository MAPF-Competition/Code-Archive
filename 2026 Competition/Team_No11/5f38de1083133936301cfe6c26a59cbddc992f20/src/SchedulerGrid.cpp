#include "SchedulerGrid.h"

#include <deque>

namespace
{
    using Clock = std::chrono::steady_clock;

    int free_neighbors(const SharedEnvironment * env, int loc, int out[4])
    {
        int count = 0;
        int r = loc / env->cols, c = loc % env->cols;
        if (r > 0 && env->map[loc - env->cols] == 0) out[count++] = loc - env->cols;
        if (r + 1 < env->rows && env->map[loc + env->cols] == 0) out[count++] = loc + env->cols;
        if (c > 0 && env->map[loc - 1] == 0) out[count++] = loc - 1;
        if (c + 1 < env->cols && env->map[loc + 1] == 0) out[count++] = loc + 1;
        return count;
    }
}

int SchedulerGrid::label_components(const SharedEnvironment * env, std::vector<int> & component,
                                    const Clock::time_point & deadline)
{
    const int cells = (int)env->map.size();
    component.assign(cells, -1);
    std::deque<int> q;
    int components = 0;
    int expanded = 0;
    int nb[4];
    for (int seed = 0; seed < cells; ++seed)
    {
        if (env->map[seed] != 0 || component[seed] >= 0)
            continue;
        component[seed] = components++;
        q.clear();
        q.push_back(seed);
        while (!q.empty())
        {
            if (((++expanded & 16383) == 0) && Clock::now() >= deadline)
                return -1;
            int cur = q.front();
            q.pop_front();
            int count = free_neighbors(env, cur, nb);
            for (int i = 0; i < count; ++i)
                if (component[nb[i]] < 0)
                {
                    component[nb[i]] = component[cur];
                    q.push_back(nb[i]);
                }
        }
    }
    return components;
}
