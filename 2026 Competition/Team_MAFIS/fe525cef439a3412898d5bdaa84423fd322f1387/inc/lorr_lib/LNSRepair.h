#pragma once

#include <vector>

#include "lorr_lib/Assignment.h"

namespace lorr {

class LNSRepair {
public:
    struct Config {
        float destroy_frac = 0.07f;
        int max_iterations = 100;
        int seed = 42;
    };

    LNSRepair();
    explicit LNSRepair(const Config& cfg);

    // Iteratively destroy worst destroy_frac of assignments and greedy-repair.
    // Stops at max_iterations OR time_limit_ms (whichever first). Returns best
    // assignment found (may equal the input if no improvement).
    std::vector<int> improve(
        const std::vector<int>& initial_assignment,
        const std::vector<AgentRef>& agents,
        const std::vector<TaskRef>& tasks,
        const std::vector<std::vector<int>>& candidates,
        CostMatrix& cm,
        int time_limit_ms);

private:
    Config cfg_;
};

}  // namespace lorr
