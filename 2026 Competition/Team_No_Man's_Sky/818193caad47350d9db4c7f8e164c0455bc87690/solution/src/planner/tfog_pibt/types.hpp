#pragma once

#include <climits>
#include <cstdint>
#include <vector>


namespace straple {

namespace tfog_pibt {

constexpr int kInfDistance = INT_MAX / 2;

enum DoneState : uint8_t {
    NOT_DONE = 0,
    DONE = 1,
};

struct EdgeFlow {
    int counts[4]{};
};

struct CommittedMove {
    int location = -1;
    DoneState state = DONE;
};

struct PibtCandidate {
    int location = 0;
    int heuristic = 0;
    uint32_t random_key = 0;
};

struct DeviationMetric {
    int agent_id = 0;
    int deviation = 0;
    int last_replan_t = 0;
    uint32_t random_key = 0;
};

using Path = std::vector<int>;
using AdjacencyList = std::vector<std::vector<int>>;

struct PathDistEntry {
    int label = 0;
    int location = -1;
    int dist_to_path = kInfDistance;
    int dist_along_path = kInfDistance;
};

}// namespace tfog_pibt

}// namespace straple
