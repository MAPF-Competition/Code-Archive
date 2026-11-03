#pragma once
#include <cstdint>
#include <vector>


namespace straple {

struct State {
    int location = -1;
    int timestep = -1;
    int orientation = -1;

    struct Hasher {
        uint64_t operator()(const State &n) const;
    };

    bool operator==(const State &other) const;

    bool operator!=(const State &other) const;

    State() = default;

    State(int location, int timestep = -1, int orientation = -1);
};

using RobotPath = std::vector<State>;

} // namespace straple

