#pragma once
// rovnou core types — pure stdlib, framework-free (README §設計原則 2).
#include <cstdint>
#include <string>
#include <vector>

namespace rovnou {

using Cell = std::int32_t;    // row * cols + col, -1 = invalid
using AgentId = std::int32_t;
using Tick = std::int32_t;

constexpr Cell kNoCell = -1;
constexpr AgentId kNoAgent = -1;
constexpr Tick kNoTick = -1;

struct MapSignature {
    std::uint64_t value = 0;
};

enum class Orientation : std::int8_t {
    kEast = 0,
    kSouth = 1,
    kWest = 2,
    kNorth = 3,
};

enum class ActionKind : std::int8_t {
    kWait = 0,
    kForward = 1,
    kRotateClockwise = 2,
    kRotateCounterClockwise = 3,
};

struct ActionState {
    ActionKind kind = ActionKind::kWait;
    std::int16_t ticks_left = 0;
};

struct TickRange {
    Tick start = 0;
    Tick end = 0;
};

struct AgentSet {
    enum class Mode : std::int8_t { kUnset, kAuto, kAll, kCsv };
    Mode mode = Mode::kUnset;
    std::vector<AgentId> ids;
};

struct TaskChain {
    std::vector<Cell> frontier;
};

}  // namespace rovnou
