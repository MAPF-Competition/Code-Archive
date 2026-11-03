#pragma once

#include <chrono>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include "common.h"
#include "States.h"

namespace sillm {

constexpr double kInfDistance = std::numeric_limits<double>::infinity();

enum class CardinalAction : int {
    East = 0,
    South = 1,
    West = 2,
    North = 3,
    Wait = 4,
};

enum class ObservationMode : int {
    PaperV1 = 1,
    LorrV2 = 2,
};

enum class GuidanceMode : int {
    BackwardDijkstra = 0,
    Static = 1,
    Dynamic = 2,
    Fallback = 3,
    Unavailable = 4,
};

struct Cell {
    int index = -1;
    Cell() = default;
    explicit Cell(int idx) : index(idx) {}
    bool valid() const { return index >= 0; }
};

struct AgentLocalState {
    int agent_id = -1;
    int location = -1;
    int orientation = 0;  // LoRR convention: 0=east, 1=south, 2=west, 3=north.
    int target = -1;
    int action_counter = 0;
    int max_counter = 1;
    bool delayed = false;
    int delay_remaining = 0;
    int reserved_location = -1;
};

struct RuntimeOptions {
    ObservationMode observation_mode = ObservationMode::PaperV1;
    int observation_radius = 4;
    std::size_t guidance_cache_capacity = 64;
    std::size_t dynamic_expansion_budget = 100000;
    int pibt_max_depth = 32;
    std::chrono::milliseconds timeout_guard{5};
};

struct RuntimeStatus {
    bool used_policy_fallback = false;
    bool used_guidance_fallback = false;
    bool used_timeout_fallback = false;
    std::string reason;
};

inline bool isMove(CardinalAction action)
{
    return action == CardinalAction::East || action == CardinalAction::South ||
           action == CardinalAction::West || action == CardinalAction::North;
}

inline int directionDelta(CardinalAction action, int cols)
{
    switch (action)
    {
    case CardinalAction::East: return 1;
    case CardinalAction::South: return cols;
    case CardinalAction::West: return -1;
    case CardinalAction::North: return -cols;
    case CardinalAction::Wait: return 0;
    }
    return 0;
}

inline CardinalAction orientationToCardinal(int orientation)
{
    switch ((orientation % 4 + 4) % 4)
    {
    case 0: return CardinalAction::East;
    case 1: return CardinalAction::South;
    case 2: return CardinalAction::West;
    default: return CardinalAction::North;
    }
}

inline int cardinalToOrientation(CardinalAction action)
{
    switch (action)
    {
    case CardinalAction::East: return 0;
    case CardinalAction::South: return 1;
    case CardinalAction::West: return 2;
    case CardinalAction::North: return 3;
    case CardinalAction::Wait: return -1;
    }
    return -1;
}

inline std::string toString(CardinalAction action)
{
    switch (action)
    {
    case CardinalAction::East: return "E";
    case CardinalAction::South: return "S";
    case CardinalAction::West: return "W";
    case CardinalAction::North: return "N";
    case CardinalAction::Wait: return "WAIT";
    }
    return "UNKNOWN";
}

inline std::string toString(GuidanceMode mode)
{
    switch (mode)
    {
    case GuidanceMode::BackwardDijkstra: return "BD";
    case GuidanceMode::Static: return "SG";
    case GuidanceMode::Dynamic: return "DG";
    case GuidanceMode::Fallback: return "FALLBACK";
    case GuidanceMode::Unavailable: return "UNAVAILABLE";
    }
    return "UNKNOWN";
}

} // namespace sillm
