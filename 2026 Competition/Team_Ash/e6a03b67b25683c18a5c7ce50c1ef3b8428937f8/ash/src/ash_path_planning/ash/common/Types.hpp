#pragma once

#include <chrono>
#include <ostream>
#include <vector>

namespace ash {

using Clock = std::chrono::steady_clock;
using Deadline = Clock::time_point;
using AgentId = unsigned int;
using Coordinate = unsigned int;
using TraversableCellIndex = unsigned int;
using PositionIndex = unsigned int;
using Cost = unsigned int;
// using Cost = double;

constexpr AgentId INVALID_AGENT_ID = ~0;
constexpr Deadline INFINITE_DEADLINE = Deadline::max();
using Priority = long long;

struct Coordinates
{
    Coordinate row;
    Coordinate col;
};

enum class Orientation
{
    EAST,
    SOUTH,
    WEST,
    NORTH
};

enum class Action
{
    WAIT,
    MOVE_FORWARD,
    ROTATE_LEFT,
    ROTATE_RIGHT,
    MOVE_EAST,
    MOVE_SOUTH,
    MOVE_WEST,
    MOVE_NORTH
};

enum class SearchResult
{
    FOUND,
    NOT_FOUND,
    TIMEOUT
};

constexpr Action ALL_ACTIONS[] = {Action::WAIT,
                                  Action::MOVE_FORWARD,
                                  Action::ROTATE_LEFT,
                                  Action::ROTATE_RIGHT,
                                  Action::MOVE_EAST,
                                  Action::MOVE_SOUTH,
                                  Action::MOVE_WEST,
                                  Action::MOVE_NORTH};

constexpr unsigned N_ACTIONS = sizeof(ALL_ACTIONS) / sizeof(Action);

using Plan = std::vector<Action>;

constexpr Orientation ALL_ORIENTATIONS[] = {Orientation::EAST,
                                            Orientation::SOUTH,
                                            Orientation::WEST,
                                            Orientation::NORTH};

constexpr unsigned N_ORIENTATIONS = sizeof(ALL_ORIENTATIONS) / sizeof(Orientation);

std::ostream& operator<<(std::ostream& os, const Orientation& orientation);
std::ostream& operator<<(std::ostream& os, const Coordinates& coordinates);
std::ostream& operator<<(std::ostream& os, Action action);
std::ostream& operator<<(std::ostream& os, SearchResult searchResult);

}
