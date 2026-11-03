#pragma once

#include <array>
#include <cstdint>

namespace straple {

enum class ActionType : uint8_t {
    FORWARD,
    ROTATE,
    COUNTER_ROTATE,
    WAIT,
};

constexpr uint32_t ACTIONS_NUM = static_cast<uint32_t>(ActionType::WAIT) + 1;

char action_to_char(ActionType action);

ActionType char_to_action(char symbol);

enum class DirectionType : uint8_t {
    EAST, // >
    SOUTH,// v
    WEST, // <
    NORTH,// ^
    NONE, // .
};

constexpr uint32_t DIRECTIONS_NUM = static_cast<uint32_t>(DirectionType::NONE);

} // namespace straple
