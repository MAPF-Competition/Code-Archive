#pragma once

#include <array>
#include <cstdint>
#include <ostream>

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

// Потоковый вывод для LOG(...): ActionType печатает символ (F/R/C/W) через
// action_to_char; DirectionType — имя стороны. ADL находит их по типу аргумента,
// поэтому LOG(PLAN, TRACE, "ops ", actions_vec) выводит vector<ActionType> как [F, R, W].
inline std::ostream &operator<<(std::ostream &output, ActionType value) {
    return output << action_to_char(value);
}

inline std::ostream &operator<<(std::ostream &output, DirectionType value) {
    switch (value) {
    case DirectionType::EAST:
        return output << "EAST";
    case DirectionType::SOUTH:
        return output << "SOUTH";
    case DirectionType::WEST:
        return output << "WEST";
    case DirectionType::NORTH:
        return output << "NORTH";
    case DirectionType::NONE:
        return output << "NONE";
    }
    return output << "?";
}

} // namespace straple
