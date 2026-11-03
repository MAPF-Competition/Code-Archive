#include <environment/action_model.hpp>

#include <utils/assert.hpp>

#include <algorithm>


namespace straple {

constexpr std::array<char, ACTIONS_NUM> ACTIONS_CHAR = {
        'F',
        'R',
        'C',
        'w'
};

char action_to_char(ActionType action) {
    ASSERT(static_cast<uint32_t>(action) < ACTIONS_CHAR.size(), 173, "invalid action");
    return ACTIONS_CHAR[static_cast<uint32_t>(action)];
}

ActionType char_to_action(char symbol) {
    auto it = std::find(ACTIONS_CHAR.begin(), ACTIONS_CHAR.end(), symbol);
    ASSERT(it != ACTIONS_CHAR.end(), 174, "invalid char: " + std::to_string(symbol));
    return static_cast<ActionType>(it - ACTIONS_CHAR.begin());
}

} // namespace straple
