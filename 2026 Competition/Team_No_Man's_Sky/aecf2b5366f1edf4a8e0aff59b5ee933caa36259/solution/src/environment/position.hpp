#pragma once

#include <environment/action_model.hpp>

#include <cstdint>


namespace straple {

class Position {
    uint16_t row = 0, col = 0, dir = 0;

public:
    Position() = default;

    explicit Position(uint32_t pos, uint32_t dir);

    Position(uint32_t x, uint32_t y, uint32_t dir);

    [[nodiscard]] uint32_t get_pos() const;

    [[nodiscard]] uint32_t get_row() const;

    [[nodiscard]] uint32_t get_col() const;

    [[nodiscard]] uint32_t get_dir() const;

    [[nodiscard]] bool is_valid() const;

    [[nodiscard]] Position move_forward() const;

    [[nodiscard]] Position rotate() const;

    [[nodiscard]] Position counter_rotate() const;

    [[nodiscard]] Position simulate(const ActionType &action) const;

    friend bool operator==(const Position &lhs, const Position &rhs);

    friend bool operator!=(const Position &lhs, const Position &rhs);

    friend bool operator<(const Position &lhs, const Position &rhs);
};

} // namespace straple
