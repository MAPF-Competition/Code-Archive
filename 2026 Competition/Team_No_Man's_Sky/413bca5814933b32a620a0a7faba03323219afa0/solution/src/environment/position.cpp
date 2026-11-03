#include <environment/position.hpp>

#include <environment/map.hpp>
#include <utils/assert.hpp>


namespace straple {

Position::Position(uint32_t pos, uint32_t dir)
    : row((pos - 1) / get_map().get_cols()),
      col((pos - 1) % get_map().get_cols()),
      dir(dir)
{
    ASSERT(pos < get_map().get_size(), 240, "invalid pos: " + std::to_string(pos));
    ASSERT(row < get_map().get_rows(), 241, "invalid row: " + std::to_string(row));
    ASSERT(col < get_map().get_cols(), 242, "invalid col: " + std::to_string(col));
    ASSERT(dir < DIRECTIONS_NUM, 243, "invalid dir");
}

Position::Position(uint32_t row, uint32_t col, uint32_t dir)
    : row(row),
      col(col),
      dir(dir)
{
    ASSERT(row < get_map().get_rows(), 244, "invalid row: " + std::to_string(row));
    ASSERT(col < get_map().get_cols(), 245, "invalid col: " + std::to_string(col));
    ASSERT(dir < DIRECTIONS_NUM, 246, "invalid dir");
}

uint32_t Position::get_pos() const {
    return row * get_map().get_cols() + col + 1;
}

uint32_t Position::get_row() const {
    return row;
}

uint32_t Position::get_col() const {
    return col;
}

uint32_t Position::get_dir() const {
    return dir;
}

bool Position::is_valid() const {
    return row < get_map().get_rows() &&
           col < get_map().get_cols() &&
           get_map().is_free(get_pos());
}

Position Position::move_forward() const {
    Position p = *this;
    ASSERT(dir < DIRECTIONS_NUM, 247, "invalid position dir");
    if (dir == 0) {
        p.col++;
    } else if (dir == 1) {
        p.row++;
    } else if (dir == 2) {
        p.col--;
    } else if (dir == 3) {
        p.row--;
    }
    return p;
}

Position Position::rotate() const {
    Position p = *this;
    p.dir = (p.dir + 1) % DIRECTIONS_NUM;
    ASSERT(p.dir < DIRECTIONS_NUM, 248, "invalid position dir");
    return p;
}

Position Position::counter_rotate() const {
    Position p = *this;
    p.dir = (p.dir + DIRECTIONS_NUM - 1) % DIRECTIONS_NUM;
    ASSERT(p.dir < DIRECTIONS_NUM, 249, "invalid position dir");
    return p;
}

Position Position::simulate(const ActionType &action) const {
    if (action == ActionType::FORWARD) {
        return move_forward();
    }
    if (action == ActionType::ROTATE) {
        return rotate();
    }
    if (action == ActionType::COUNTER_ROTATE) {
        return counter_rotate();
    }
    ASSERT(action == ActionType::WAIT, 250, "unexpected action");
    return *this;
}

bool operator==(const Position &lhs, const Position &rhs) {
    return lhs.row == rhs.row &&
           lhs.col == rhs.col &&
           lhs.dir == rhs.dir;
}

bool operator!=(const Position &lhs, const Position &rhs) {
    return !(lhs == rhs);
}

bool operator<(const Position &lhs, const Position &rhs) {
    if (lhs.row != rhs.row) {
        return lhs.row < rhs.row;
    }
    if (lhs.col != rhs.col) {
        return lhs.col < rhs.col;
    }
    return lhs.dir < rhs.dir;
}

} // namespace straple
