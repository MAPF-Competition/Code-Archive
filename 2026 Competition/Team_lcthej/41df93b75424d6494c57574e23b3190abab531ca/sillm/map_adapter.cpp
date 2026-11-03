#include "map_adapter.h"

#include "SharedEnv.h"

#include <cstdlib>

namespace sillm {

MapAdapter::MapAdapter(int rows, int cols, const std::vector<int>& map, std::string map_name):
    rows_(rows), cols_(cols), map_(map), map_name_(std::move(map_name))
{
    if (rows_ <= 0 || cols_ <= 0)
        throw std::invalid_argument("MapAdapter requires positive rows and cols");
    if (static_cast<int>(map_.size()) != rows_ * cols_)
        throw std::invalid_argument("MapAdapter map size does not match rows*cols");
}

MapAdapter::MapAdapter(const SharedEnvironment& env):
    MapAdapter(env.rows, env.cols, env.map, env.map_name)
{
}

bool MapAdapter::validIndex(int index) const
{
    return index >= 0 && index < static_cast<int>(map_.size());
}

bool MapAdapter::inBounds(int row, int col) const
{
    return row >= 0 && col >= 0 && row < rows_ && col < cols_;
}

int MapAdapter::toIndex(int row, int col) const
{
    if (!inBounds(row, col)) return -1;
    return row * cols_ + col;
}

std::pair<int, int> MapAdapter::toRowCol(int index) const
{
    if (!validIndex(index)) return {-1, -1};
    return {index / cols_, index % cols_};
}

bool MapAdapter::passable(int index) const
{
    return validIndex(index) && map_[index] == 0;
}

bool MapAdapter::validMove(int from, int to) const
{
    if (!passable(from) || !passable(to)) return false;
    const auto [fr, fc] = toRowCol(from);
    const auto [tr, tc] = toRowCol(to);
    return std::abs(fr - tr) + std::abs(fc - tc) <= 1;
}

int MapAdapter::neighbor(int from, CardinalAction action) const
{
    if (!passable(from)) return -1;
    if (action == CardinalAction::Wait) return from;
    const auto [row, col] = toRowCol(from);
    int next = -1;
    switch (action)
    {
    case CardinalAction::East: next = toIndex(row, col + 1); break;
    case CardinalAction::South: next = toIndex(row + 1, col); break;
    case CardinalAction::West: next = toIndex(row, col - 1); break;
    case CardinalAction::North: next = toIndex(row - 1, col); break;
    case CardinalAction::Wait: next = from; break;
    }
    return validMove(from, next) ? next : -1;
}

std::vector<int> MapAdapter::neighbors(int from) const
{
    std::vector<int> out;
    for (CardinalAction action : {CardinalAction::East, CardinalAction::South, CardinalAction::West, CardinalAction::North})
    {
        int next = neighbor(from, action);
        if (next >= 0) out.push_back(next);
    }
    return out;
}

std::array<int, 4> MapAdapter::cardinalNeighbors(int from) const
{
    return {neighbor(from, CardinalAction::East),
            neighbor(from, CardinalAction::South),
            neighbor(from, CardinalAction::West),
            neighbor(from, CardinalAction::North)};
}

} // namespace sillm
