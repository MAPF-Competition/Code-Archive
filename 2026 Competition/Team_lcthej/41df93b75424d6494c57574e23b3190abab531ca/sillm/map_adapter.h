#pragma once

#include <array>
#include <stdexcept>
#include <vector>

#include "types.h"

class SharedEnvironment;

namespace sillm {

class MapAdapter {
public:
    MapAdapter() = default;
    MapAdapter(int rows, int cols, const std::vector<int>& map, std::string map_name = "");
    explicit MapAdapter(const SharedEnvironment& env);

    int rows() const { return rows_; }
    int cols() const { return cols_; }
    int size() const { return static_cast<int>(map_.size()); }
    const std::string& mapName() const { return map_name_; }
    const std::vector<int>& rawMap() const { return map_; }

    bool validIndex(int index) const;
    bool inBounds(int row, int col) const;
    int toIndex(int row, int col) const;
    std::pair<int, int> toRowCol(int index) const;
    bool passable(int index) const;
    bool validMove(int from, int to) const;
    int neighbor(int from, CardinalAction action) const;
    std::vector<int> neighbors(int from) const;
    std::array<int, 4> cardinalNeighbors(int from) const;

private:
    int rows_ = 0;
    int cols_ = 0;
    std::vector<int> map_;
    std::string map_name_;
};

} // namespace sillm
