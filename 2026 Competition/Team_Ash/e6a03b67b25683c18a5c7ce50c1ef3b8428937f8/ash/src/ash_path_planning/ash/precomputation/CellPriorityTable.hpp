#pragma once
#include "ash/common/Map.hpp"
#include "BottleneckFinder.hpp"

namespace ash {

class CellPriorityTable
{
public:
    CellPriorityTable(const Map& map);
    Priority getCellPriority(TraversableCellIndex cell) const;

private:
    void init(const Map& map, const BottleneckFinder& bottlenecks, TraversableCellIndex seed);

    std::vector<Priority> _table;
};

}
