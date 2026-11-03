#include "CellPriorityTable.hpp"

#include <iostream>
#include <unordered_set>

using namespace ash;

namespace {

constexpr Priority NOT_INITIALIZED = ~0LL;

}

CellPriorityTable::CellPriorityTable(const Map& map)
    : _table(map.getNumberOfTraversableCells(), NOT_INITIALIZED)
{
    BottleneckFinder bottlenecks(map);
    for (TraversableCellIndex cell = 0; cell < map.getNumberOfTraversableCells(); ++cell)
    {
        if (_table[cell] == NOT_INITIALIZED)
        {
            init(map, bottlenecks, cell);
        }
    }
}

Priority CellPriorityTable::getCellPriority(TraversableCellIndex cell) const
{
    return _table[cell];
}

void CellPriorityTable::init(const Map& map,
                             const BottleneckFinder& bottlenecks,
                             TraversableCellIndex seed)
{
    Priority priority = 0;
    std::unordered_set visited{seed};
    std::vector stack{seed};
    while (!stack.empty())
    {
        auto top = stack.back();
        stack.pop_back();
        for (auto orientation : ALL_ORIENTATIONS)
        {
            if (auto next = map.getForwardLocation(top, orientation);
                next != Map::NON_TRAVERSABLE_CELL)
            {
                if (auto* bridge = bottlenecks.getBridge(top, orientation))
                {
                    priority = std::max<Priority>(priority, bridge->capacityAfter);
                }
                else if (!visited.count(next))
                {
                    visited.insert(next);
                    stack.push_back(next);
                }
            }
        }
    }
    for (auto cell : visited)
    {
        _table[cell] = priority;
    }
}
