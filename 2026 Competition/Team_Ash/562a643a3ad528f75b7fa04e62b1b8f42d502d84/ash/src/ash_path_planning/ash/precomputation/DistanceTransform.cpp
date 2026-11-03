#include "DistanceTransform.hpp"

#include <queue>

#include "ash/common/ActionModel.hpp"
#include "ash/neighbor_generators/DefaultPredecessorGenerator.hpp"

using namespace ash;

namespace {

TraversableCellIndex getPredecessor(const Map& map,
                                    const Roadmap* roadmap,
                                    TraversableCellIndex cell,
                                    Orientation orientation)
{
    auto predecessor = map.getBackwardLocation(cell, orientation);
    if (predecessor != Map::NON_TRAVERSABLE_CELL && roadmap
        && !roadmap->isOutDirectionAllowed(predecessor, orientation))
    {
        predecessor = Map::NON_TRAVERSABLE_CELL;
    }
    return predecessor;
}

}

DistanceTransform::DistanceTransform() = default;

DistanceTransform::DistanceTransform(const Map& map,
                                     const std::vector<TraversableCellIndex>& sinkRegion,
                                     const Roadmap* roadmap)
{
    initialize(map, sinkRegion, roadmap);
}

void DistanceTransform::initialize(const Map& map,
                                   const std::vector<TraversableCellIndex>& sinkRegion,
                                   const Roadmap* roadmap)
{
    _distanceTable.resize(map.getNumberOfTraversableCells(), UNREACHABLE);

    std::queue<TraversableCellIndex> open;

    for (auto sinkLocation : sinkRegion)
    {
        open.push(sinkLocation);
        _distanceTable[sinkLocation] = 0;
    }

    while (!open.empty())
    {
        auto front = open.front();
        open.pop();
        auto gFront = _distanceTable[front];
        for (auto orientation : ALL_ORIENTATIONS)
        {
            if (auto predecessor = getPredecessor(map, roadmap, front, orientation);
                predecessor != Map::NON_TRAVERSABLE_CELL
                && _distanceTable[predecessor] == UNREACHABLE)
            {
                _distanceTable[predecessor] = gFront + 1;
                open.push(predecessor);
            }
        }
    }
}

Cost DistanceTransform::operator[](TraversableCellIndex index) const
{
    return _distanceTable[index];
}

size_t DistanceTransform::getMemoryUsage() const
{
    return sizeof(*this) + _distanceTable.capacity() * sizeof(unsigned short);
}
