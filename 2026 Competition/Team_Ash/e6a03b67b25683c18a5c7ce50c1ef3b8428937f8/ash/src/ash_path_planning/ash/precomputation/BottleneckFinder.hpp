#pragma once
#include "ash/common/Edge.hpp"
#include "ash/common/Map.hpp"

namespace ash {

class BottleneckFinder
{
public:
    struct Bridge
    {
        TraversableCellIndex from;
        Orientation direction;
        unsigned capacityBefore;
        unsigned capacityAfter;
    };

    BottleneckFinder(const Map& map);
    const std::vector<TraversableCellIndex>& getAticulationVertices() const;
    const std::vector<Bridge>& getBridges() const;
    const Bridge* getBridge(TraversableCellIndex locationIndex, Orientation direction) const;

private:
    std::vector<TraversableCellIndex> _articulationVertices;
    std::vector<Bridge> _bridges;
    std::unordered_map<Edge, const Bridge*> _edgeToBridge;
};

}
