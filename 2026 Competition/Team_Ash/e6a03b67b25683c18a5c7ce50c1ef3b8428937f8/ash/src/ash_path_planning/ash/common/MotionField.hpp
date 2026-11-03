#pragma once
#include <unordered_set>

#include "Edge.hpp"
#include "Map.hpp"

namespace ash {

class MotionField
{
public:
    MotionField(const Map& map, size_t startCapacity = 1);
    bool createsLoop(TraversableCellIndex root, Orientation direction) const;
    bool hasMotion(TraversableCellIndex cell, Orientation direction) const;
    void addMotion(TraversableCellIndex cell, Orientation direction);
    void reset();

private:
    bool hasInEdge(TraversableCellIndex cell) const;

    const Map& _map;
    std::unordered_set<Edge> _motions;
};

}
