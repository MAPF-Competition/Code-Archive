#include "MotionField.hpp"

#include "Edge.hpp"
#include "Utils.hpp"

using namespace ash;

MotionField::MotionField(const Map& map, size_t startCapacity) : _map(map), _motions(startCapacity)
{}

bool MotionField::createsLoop(TraversableCellIndex root, Orientation direction) const
{
    if (!hasInEdge(root))
    {
        return false;
    }

    std::vector<TraversableCellIndex> stack;
    if (auto next = _map.getForwardLocation(root, direction); next != Map::NON_TRAVERSABLE_CELL)
    {
        stack.push_back(next);
    }

    std::unordered_set<TraversableCellIndex> visited;
    while (!stack.empty())
    {
        auto front = stack.back();
        visited.insert(front);
        stack.pop_back();
        for (auto dir : ALL_ORIENTATIONS)
        {
            if (hasMotion(front, dir))
            {
                auto successor = _map.getForwardLocation(front, dir);
                ASH_TERMINATE_UNLESS(successor != Map::NON_TRAVERSABLE_CELL, "Invalid motion");
                if (visited.count(successor))
                {
                    continue;
                }
                if (successor == root)
                {
                    return true;
                }
                stack.push_back(successor);
            }
        }
    }
    return false;
}

bool MotionField::hasMotion(TraversableCellIndex cell, Orientation direction) const
{
    return _motions.count({cell, direction});
}

void MotionField::addMotion(TraversableCellIndex cell, Orientation direction)
{
    _motions.insert({cell, direction});
}

void MotionField::reset()
{
    _motions.clear();
}

bool MotionField::hasInEdge(TraversableCellIndex cell) const
{
    for (auto orientation : ALL_ORIENTATIONS)
    {
        if (auto predecessor = _map.getBackwardLocation(cell, orientation);
            predecessor != Map::NON_TRAVERSABLE_CELL)
        {
            if (hasMotion(predecessor, orientation))
            {
                return true;
            }
        }
    }
    return false;
}
