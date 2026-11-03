#include "BottleneckFinder.hpp"

#include "ash/common/Utils.hpp"

namespace {

class Search
{
public:
    Search(const ash::Map& map)
        : _map(map)
        , _timeIn(map.getNumberOfTraversableCells(), INF)
        , _low(map.getNumberOfTraversableCells(), INF)
        , _nReachableChildren(map.getNumberOfTraversableCells(), 0)
    {}

    void operator()(std::vector<ash::BottleneckFinder::Bridge>& bridges,
                    std::vector<ash::TraversableCellIndex>& articulationVertices)
    {
        for (ash::TraversableCellIndex index = 0; index < _map.getNumberOfTraversableCells();
             ++index)
        {
            if (_timeIn[index] == INF)
            {
                size_t indexNewInsertedBridges = _bridges.size();
                dfs(index);
                unsigned nNodes = 1 + _nReachableChildren[index];
                for (size_t i = indexNewInsertedBridges; i < _bridges.size(); i += 2)
                {
                    _bridges[i].capacityBefore = _bridges[i + 1].capacityAfter =
                        nNodes - _bridges[i].capacityAfter;
                }
            }
        }
        bridges = std::move(_bridges);
        articulationVertices = std::move(_articulationVertices);
    }

private:
    static constexpr unsigned INF = ~0;
    static constexpr ash::TraversableCellIndex NO_PARENT = ~0;

    struct StackEntry
    {
        ash::TraversableCellIndex node;
        unsigned nextNeighborIndex;
        bool isNeighborDirectDescendant;
        bool isBottleneck;
    };

    void dfs(ash::TraversableCellIndex root)
    {
        _stack.clear();
        _stack.push_back({root, 0, false});
        _nChildrenRoot = 0;
        _timeIn[root] = _low[root] = _timer++;
        while (!_stack.empty())
        {
            doStep();
        }
    }

    void doStep()
    {
        auto& nextNeighborIndex = _stack.back().nextNeighborIndex;
        bool isRoot = _stack.size() == 1;
        ash::TraversableCellIndex parent = isRoot ? NO_PARENT : _stack[_stack.size() - 2].node;
        if (nextNeighborIndex == ash::N_ORIENTATIONS)
        {
            handleBaseCase();
            return;
        }
        ash::Orientation direction = ash::ALL_ORIENTATIONS[nextNeighborIndex];
        auto neighbor = _map.getForwardLocation(_stack.back().node, direction);
        if (neighbor == ash::Map::NON_TRAVERSABLE_CELL || neighbor == parent)
        {
            ++nextNeighborIndex;
        }
        else if (_timeIn[neighbor] == INF)
        {
            handleUnvisitedNode(neighbor);
        }
        else if (_stack.back().isNeighborDirectDescendant)
        {
            handleDirectDescendant(direction, neighbor);
        }
        else
        {
            handleVisitedNode(neighbor);
        }
    }

    void handleBaseCase()
    {
        auto node = _stack.back().node;
        bool isBottleneck = _stack.back().isBottleneck;
        bool isRoot = _stack.size() == 1;
        if ((!isRoot && isBottleneck) || (isRoot && _nChildrenRoot > 1))
        {
            _articulationVertices.push_back(node);
        }
        _stack.pop_back();
    }

    void handleUnvisitedNode(ash::TraversableCellIndex neighbor)
    {
        bool parentIsRoot = _stack.size() == 1;
        _stack.back().isNeighborDirectDescendant = true;
        _timeIn[neighbor] = _low[neighbor] = _timer++;
        _nChildrenRoot += parentIsRoot;
        _stack.push_back({neighbor, 0, false, false});
    }

    void handleDirectDescendant(ash::Orientation direction, ash::TraversableCellIndex neighbor)
    {
        auto node = _stack.back().node;
        ++_stack.back().nextNeighborIndex;
        bool& isBottleneck = _stack.back().isBottleneck;
        _stack.back().isNeighborDirectDescendant = false;
        unsigned nNewReachableChildren = 1 + _nReachableChildren[neighbor];
        _nReachableChildren[node] += nNewReachableChildren;
        _low[node] = std::min(_low[node], _low[neighbor]);
        if (_low[neighbor] > _timeIn[node])
        {
            auto opDir = ash::getOppositeOrientation(direction);
            _bridges.push_back({node, direction, 0, nNewReachableChildren});
            _bridges.push_back({neighbor, opDir, nNewReachableChildren, 0});
        }
        isBottleneck = isBottleneck || _low[neighbor] >= _timeIn[node];
    }

    void handleVisitedNode(ash::TraversableCellIndex neighbor)
    {
        auto node = _stack.back().node;
        ++_stack.back().nextNeighborIndex;
        _low[node] = std::min(_low[node], _timeIn[neighbor]);
    }

    const ash::Map& _map;
    std::vector<StackEntry> _stack;
    std::vector<unsigned> _timeIn;
    std::vector<unsigned> _low;
    std::vector<unsigned> _nReachableChildren;
    std::vector<ash::BottleneckFinder::Bridge> _bridges;
    std::vector<ash::TraversableCellIndex> _articulationVertices;
    unsigned _timer = 0;
    unsigned _nChildrenRoot = 0;
};

}

namespace ash {

BottleneckFinder::BottleneckFinder(const Map& map)
{
    Search search(map);
    search(_bridges, _articulationVertices);
    for (const auto& bridge : _bridges)
    {
        _edgeToBridge[{bridge.from, bridge.direction}] = &bridge;
    }
}

const std::vector<TraversableCellIndex>& BottleneckFinder::getAticulationVertices() const
{
    return _articulationVertices;
}

const std::vector<BottleneckFinder::Bridge>& BottleneckFinder::getBridges() const
{
    return _bridges;
}

const BottleneckFinder::Bridge* BottleneckFinder::getBridge(TraversableCellIndex locationIndex,
                                                            Orientation direction) const
{
    auto it = _edgeToBridge.find({locationIndex, direction});
    if (it == _edgeToBridge.end())
    {
        return nullptr;
    }
    return it->second;
}

}
