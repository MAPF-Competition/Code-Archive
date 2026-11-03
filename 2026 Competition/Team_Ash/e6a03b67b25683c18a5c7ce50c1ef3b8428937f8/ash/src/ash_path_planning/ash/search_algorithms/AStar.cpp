#include "AStar.hpp"

#include <ash/data_structures/BucketPriorityQueue.hpp>
#include <ash/data_structures/HeapPriorityQueue.hpp>

namespace ash {

AStar::AStar(const Map& map,
             const ActionModel& actionModel,
             const ICostFunction& costFunction,
             const IHeuristic& heuristic,
             const INeighborGenerator& neighborGenerator,
             size_t horizon,
             QueueType queueType)
    : SearchBase(map, "AStar")
    , _actionModel(actionModel)
    , _costFunction(costFunction)
    , _heuristic(heuristic)
    , _neighborGenerator(neighborGenerator)
    , _horizon(horizon)
{
    switch (queueType)
    {
        case QueueType::BUCKET:
            _open = std::make_unique<BucketPriorityQueue<AgentPosition>>();
            break;
        case QueueType::HEAP:
            _open = std::make_unique<HeapPriorityQueue<AgentPosition>>();
            break;
        default:
            ASH_TERMINATE_UNLESS(false,
                                 "Unknown queue type (" << static_cast<int>(queueType) << ')');
    }
}

bool AStar::setup()
{
    Cost costHStartPosition = _heuristic.calculateHeuristic(_startPosition, _goal);
    if (costHStartPosition == IHeuristic::UNREACHABLE)
    {
        return false;
    }
    _open->clear();
    _nodeTable[_startPosition.toFlatIndex()] = {_runIndex, 0, {}, INVALID_NODE_INDEX, 0, false};
    _open->push(costHStartPosition, costHStartPosition, _startPosition);
    return true;
}

bool AStar::doStep()
{
    if (_open->empty())
    {
        return true;
    }

    auto parent = _open->pop();
    unsigned parentIndex = parent.toFlatIndex();
    auto& parentInfo = _nodeTable[parentIndex];

    ++_nExpansions;
#if ENABLE_INSTRUMENTALIZATION
    notifyExpansion(parent);
#endif

    if (parentInfo.closed)
    {
        return false;
    }
    parentInfo.closed = true;

    if (parent.locationIndex == _goal || parentInfo.planLength >= _horizon)
    {
        _terminalNodeIndex = parentIndex;
        return true;
    }

    for (auto action : _actionModel)
    {
        AgentPosition successor{};
        if (!_neighborGenerator.generateNeighbor(parent, action, successor))
        {
            continue;
        }
#if ENABLE_INSTRUMENTALIZATION
        notifyGeneration(successor);
#endif
        ++_nGenerated;

        Cost actionCost = _costFunction.getActionCost(parent, action, successor);
        Cost successorCostG = parentInfo.costG + actionCost;
        auto& successorInfo = _nodeTable[successor.toFlatIndex()];
        if (successorInfo.runIndex != _runIndex || successorCostG < successorInfo.costG)
        {
            successorInfo =
                {_runIndex, parentInfo.planLength + 1, action, parentIndex, successorCostG, false};
            Cost successorCostH = _heuristic.calculateHeuristic(successor, _goal);
            Cost successorCostF = successorCostG + successorCostH;
            _open->push(successorCostF, successorCostH, successor);
        }
    }

    return false;
}
}
