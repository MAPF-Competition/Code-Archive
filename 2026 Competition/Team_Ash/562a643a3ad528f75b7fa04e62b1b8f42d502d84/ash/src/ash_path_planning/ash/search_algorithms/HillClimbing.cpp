#include "HillClimbing.hpp"

#include <algorithm>

namespace ash {

HillClimbing::HillClimbing(const Map& map,
                           const ActionModel& actionModel,
                           const ICostFunction& costFunction,
                           const IHeuristic& heuristic,
                           const INeighborGenerator& neighborGenerator)
    : SearchBase(map, "HillClimbing")
    , _actionModel(actionModel)
    , _costFunction(costFunction)
    , _heuristic(heuristic)
    , _neighborGenerator(neighborGenerator)
{}

bool HillClimbing::setup()
{
    Cost costHStartPosition = _heuristic.calculateHeuristic(_startPosition, _goal);
    if (costHStartPosition == IHeuristic::UNREACHABLE)
    {
        return false;
    }
    _openStack.clear();
    _nodeTable[_startPosition.toFlatIndex()] = {_runIndex, 0, {}, INVALID_NODE_INDEX, 0, false};
    _openStack.push_back(_startPosition);
    return true;
}

bool HillClimbing::doStep()
{
    if (_openStack.empty())
    {
        return true;
    }

    auto parent = _openStack.back();
    _openStack.pop_back();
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

    if (parent.locationIndex == _goal)
    {
        _terminalNodeIndex = parentIndex;
        return true;
    }

    std::vector<std::pair<Cost, AgentPosition>> successors;
    successors.reserve(_actionModel.getNumberOfActions());

    for (auto action : _actionModel)
    {
        AgentPosition successor{};
        if (!_neighborGenerator.generateNeighbor(parent, action, successor))
        {
            continue;
        }
        ++_nGenerated;
#if ENABLE_INSTRUMENTALIZATION
        notifyGeneration(successor);
#endif

        Cost actionCost = _costFunction.getActionCost(parent, action, successor);
        Cost successorCostG = parentInfo.costG + actionCost;
        auto& successorInfo = _nodeTable[successor.toFlatIndex()];
        if (successorInfo.runIndex != _runIndex)
        {
            successorInfo =
                {_runIndex, parentInfo.planLength + 1, action, parentIndex, successorCostG, false};
            Cost successorCostH = _heuristic.calculateHeuristic(successor, _goal);
            Cost successorCostF = successorCostG + successorCostH;
            successors.emplace_back(successorCostF, successor);
        }
    }

    std::sort(successors.begin(),
              successors.end(),
              [](const auto& s1, const auto& s2) { return s1.first > s2.first; });

    for (const auto& [_, successor] : successors)
    {
        _openStack.push_back(successor);
    }

    return false;
}

}
