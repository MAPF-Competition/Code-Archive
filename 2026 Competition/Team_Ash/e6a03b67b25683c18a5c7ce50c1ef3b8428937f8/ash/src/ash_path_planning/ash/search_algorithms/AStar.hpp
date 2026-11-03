#pragma once

#include <ash/common/Map.hpp>

#include "ash/common/ActionModel.hpp"
#include "ash/cost_functions/ICostFunction.hpp"
#include "ash/data_structures/IPriorityQueue.hpp"
#include "ash/heuristics/IHeuristic.hpp"
#include "ash/neighbor_generators/INeighborGenerator.hpp"
#include "SearchBase.hpp"

namespace ash {

class AStar final : public SearchBase
{
public:
    enum class QueueType
    {
        BUCKET,
        HEAP
    };

    AStar(const Map& map,
          const ActionModel& actionModel,
          const ICostFunction& costFunction,
          const IHeuristic& heuristic,
          const INeighborGenerator& neighborGenerator,
          size_t horizon = ~0ULL,
          QueueType queueType = QueueType::BUCKET);

private:
    bool setup() override;
    bool doStep() override;

    IPriorityQueuePtr<AgentPosition> _open;
    const ActionModel& _actionModel;
    const ICostFunction& _costFunction;
    const IHeuristic& _heuristic;
    const INeighborGenerator& _neighborGenerator;
    size_t _horizon;
};
}
