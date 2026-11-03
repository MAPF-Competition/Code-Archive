#pragma once

#include <ash/common/Map.hpp>

#include "ash/common/ActionModel.hpp"
#include "ash/cost_functions/ICostFunction.hpp"
#include "ash/heuristics/IHeuristic.hpp"
#include "ash/neighbor_generators/INeighborGenerator.hpp"
#include "SearchBase.hpp"

namespace ash {

class HillClimbing final : public SearchBase
{
public:
    HillClimbing(const Map& map,
                 const ActionModel& actionModel,
                 const ICostFunction& costFunction,
                 const IHeuristic& heuristic,
                 const INeighborGenerator& neighborGenerator);

private:
    bool setup() override;
    bool doStep() override;

    std::vector<AgentPosition> _openStack;
    const ActionModel& _actionModel;
    const ICostFunction& _costFunction;
    const IHeuristic& _heuristic;
    const INeighborGenerator& _neighborGenerator;
};
}
