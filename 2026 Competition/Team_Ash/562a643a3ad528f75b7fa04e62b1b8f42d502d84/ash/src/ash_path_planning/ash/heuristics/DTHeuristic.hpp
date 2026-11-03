#pragma once
#include "ash/precomputation/DistanceTransform.hpp"
#include "HeuristicBase.hpp"

namespace ash {

class DTHeuristic : public HeuristicBase
{
public:
    DTHeuristic(const Map& map, const Roadmap* roadmap = nullptr);
    Cost calculateHeuristic(const AgentPosition& agentPosition,
                            TraversableCellIndex goal) const override;
    size_t getMemoryUsage() const override;

private:
    void initialize(TraversableCellIndex goal, const Map& map, const Roadmap* roadmap = nullptr);

    std::vector<DistanceTransform> _tables;
};

}
