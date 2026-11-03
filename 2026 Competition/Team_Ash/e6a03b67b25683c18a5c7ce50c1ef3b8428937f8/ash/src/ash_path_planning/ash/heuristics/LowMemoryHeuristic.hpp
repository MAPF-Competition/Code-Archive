#pragma once
#include "ash/precomputation/DistanceTransform.hpp"
#include "ash/precomputation/GraphPartition.hpp"
#include "HeuristicBase.hpp"
#include "ManhattanHeuristic.hpp"

namespace ash {

class LowMemoryHeuristic : public HeuristicBase
{
public:
    LowMemoryHeuristic(const Map& map,
                       double memoryUsageHintMB,
                       const Roadmap* roadmap = nullptr,
                       bool onlyLargestComponent = false);
    Cost calculateHeuristic(const AgentPosition& agentPosition,
                            TraversableCellIndex goal) const override;
    size_t getMemoryUsage() const override;
    const GraphPartition& getGraphPartition() const;

private:
    void initialize(GraphPartition::Label partitionLabel, const Map& map, const Roadmap* roadmap);

    GraphPartition _graphPartition;
    std::vector<DistanceTransform> _distanceTables;
    ManhattanHeuristic _manhattanHeuristic;
};

}
