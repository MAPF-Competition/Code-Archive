#include "LowMemoryHeuristic.hpp"

#include <cmath>
#include <iostream>

#include "ash/thread_pool/ThreadPool.hpp"

namespace {

size_t calculatePartitionSizeHint(const ash::Map& map, double memoryUsageHintMB)
{
    size_t nTraversableCells = map.getNumberOfTraversableCells();
    double fullHeuristicMemoryMB =
        nTraversableCells * nTraversableCells * sizeof(unsigned short) / (1024.0 * 1024.0);
    size_t maxPartitionSize = std::ceil(fullHeuristicMemoryMB / memoryUsageHintMB);
    return std::max<size_t>(maxPartitionSize, 1);
}

constexpr size_t MIN_SET_SIZE = 10;

}

namespace ash {

LowMemoryHeuristic::LowMemoryHeuristic(const Map& map,
                                       double memoryUsageHintMB,
                                       const Roadmap* roadmap,
                                       bool onlyLargestComponent)
    : HeuristicBase("LowMemoryHeuristic")
    , _graphPartition(map,
                      calculatePartitionSizeHint(map, memoryUsageHintMB),
                      MIN_SET_SIZE,
                      onlyLargestComponent)
    , _distanceTables(_graphPartition.getNumberOfSets())
    , _manhattanHeuristic(map)
{
    auto start = Clock::now();
    auto& pool = ThreadPool::get();
    auto future = pool.enqueueLoop(0,
                                   _graphPartition.getNumberOfSets(),
                                   [&, this](size_t partitionLabel, size_t)
                                   { initialize(partitionLabel, map, roadmap); });
    future.wait();
    _elapsedSeconds = std::chrono::duration<double>(Clock::now() - start).count();
}

Cost LowMemoryHeuristic::calculateHeuristic(const AgentPosition& agentPosition,
                                            TraversableCellIndex goal) const
{
    auto partitionRegion = _graphPartition.getSetLabel(goal);
    if (partitionRegion >= _graphPartition.getNumberOfSets())
    {
        return UNREACHABLE;
    }
    Cost h1 = _distanceTables[partitionRegion][agentPosition.locationIndex];
    Cost h2 = _manhattanHeuristic.calculateHeuristic(agentPosition, goal);
    return std::max(h1, h2);
}

size_t LowMemoryHeuristic::getMemoryUsage() const
{
    return sizeof(*this) - sizeof(GraphPartition) + _graphPartition.getMemoryUsage()
         + _distanceTables.size() * _distanceTables[0].getMemoryUsage();
}

const GraphPartition& LowMemoryHeuristic::getGraphPartition() const
{
    return _graphPartition;
}

void LowMemoryHeuristic::initialize(GraphPartition::Label partitionLabel,
                                    const Map& map,
                                    const Roadmap* roadmap)
{
    _distanceTables[partitionLabel].initialize(map,
                                               _graphPartition.getSet(partitionLabel),
                                               roadmap);
}

}
