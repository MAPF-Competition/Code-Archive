#include "DTHeuristic.hpp"

#include "ash/thread_pool/ThreadPool.hpp"

namespace ash {

DTHeuristic::DTHeuristic(const Map& map, const Roadmap* roadmap)
    : HeuristicBase("DTHeuristic")
    , _tables(map.getNumberOfTraversableCells())
{
    auto start = Clock::now();
    auto& pool = ThreadPool::get();
    auto future =
        pool.enqueueLoop(0,
                         map.getNumberOfTraversableCells(),
                         [&, this](size_t goal, size_t) { initialize(goal, map, roadmap); });
    future.wait();
    _elapsedSeconds = std::chrono::duration<double>(Clock::now() - start).count();
}

Cost DTHeuristic::calculateHeuristic(const AgentPosition& agentPosition,
                                     TraversableCellIndex goal) const
{
    return _tables[goal][agentPosition.locationIndex];
}

size_t DTHeuristic::getMemoryUsage() const
{
    return sizeof(*this) + _tables.size() * _tables[0].getMemoryUsage();
}

void DTHeuristic::initialize(TraversableCellIndex goal, const Map& map, const Roadmap* roadmap)
{
    _tables[goal].initialize(map, {goal}, roadmap);
}

}
