#include "LearningHeuristic.hpp"

#include <ash/cost_functions/DefaultCostFunction.hpp>

namespace ash {

LearningHeuristic::LearningHeuristic(IHeuristicPtr&& baseHeuristic, size_t cacheSize)
    : HeuristicBase("LearningHeuristic")
    , _baseHeuristic(std::move(baseHeuristic))
    , _cachedValues(cacheSize)
{}

void LearningHeuristic::update(const AgentPosition& agentPosition,
                               TraversableCellIndex goal,
                               Cost value)
{
    _cachedValues.emplace({agentPosition.toFlatIndex(), goal}, value);
}

Cost LearningHeuristic::calculateHeuristic(const AgentPosition& agentPosition,
                                           TraversableCellIndex goal) const
{
    if (auto childValue = _cachedValues.tryGetConst({agentPosition.toFlatIndex(), goal}))
    {
        return *childValue;
    }
    else
    {
        return _baseHeuristic->calculateHeuristic(agentPosition, goal);
    }
}

size_t LearningHeuristic::getMemoryUsage() const
{
    // Approximate, not easy to measure exactly the memory cost of the LRU cache without a custom
    // allocator
    return sizeof(*this) + _cachedValues.capacity() * (sizeof(Args) + sizeof(Cost)) * 2;
}

void LearningHeuristic::printStats(std::ostream& out) const
{
    HeuristicBase::printStats(out);
    out << "Base heuristic:\n";
    _baseHeuristic->printStats(out);
}

size_t LearningHeuristic::Args::Hasher::operator()(const Args& args) const
{
    size_t h = args.positionIndex;
    h = h * 2'300'003 + args.goal;
    return h;
}

bool LearningHeuristic::Args::operator==(const Args& other) const
{
    return positionIndex == other.positionIndex && goal == other.goal;
}

}
