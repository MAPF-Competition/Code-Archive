#pragma once
#include "ash/common/Types.hpp"
#include "ash/data_structures/LruCache.hpp"
#include "HeuristicBase.hpp"
#include "IHeuristic.hpp"

namespace ash {

class LearningHeuristic : public HeuristicBase
{
public:
    static constexpr size_t DEFAULT_CACHE_SIZE = 100000000;

    LearningHeuristic(IHeuristicPtr&& baseHeuristic, size_t cacheSize = DEFAULT_CACHE_SIZE);

    void update(const AgentPosition& agentPosition, TraversableCellIndex goal, Cost value);
    Cost calculateHeuristic(const AgentPosition& agentPosition,
                            TraversableCellIndex goal) const override;
    size_t getMemoryUsage() const override;

    void printStats(std::ostream& out) const override;

private:
    struct Args
    {
        struct Hasher
        {
            size_t operator()(const Args& args) const;
        };

        PositionIndex positionIndex;
        TraversableCellIndex goal;

        bool operator==(const Args& other) const;
    };

    IHeuristicPtr _baseHeuristic;
    LruCache<Args, Cost, Args::Hasher> _cachedValues;
};

}
