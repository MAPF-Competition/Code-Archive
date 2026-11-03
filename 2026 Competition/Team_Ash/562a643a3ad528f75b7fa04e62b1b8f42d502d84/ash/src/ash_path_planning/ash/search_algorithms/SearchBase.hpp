#pragma once

#include "ash/common/Map.hpp"
#include "ISearch.hpp"

#ifndef ENABLE_INSTRUMENTALIZATION
#define ENABLE_INSTRUMENTALIZATION 0
#endif

namespace ash {

class SearchBase : public ISearch
{
public:
    SearchBase(const Map& map, std::string algorithmName);
    SearchResult search(const AgentPosition& startPosition,
                        TraversableCellIndex goal,
                        Deadline deadline = INFINITE_DEADLINE) final;
    Cost getPlanCost() const final;
    Plan getPlan() const final;
    AgentPosition getTerminalPosition() const final;
    Trajectory getTrajectory() const final;
    double getElapsedSeconds() const final;
    size_t getNumberOfExpansions() const final;
    size_t getNumberOfGeneratedNodes() const final;
    SearchResult getLastSearchResult() const final;
    void printStats(std::ostream& out) const final;
    void addObserver(ISearchObserver& observer) override;

protected:
    static constexpr PositionIndex INVALID_NODE_INDEX = ~0;

    struct NodeInfo
    {
        size_t runIndex = 0;
        size_t planLength = 0;
        Action actionFromParent = {};
        PositionIndex parent = INVALID_NODE_INDEX;
        Cost costG = 0;
        bool closed = false;
    };

#if ENABLE_INSTRUMENTALIZATION
    void notifyExpansion(const AgentPosition& agentPosition) const;
    void notifyGeneration(const AgentPosition& agentPosition) const;

    std::vector<ISearchObserver*> _observers;
#endif

    const Map& _map;
    std::vector<NodeInfo> _nodeTable;
    std::string _algorithmName;
    size_t _runIndex = 0;
    size_t _nExpansions = 0;
    size_t _nGenerated = 0;
    double _elapsedSeconds = 0;
    AgentPosition _startPosition = {0, {}};
    TraversableCellIndex _goal = 0;
    SearchResult _lastSearchResult = SearchResult::NOT_FOUND;
    PositionIndex _terminalNodeIndex = INVALID_NODE_INDEX;

private:
    void checkPlanFound() const;

    virtual bool setup() { return true; }
    virtual bool doStep() = 0;
    virtual void finalize() {}
};

}
