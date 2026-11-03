#pragma once

#include <filesystem>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "ash/common/Types.hpp"

namespace ash::cluster_planning {

class DependenceGraph
{
public:
    using Ptr = std::unique_ptr<DependenceGraph>;

    struct Edge
    {
        TraversableCellIndex from;
        Action action;
        TraversableCellIndex to;
        Cost cost;

        bool isSelfEdge() const;
    };

    struct Node
    {
        AgentId agentId = INVALID_AGENT_ID;
        std::vector<size_t> inEdges;
        std::vector<size_t> outEdges;

        bool hasAgent() const;
    };

    const Edge& getEdge(size_t i) const;

    const Node& getNode(TraversableCellIndex cell) const;

    size_t getNumberOfNodes() const;

    size_t getNumberOfEdges() const;

    size_t getNumberOfAgents() const;

    void addEdge(AgentId agentId,
                 TraversableCellIndex from,
                 Action action,
                 TraversableCellIndex to,
                 Cost cost);

    std::vector<Ptr> split(bool sorted = false) const;

    std::string toDot() const;

    bool render(const std::filesystem::path& path, unsigned padding = 0, bool cleanup = true) const;

private:
    using NodeSet = std::unordered_set<TraversableCellIndex>;

    Ptr buildSubgraph(TraversableCellIndex seed, NodeSet& visited) const;

    std::unordered_map<TraversableCellIndex, Node> _nodes;
    std::vector<Edge> _edges;
    size_t _nAgents = 0;
};

std::ostream& operator<<(std::ostream& out, const DependenceGraph::Edge& edge);

}
