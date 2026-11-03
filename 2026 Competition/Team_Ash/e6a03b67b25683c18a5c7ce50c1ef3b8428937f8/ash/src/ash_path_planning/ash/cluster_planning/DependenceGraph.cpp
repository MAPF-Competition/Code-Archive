#include "DependenceGraph.hpp"

#include <algorithm>
#include <fstream>
#include <sstream>

#include "ash/common/AshError.hpp"

namespace ash::cluster_planning {

bool DependenceGraph::Edge::isSelfEdge() const
{
    return from == to;
}

bool DependenceGraph::Node::hasAgent() const
{
    return agentId != INVALID_AGENT_ID;
}

size_t DependenceGraph::getNumberOfAgents() const
{
    return _nAgents;
}

void DependenceGraph::addEdge(AgentId agentId,
                              TraversableCellIndex from,
                              Action action,
                              TraversableCellIndex to,
                              Cost cost)
{
    auto& nodeFrom = _nodes[from];
    auto& nodeTo = _nodes[to];
    size_t edgeId = _edges.size();
    _edges.push_back({from, action, to, cost});
    _nAgents += !nodeFrom.hasAgent();
    ASH_TERMINATE_UNLESS(nodeFrom.agentId == INVALID_AGENT_ID || nodeFrom.agentId == agentId,
                         "Inconsistent agent id");
    nodeFrom.agentId = agentId;
    nodeFrom.outEdges.push_back(edgeId);
    nodeTo.inEdges.push_back(edgeId);
}

std::vector<DependenceGraph::Ptr> DependenceGraph::split(bool sorted) const
{
    std::vector<Ptr> subgraphs;
    subgraphs.reserve(_nodes.size());
    NodeSet visited;
    for (const auto& [cell, node] : _nodes)
    {
        if (!visited.count(cell))
        {
            subgraphs.push_back(buildSubgraph(cell, visited));
        }
    }
    if (sorted)
    {
        std::sort(subgraphs.begin(),
                  subgraphs.end(),
                  [](const Ptr& g1, const Ptr& g2)
                  { return g1->getNumberOfAgents() < g2->getNumberOfAgents(); });
    }
    return subgraphs;
}
std::string DependenceGraph::toDot() const
{
    std::ostringstream out;

    out << "digraph DependencyGraph {\n";
    out << "    rankdir=LR;\n";

    // Emit nodes
    for (const auto& [nodeId, node] : _nodes)
    {
        if (node.agentId == INVALID_AGENT_ID)
        {
            out << "    \"" << nodeId << "\" [shape=square,label=<<font color=\"red\">" << nodeId
                << "</font>>]\n";
        }
        else
        {
            out << "    \"" << nodeId << "\" [shape=circle,label=<" << node.agentId
                << "<br/><font color=\"red\">" << nodeId << "</font>>]\n";
        }
    }

    // Emit edges
    for (const auto& [toId, node] : _nodes)
    {
        for (const auto& edgeId : node.inEdges)
        {
            const auto& edge = _edges[edgeId];
            out << "    \"" << edge.from << "\" -> \"" << toId << "\" ";

            if (edge.cost == 0)
            {
                out << "[penwidth=3,label=<<B>0</B>>]";
            }
            else
            {
                out << "[label=\"" << edge.cost << "\"]";
            }

            out << ";\n";
        }
    }

    out << "}\n";

    return out.str();
}

bool DependenceGraph::render(const std::filesystem::path& path,
                             unsigned padding,
                             bool cleanup) const
{
    auto dotPath = path;
    dotPath.replace_extension("dot");

    {
        std::ofstream dotOut(dotPath);
        if (!dotOut)
        {
            return false;
        }
        dotOut << toDot();
    }

    auto extension = path.extension().string().substr(1);
    std::ostringstream oss;
    oss << "neato -Gspline=true ";
    if (padding > 0)
    {
        oss << "-Goverlap=false -Gsep=\"+" << padding << "\" ";
    }
    oss << "-T" << extension << ' ' << dotPath.string() << " -o " << path.string();
    if (std::system(oss.str().c_str()) != 0)
    {
        return false;
    }

    if (cleanup)
    {
        std::error_code ec;
        std::filesystem::remove(dotPath, ec);
    }

    return true;
}

DependenceGraph::Ptr DependenceGraph::buildSubgraph(TraversableCellIndex seed,
                                                    NodeSet& visited) const
{
    std::vector stack{seed};
    visited.insert(seed);
    auto subgraph = std::make_unique<DependenceGraph>();
    while (!stack.empty())
    {
        auto top = stack.back();
        stack.pop_back();
        const auto& node = _nodes.find(top)->second;
        for (auto edgeId : node.inEdges)
        {
            const auto& edge = _edges[edgeId];
            if (!visited.count(edge.from))
            {
                visited.insert(edge.from);
                stack.push_back(edge.from);
            }
        }
        for (auto edgeId : node.outEdges)
        {
            const auto& edge = _edges[edgeId];
            subgraph->addEdge(node.agentId, edge.from, edge.action, edge.to, edge.cost);
            if (!visited.count(edge.to))
            {
                visited.insert(edge.to);
                stack.push_back(edge.to);
            }
        }
    }
    return subgraph;
}

const DependenceGraph::Edge& DependenceGraph::getEdge(size_t i) const
{
    return _edges[i];
}

const DependenceGraph::Node& DependenceGraph::getNode(TraversableCellIndex cell) const
{
    return _nodes.find(cell)->second;
}

size_t DependenceGraph::getNumberOfNodes() const
{
    return _nodes.size();
}

size_t DependenceGraph::getNumberOfEdges() const
{
    return _edges.size();
}

std::ostream& operator<<(std::ostream& out, const DependenceGraph::Edge& edge)
{
    return out << '{' << edge.from << ',' << edge.action << ',' << edge.to << ',' << edge.cost
               << '}';
}

}
