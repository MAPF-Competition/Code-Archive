#include <iostream>
#include <set>
#include <unordered_set>
#include <z3++.h>

#include <ash/cost_functions/DefaultCostFunction.hpp>
// #include <ash/heuristics/DeltaHeuristicTable.hpp>
#include <fstream>
#include <numeric>
#include <random>
#include <sstream>

#include <ash/neighbor_generators/DefaultSuccessorGenerator.hpp>
#include <ash/search_algorithms/AStar.hpp>
#include <ash/thread_pool/ThreadPool.hpp>

#include "ash/common/AshError.hpp"
#include "ash/common/PrintableCollection.hpp"
#include "ash/heuristics/DTHeuristic.hpp"
#include "ash/heuristics/ManhattanHeuristic.hpp"
#include "ash/neighbor_generators/DefaultPredecessorGenerator.hpp"
#include "ash/neighbor_generators/RoadmapPredecessorGenerator.hpp"
#include "ash/neighbor_generators/RoadmapSuccessorGenerator.hpp"
#include "ash/search_algorithms/HillClimbing.hpp"
#include "ash/viz/Canvas.hpp"

using namespace ash;

class DependenceGraph
{
public:
    using Ptr = std::unique_ptr<DependenceGraph>;

    struct Edge
    {
        TraversableCellIndex from;
        TraversableCellIndex to;
        int cost;

        bool isSelfEdge() const { return from == to; }
    };

    struct Node
    {
        AgentId agentId = INVALID_AGENT_ID;
        std::vector<size_t> inEdges;
        std::vector<size_t> outEdges;

        bool hasAgent() const { return agentId != INVALID_AGENT_ID; }
    };

    const Edge& getEdge(size_t i) const { return _edges[i]; }

    const Node& getNode(TraversableCellIndex cell) const { return _nodes.find(cell)->second; }

    size_t getNumberOfNodes() const { return _nodes.size(); }

    size_t getNumberOfEdges() const { return _edges.size(); }

    size_t getNumberOfAgents() const { return _nAgents; }

    void addEdge(AgentId agentId, TraversableCellIndex from, TraversableCellIndex to, int cost)
    {
        auto& nodeFrom = _nodes[from];
        auto& nodeTo = _nodes[to];
        size_t edgeId = _edges.size();
        _edges.push_back({from, to, cost});
        _nAgents += !nodeFrom.hasAgent();
        nodeFrom.agentId = agentId;
        nodeFrom.outEdges.push_back(edgeId);
        nodeTo.inEdges.push_back(edgeId);
    }

    std::vector<Ptr> split(bool sorted = false) const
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
                      { return g1->getNumberOfAgents() > g2->getNumberOfAgents(); });
        }
        return subgraphs;
    }

    std::string toDot() const
    {
        std::ostringstream out;

        out << "digraph DependencyGraph {\n";
        out << "    rankdir=LR;\n";

        // Emit nodes
        for (const auto& [nodeId, node] : _nodes)
        {
            if (node.agentId == INVALID_AGENT_ID)
            {
                out << "    \"" << nodeId << "\" [shape=square,label=<<font color=\"red\">"
                    << nodeId << "</font>>]\n";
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

    bool render(const std::filesystem::path& path, unsigned padding = 0, bool cleanup = true) const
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
        std::cout << oss.str() << std::endl;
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

private:
    using NodeSet = std::unordered_set<TraversableCellIndex>;

    Ptr buildSubgraph(TraversableCellIndex seed, NodeSet& visited) const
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
                subgraph->addEdge(node.agentId, edge.from, edge.to, edge.cost);
                if (!visited.count(edge.to))
                {
                    visited.insert(edge.to);
                    stack.push_back(edge.to);
                }
            }
        }
        return subgraph;
    }

    std::unordered_map<TraversableCellIndex, Node> _nodes;
    std::vector<Edge> _edges;
    size_t _nAgents = 0;
};

enum class EdgeStatus
{
    UNAVAILABLE,
    AVAILABLE,
    SELECTED,
    REJECTED
};

struct Solution
{
    std::vector<EdgeStatus> edgeStatus;
    int cost;
};

std::ostream& operator<<(std::ostream& out, EdgeStatus status)
{
    switch (status)
    {
        case EdgeStatus::UNAVAILABLE:
            return out << "UNAVAILABLE";
        case EdgeStatus::AVAILABLE:
            return out << "AVAILABLE";
        case EdgeStatus::SELECTED:
            return out << "SELECTED";
        case EdgeStatus::REJECTED:
            return out << "REJECTED";
    }
    return out << "UNKNOWN (" << static_cast<int>(status) << ')';
}

class BacktrackingSolutionBuilder
{
public:
    static constexpr size_t INVALID_EDGE = ~0ULL;

    BacktrackingSolutionBuilder(const DependenceGraph& graph)
        : _graph(graph)
        , _decisions(graph.getNumberOfEdges(), EdgeStatus::UNAVAILABLE)
        , _nextEdge(_graph.getNumberOfEdges(), INVALID_EDGE)
        , _nWaitingAgents(0)
        , _nextAvailableEdge(0)
        , _costSoFar(0)
        , _costSelfEdges(0)
        , _nRemainingZeroCostEdges(0)
    {
        std::vector<size_t> sortedEdges(_graph.getNumberOfEdges());
        std::iota(sortedEdges.begin(), sortedEdges.end(), 0);
        std::sort(sortedEdges.begin(),
                  sortedEdges.end(),
                  [this](size_t i, size_t j) { return edgeGoesBefore(i, j); });
        for (size_t i = 1; i < sortedEdges.size(); ++i)
        {
            _nextEdge[sortedEdges[i - 1]] = sortedEdges[i];
        }

        bool firstAvailableEdgeFound = false;
        for (size_t i : sortedEdges)
        {
            const auto& edge = _graph.getEdge(i);

            if (edge.cost == 0)
            {
                ++_nRemainingZeroCostEdges;
            }

            if (!_graph.getNode(edge.to).hasAgent())
            {
                _decisions[i] = EdgeStatus::AVAILABLE;
                if (!firstAvailableEdgeFound)
                {
                    _nextAvailableEdge = i;
                    firstAvailableEdgeFound = true;
                }
            }
            else if (edge.isSelfEdge())
            {
                _costSelfEdges += edge.cost;
                _decisions[i] = EdgeStatus::SELECTED;
                ++_nWaitingAgents;
            }
        }
        ASH_TERMINATE_UNLESS(_nWaitingAgents == _graph.getNumberOfAgents(),
                             "Not all agent nodes have a self-edge");
    }

    void selectNext()
    {
        auto& frame = _history.emplace_back();

        frame.edge = _nextAvailableEdge;
        frame.decision = EdgeStatus::SELECTED;
        frame.prevNRemainingZeroCostEdges = _nRemainingZeroCostEdges;
        frame.prevCostSelfEdges = _costSelfEdges;
        frame.prevCostSoFar = _costSoFar;

        const auto& selectedEdge = _graph.getEdge(_nextAvailableEdge);
        const auto& nodeFrom = _graph.getNode(selectedEdge.from);
        const auto& nodeTo = _graph.getNode(selectedEdge.to);

        _nRemainingZeroCostEdges -= selectedEdge.cost == 0;

        _decisions[_nextAvailableEdge] = EdgeStatus::SELECTED;

        for (size_t i : nodeTo.inEdges)
        {
            if (i != _nextAvailableEdge)
            {
                rejectEdge(i, frame);
            }
        }
        for (size_t i : nodeFrom.outEdges)
        {
            if (i != _nextAvailableEdge)
            {
                rejectEdge(i, frame);
            }
        }

        for (size_t i : nodeFrom.inEdges)
        {
            if (_decisions[i] == EdgeStatus::UNAVAILABLE)
            {
                frame.transitions.push_back({i, EdgeStatus::UNAVAILABLE, EdgeStatus::AVAILABLE});
                _decisions[i] = EdgeStatus::AVAILABLE;
                if (edgeGoesBefore(i, _nextAvailableEdge))
                {
                    // std::cout << "to " << i << ' ' << _decisions[i] << std::endl;
                    _nextAvailableEdge = i;
                }
            }
        }

        _costSoFar += selectedEdge.cost;
        --_nWaitingAgents;
        advance();
    }

    void rejectNext()
    {
        auto& frame = _history.emplace_back();
        frame.edge = _nextAvailableEdge;
        frame.decision = EdgeStatus::REJECTED;
        frame.prevNRemainingZeroCostEdges = _nRemainingZeroCostEdges;
        frame.prevCostSelfEdges = _costSelfEdges;
        frame.prevCostSoFar = _costSoFar;
        _nRemainingZeroCostEdges -= _graph.getEdge(_nextAvailableEdge).cost == 0;
        _decisions[_nextAvailableEdge] = EdgeStatus::REJECTED;
        advance();
    }

    void undo()
    {
        const auto& frame = _history.back();
        for (const auto& [i, previousStatus, _] : frame.transitions)
        {
            _decisions[i] = previousStatus;
        }
        if (frame.decision == EdgeStatus::SELECTED)
        {
            ++_nWaitingAgents;
        }
        _decisions[frame.edge] = EdgeStatus::AVAILABLE;
        _nextAvailableEdge = frame.edge;
        _nRemainingZeroCostEdges = frame.prevNRemainingZeroCostEdges;
        _costSoFar = frame.prevCostSoFar;
        _costSelfEdges = frame.prevCostSelfEdges;
        _history.pop_back();
    }

    size_t getNextAvailableEdge() const { return _nextAvailableEdge; }

    bool hasAvailableEdges() const { return _nextAvailableEdge != INVALID_EDGE; }

    int getCost() const { return _costSoFar + _costSelfEdges; }

    int getLowerBound() const
    {
        return _costSoFar + std::max<int>(0, (int)_nWaitingAgents - _nRemainingZeroCostEdges);
    }

    Solution getSolution() const { return {_decisions, getCost()}; }

private:
    struct Transition
    {
        size_t edge;
        EdgeStatus previousStatus;
        EdgeStatus newStatus;
    };

    struct HistoryFrame
    {
        std::vector<Transition> transitions;
        size_t edge;
        EdgeStatus decision;
        int prevNRemainingZeroCostEdges;
        int prevCostSoFar;
        int prevCostSelfEdges;
    };

    bool edgeGoesBefore(size_t i, size_t j) const
    {
        const auto& edgeI = _graph.getEdge(i);
        const auto& edgeJ = _graph.getEdge(j);
        if (edgeI.cost != edgeJ.cost)
        {
            return edgeI.cost < edgeJ.cost;
        }
        return i < j;
    }

    void advance()
    {
        // std::cout << PrintableCollection(_decisions) << std::endl;
        while (_nextAvailableEdge != INVALID_EDGE
               && _decisions[_nextAvailableEdge] != EdgeStatus::AVAILABLE)
        {
            // std::cout << "from " << _nextAvailableEdge << " to " << _nextEdge[_nextAvailableEdge]
            //           << std::endl;
            _nextAvailableEdge = _nextEdge[_nextAvailableEdge];
        }
    }

    void rejectEdge(size_t i, HistoryFrame& frame)
    {
        if (_decisions[i] != EdgeStatus::REJECTED)
        {
            const auto& edge = _graph.getEdge(i);
            frame.transitions.push_back({i, _decisions[i], EdgeStatus::REJECTED});
            _decisions[i] = EdgeStatus::REJECTED;
            _nRemainingZeroCostEdges -= edge.cost == 0;
            _costSelfEdges -= edge.isSelfEdge() ? edge.cost : 0;
        }
    }

    const DependenceGraph& _graph;
    std::vector<EdgeStatus> _decisions;
    std::vector<size_t> _nextEdge;
    std::vector<HistoryFrame> _history;
    size_t _nWaitingAgents;
    size_t _nextAvailableEdge;
    int _costSoFar;
    int _costSelfEdges;
    int _nRemainingZeroCostEdges;
};

class BacktrackingOptimizer
{
public:
    BacktrackingOptimizer(const DependenceGraph& graph)
        : _graph(graph)
        , _solutionBuilder(_graph)
        , _bestSolution(_solutionBuilder.getSolution())
    {}

    void optimize(unsigned long long timeoutMs = ~0ULL)
    {
        TimePoint start = Clock::now();
        TimePoint deadline =
            timeoutMs == ~0ULL ? TimePoint::max() : start + std::chrono::milliseconds(timeoutMs);

        if (!stackNextAvailableEdge())
        {
            checkSolution();
        }
        while (!_stack.empty() && Clock::now() < deadline)
        {
            auto [edge, previousDecision] = _stack.back();
            _stack.pop_back();
            EdgeStatus nextDecision = EdgeStatus::AVAILABLE;
            switch (previousDecision)
            {
                case EdgeStatus::AVAILABLE:
                    _solutionBuilder.selectNext();
                    nextDecision = EdgeStatus::SELECTED;
                    break;
                case EdgeStatus::SELECTED:
                    _solutionBuilder.undo();
                    _solutionBuilder.rejectNext();
                    nextDecision = EdgeStatus::REJECTED;
                    break;
                case EdgeStatus::REJECTED:
                    _solutionBuilder.undo();
                    break;
            }

            if (nextDecision != EdgeStatus::AVAILABLE)
            {
                _stack.push_back({edge, nextDecision});
                if (_solutionBuilder.getLowerBound() < _bestSolution.cost
                    && !stackNextAvailableEdge())
                {
                    checkSolution();
                }
            }
        }

        _elapsed = std::chrono::duration<double>(Clock::now() - start).count();
    }

    void printStats(std::ostream& out) const
    {
        std::vector<std::string> selectedEdges;
        for (size_t i = 0; i < _bestSolution.edgeStatus.size(); ++i)
        {
            if (_bestSolution.edgeStatus[i] == EdgeStatus::SELECTED)
            {
                const auto& edge = _graph.getEdge(i);
                std::ostringstream oss;
                oss << '{' << edge.from << ',' << edge.to << ',' << edge.cost << "} (" << i << ')';
                selectedEdges.push_back(oss.str());
            }
        }
        out << "Elapsed (s): " << _elapsed << '\n';
        out << "Selected edges: " << PrintableCollection(selectedEdges) << '\n';
        out << "Cost: " << _bestSolution.cost << '\n';
        out << "Number of solutions checked: " << _nSolutionsChecked << '\n';
    }

    const Solution& getBestSolution() { return _bestSolution; }

    size_t getNumberOfSolutionsChecked() const { return _nSolutionsChecked; }

private:
    using Clock = std::chrono::steady_clock;
    using TimePoint = Clock::time_point;

    struct Decision
    {
        size_t edge;
        EdgeStatus decision;
    };

    bool stackNextAvailableEdge()
    {
        if (size_t nextEdge = _solutionBuilder.getNextAvailableEdge();
            nextEdge != BacktrackingSolutionBuilder::INVALID_EDGE)
        {
            _stack.push_back({nextEdge, EdgeStatus::AVAILABLE});
            return true;
        }
        return false;
    }

    void checkSolution()
    {
        if (_solutionBuilder.getCost() < _bestSolution.cost)
        {
            _bestSolution = _solutionBuilder.getSolution();
        }
        ++_nSolutionsChecked;
    }

    const DependenceGraph& _graph;
    BacktrackingSolutionBuilder _solutionBuilder;
    Solution _bestSolution;
    std::vector<Decision> _stack;
    size_t _nSolutionsChecked = 0;
    double _elapsed = 0;
};

// class BanditsSolutionBuilder
//{
// public:
//     using EdgeSet = std::unordered_set<size_t>;
//
//     BanditsSolutionBuilder(const DependenceGraph& graph)
//         : _graph(graph)
//         , _edgeStatus(graph.getNumberOfEdges(), EdgeStatus::UNDECIDED)
//     {
//         for (size_t i = 0; i < _graph.getNumberOfEdges(); ++i)
//         {
//             const auto& edge = _graph.getEdge(i);
//             if (edge.isSelfEdge() || !_graph.getNode(edge.to).hasAgent())
//             {
//                 _initialAvailableEdges.insert(i);
//             }
//         }
//         reset();
//     }
//
//     void selectEdge(size_t i)
//     {
//         const auto& selectedEdge = _graph.getEdge(i);
//         const auto& nodeFrom = _graph.getNode(selectedEdge.from);
//         const auto& nodeTo = _graph.getNode(selectedEdge.to);
//
//         for (size_t j : nodeTo.inEdges)
//         {
//             _edgeStatus[j] = EdgeStatus::REJECTED;
//             _availableEdges.erase(j);
//         }
//         for (size_t j : nodeFrom.outEdges)
//         {
//             _edgeStatus[j] = EdgeStatus::REJECTED;
//             _availableEdges.erase(j);
//         }
//
//         if (!selectedEdge.isSelfEdge())
//         {
//             for (size_t j : nodeFrom.inEdges)
//             {
//                 if (_edgeStatus[j] == EdgeStatus::UNDECIDED)
//                 {
//                     _availableEdges.insert(j);
//                 }
//             }
//         }
//
//         _edgeStatus[i] = EdgeStatus::SELECTED;
//         _cost += selectedEdge.cost;
//     }
//
//     void reset()
//     {
//         _availableEdges = _initialAvailableEdges;
//         _edgeStatus.assign(_edgeStatus.size(), EdgeStatus::UNDECIDED);
//         _cost = 0;
//     }
//
//     const EdgeSet& getAvailableEdges() const { return _availableEdges; }
//
//     EdgeStatus getEdgeStatus(size_t i) const { return _edgeStatus[i]; }
//
//     int getCost() const { return _cost; }
//
//     size_t getNumberOfAvailableEdges() const { return _availableEdges.size(); }
//
//     bool isComplete() const { return _availableEdges.empty(); }
//
//     Solution getSolution() { return {_edgeStatus, _cost}; }
//
// private:
//     const DependenceGraph& _graph;
//     EdgeSet _availableEdges;
//     EdgeSet _initialAvailableEdges;
//     std::vector<EdgeStatus> _edgeStatus;
//     int _cost;
// };
//
// class BanditsOptimizer
//{
// public:
//     BanditsOptimizer(const DependenceGraph& graph, double c = -1)
//         : _graph(graph)
//         , _solutionBuilder(_graph)
//         , _arms(graph.getNumberOfEdges())
//         , _c(c < 0 ? graph.getNumberOfAgents() : c)
//         , _bestSolution({{}, std::numeric_limits<int>::max()})
//     {
//         _selected.reserve(_graph.getNumberOfAgents());
//     }
//
//     void optimize(unsigned long long timeoutMs = 100)
//     {
//         auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeoutMs);
//
//         while (std::chrono::steady_clock::now() < deadline)
//         {
//             _selected.clear();
//             while (!_solutionBuilder.isComplete())
//             {
//                 size_t i = selectArm();
//                 _solutionBuilder.selectEdge(i);
//                 _selected.push_back(i);
//             }
//             if (_solutionBuilder.getCost() < _bestSolution.cost)
//             {
//                 _bestSolution = _solutionBuilder.getSolution();
//             }
//
//             updateArms();
//             _solutionBuilder.reset();
//         }
//     }
//
//     void printStats(std::ostream& out) const
//     {
//         std::vector<std::string> selectedEdges;
//         for (size_t i = 0; i < _bestSolution.edgeStatus.size(); ++i)
//         {
//             if (_bestSolution.edgeStatus[i] == EdgeStatus::SELECTED)
//             {
//                 const auto& edge = _graph.getEdge(i);
//                 std::ostringstream oss;
//                 oss << '{' << edge.from << ',' << edge.to << ',' << edge.cost << "} (" << i <<
//                 ')'; selectedEdges.push_back(oss.str());
//             }
//         }
//         out << "Selected edges: " << PrintableCollection(selectedEdges) << '\n';
//         out << "Cost: " << _bestSolution.cost << '\n';
//         out << "Number of solutions checked: " << _totalTrials << '\n';
//     }
//
// private:
//     struct Arm
//     {
//         double value = 0;
//         unsigned long long trials = 0;
//     };
//
//     size_t selectArm() const
//     {
//         size_t selected = 0;
//         double bestValue = std::numeric_limits<double>::infinity();
//         for (size_t i : _solutionBuilder.getAvailableEdges())
//         {
//             const auto& arm = _arms[i];
//             if (arm.trials == 0)
//             {
//                 return i;
//             }
//             double lowerConfidenceBound = arm.value - _c * sqrt(log(_totalTrials) / arm.trials);
//             if (lowerConfidenceBound < bestValue)
//             {
//                 selected = i;
//                 bestValue = lowerConfidenceBound;
//             }
//         }
//         return selected;
//     }
//
//     void updateArms()
//     {
//         double target = _solutionBuilder.getCost();
//         for (size_t i : _selected)
//         {
//             auto& arm = _arms[i];
//             ++arm.trials;
//             arm.value += (target - arm.value) / arm.trials;
//         }
//         ++_totalTrials;
//     }
//
//     const DependenceGraph& _graph;
//     BanditsSolutionBuilder _solutionBuilder;
//     std::vector<Arm> _arms;
//     std::vector<size_t> _selected;
//     Solution _bestSolution;
//     double _c;
//     unsigned long long _totalTrials = 0;
// };

int main(int argc, char* argv[])
{
    ThreadPool::initialize();

    std::mt19937_64 rng(42);

    // size_t mapSize = 7;
    // size_t N = (mapSize - 2) * (mapSize - 2);

    // auto map = Map(mapSize, mapSize, std::vector<int>(mapSize * mapSize));
    // std::vector<ash::AgentPosition> agents(N);
    // for (unsigned i = 1; i < mapSize - 1; ++i)
    //{
    //     for (unsigned j = 1; j < mapSize - 1; ++j)
    //     {
    //         AgentId id = (i - 1) * (mapSize - 2) + (j - 1);
    //         agents[id] = {map.ravel({i, j}),
    //                       ash::ALL_ORIENTATIONS[std::uniform_int_distribution{0, 3}(rng)]};
    //     }
    // }

    // std::cout << "#Agents: " << N << std::endl;

    auto map = Map::fromDomainName("warehouse");
    //  Roadmap roadmap(map);
    //  roadmap.loadFromDomainName("warehouse");

    auto freeLocations = map.getTraversableCells();
    std::shuffle(freeLocations.begin(), freeLocations.end(), rng);
    // int N = freeLocations.size();
    int N = std::min<int>(1000, freeLocations.size());
    std::vector<ash::AgentPosition> agents(N);
    for (int i = 0; i < N; ++i)
    {
        agents[i] = {map.ravel(freeLocations[i]),
                     ash::ALL_ORIENTATIONS[std::uniform_int_distribution{0, 3}(rng)]};
    }

    // Roadmap roadmap(map);
    // roadmap.load(std::filesystem::path(ROOT_DIRECTORY) / "roadmaps" /
    // mapFile.filename().replace_extension(".roadmap")); DeltaHeuristicTable table(map, &roadmap);
    // table.printStats(std::cout);

    ActionModel actionModel(ActionModel::FOUR_DIRECTIONS, true);
    DefaultCostFunction costFunction;
    // PerfectHeuristic heuristic(map, RoadmapPredecessorGenerator(map, roadmap));
    ManhattanHeuristic heuristic(map);
    // heuristic.printStats(std::cout);
    //  RoadmapSuccessorGenerator successorGenerator(map, roadmap);
    DefaultSuccessorGenerator successorGenerator(map);

    DependenceGraph graph;
    std::uniform_int_distribution costDistribution(0, 4);
    for (AgentId id = 0; id < N; ++id)
    {
        for (Action action : actionModel)
        {
            AgentPosition successor{};

            if (successorGenerator.generateNeighbor(agents[id], action, successor))
            {
                int cost = costDistribution(rng);
                graph.addEdge(id, agents[id].locationIndex, successor.locationIndex, cost);
            }
        }
    }

    // if (!graph.render("graph.pdf"))
    //{
    //     std::cerr << "Oh no! Couldn't render graph\n";
    // }

    size_t sizeLargestSubgraph = 0;
    size_t idxLargest = 0;
    size_t nNonTrivialGraphs = 0;

    auto start = Clock::now();
    auto subgraphs = graph.split(true);
    auto elapsed = std::chrono::steady_clock::now() - start;
    std::cout << "Elapsed (split): "
              << std::chrono::duration_cast<std::chrono::microseconds>(elapsed).count() << " us"
              << std::endl;
    std::cout << subgraphs.size() << " subgraph(s)" << std::endl;
    for (size_t i = 0; i < subgraphs.size(); ++i)
    {
        std::cout << "Subgraph " << i << " with " << subgraphs[i]->getNumberOfAgents()
                  << " agent(s)" << std::endl;
        if (subgraphs[i]->getNumberOfNodes() > sizeLargestSubgraph)
        {
            sizeLargestSubgraph = subgraphs[i]->getNumberOfNodes();
            idxLargest = i;
        }
        nNonTrivialGraphs += subgraphs[i]->getNumberOfAgents() > 10;
        // std::ofstream out("graph" + std::to_string(i) + ".dot");
        // out << subgraphs[i].toDot();
    }
    const auto& largestSubgraph = subgraphs[idxLargest];
    // auto elapsed = std::chrono::steady_clock::now() - start;
    //  std::cout << "Elapsed: "
    //            << std::chrono::duration_cast<std::chrono::microseconds>(elapsed).count() << "
    //            us"
    //            << std::endl;

    std::cout << "Largest subgraph is subgraph " << idxLargest << " with " << sizeLargestSubgraph
              << " node(s), " << largestSubgraph->getNumberOfEdges() << " edge(s) and "
              << largestSubgraph->getNumberOfAgents() << " agent(s)" << std::endl;
    std::cout << "#Non-trivial: " << nNonTrivialGraphs << std::endl;

    largestSubgraph->render("largestSubgraph.pdf");

    // std::cout << "done!" << std::endl;

    BacktrackingOptimizer optimizer(*largestSubgraph);
    optimizer.optimize(10);
    optimizer.printStats(std::cout);

    // BanditsOptimizer optimizer(largestSubgraph);
    // optimizer.optimize(100);
    // optimizer.printStats(std::cout);

    BacktrackingSolutionBuilder solutionBuilder(*largestSubgraph);

    int nSelected = 0;
    while (solutionBuilder.hasAvailableEdges())
    {
        size_t i = solutionBuilder.getNextAvailableEdge();

        std::cout << "Cost so far: " << solutionBuilder.getCost() << std::endl;
        std::cout << "Lower bound: " << solutionBuilder.getLowerBound() << std::endl;

        const auto& edge = largestSubgraph->getEdge(i);
        std::cout << "\t" << i << ": {" << edge.from << ", " << edge.to << ", " << edge.cost << "}"
                  << std::endl;

        int selected;
        std::cout << "Select: ";
        std::cout.flush();
        std::cin >> selected;
        if (selected == -1)
        {
            --nSelected;
            solutionBuilder.undo();
        }
        else if (selected == 1)
        {
            ++nSelected;
            solutionBuilder.selectNext();
        }
        else
        {
            solutionBuilder.rejectNext();
        }
    }
    std::cout << "Cost: " << solutionBuilder.getCost() << std::endl;
    std::cout << "Selected " << nSelected << " edge(s)" << std::endl;
    auto solution = solutionBuilder.getSolution();
    for (size_t i = 0; i < largestSubgraph->getNumberOfEdges(); ++i)
    {
        if (solution.edgeStatus[i] == EdgeStatus::SELECTED)
        {
            const auto& edge = largestSubgraph->getEdge(i);
            std::cout << "    {" << edge.from << "," << edge.to << "," << edge.cost << "} (" << i
                      << ") " << std::endl;
        }
    }
}
