#include <iostream>
#include <z3++.h>

#include <ash/cost_functions/DefaultCostFunction.hpp>
// #include <ash/heuristics/DeltaHeuristicTable.hpp>
#include <random>

#include <ash/heuristics/OrientationAwareManhattanHeuristic.hpp>
#include <ash/neighbor_generators/DefaultSuccessorGenerator.hpp>
#include <ash/search_algorithms/AStar.hpp>
#include <ash/thread_pool/ThreadPool.hpp>

#include "ash/common/PrintableCollection.hpp"
#include "ash/heuristics/AlmostPerfectHeuristic.hpp"
#include "ash/heuristics/ManhattanHeuristic.hpp"
#include "ash/heuristics/PerfectHeuristic.hpp"
#include "ash/neighbor_generators/DefaultPredecessorGenerator.hpp"
#include "ash/neighbor_generators/RoadmapPredecessorGenerator.hpp"
#include "ash/neighbor_generators/RoadmapSuccessorGenerator.hpp"
#include "ash/search_algorithms/HillClimbing.hpp"
#include "ash/viz/Canvas.hpp"

using namespace ash;

class SymbolTable
{
public:
    SymbolTable(z3::context& z3Ctx) : _z3Ctx(z3Ctx) {}

    z3::expr x(AgentId agent, Action action)
    {
        size_t index = agent * N_ACTIONS + static_cast<int>(action);
        auto it = _xVars.find(index);
        if (it == _xVars.end())
        {
            std::ostringstream oss;
            oss << "x(" << agent << ',' << action << ')';
            auto name = oss.str();
            it = _xVars.emplace(index, _z3Ctx.bool_const(name.c_str())).first;
        }
        return it->second;
    }

    z3::expr y(AgentId agent)
    {
        auto it = _yVars.find(agent);
        if (it == _yVars.end())
        {
            std::ostringstream oss;
            oss << "y(" << agent << ')';
            auto name = oss.str();
            it = _yVars.emplace(agent, _z3Ctx.int_const(name.c_str())).first;
        }
        return it->second;
    }

private:
    z3::context& _z3Ctx;
    std::unordered_map<size_t, z3::expr> _xVars;
    std::unordered_map<AgentId, z3::expr> _yVars;
};

void atMostOne(z3::optimize& opt, const z3::expr_vector& vars)
{
    for (unsigned i = 0; i < vars.size() - 1; ++i)
    {
        for (unsigned j = i + 1; j < vars.size(); ++j)
        {
            opt.add(!vars[i] || !vars[j]);
        }
    }
}

void atMostOne(z3::solver& opt, const z3::expr_vector& vars)
{
    for (unsigned i = 0; i < vars.size() - 1; ++i)
    {
        for (unsigned j = i + 1; j < vars.size(); ++j)
        {
            opt.add(!vars[i] || !vars[j]);
        }
    }
}

struct Cluster
{
    std::vector<AgentId> agents;
};

class Problem
{
public:
    Problem(size_t nAgents) : _z3Optimizer(_z3Context), _symbolTable(_z3Context)
    {
        _agentsInfo.reserve(nAgents);
        for (size_t i = 0; i < nAgents; ++i)
        {
            _agentsInfo.push_back({{}, z3::expr_vector(_z3Context)});
        }
    }

    void addAgent(const AgentPosition& position, AgentId agentId)
    {
        _agentsInfo[agentId].position = position;
        _cellToAgentMap[position.locationIndex] = agentId;
    }

    void addAction(AgentId id,
                   Action action,
                   const AgentPosition& nextPosition,
                   unsigned penalty = 0)
    {
        auto& info = _agentsInfo[id];
        auto x = _symbolTable.x(id, action);
        auto y = _symbolTable.y(id);
        info.availableActions.push_back(x);
        auto it = _cellToAgentMap.find(nextPosition.locationIndex);
        if (it != _cellToAgentMap.end() && it->second != id)
        {
            int idNext = it->second;
            auto yNext = _symbolTable.y(idNext);
            _z3Optimizer.add(z3::implies(x, y == yNext + 1));
        }
        else
        {
            _z3Optimizer.add(z3::implies(x, y == 0));
        }
        if (penalty > 0)
        {
            // std::cout << "Add penalty of " << penalty << " for " << !x << std::endl;
            _z3Optimizer.add_soft(!x, penalty);
        }
        auto it2 = _contestedVertices.find(nextPosition.locationIndex);
        if (it2 == _contestedVertices.end())
        {
            it2 = _contestedVertices.try_emplace(nextPosition.locationIndex, _z3Context).first;
        }
        it2->second.push_back(x);
    }

    void encode()
    {
        for (size_t i = 0; i < _agentsInfo.size(); ++i)
        {
            _z3Optimizer.add(_symbolTable.y(i) >= 0);
            _z3Optimizer.add(_symbolTable.y(i) < int(_agentsInfo.size()));
        }
        for (const auto& info : _agentsInfo)
        {
            std::cout << info.availableActions << std::endl;
            _z3Optimizer.add(z3::mk_or(info.availableActions));
            atMostOne(_z3Optimizer, info.availableActions);
        }
        for (const auto& [_, conflicts] : _contestedVertices)
        {
            if (conflicts.size() > 1)
            {
                atMostOne(_z3Optimizer, conflicts);
            }
        }
    }

    void solve()
    {
        z3::params p(_z3Context);
        p.set("timeout", 5000U);
        _z3Optimizer.set(p);
        auto result = _z3Optimizer.check();
        if (result == z3::unsat)
        {
            std::cout << "couldn't solve" << std::endl;
        }
        else if (result == z3::unknown)
        {
            std::cout << "timeout" << std::endl;
        }
        else
        {
            std::cout << "solved!" << std::endl;
            std::cout << _z3Optimizer.get_model() << std::endl;
            for (auto obj : _z3Optimizer.objectives())
            {
                std::cout << _z3Optimizer.get_model().eval(obj).get_numeral_int() << std::endl;
            }
        }
    }

    std::vector<Cluster> findClusters(const Map& map) const
    {
        std::vector<Cluster> clusters;
        std::vector<bool> marked(_agentsInfo.size());
        for (AgentId id = 0; id < marked.size(); ++id)
        {
            if (!marked[id])
            {
                Cluster cluster;
                marked[id] = true;
                std::vector<AgentId> stk{id};
                while (!stk.empty())
                {
                    AgentId top = stk.back();
                    stk.pop_back();
                    cluster.agents.push_back(top);
                    TraversableCellIndex cell = _agentsInfo[top].position.locationIndex;
                    for (auto orientation : ALL_ORIENTATIONS)
                    {
                        auto nextCell = map.getForwardLocation(cell, orientation);
                        if (nextCell == Map::NON_TRAVERSABLE_CELL)
                        {
                            continue;
                        }
                        auto it = _cellToAgentMap.find(nextCell);
                        if (it == _cellToAgentMap.end())
                        {
                            continue;
                        }
                        if (!marked[it->second])
                        {
                            marked[it->second] = true;
                            stk.push_back(it->second);
                        }
                    }
                }
                clusters.push_back(std::move(cluster));
            }
        }
        return clusters;
    }

private:
    struct AgentEntry
    {
        AgentPosition position;
        z3::expr_vector availableActions;
    };

    z3::context _z3Context;
    z3::optimize _z3Optimizer;
    SymbolTable _symbolTable;
    std::vector<AgentEntry> _agentsInfo;
    std::unordered_map<TraversableCellIndex, AgentId> _cellToAgentMap;
    std::unordered_map<TraversableCellIndex, z3::expr_vector> _contestedVertices;
};

// class Problem
//{
// public:
//     Problem(size_t nAgents)
//         : _accPenalty(_z3Context)
//         , _z3Solver(_z3Context)
//         , _symbolTable(_z3Context)
//     {
//         _agentsInfo.reserve(nAgents);
//         for (size_t i = 0; i < nAgents; ++i)
//         {
//             _agentsInfo.push_back({{}, z3::expr_vector(_z3Context)});
//         }
//         z3::params p(_z3Context);
//         p.set("timeout", 10000U);
//         _z3Solver.set(p);
//     }
//
//     void addAgent(const AgentPosition& position, AgentId agentId)
//     {
//         _agentsInfo[agentId].position = position;
//         _cellToAgentMap[position.locationIndex] = agentId;
//     }
//
//     void tryAddAction(AgentId id,
//                       Action action,
//                       const AgentPosition& nextPosition,
//                       unsigned penalty = 0)
//     {
//         auto& info = _agentsInfo[id];
//         auto x = _symbolTable.x(id, action);
//         auto y = _symbolTable.y(id);
//         info.availableActions.push_back(x);
//         auto it = _cellToAgentMap.find(nextPosition.locationIndex);
//         if (it != _cellToAgentMap.end() && it->second != id)
//         {
//             int idNext = it->second;
//             auto yNext = _symbolTable.y(idNext);
//             _z3Solver.add(z3::implies(x, y == yNext + 1));
//         }
//         else
//         {
//             _z3Solver.add(z3::implies(x, y == 0));
//         }
//         if (penalty > 0)
//         {
//             _accPenalty.push_back(x);
//             _weights.push_back(penalty);
//         }
//         auto it2 = _contestedVertices.find(nextPosition.locationIndex);
//         if (it2 == _contestedVertices.end())
//         {
//             it2 = _contestedVertices.try_emplace(nextPosition.locationIndex, _z3Context).first;
//         }
//         it2->second.push_back(x);
//     }
//
//     void encodeQuantityConstraints()
//     {
//         for (size_t i = 0; i < _agentsInfo.size(); ++i)
//         {
//             _z3Solver.add(_symbolTable.y(i) >= 0);
//             _z3Solver.add(_symbolTable.y(i) < int(_agentsInfo.size()));
//         }
//         for (const auto& info : _agentsInfo)
//         {
//             std::cout << info.availableActions << std::endl;
//             _z3Solver.add(z3::mk_or(info.availableActions));
//             atMostOne(_z3Solver, info.availableActions);
//         }
//         for (const auto& [_, conflicts] : _contestedVertices)
//         {
//             if (conflicts.size() > 1)
//             {
//                 atMostOne(_z3Solver, conflicts);
//             }
//         }
//     }
//
//     void solve(int maxBound = -1)
//     {
//         if (maxBound < 0)
//         {
//             maxBound = _agentsInfo.size();
//         }
//         _z3Solver.push();
//         _z3Solver.add(z3::pble(_accPenalty, _weights.data(), maxBound));
//         auto result = _z3Solver.check();
//         if (result == z3::unsat)
//         {
//             std::cout << "couldn't solve" << std::endl;
//         }
//         else if (result == z3::unknown)
//         {
//             std::cout << "timeout" << std::endl;
//         }
//         else
//         {
//             std::cout << "solved!" << std::endl;
//             auto model = _z3Solver.get_model();
//             int penalty = 0;
//             for (auto x : _accPenalty)
//             {
//                 penalty += model.eval(x).is_true();
//             }
//             std::cout << penalty << std::endl;
//             // std::cout << _z3Solver.get_model() << std::endl;
//         }
//         _z3Solver.pop();
//     }
//
// private:
//     struct AgentEntry
//     {
//         AgentPosition position;
//         z3::expr_vector availableActions;
//     };
//
//     z3::context _z3Context;
//     z3::solver _z3Solver;
//     z3::expr_vector _accPenalty;
//     std::vector<int> _weights;
//     SymbolTable _symbolTable;
//     std::vector<AgentEntry> _agentsInfo;
//     std::unordered_map<TraversableCellIndex, AgentId> _cellToAgentMap;
//     std::unordered_map<TraversableCellIndex, z3::expr_vector> _contestedVertices;
// };

int main(int argc, char* argv[])
{
    ThreadPool::initialize();

    std::mt19937_64 rng(42);

    auto map = Map::fromDomainName("room");
    Roadmap roadmap(map);
    roadmap.loadFromDomainName("room");

    auto freeLocations = map.getTraversableCells();
    std::shuffle(freeLocations.begin(), freeLocations.end(), rng);
    // int N = freeLocations.size();
    int N = std::min<int>(1000, freeLocations.size());
    std::vector<ash::AgentPosition> agents(N);
    std::vector<int> goals(N);
    for (int i = 0; i < N; ++i)
    {
        agents[i] = {map.ravel(freeLocations[i]),
                     ash::ALL_ORIENTATIONS[std::uniform_int_distribution{0, 3}(rng)]};
        goals[i] = map.ravel(freeLocations[freeLocations.size() - 1 - i]);
    }

    // Roadmap roadmap(map);
    // roadmap.load(std::filesystem::path(ROOT_DIRECTORY) / "roadmaps" /
    // mapFile.filename().replace_extension(".roadmap")); DeltaHeuristicTable table(map, &roadmap);
    // table.printStats(std::cout);

    ActionModel actionModel(ActionModel::FOUR_DIRECTIONS, true);
    DefaultCostFunction costFunction;
    PerfectHeuristic heuristic(map, RoadmapPredecessorGenerator(map, roadmap));
    heuristic.printStats(std::cout);
    RoadmapSuccessorGenerator successorGenerator(map, roadmap);

    Problem problem(N);

    for (AgentId id = 0; id < N; ++id)
    {
        problem.addAgent(agents[id], id);
    }

    for (AgentId id = 0; id < N; ++id)
    {
        std::vector<Cost> fCosts;
        for (auto action : actionModel)
        {
            AgentPosition successor{};
            if (successorGenerator.generateNeighbor(agents[id], action, successor))
            {
                Cost fCost = costFunction.getActionCost(agents[id], action, successor)
                           + heuristic.calculateHeuristic(successor, goals[id]);
                fCosts.push_back(fCost);
            }
            else
            {
                fCosts.push_back(std::numeric_limits<Cost>::max());
            }
        }
        // std::cout << id << ' ' << PrintableCollection(fCosts) << std::endl;
        size_t bestAction = std::min_element(fCosts.begin(), fCosts.end()) - fCosts.begin();
        size_t i = 0;
        for (auto action : actionModel)
        {
            AgentPosition successor{};
            unsigned penalty = i == bestAction ? 0 : 1;
            if (successorGenerator.generateNeighbor(agents[id], action, successor))
            {
                problem.addAction(id, action, successor, penalty);
            }
            ++i;
        }
    }

    // auto clusters = problem.findClusters(map);
    // std::cout << clusters.size() << " cluster(s)" << std::endl;
    // for (const auto& cluster : clusters)
    //{
    //     std::cout << "Cluster with " << cluster.agents.size()
    //               << " agent(s): " << PrintableCollection(cluster.agents, 10) << std::endl;
    // }

    problem.encode();
    problem.solve();
}
