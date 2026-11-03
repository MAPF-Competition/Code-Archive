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

    const auto& xVars() const { return _xVars; }

    const auto& yVars() const { return _yVars; }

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
        info.availableActions.push_back(x);
        info.destinations.push_back(nextPosition.locationIndex);
        info.penalties.push_back(penalty);
        auto it2 = _contestedVertices.find(nextPosition.locationIndex);
        if (it2 == _contestedVertices.end())
        {
            it2 = _contestedVertices.try_emplace(nextPosition.locationIndex, _z3Context).first;
        }
        it2->second.push_back(x);
    }

    void encode()
    {
        // for (size_t i = 0; i < _agentsInfo.size(); ++i)
        //{
        //_z3Optimizer.add(_symbolTable.y(i) >= 0);
        //_z3Optimizer.add(_symbolTable.y(i) < int(_agentsInfo.size()));
        //}

        for (AgentId id = 0; id < _agentsInfo.size(); ++id)
        {
            const auto& agentEntry = _agentsInfo[id];
            auto y = _symbolTable.y(id);
            for (size_t i = 0; i < agentEntry.availableActions.size(); ++i)
            {
                auto x = agentEntry.availableActions[i];
                auto it = _cellToAgentMap.find(agentEntry.destinations[i]);
                if (it != _cellToAgentMap.end() && it->second != id)
                {
                    AgentId idNext = it->second;
                    auto yNext = _symbolTable.y(idNext);
                    _z3Optimizer.add(z3::implies(x, y == yNext + 1));
                }
                else
                {
                    _z3Optimizer.add(z3::implies(x, y == 0));
                }

                if (agentEntry.penalties[i] > 0)
                {
                    _z3Optimizer.add_soft(!x, agentEntry.penalties[i]);
                }
            }
        }

        for (const auto& info : _agentsInfo)
        {
            // std::cout << info.availableActions << std::endl;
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
            // auto model = _z3Optimizer.get_model();
            // for (const auto& [_, x] : _symbolTable.xVars())
            //{
            //     if (model.eval(x).is_true())
            //     {
            //         std::cout << x << std::endl;
            //     }
            // }
            // for (const auto& [_, y] : _symbolTable.yVars())
            //{
            //     auto value = model.eval(y).as_int64();
            //     std::cout << y << " = " << value << std::endl;
            // }
            // for (auto obj : _z3Optimizer.objectives())
            //{
            //     std::cout << model.eval(obj).get_numeral_int() << std::endl;
            // }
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
        std::vector<TraversableCellIndex> destinations;
        std::vector<unsigned> penalties;
    };

    z3::context _z3Context;
    z3::optimize _z3Optimizer;
    SymbolTable _symbolTable;
    std::vector<AgentEntry> _agentsInfo;
    std::unordered_map<TraversableCellIndex, AgentId> _cellToAgentMap;
    std::unordered_map<TraversableCellIndex, z3::expr_vector> _contestedVertices;
};

int main(int argc, char* argv[])
{
    ThreadPool::initialize();

    std::mt19937_64 rng(42);

    ActionModel actionModel(ActionModel::FOUR_DIRECTIONS, true);

    size_t mapSize = 4;
    size_t N = mapSize * mapSize;

    auto map = Map(mapSize, mapSize, std::vector<int>(N));

    size_t maxElapsedUs = 0;

    for (int i = 0; i < 10; ++i)
    {
        size_t nEdges = 0;
        DefaultSuccessorGenerator gen(map);
        std::uniform_int_distribution costDistribution(0, 10);
        Problem problem(N);
        for (TraversableCellIndex i = 0; i < map.getNumberOfTraversableCells(); ++i)
        {
            AgentPosition position = {i, Orientation::NORTH};
            problem.addAgent(position, i);
            for (auto action : actionModel)
            {
                int penalty = action == Action::WAIT ? 1 : costDistribution(rng);
                AgentPosition next{};
                if (gen.generateNeighbor(position, action, next))
                {
                    ++nEdges;
                    problem.addAction(i, action, next, penalty);
                }
            }
        }

        if (i == 0)
        {
            std::cout << nEdges << " edge(s)" << std::endl;
        }

        auto start = std::chrono::steady_clock::now();
        problem.encode();
        problem.solve();
        auto elapsed = std::chrono::steady_clock::now() - start;
        auto elapsedUs = std::chrono::duration_cast<std::chrono::microseconds>(elapsed);
        std::cout << "Elapsed (us): " << elapsedUs.count() << std::endl;

        maxElapsedUs = std::max<size_t>(maxElapsedUs, elapsedUs.count());
    }

    std::cout << "Max elapsed (us): " << maxElapsedUs << std::endl;
}
