#include <iostream>

#include <ash/common/AshError.hpp>

#include "ash/common/ActionModel.hpp"
#include "ash/common/AgentPosition.hpp"
#include "ash/common/Map.hpp"
#include "ash/cost_functions/DefaultCostFunction.hpp"
#include "ash/heuristics/LearningHeuristic.hpp"
#include "ash/heuristics/LowMemoryHeuristic.hpp"
#include "ash/heuristics/ManhattanHeuristic.hpp"
#include "ash/neighbor_generators/DefaultSuccessorGenerator.hpp"
#include "ash/neighbor_generators/RoadmapSuccessorGenerator.hpp"
#include "ash/thread_pool/ThreadPool.hpp"
using namespace ash;

TraversableCellIndex findLeftmostPosition(const Map& map)
{
    Coordinates result{0, std::numeric_limits<TraversableCellIndex>::max()};
    for (const auto& [row, col] : map.getTraversableCells())
    {
        if (col < result.col)
        {
            result = {row, col};
        }
    }
    return map.ravel(result);
}

TraversableCellIndex findRightmostPosition(const Map& map)
{
    Coordinates result{0, std::numeric_limits<TraversableCellIndex>::min()};
    for (const auto& [row, col] : map.getTraversableCells())
    {
        if (col > result.col)
        {
            result = {row, col};
        }
    }
    return map.ravel(result);
}

std::pair<Action, Cost> getBestAction(const ActionModel& actionModel,
                                      const INeighborGenerator& neighborGenerator,
                                      const IHeuristic& heuristic,
                                      const AgentPosition& agentPosition,
                                      TraversableCellIndex goal)
{
    Action bestAction = Action::WAIT;
    Cost bestFCost = IHeuristic::UNREACHABLE;
    for (auto action : actionModel)
    {
        AgentPosition successor{};
        if (neighborGenerator.generateNeighbor(agentPosition, action, successor))
        {
            DefaultCostFunction costFunction;
            Cost fCost = heuristic.calculateHeuristic(successor, goal);
            if (fCost != IHeuristic::UNREACHABLE)
            {
                fCost += costFunction.getActionCost(agentPosition, action, successor);
            }
            if (fCost < bestFCost)
            {
                bestAction = action;
                bestFCost = fCost;
            }
        }
    }
    return {bestAction, bestFCost};
}

int main()
{
    ThreadPool::initialize();
    auto map = Map::fromDomainName("game");
    Roadmap roadmap(map);
    roadmap.loadFromDomainName("game");

    AgentPosition position = {findLeftmostPosition(map), Orientation::NORTH};
    auto goal = findRightmostPosition(map);

    ActionModel actionModel(ActionModel::FOUR_DIRECTIONS);
    // DefaultSuccessorGenerator successorGenerator(map);
    RoadmapSuccessorGenerator successorGenerator(map, roadmap);
    DefaultCostFunction costFunction;
    // ManhattanHeuristic heuristic(map);
    // ManhattanHeuristic baseHeuristic(map);

    auto baseHeuristic = std::make_unique<LowMemoryHeuristic>(map, 1024, &roadmap);
    // auto baseHeuristic = std::make_unique<ManhattanHeuristic>(map);
    baseHeuristic->printStats(std::cout);
    LearningHeuristic heuristic(std::move(baseHeuristic));

    // LowMemoryHeuristic heuristic(map, 1024, &roadmap);

    size_t iterations = 0;

    Cost cost = 0;
    auto start = Clock::now();
    auto deadline = start + std::chrono::milliseconds(30000);
    while (position.locationIndex != goal && Clock::now() < deadline)
    {
        auto [action, fCost] =
            getBestAction(actionModel, successorGenerator, heuristic, position, goal);
        heuristic.update(position, goal, fCost);

        AgentPosition successor{};
        ASH_TERMINATE_UNLESS(successorGenerator.generateNeighbor(position, action, successor),
                             "Couldn't generate successor");
        cost += costFunction.getActionCost(position, action, successor);
        position = successor;
        ++iterations;
    }
    double elapsed = std::chrono::duration<double>(Clock::now() - start).count();

    std::cout << "Number of iterations: " << iterations << std::endl;
    std::cout << "Time elapsed (s): " << elapsed << std::endl;
    std::cout << "Reached goal? " << (position.locationIndex == goal ? "yes" : "no") << std::endl;
    std::cout << "Cost: " << cost << std::endl;
}
