#include <iostream>

#include <ash/cost_functions/DefaultCostFunction.hpp>
// #include <ash/heuristics/DeltaHeuristicTable.hpp>
#include <ash/neighbor_generators/DefaultSuccessorGenerator.hpp>
#include <ash/search_algorithms/AStar.hpp>
#include <ash/thread_pool/ThreadPool.hpp>

#include "ash/heuristics/DTHeuristic.hpp"
#include "ash/heuristics/ManhattanHeuristic.hpp"
#include "ash/neighbor_generators/DefaultPredecessorGenerator.hpp"
#include "ash/neighbor_generators/RoadmapPredecessorGenerator.hpp"
#include "ash/neighbor_generators/RoadmapSuccessorGenerator.hpp"
#include "ash/search_algorithms/HillClimbing.hpp"
#include "ash/viz/Canvas.hpp"

using namespace ash;

constexpr Color EXPANDED_COLOR{1, 0, 0.1, 1};
constexpr Color GENERATED_COLOR{0.4, 0, 0.03, 1};

class Observer : public ISearchObserver
{
public:
    Observer(ISearch& search) { search.addObserver(*this); }

    void notifyExpansion(const AgentPosition& expanded) override
    {
        _expandedNodes.push_back(expanded);
    }

    void notifyGeneration(const AgentPosition& generated) override
    {
        _generatedNodes.push_back(generated);
    }

    void paintVisitedNodes(Canvas& canvas) const
    {
        for (const auto& agentPosition : _generatedNodes)
        {
            canvas.color(agentPosition, GENERATED_COLOR);
        }
        for (const auto& agentPosition : _expandedNodes)
        {
            canvas.color(agentPosition, EXPANDED_COLOR);
        }
    }

private:
    std::vector<AgentPosition> _expandedNodes;
    std::vector<AgentPosition> _generatedNodes;
};

int main(int argc, char* argv[])
{
    ThreadPool::initialize();

    // std::string obstacleMask =
    //     "..@...."
    //     "......."
    //     "..@@..."
    //     "..@.@.."
    //     "@.@....";

    // auto map = Map::fromFile(
    //     R"(/home/asher/Software/LORR26_sprkrd/example_problems/iron_harvest.domain/maps/scene_mp_2p_01.map)");
    // auto map = Map::fromString(7, 5, obstacleMask);
    auto map = Map::fromDomainName("small");
    Roadmap roadmap(map);
    roadmap.loadFromDomainName("small");

    // std::cout << map << std::endl;

    RoadmapSuccessorGenerator successorGenerator(map, roadmap);
    ActionModel actionModel(ActionModel::FOUR_DIRECTIONS, false);
    DefaultCostFunction costFunction;
    // OrientationAwareManhattanHeuristic heuristic(map);
    DTHeuristic heuristic(map, &roadmap);
    // ManhattanHeuristic heuristic(map);
    //  AlmostPerfectHeuristic heuristic(map, predecessorGenerator);
    heuristic.printStats(std::cout);

    AStar astar(map, actionModel, costFunction, heuristic, successorGenerator);
    Observer observer(astar);

    AgentPosition startPosition{map.ravel({2, 3}), Orientation::NORTH};
    TraversableCellIndex goal = map.ravel({4, 1});

    astar.search(startPosition, goal);
    astar.printStats(std::cout);

    Canvas::Options options;
    options.subgridWidth = 0;
    Canvas canvas(map, "plan.pdf", options);
    canvas.representTrajectory(astar.getTrajectory(), GREEN);
    observer.paintVisitedNodes(canvas);
}
