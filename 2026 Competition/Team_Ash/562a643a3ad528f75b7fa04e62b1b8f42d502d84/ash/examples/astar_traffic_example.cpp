#include <iostream>

#include <ash/cost_functions/DefaultCostFunction.hpp>
// #include <ash/heuristics/DeltaHeuristicTable.hpp>
#include <numeric>
#include <random>

#include <ash/neighbor_generators/DefaultSuccessorGenerator.hpp>
#include <ash/search_algorithms/AStar.hpp>
#include <ash/thread_pool/ThreadPool.hpp>

#include "ash/cost_functions/CongestionCostFunction.hpp"
#include "ash/heuristics/DTHeuristic.hpp"
#include "ash/heuristics/ManhattanHeuristic.hpp"
#include "ash/neighbor_generators/DefaultPredecessorGenerator.hpp"
#include "ash/search_algorithms/HillClimbing.hpp"
#include "ash/viz/Canvas.hpp"

using namespace ash;

constexpr Color EXPANDED_COLOR{1, 0, 0.1, 1};
constexpr Color GENERATED_COLOR{0.4, 0, 0.03, 1};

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
    //     R"(C:\Users\suaale\Software\LORR26_sprkrd\example_problems\random.domain\maps\random-64-64-10.map)");
    auto map = Map::fromFile(
        R"(C:\Users\suaale\Software\LORR26_sprkrd\example_problems\warehouse.domain\maps\warehouse_long_corridor_large.map)");
    //  auto map = Map::fromString(7, 5, obstacleMask);

    // std::cout << map << std::endl;

    std::mt19937_64 rng(42);
    size_t N = 10000;
    N = std::min(N, map.getNumberOfTraversableCells());
    std::vector<TraversableCellIndex> availableCells(map.getNumberOfTraversableCells());
    std::iota(availableCells.begin(), availableCells.end(), 0);
    std::shuffle(availableCells.begin(), availableCells.end(), rng);

    CongestionMonitor trafficMonitor(map, 5);
    for (size_t i = 0; i < N; ++i)
    {
        trafficMonitor.addAgent(availableCells[i], i);
    }
    ActionModel actionModel(ActionModel::FOUR_DIRECTIONS);
    CongestionCostFunction costFunction(trafficMonitor);
    DefaultCostFunction costFunction2;
    DTHeuristic heuristic(map);
    heuristic.printStats(std::cout);
    DefaultSuccessorGenerator successorGenerator(map);

    AStar search(map, actionModel, costFunction, heuristic, successorGenerator);
    AStar search2(map, actionModel, costFunction2, heuristic, successorGenerator);

    std::cout << map.getNumberOfValidAgentPositions() << std::endl;

    search.search({0, Orientation::EAST}, map.getNumberOfTraversableCells() - 1);
    search.printStats(std::cout);

    search2.search({0, Orientation::EAST}, map.getNumberOfTraversableCells() - 1);
    search2.printStats(std::cout);

    std::cout << "Drawing..." << std::endl;
    Canvas::Options options;
    options.contourWidth = 0;
    options.paintSubcells = false;
    Canvas canvas(map, "plan.pdf", options);
    canvas.setHeatmap(trafficMonitor);
    canvas.representTrajectory(search.getTrajectory(), GREEN);
    canvas.representTrajectory(search2.getTrajectory(), RED);
}
