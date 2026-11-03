#include <filesystem>
#include <Grid.h>
#include <iostream>
#include <random>

#include <ash/cost_functions/DefaultCostFunction.hpp>
#include <ash/heuristics/DTHeuristic.hpp>
#include <ash/neighbor_generators/RoadmapSuccessorGenerator.hpp>

#include "ash/common/Agent.hpp"
#include "ash/common/Map.hpp"
#include "ash/common/PrintableCollection.hpp"
#include "ash/cost_functions/CongestionCostFunction.hpp"
#include "ash/cost_functions/TrafficCostFunction.hpp"
#include "ash/heuristics/LowMemoryHeuristic.hpp"
#include "ash/heuristics/ManhattanHeuristic.hpp"
#include "ash/neighbor_generators/DefaultPredecessorGenerator.hpp"
#include "ash/neighbor_generators/DefaultSuccessorGenerator.hpp"
#include "ash/search_algorithms/AStar.hpp"
#include "ash/search_algorithms/HillClimbing.hpp"
#include "ash/thread_pool/ThreadPool.hpp"
#include "ash/traffic/CongestionMonitor.hpp"
#include "ash/traffic/TrafficMonitor.hpp"
#include "ash/traffic_planner/Pibt.hpp"
#include "ash/traffic_planner/TrafficPlanner.hpp"
#include "ash/viz/Canvas.hpp"

constexpr size_t HORIZON = 1000;

using namespace ash;

// void main1()
// {
//     ThreadPool::initialize(16);
//     std::cout << ThreadPool::get().getNumberOfThreads() << std::endl;
//
//     std::mt19937_64 rng(42);
//     // std::mt19937_64 rng(std::random_device{}());
//
//     auto map = Map::fromDomainName("warehouse");
//     Roadmap roadmap(map);
//     roadmap.loadFromDomainName("warehouse");
//
//     auto freeLocations = map.getTraversableCells();
//     std::shuffle(freeLocations.begin(), freeLocations.end(), rng);
//     std::cout << freeLocations.size() << std::endl;
//     int N = std::min<int>(10000, freeLocations.size());
//     std::vector<Agent*> agents(N);
//
//     for (int i = 0; i < N; ++i)
//     {
//         agents[i] = new Agent;
//         agents[i]->id = i;
//         agents[i]->currentPosition = {
//             map.ravel(freeLocations[i]),
//             ash::ALL_ORIENTATIONS[std::uniform_int_distribution{0, 3}(rng)]};
//         agents[i]->currentTask = Task({map.ravel(freeLocations[freeLocations.size() - 1 - i])});
//     }
//
//     ActionModel actionModel(ActionModel::FOUR_DIRECTIONS);
//     DTHeuristic heuristic(map, &roadmap);
//     heuristic.printStats(std::cout);
//     RoadmapSuccessorGenerator successorGenerator(map, roadmap);
//
//     traffic_planner::TrafficPlanner
//         planner(map, actionModel, successorGenerator, heuristic, N, HORIZON, 20);
//     auto start = std::chrono::steady_clock::now();
//     planner.reset();
//     planner.update(agents);
//     // planner.update(agents);
//     double elapsed =
//         std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
//     std::cout << "Time needed to compute paths: " << elapsed << " s" << std::endl;
//
//     Canvas::Options options;
//     options.contourWidth = 0;
//     options.cellSize = 4;
//     options.paintSubcells = false;
//     Canvas canvas(map, "warehouse_control.png", options);
//     canvas.setHeatmap(planner.getTrafficMonitor(), HORIZON);
// }

class WeightedHeuristic : public HeuristicBase
{
public:
    WeightedHeuristic(const IHeuristic& baseHeuristic, Cost weight = 1)
        : HeuristicBase("WeightedHeuristic")
        , _baseHeuristic(baseHeuristic)
        , _weight(weight)
    {}

    Cost calculateHeuristic(const AgentPosition& agentPosition,
                            TraversableCellIndex goal) const override
    {
        Cost h = _baseHeuristic.calculateHeuristic(agentPosition, goal);
        return h == UNREACHABLE ? UNREACHABLE : _weight * h;
    }

    size_t getMemoryUsage() const override { return 0; }

private:
    const IHeuristic& _baseHeuristic;
    Cost _weight;
};

void main2()
{
    ThreadPool::initialize();

    std::mt19937_64 rng(42);
    // std::mt19937_64 rng(std::random_device{}());

    auto map = Map::fromDomainName("warehouse");
    Roadmap roadmap(map);
    roadmap.loadFromDomainName("warehouse");

    auto freeLocations = map.getTraversableCells();
    std::shuffle(freeLocations.begin(), freeLocations.end(), rng);
    std::cout << freeLocations.size() << std::endl;
    // int N = freeLocations.size();
    int N = std::min<int>(10000, freeLocations.size());
    std::vector<ash::AgentPosition> agents(N);
    std::vector<int> goals(N);
    TrafficMonitor trafficMonitor(map);

    for (int i = 0; i < N; ++i)
    {
        agents[i] = {map.ravel(freeLocations[i]),
                     ash::ALL_ORIENTATIONS[std::uniform_int_distribution{0, 3}(rng)]};
        goals[i] = map.ravel(freeLocations[freeLocations.size() - 1 - i]);
        trafficMonitor.increaseCost(agents[i].locationIndex);
    }

    // Roadmap roadmap(map);
    // roadmap.load(std::filesystem::path(ROOT_DIRECTORY) / "roadmaps" /
    // mapFile.filename().replace_extension(".roadmap")); DeltaHeuristicTable table(map, &roadmap);
    // table.printStats(std::cout);

    ActionModel actionModel(ActionModel::FOUR_DIRECTIONS);
    // DefaultCostFunction costFunction;
    // CongestionCostFunction costFunction(congestionMonitor);
    TrafficCostFunction costFunction(trafficMonitor);
    // ManhattanHeuristic heuristic(map);
    // LowMemoryHeuristic heuristic(map, 1 * 1024.0, &roadmap);
    // LowMemoryHeuristic baseHeuristic(map, 10 * 1024.0, &roadmap);
    // DTHeuristic heuristic(map);
    // DTHeuristic heuristic(map, &roadmap);
    DTHeuristic baseHeuristic(map, &roadmap);
    // baseHeuristic.printStats(std::cout);
    WeightedHeuristic heuristic(baseHeuristic, 5);
    heuristic.printStats(std::cout);
    // DefaultSuccessorGenerator successorGenerator(map);
    RoadmapSuccessorGenerator successorGenerator(map, roadmap);

    AStar search(map,
                 actionModel,
                 costFunction,
                 heuristic,
                 successorGenerator,
                 HORIZON,
                 AStar::QueueType::HEAP);
    // HillClimbing search(map, actionModel, costFunction, heuristic, successorGenerator);

    double avgPathLength = 0;
    size_t found = 0;
    size_t notFound = 0;
    auto start = std::chrono::steady_clock::now();
    for (int i = 0; i < N; ++i)
    {
        if (i % 100 == 0)
        {
            std::cout << i << "/" << N << " [ETA: ";
            if (i > 0)
            {
                double elapsed =
                    std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
                double timePerIteration = elapsed / i;
                unsigned etaSeconds = timePerIteration * (N - i);
                unsigned etaMinutes = etaSeconds / 60;
                etaSeconds = etaSeconds % 60;
                unsigned etaHours = etaMinutes / 60;
                etaMinutes = etaMinutes % 60;
                std::cout << std::setw(2) << std::setfill('0') << etaHours << ":" << std::setw(2)
                          << std::setfill('0') << etaMinutes << ":" << std::setw(2)
                          << std::setfill('0') << etaSeconds << ']' << std::endl;
            }
            else
            {
                std::cout << "???]" << std::endl;
            }
        }
        // std::cout << agents[i] << ' ' << goals[i] << std::endl;
        if (search.search(agents[i], goals[i]) != SearchResult::FOUND)
        {
            ++notFound;
        }
        else
        {
            const auto& trajectory = search.getTrajectory();
            trafficMonitor.increaseCost(trajectory, 1);
            avgPathLength += trajectory.size() - 1;
            ++found;
        }
        // search.printStats(std::cout);
    }

    avgPathLength /= found;
    double elapsed =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
    std::cout << "Time needed to compute paths: " << elapsed << " s" << std::endl;
    std::cout << "Found paths: " << found << std::endl;
    std::cout << "Not found paths: " << notFound << std::endl;
    std::cout << "Avg. path length: " << avgPathLength << std::endl;
    std::cout << "Max traffic: " << trafficMonitor.getMaxTraffic() << std::endl;

    Canvas::Options options;
    options.contourWidth = 0;
    options.cellSize = 4;
    options.paintSubcells = false;
    Canvas canvas(map, "warehouse_traffic_cost.png", options);
    canvas.setHeatmap(trafficMonitor, trafficMonitor.getMaxTraffic());
}

int main(int argc, char* argv[])
{
    // main1();
    main2();
}
