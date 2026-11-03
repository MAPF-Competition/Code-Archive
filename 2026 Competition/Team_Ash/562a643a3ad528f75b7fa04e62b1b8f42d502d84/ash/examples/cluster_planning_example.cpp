

#include <iostream>
#include <random>

#include "ash/cluster_planning/Algorithm.hpp"
#include "ash/common/Map.hpp"
#include "ash/common/PrintableCollection.hpp"
#include "ash/common/Roadmap.hpp"
#include "ash/cost_functions/DefaultCostFunction.hpp"
#include "ash/heuristics/AlmostPerfectHeuristic.hpp"
#include "ash/heuristics/DTHeuristic.hpp"
#include "ash/neighbor_generators/RoadmapPredecessorGenerator.hpp"
#include "ash/neighbor_generators/RoadmapSuccessorGenerator.hpp"
#include "ash/thread_pool/ThreadPool.hpp"

using namespace ash;

int main()
{
    ThreadPool::initialize();

    std::mt19937_64 rng(42);
    // std::mt19937_64 rng(std::random_device{}());

    auto map = Map::fromDomainName("random");
    Roadmap roadmap(map);
    roadmap.loadFromDomainName("random");

    auto freeLocations = map.getTraversableCells();
    std::shuffle(freeLocations.begin(), freeLocations.end(), rng);
    std::cout << freeLocations.size() << std::endl;
    // int N = freeLocations.size();
    int N = std::min<int>(800, freeLocations.size());

    std::vector<Agent> agents(N);
    for (int i = 0; i < N; ++i)
    {
        agents[i].id = i;
        agents[i].currentPosition = {
            map.ravel(freeLocations[i]),
            ash::ALL_ORIENTATIONS[std::uniform_int_distribution{0, 3}(rng)]};
        agents[i].currentTask = Task({map.ravel(freeLocations[freeLocations.size() - 1 - i])});
        // std::cout << agents[i].currentPosition << std::endl;
        // std::cout << agents[i].currentTask.getNextGoal() << std::endl;
    }

    RoadmapSuccessorGenerator successorGenerator(map, roadmap);
    DefaultCostFunction costFunction;
    DTHeuristic heuristic(map, RoadmapPredecessorGenerator(map, roadmap));
    heuristic.printStats(std::cout);

    cluster_planning::Algorithm algorithm(heuristic, successorGenerator, costFunction, 10);
    algorithm.search(agents, 16000);

    algorithm.printStats(std::cout);

    int n = 0;
    for (const auto& agent : agents)
    {
        std::cout << PrintableCollection(agent.currentPlan, 6) << std::endl;
        if (++n == 10)
        {
            break;
        }
    }

    int completed = 0;
    for (auto& agent : agents)
    {
        completed += agent.currentTask.isComplete();
    }
    std::cout << completed << " completed task(s)" << std::endl;
}
