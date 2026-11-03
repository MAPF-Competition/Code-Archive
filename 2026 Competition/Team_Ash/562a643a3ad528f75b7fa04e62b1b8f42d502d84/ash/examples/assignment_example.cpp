#include <filesystem>
#include <Grid.h>
#include <iostream>
#include <random>

#include <ash/common/AshError.hpp>
#include <ash/common/PrintableCollection.hpp>
#include <ash/heuristics/DTHeuristic.hpp>
#include <ash/heuristics/LowMemoryHeuristic.hpp>
#include <ash/neighbor_generators/RoadmapSuccessorGenerator.hpp>
#include <ash/scheduling/Algorithm.hpp>
#include <ash/traffic_planner/Algorithm.hpp>

#include "ash/common/Agent.hpp"
#include "ash/common/Map.hpp"
#include "ash/search_algorithms/AStar.hpp"
#include "ash/thread_pool/ThreadPool.hpp"
#include "ash/traffic/CongestionMonitor.hpp"
#include "ash/viz/Canvas.hpp"

using namespace ash;

using Rng = std::mt19937_64;

namespace {
Rng rng(42);
int gNextTaskId = 0;
std::unordered_map<int, Task> gTasks;
}

Task* newTask(const IHeuristic& heuristic, std::vector<TraversableCellIndex> goals)
{
    auto [it, _] = gTasks.emplace(gNextTaskId, Task(gNextTaskId, std::move(goals)));
    ++gNextTaskId;
    return &it->second;
}

void eraseTask(Task* task)
{
    if (task)
    {
        gTasks.erase(task->getId());
    }
}

void createTasks(const Map& map, const IHeuristic& heuristic, size_t nTasks)
{
    static constexpr int N_ERRANDS = 2;
    const auto& freeLocations = map.getTraversableCells();
    auto dist = std::uniform_int_distribution<size_t>(0, freeLocations.size() - 1);
    for (size_t i = 0; i < nTasks; ++i)
    {
        std::vector<TraversableCellIndex> goals;
        for (int j = 0; j < N_ERRANDS; ++j)
        {
            goals.push_back(map.ravel(freeLocations[dist(rng)]));
        }
        newTask(heuristic, std::move(goals));
    }
}

int main(int argc, char* argv[])
{
    ThreadPool::initialize();
    std::cout << ThreadPool::get().getNumberOfThreads() << std::endl;

    std::mt19937_64 rng(42);
    // std::mt19937_64 rng(std::random_device{}());

    auto map = Map::fromDomainName("maze");
    Roadmap roadmap(map);
    roadmap.loadFromDomainName("maze");

    auto freeLocations = map.getTraversableCells();
    std::shuffle(freeLocations.begin(), freeLocations.end(), rng);
    std::cout << freeLocations.size() << std::endl;
    int N = std::min<int>(400, freeLocations.size());
    std::vector<Agent> agents(N);

    std::cout << N << " agents" << std::endl;

    for (int i = 0; i < N; ++i)
    {
        agents[i].id = i;
        agents[i].initialPosition = agents[i].currentPosition = {
            map.ravel(freeLocations[i]),
            ash::ALL_ORIENTATIONS[std::uniform_int_distribution{0, 3}(rng)]};
    }

    DTHeuristic heuristic(map, &roadmap);
    // LowMemoryHeuristic heuristic(map, 5 * 1024, &roadmap);
    heuristic.printStats(std::cout);

    createTasks(map, heuristic, 2 * N);

    gTasks.find(50)->second.step();
    agents[0].currentTask = &gTasks.find(50)->second;
    gTasks.find(50)->second.assignAgent(&agents[0]);

    scheduling::Algorithm scheduler(heuristic, 42);

    for (size_t i = 0; i < 10; ++i)
    {
        scheduler.schedule(agents, gTasks, Clock::now() + std::chrono::milliseconds(500));
        std::cout << "Cost: " << scheduler.getCost() << std::endl;
        std::cout << "Elapsed (s): " << scheduler.getElapsedSeconds() << std::endl;

        for (AgentId id = 0; id < N; ++id)
        {
            if (id < 10)
            {
                std::cout << scheduler.getAssignedTaskId(id) << std::endl;
            }
            agents[id].currentTask = &gTasks.find(scheduler.getAssignedTaskId(id))->second;
            agents[id].currentTask->assignAgent(&agents[id]);
        }
    }
}
