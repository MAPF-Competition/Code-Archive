#include <filesystem>
#include <Grid.h>
#include <iostream>
#include <random>

#include <ash/common/AshError.hpp>
#include <ash/common/PrintableCollection.hpp>
#include <ash/heuristics/DTHeuristic.hpp>
#include <ash/neighbor_generators/RoadmapSuccessorGenerator.hpp>
#include <ash/traffic_planner/Algorithm.hpp>

#include "ash/common/Agent.hpp"
#include "ash/common/Map.hpp"
#include "ash/search_algorithms/AStar.hpp"
#include "ash/thread_pool/ThreadPool.hpp"
#include "ash/traffic/CongestionMonitor.hpp"
#include "ash/viz/Canvas.hpp"

using namespace ash;

constexpr size_t HORIZON = 48;

using Rng = std::mt19937_64;

bool operator==(const AgentPosition& a, const AgentPosition& b)
{
    return a.locationIndex == b.locationIndex && a.orientation == b.orientation;
}

int gNextTaskId = 0;
std::unordered_map<int, Task> gTasks;

Task* newTask(std::vector<TraversableCellIndex> goals)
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

void advance(const Map& map,
             const Roadmap& roadmap,
             CongestionMonitor& congestionMonitor,
             size_t& offset,
             std::vector<Agent>& agents)
{
    size_t planSize = agents[0].currentPlan.size();
    RoadmapSuccessorGenerator roadmapSuccessorGenerator(map, roadmap);
    for (size_t i = 0; i < planSize; ++i)
    {
        congestionMonitor.reset();
        for (Agent& agent : agents)
        {
            congestionMonitor.addAgent(agent.initialPosition.locationIndex, agent.id);
            ASH_TERMINATE_UNLESS(
                roadmapSuccessorGenerator.generateNeighbor(agent.initialPosition,
                                                           agents[agent.id].currentPlan[i],
                                                           agent.initialPosition),
                "Cannot take action");
            if (i == planSize - 1)
            {
                ASH_TERMINATE_UNLESS(agent.initialPosition == agent.currentPosition, "");
                agent.currentPlan.clear();
            }
        }
        Canvas::Options options;
        options.contourWidth = 0;
        options.cellSize = 10;
        options.paintSubcells = false;
        std::ostringstream oss;
        oss << "frame_" << std::setfill('0') << std::setw(4) << (offset + i) << ".png";
        Canvas canvas(map, "out_frames/" + oss.str(), options);
        canvas.setHeatmap(congestionMonitor);
    }
    offset += planSize;
}

size_t assignNewTasks(Rng& rng, const Map& map, std::vector<Agent>& agents)
{
    static constexpr int N_ERRANDS = 2;
    const auto& freeLocations = map.getTraversableCells();
    size_t nTasksCompleted = 0;
    auto dist = std::uniform_int_distribution<size_t>(0, freeLocations.size() - 1);
    for (auto& agent : agents)
    {
        if (!agent.getNextErrand().has_value())
        {
            ++nTasksCompleted;

            std::vector<TraversableCellIndex> goals;
            for (int i = 0; i < N_ERRANDS; ++i)
            {
                goals.push_back(map.ravel(freeLocations[dist(rng)]));
            }
            eraseTask(agent.currentTask);
            agent.currentTask = newTask(std::move(goals));
        }
    }
    return nTasksCompleted;
}

int main(int argc, char* argv[])
{
    ThreadPool::initialize();
    std::cout << ThreadPool::get().getNumberOfThreads() << std::endl;

    std::mt19937_64 rng(42);
    // std::mt19937_64 rng(std::random_device{}());

    auto map = Map::fromDomainName("warehouse");
    Roadmap roadmap(map);
    roadmap.loadFromDomainName("warehouse");

    auto freeLocations = map.getTraversableCells();
    std::shuffle(freeLocations.begin(), freeLocations.end(), rng);
    std::cout << freeLocations.size() << std::endl;
    int N = std::min<int>(10000, freeLocations.size());
    std::vector<Agent> agents(N);

    std::cout << N << " agents" << std::endl;

    for (int i = 0; i < N; ++i)
    {
        agents[i].id = i;
        agents[i].initialPosition = agents[i].currentPosition = {
            map.ravel(freeLocations[i]),
            ash::ALL_ORIENTATIONS[std::uniform_int_distribution{0, 3}(rng)]};
    }
    assignNewTasks(rng, map, agents);

    traffic_planner::Configuration config;

    DTHeuristic heuristic(map, &roadmap);

    config.roadmap = &roadmap;
    // config.heuristicType = traffic_planner::Configuration::LOW_MEMORY;
    config.nActionsToSchedule = 4;
    config.trafficPlannerHorizon = HORIZON;
    config.trafficPlannerNBlocks = 20;
    config.nAgents = N;

    traffic_planner::Algorithm algorithm(map, config, heuristic);

    // std::filesystem::remove_all("out_frames");
    // std::filesystem::create_directories("out_frames");
    CongestionMonitor congestionMonitor(map, 1);
    size_t nTasksCompleted = 0;
    auto start = Clock::now();
    size_t offset = 0;
    int dummy;
    while (Clock::now() - start < std::chrono::seconds(180))
    {
        std::cout << ">>>> " << nTasksCompleted << " task(s) completed" << std::endl;

        algorithm.schedule(agents);
        std::cout << PrintableCollection(agents[0].currentPlan) << std::endl;
        advance(map, roadmap, congestionMonitor, offset, agents);
        nTasksCompleted += assignNewTasks(rng, map, agents);
        std::cout << "Elapsed: " << algorithm.getElapsedSeconds() << " seconds" << std::endl;
        // std::cin >> dummy;
    }

    std::cout << ">>>> " << nTasksCompleted << " task(s) completed" << std::endl;
}
