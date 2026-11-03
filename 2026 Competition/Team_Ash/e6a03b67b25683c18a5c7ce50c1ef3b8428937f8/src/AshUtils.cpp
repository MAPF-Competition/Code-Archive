#include "AshUtils.hpp"

#include <ash/common/AshError.hpp>
#include <ash/common/PrintableCollection.hpp>
#include <ash/heuristics/DTHeuristic.hpp>
#include <ash/heuristics/LowMemoryHeuristic.hpp>
#include <ash/thread_pool/ThreadPool.hpp>

using namespace ash;

namespace {

ash::Orientation convertToAshOrientation(int orientation)
{
    switch (orientation)
    {
        case 0:
            return ash::Orientation::EAST;
        case 1:
            return ash::Orientation::SOUTH;
        case 2:
            return ash::Orientation::WEST;
        case 3:
            return ash::Orientation::NORTH;
        default:
            ASH_TERMINATE_UNLESS(false, "Invalid orientation");
    }
}

}

Initialization& Initialization::instance(const SharedEnvironment& env)
{
    static Initialization init(env);
    return init;
}

ash::Initialization::Initialization(const SharedEnvironment& env)
{
    auto start = Clock::now();

    ThreadPool::initialize(std::thread::hardware_concurrency() - 1);
    // ThreadPool::initialize(1);
    // ash::ThreadPool::initialize(31);

    map = std::make_unique<ash::Map>(env.cols, env.rows, env.map, env.map_name);
    roadmap = std::make_unique<ash::Roadmap>(*map);
    std::filesystem::path pathToRoadmap =
        (std::filesystem::path(env.file_storage_path) / map->getName())
            .replace_extension("roadmap");
    roadmap->load(pathToRoadmap);

    plannerConfig.roadmap = roadmap.get();
    if (map->getName() == "scene_mp_2p_01.map" || map->getName() == "orz900d.map")
    {
        double memoryUsageHintMB = map->getName() == "scene_mp_2p_01.map" ? 18 * 1024 : 1024;
        heuristic =
            std::make_unique<LowMemoryHeuristic>(*map, memoryUsageHintMB, roadmap.get(), true);
    }
    else
    {
        heuristic = std::make_unique<DTHeuristic>(*map, roadmap.get());
    }
    plannerConfig.trafficPlannerHorizon = map->getName() == "orz900d.map" ? 48 : 64;
    heuristic->printStats(std::cout);
    // plannerConfig.recomputePathsEachTime = false;
    if (map->getName() == "scene_mp_2p_01.map" || map->getName() == "random-64-64-10.map")
    {
        plannerConfig.recomputePathsEachTime = true;
    }
    else
    {
        plannerConfig.recomputePathsEachTime = false;
    }
    plannerConfig.nActionsToSchedule =
        env.min_planner_communication_time / (env.action_time * env.max_counter) + 1;
    plannerConfig.trafficPlannerNBlocks = 20;
    plannerConfig.nAgents = env.num_of_agents;

    double elapsed = std::chrono::duration<double>(Clock::now() - start).count();
    std::cout << "Initialization complete (" << elapsed << " s)" << std::endl;
}

ash::State& ash::State::getUpdatedState(const SharedEnvironment& env, Caller caller)
{
    static State instance;

    if (caller == Caller::PATH_PLANNER && instance.lastCaller == Caller::TASK_SCHEDULER)
    {
        return instance;
    }

    std::cout << "Updating state..." << std::endl;

    instance.lastCaller = caller;

    const auto& map = *Initialization::instance(env).map;
    auto& agents = instance.agents;
    auto& tasks = instance.tasks;

    tasks.clear();
    for (const auto& [_, task] : env.task_pool)
    {
        std::vector<ash::TraversableCellIndex> errands;
        for (auto goal : task.locations)
        {
            errands.push_back(map.linearIndexToTraversableCellIndex(goal));
        }
        auto [it, _2] =
            tasks.emplace(task.task_id,
                          ash::Task(task.task_id, std::move(errands), task.idx_next_loc));

        // if (it->second.isStarted())
        // {
        //     std::cout << "hey a started task: " << it->second.getId() << std::endl;
        //     std::cout << task.t_completed << ' ' << task.idx_next_loc << ' '
        //               << task.locations.size() << std::endl;
        // }
    }

    agents.resize(env.num_of_agents);

    for (ash::AgentId agentId = 0; agentId < env.num_of_agents; ++agentId)
    {
        auto& agent = agents[agentId];
        agent.id = agentId;
        agent.currentPlan.clear();
        agent.initialPosition = agent.currentPosition = agent.initialPosition = {
            map.linearIndexToTraversableCellIndex(env.curr_states[agentId].location),
            convertToAshOrientation(env.curr_states[agentId].orientation)};
        agent.currentTask = nullptr;
        if (int taskId = env.curr_task_schedule[agentId]; taskId >= 0)
        {
            auto it = tasks.find(taskId);
            ASH_TERMINATE_UNLESS(it != tasks.end(), "Assigned task was not present in task pool");
            ash::Task* task = &it->second;
            task->assignAgent(&agent);
            agent.currentTask = task;
        }
    }

    return instance;
}
