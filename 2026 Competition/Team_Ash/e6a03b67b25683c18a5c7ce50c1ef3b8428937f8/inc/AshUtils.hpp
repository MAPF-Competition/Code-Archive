#pragma once
#include <SharedEnv.h>

#include <ash/heuristics/IHeuristic.hpp>
#include <ash/traffic_planner/Algorithm.hpp>

namespace ash {

enum class Caller
{
    NONE,
    PATH_PLANNER,
    TASK_SCHEDULER
};

struct Initialization
{
    static Initialization& instance(const SharedEnvironment& env);

    std::unique_ptr<Map> map;
    std::unique_ptr<Roadmap> roadmap;
    IHeuristicPtr heuristic;
    traffic_planner::Configuration plannerConfig;

private:
    Initialization(const SharedEnvironment& env);
};

using InitializationPtr = std::shared_ptr<Initialization>;

struct State
{
    static State& getUpdatedState(const SharedEnvironment& env, Caller caller);

    std::vector<Agent> agents;
    std::unordered_map<int, ash::Task> tasks;
    Caller lastCaller = Caller::NONE;

private:
    State() = default;
};

}
