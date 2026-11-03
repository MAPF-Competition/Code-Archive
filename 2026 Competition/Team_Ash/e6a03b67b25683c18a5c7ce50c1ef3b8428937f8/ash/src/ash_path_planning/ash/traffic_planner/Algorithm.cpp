#include "Algorithm.hpp"

#include <iostream>

#include <ash/common/AshError.hpp>
#include <ash/common/PlanConversions.hpp>
#include <ash/heuristics/DTHeuristic.hpp>
#include <ash/heuristics/LearningHeuristic.hpp>
#include <ash/heuristics/LowMemoryHeuristic.hpp>
#include <ash/neighbor_generators/RoadmapSuccessorGenerator.hpp>

using namespace ash::traffic_planner;

Algorithm::Algorithm(const Map& map, const Configuration& config, const IHeuristic& heuristic)
    : _map(map)
    , _config(config)
    , _actionModel(ActionModel::FOUR_DIRECTIONS)
    , _heuristic(heuristic)
    , _cellPriorityTable(_map)
{
    std::cout << "Initializing algorithm" << std::endl;
    if (_config.roadmap)
    {
        _neighborGenerator = std::make_unique<RoadmapSuccessorGenerator>(_map, *_config.roadmap);
    }
    else
    {
        _neighborGenerator = std::make_unique<DefaultSuccessorGenerator>(_map);
    }
    _trafficPlanner = std::make_unique<TrafficPlanner>(_map,
                                                       _actionModel,
                                                       *_neighborGenerator,
                                                       _heuristic,
                                                       _config.nAgents,
                                                       _config.trafficPlannerHorizon,
                                                       _config.trafficPlannerNBlocks);
    _pibt = std::make_unique<Pibt>(_map,
                                   _actionModel,
                                   *_neighborGenerator,
                                   _heuristic,
                                   *_trafficPlanner);
}

void Algorithm::schedule(std::vector<Agent>& agents) const
{
    auto start = Clock::now();
    auto prioritizedAgents = getPrioritizedAgents(agents);
    if (_config.recomputePathsEachTime)
    {
        _trafficPlanner->reset();
    }
    else
    {
        _trafficPlanner->reset(prioritizedAgents);
    }
    _pibt->reset();
    updateAgents(agents);
    for (size_t i = 0; i < _config.nActionsToSchedule; ++i)
    {
        _trafficPlanner->update(prioritizedAgents);
        _pibt->schedule(prioritizedAgents);
        for (AgentId id = 0; id < agents.size(); ++id)
        {
            agents[id].currentPlan.push_back(_pibt->getScheduledAction(id));
        }
        updateAgents(agents);
        // updatePriorities(prioritizedAgents);
    }
    _elapsedSeconds = std::chrono::duration<double>(Clock::now() - start).count();
}

double Algorithm::getElapsedSeconds() const
{
    return _elapsedSeconds;
}

std::vector<ash::Agent*> Algorithm::getPrioritizedAgents(std::vector<Agent>& agents) const
{
    std::vector<Agent*> sorted(agents.size());
    for (size_t i = 0; i < agents.size(); ++i)
    {
        sorted[i] = &agents[i];
    }
    updatePriorities(sorted);
    return sorted;
}

void Algorithm::updatePriorities(std::vector<Agent*>& agents) const
{
    static int count = 0;
    static constexpr Priority CELL_WEIGHT = 1'000'000;
    static constexpr Priority N_REMAINING_GOALS_WEIGHT = -2'000;
    static constexpr Priority GOAL_DISTANCE_WEIGHT = -1;
    for (auto* agent : agents)
    {
        agent->priority =
            _cellPriorityTable.getCellPriority(agent->currentPosition.locationIndex) * CELL_WEIGHT;
        if (auto errand = agent->getNextErrand())
        {
            agent->priority +=
                N_REMAINING_GOALS_WEIGHT * agent->currentTask->getNumberOfRemainingGoals();
            agent->priority += GOAL_DISTANCE_WEIGHT
                             * _heuristic.calculateHeuristic(agent->currentPosition, *errand);
        }
    }
    std::sort(agents.begin(),
              agents.end(),
              [](const Agent* agent1, const Agent* agent2)
              {
                  if (agent1->priority != agent2->priority)
                  {
                      return agent1->priority > agent2->priority;
                  }
                  return agent1->id < agent2->id;
              });
}

void Algorithm::updateAgents(std::vector<Agent>& agents) const
{
    for (auto& agent : agents)
    {
        if (!agent.currentPlan.empty())
        {
            ASH_TERMINATE_UNLESS(_neighborGenerator->generateNeighbor(agent.currentPosition,
                                                                      agent.currentPlan.back(),
                                                                      agent.currentPosition),
                                 "Cannot execute last action of plan");
        }
        agent.tryUpdateErrand();
    }
}
