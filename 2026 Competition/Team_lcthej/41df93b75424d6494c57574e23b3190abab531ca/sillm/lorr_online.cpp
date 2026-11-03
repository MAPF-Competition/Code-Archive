#include "lorr_online.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <memory>
#include <numeric>
#include <queue>
#include <stdexcept>
#include <unordered_map>
#include <unordered_set>

#include "model_backend.h"
#include "online_config.h"

namespace sillm {
namespace {

constexpr double kHugeCost = 1e12;
constexpr int kPlannerFallbackGuardMs = 5;

bool inFlight(const State& state)
{
    return state.counter.count > 0 && state.current_action != Action::NA;
}

std::size_t envSizeLocal(const char* name, std::size_t default_value)
{
    const char* raw = std::getenv(name);
    if (!raw || std::string(raw).empty()) return default_value;
    try { return static_cast<std::size_t>(std::stoull(raw)); }
    catch (...) { return default_value; }
}

bool onlineAllowedForEnv(const SharedEnvironment& env)
{
    if (envFlagEnabled("LORR_SILLM_FORCE", false)) return true;
    const std::size_t max_agents = envSizeLocal("LORR_SILLM_MAX_ONLINE_AGENTS", 256);
    const std::size_t max_cells = envSizeLocal("LORR_SILLM_MAX_ONLINE_CELLS", 100000);
    return static_cast<std::size_t>(std::max(0, env.num_of_agents)) <= max_agents && env.map.size() <= max_cells;
}

std::chrono::steady_clock::time_point deadlineFrom(const SharedEnvironment& env, int time_limit_ms, int guard_ms)
{
    const int effective = std::max(0, time_limit_ms - std::max(0, guard_ms));
    return env.plan_start_time + std::chrono::milliseconds(effective);
}

bool nearTimeout(const SharedEnvironment& env, int time_limit_ms, int guard_ms)
{
    return std::chrono::steady_clock::now() + std::chrono::milliseconds(std::max(0, guard_ms)) >=
           env.plan_start_time + std::chrono::milliseconds(std::max(0, time_limit_ms));
}

int nextLocForAction(const SharedEnvironment& env, const State& state, Action action)
{
    if (action != Action::FW) return state.location;
    static constexpr int kBad = -1;
    if (state.orientation < 0 || state.orientation > 3) return kBad;
    const int moves[4] = {1, env.cols, -1, -env.cols};
    const int next = state.location + moves[state.orientation];
    if (next < 0 || next >= static_cast<int>(env.map.size()) || env.map[next] != 0) return kBad;
    return next;
}

CardinalAction directionFromTo(const MapAdapter& map, int from, int to)
{
    for (CardinalAction a : {CardinalAction::East, CardinalAction::South, CardinalAction::West, CardinalAction::North})
        if (map.neighbor(from, a) == to) return a;
    return CardinalAction::Wait;
}

CardinalAction firstStepToward(const MapAdapter& map, const GuidanceField& field, int from)
{
    double best = field.at(from);
    CardinalAction best_action = CardinalAction::Wait;
    for (CardinalAction a : {CardinalAction::East, CardinalAction::South, CardinalAction::West, CardinalAction::North})
    {
        const int next = map.neighbor(from, a);
        if (next < 0) continue;
        const double d = field.at(next);
        if (std::isfinite(d) && (!std::isfinite(best) || d + 1e-9 < best))
        {
            best = d;
            best_action = a;
        }
    }
    return best_action;
}

double orientationPenalty(const MapAdapter& map, const State& state, const GuidanceField& field)
{
    const CardinalAction step = firstStepToward(map, field, state.location);
    if (step == CardinalAction::Wait) return 0.0;
    const int desired = cardinalToOrientation(step);
    const int current = (state.orientation % 4 + 4) % 4;
    const int cw = (desired - current + 4) % 4;
    const int ccw = (current - desired + 4) % 4;
    return static_cast<double>(std::min(cw, ccw));
}

std::vector<double> buildTraffic(const SharedEnvironment& env)
{
    std::vector<double> traffic(env.map.size(), 0.0);
    const std::vector<State>& states = !env.system_states.empty() ? env.system_states : env.curr_states;
    for (const State& s : states)
        if (s.location >= 0 && s.location < static_cast<int>(traffic.size())) traffic[s.location] += 1.0;
    for (int a = 0; a < static_cast<int>(env.staged_actions.size()) && a < static_cast<int>(states.size()); ++a)
    {
        State sim = states[a];
        for (Action action : env.staged_actions[a])
        {
            if (action == Action::FW)
            {
                const int loc = nextLocForAction(env, sim, action);
                if (loc >= 0 && loc < static_cast<int>(traffic.size()))
                {
                    traffic[loc] += 0.5;
                    sim.location = loc;
                }
            }
            else if (action == Action::CR) sim.orientation = (sim.orientation + 1) % 4;
            else if (action == Action::CCR) sim.orientation = (sim.orientation + 3) % 4;
        }
    }
    return traffic;
}

std::shared_ptr<GuidanceProvider> makeGuidanceProvider(const SharedEnvironment& env, const MapAdapter& map, const OnlineConfig& cfg, bool require_static)
{
    auto bd = std::make_shared<BackwardDijkstraGuidance>(map, cfg.guidance_cache_capacity);
    if (cfg.guidance_mode == GuidanceMode::BackwardDijkstra || cfg.guidance_mode == GuidanceMode::Fallback)
        return bd;

    if (cfg.guidance_mode == GuidanceMode::Static)
    {
        auto sg = std::make_shared<StaticGuidanceProvider>(map, bd, cfg.guidance_cache_capacity);
        if (!cfg.static_weights_path.empty())
        {
            std::string error;
            const std::string path = resolveAuxPath(env, cfg.static_weights_path);
            if (!sg->loadCellWeightsCsv(path, &error) && require_static)
                throw std::runtime_error("failed to load static SILLM guidance weights: " + error);
        }
        return sg;
    }

    std::shared_ptr<GuidanceProvider> fallback = bd;
    if (!cfg.static_weights_path.empty())
    {
        auto sg = std::make_shared<StaticGuidanceProvider>(map, bd, cfg.guidance_cache_capacity);
        std::string error;
        const std::string path = resolveAuxPath(env, cfg.static_weights_path);
        if (sg->loadCellWeightsCsv(path, &error)) fallback = sg;
        else if (require_static) throw std::runtime_error("failed to load static fallback guidance weights: " + error);
    }
    auto dg = std::make_shared<DynamicGuidanceProvider>(map, fallback, std::max<std::size_t>(1, cfg.guidance_cache_capacity / 2));
    dg->updateTraffic(buildTraffic(env));
    return dg;
}

std::vector<AgentLocalState> buildAgents(const SharedEnvironment& env)
{
    const std::vector<State>& states = !env.system_states.empty() ? env.system_states : env.curr_states;
    std::vector<AgentLocalState> agents;
    agents.reserve(states.size());
    for (int i = 0; i < static_cast<int>(states.size()); ++i)
    {
        const State& s = states[i];
        AgentLocalState a;
        a.agent_id = i;
        a.location = s.location;
        a.orientation = s.orientation;
        a.action_counter = s.counter.count;
        a.max_counter = std::max(1, s.counter.maxCount);
        a.delayed = s.delay.inDelay;
        a.delay_remaining = s.delay.inDelay ? std::max(1, s.delay.maxDelay) : 0;
        a.reserved_location = s.location;
        if (i < static_cast<int>(env.staged_actions.size()) && !env.staged_actions[i].empty())
        {
            const Action front = env.staged_actions[i].front();
            if (front == Action::FW) a.reserved_location = nextLocForAction(env, s, front);
        }
        if (i < static_cast<int>(env.goal_locations.size()) && !env.goal_locations[i].empty())
            a.target = env.goal_locations[i].front().first;
        else
            a.target = s.location;
        agents.push_back(a);
    }
    return agents;
}

std::vector<double> buildPriorities(const SharedEnvironment& env)
{
    std::vector<double> priorities(env.num_of_agents, 0.0);
    for (int a = 0; a < env.num_of_agents; ++a)
    {
        double p = 0.0;
        if (a < static_cast<int>(env.curr_task_schedule.size()) && env.curr_task_schedule[a] >= 0)
        {
            auto it = env.task_pool.find(env.curr_task_schedule[a]);
            if (it != env.task_pool.end()) p += 1000.0 + std::max(0, env.curr_timestep - it->second.t_revealed);
        }
        if (a < static_cast<int>(env.system_states.size()))
        {
            p += env.system_states[a].counter.count * 0.01;
            if (env.system_states[a].delay.inDelay) p -= 100.0;
        }
        priorities[a] = p;
    }
    return priorities;
}

struct PlannerState {
    bool initialized = false;
    OnlineConfig cfg;
    MapAdapter map;
    std::shared_ptr<SillmRuntime> runtime;
    std::shared_ptr<GuidanceProvider> guidance;
    std::string last_error;
};

std::unordered_map<const SharedEnvironment*, std::unique_ptr<PlannerState>> planners;

PlannerState& plannerState(SharedEnvironment* env)
{
    auto& ptr = planners[env];
    if (!ptr) ptr = std::make_unique<PlannerState>();
    return *ptr;
}

struct ExecutorState {
    bool initialized = false;
    std::vector<int> previous_locations;
    std::unordered_map<int, std::deque<int>> location_order;
    std::vector<State> predicted_states;
};

std::unordered_map<const SharedEnvironment*, std::unique_ptr<ExecutorState>> executors;

ExecutorState& executorState(SharedEnvironment* env)
{
    auto& ptr = executors[env];
    if (!ptr) ptr = std::make_unique<ExecutorState>();
    return *ptr;
}

bool validTaskObject(const SharedEnvironment& env, const Task& task)
{
    return task.t_revealed >= 0 && task.t_revealed <= env.curr_timestep && task.t_completed < 0 &&
           task.idx_next_loc == 0 && task.idx_next_loc < static_cast<int>(task.locations.size());
}

bool taskAlreadyScheduled(int tid, const std::vector<int>& schedule_prefix)
{
    return std::find(schedule_prefix.begin(), schedule_prefix.end(), tid) != schedule_prefix.end();
}

std::vector<int> freeAgents(const SharedEnvironment& env, const std::vector<int>& current)
{
    std::vector<int> free;
    const auto consider = [&](int a) {
        if (a < 0 || a >= env.num_of_agents) return;
        if (a >= static_cast<int>(current.size()) || current[a] == -1) free.push_back(a);
    };
    if (!env.new_freeagents.empty())
        for (int a : env.new_freeagents) consider(a);
    else
        for (int a = 0; a < env.num_of_agents; ++a) consider(a);
    std::sort(free.begin(), free.end());
    free.erase(std::unique(free.begin(), free.end()), free.end());
    return free;
}

std::vector<int> candidateTasks(const SharedEnvironment& env, const std::vector<int>& schedule)
{
    std::vector<int> candidates;
    std::unordered_set<int> seen;
    const auto consider = [&](int tid) {
        if (seen.count(tid)) return;
        auto it = env.task_pool.find(tid);
        if (it == env.task_pool.end()) return;
        if (!validTaskObject(env, it->second)) return;
        if (it->second.agent_assigned != -1) return;
        if (taskAlreadyScheduled(tid, schedule)) return;
        seen.insert(tid);
        candidates.push_back(tid);
    };
    for (int tid : env.new_tasks) consider(tid);
    for (const auto& kv : env.task_pool) consider(kv.first);
    std::sort(candidates.begin(), candidates.end());
    return candidates;
}

double guidanceDistanceBetween(GuidanceProvider& provider, int from, int target, const std::vector<double>* traffic, std::size_t budget)
{
    GuidanceField field = provider.getGuidance(target, traffic, budget);
    const double d = field.at(from);
    return std::isfinite(d) ? d : kHugeCost;
}

double scheduleCost(const SharedEnvironment& env,
                    const MapAdapter& map,
                    GuidanceProvider& provider,
                    const std::vector<double>& traffic,
                    int agent,
                    const Task& task,
                    const OnlineConfig& cfg)
{
    const std::vector<State>& states = !env.system_states.empty() ? env.system_states : env.curr_states;
    if (agent < 0 || agent >= static_cast<int>(states.size())) return kHugeCost;
    if (task.idx_next_loc >= static_cast<int>(task.locations.size())) return kHugeCost;

    const int first = task.locations[task.idx_next_loc];
    GuidanceField first_field = provider.getGuidance(first, &traffic, cfg.dynamic_expansion_budget);
    double cost = first_field.at(states[agent].location);
    if (!std::isfinite(cost)) cost = kHugeCost / 2.0;

    for (int i = task.idx_next_loc; i + 1 < static_cast<int>(task.locations.size()); ++i)
        cost += guidanceDistanceBetween(provider, task.locations[i], task.locations[i + 1], &traffic, cfg.dynamic_expansion_budget);

    const double congestion = (first >= 0 && first < static_cast<int>(traffic.size())) ? traffic[first] : 0.0;
    cost += 2.0 * congestion;
    cost += 0.25 * orientationPenalty(map, states[agent], first_field);
    if (states[agent].delay.inDelay) cost += 100.0;
    if (states[agent].counter.count > 0) cost += static_cast<double>(states[agent].counter.count) / std::max(1, states[agent].counter.maxCount);
    return cost;
}

void preserveCurrentAssignments(const SharedEnvironment& env, std::vector<int>& proposed)
{
    proposed.assign(env.num_of_agents, -1);
    for (int a = 0; a < env.num_of_agents; ++a)
    {
        int tid = -1;
        if (a < static_cast<int>(env.curr_task_schedule.size())) tid = env.curr_task_schedule[a];
        if (tid < 0) continue;
        auto it = env.task_pool.find(tid);
        if (it == env.task_pool.end()) continue;
        const Task& task = it->second;
        if (task.t_completed >= 0 || task.idx_next_loc >= static_cast<int>(task.locations.size())) continue;
        if (task.agent_assigned != -1 && task.agent_assigned != a) continue;
        proposed[a] = tid;
    }
}

bool passableActionTarget(const SharedEnvironment& env, const State& s, Action action)
{
    if (action != Action::FW) return true;
    const int next = nextLocForAction(env, s, action);
    return next >= 0;
}

void rebuildLocationOrder(const SharedEnvironment& env, ExecutorState& st, const std::vector<std::vector<Action>>& staged_actions)
{
    st.location_order.clear();
    const std::vector<State>& states = !env.system_states.empty() ? env.system_states : env.curr_states;
    for (int a = 0; a < static_cast<int>(states.size()); ++a)
    {
        State sim = states[a];
        st.location_order[sim.location].push_back(a);
        if (a >= static_cast<int>(staged_actions.size())) continue;
        for (Action action : staged_actions[a])
        {
            if (action == Action::FW)
            {
                const int next = nextLocForAction(env, sim, action);
                if (next >= 0)
                {
                    sim.location = next;
                    st.location_order[next].push_back(a);
                }
            }
            else if (action == Action::CR) sim.orientation = (sim.orientation + 1) % 4;
            else if (action == Action::CCR) sim.orientation = (sim.orientation + 3) % 4;
        }
    }
    st.predicted_states = states;
    st.previous_locations.resize(states.size());
    for (int a = 0; a < static_cast<int>(states.size()); ++a) st.previous_locations[a] = states[a].location;
}

void updateLocationOrderFromActual(const SharedEnvironment& env, ExecutorState& st)
{
    const std::vector<State>& states = env.system_states;
    if (st.previous_locations.size() != states.size())
    {
        st.previous_locations.resize(states.size(), -1);
        for (int a = 0; a < static_cast<int>(states.size()); ++a) st.previous_locations[a] = states[a].location;
        return;
    }
    for (int a = 0; a < static_cast<int>(states.size()); ++a)
    {
        const int prev = st.previous_locations[a];
        const int curr = states[a].location;
        if (prev != curr)
        {
            auto it = st.location_order.find(prev);
            if (it != st.location_order.end() && !it->second.empty() && it->second.front() == a)
                it->second.pop_front();
            st.previous_locations[a] = curr;
        }
    }
}

bool frontIsAgent(const std::unordered_map<int, std::deque<int>>& order, int loc, int agent)
{
    auto it = order.find(loc);
    if (it == order.end() || it->second.empty()) return true;
    return it->second.front() == agent;
}

bool safeLocalGo(const SharedEnvironment& env,
                 const std::vector<ExecutionCommand>& partial,
                 int agent,
                 Action action,
                 int target)
{
    if (action != Action::FW) return true;
    const State& s = env.system_states[agent];
    if (target < 0) return false;
    for (int other = 0; other < static_cast<int>(env.system_states.size()); ++other)
    {
        if (other == agent) continue;
        const State& os = env.system_states[other];
        Action other_action = Action::W;
        if (other < static_cast<int>(env.staged_actions.size()) && !env.staged_actions[other].empty())
            other_action = env.staged_actions[other].front();
        const bool other_go = other < static_cast<int>(partial.size()) && partial[other] == ExecutionCommand::GO;
        const int other_target = other_go ? nextLocForAction(env, os, other_action) : os.location;
        if (other_go && other_action == Action::FW && other_target == target) return false;
        if (os.location == target && !(other_go && other_action == Action::FW && other_target != os.location)) return false;
        if (other_go && other_action == Action::FW && other_target == s.location && os.location == target) return false;
    }
    return true;
}

} // namespace

bool onlineEnabled()
{
    return envFlagEnabled("LORR_SILLM_ENABLE", false) &&
           !envFlagEnabled("LORR_SILLM_DISABLE", false);
}

bool onlinePlannerInitialize(SharedEnvironment* env, int)
{
    if (!env || !onlineEnabled() || !onlineAllowedForEnv(*env)) return false;
    PlannerState& st = plannerState(env);
    st.cfg = loadOnlineConfig(*env);
    st.map = MapAdapter(*env);
    st.guidance = makeGuidanceProvider(*env, st.map, st.cfg, st.cfg.require_model);
    RuntimeOptions options;
    options.observation_mode = st.cfg.observation_mode;
    options.observation_radius = st.cfg.observation_radius;
    options.guidance_cache_capacity = st.cfg.guidance_cache_capacity;
    options.dynamic_expansion_budget = st.cfg.dynamic_expansion_budget;
    options.timeout_guard = std::chrono::milliseconds(st.cfg.timeout_guard_ms);
    ModelLoadResult model = makeOnlinePolicy(*env, st.cfg);
    if (!model.message.empty()) std::cerr << "[SILLM] " << model.message << std::endl;
    st.runtime = std::make_shared<SillmRuntime>(st.guidance, model.policy, options);
    st.initialized = true;
    return true;
}

bool onlinePlan(SharedEnvironment* env, int time_limit, Plan& plan)
{
    if (!env || !onlineEnabled() || !onlineAllowedForEnv(*env)) return false;
    if (nearTimeout(*env, time_limit, kPlannerFallbackGuardMs))
    {
        plan.actions.assign(env->num_of_agents, std::vector<Action>{Action::W});
        return true;
    }
    PlannerState& st = plannerState(env);
    if (!st.initialized && !onlinePlannerInitialize(env, time_limit)) return false;
    if (!st.runtime) return false;

    RuntimeInput input;
    input.map = st.map;
    input.agents = buildAgents(*env);
    input.traffic = buildTraffic(*env);
    input.priorities = buildPriorities(*env);
    input.deadline = deadlineFrom(*env, time_limit, st.cfg.timeout_guard_ms);

    RuntimeOutput out = st.runtime->plan(input);
    plan.actions.assign(env->num_of_agents, std::vector<Action>{Action::W});
    const std::vector<State>& states = !env->system_states.empty() ? env->system_states : env->curr_states;
    for (int a = 0; a < env->num_of_agents && a < static_cast<int>(out.lorr_actions.size()); ++a)
    {
        Action action = out.lorr_actions[a];
        const bool executor_owns_action = a < static_cast<int>(states.size()) && inFlight(states[a]);
        const bool delayed = a < static_cast<int>(states.size()) && states[a].delay.inDelay;
        if (executor_owns_action || delayed)
            action = Action::W;
        if (a < static_cast<int>(states.size()) && !passableActionTarget(*env, states[a], action))
            action = Action::W;
        plan.actions[a].assign(std::max(1, st.cfg.horizon), Action::W);
        plan.actions[a][0] = action;
    }
    return true;
}

bool onlineSchedulerInitialize(SharedEnvironment* env, int) { return env && onlineEnabled() && onlineAllowedForEnv(*env); }

bool onlineSchedule(SharedEnvironment* env, int time_limit, std::vector<int>& proposed_schedule)
{
    if (!env || !onlineEnabled() || !onlineAllowedForEnv(*env)) return false;
    if (nearTimeout(*env, time_limit, kPlannerFallbackGuardMs)) return false;
    OnlineConfig cfg = loadOnlineConfig(*env);
    MapAdapter map(*env);
    auto provider = makeGuidanceProvider(*env, map, cfg, false);
    std::vector<double> traffic = buildTraffic(*env);

    preserveCurrentAssignments(*env, proposed_schedule);
    const std::vector<int> free = freeAgents(*env, proposed_schedule);
    const std::vector<int> tasks = candidateTasks(*env, proposed_schedule);

    struct Candidate { double cost; int agent; int task; };
    std::vector<Candidate> all;
    for (int a : free)
    {
        for (int tid : tasks)
        {
            if (nearTimeout(*env, time_limit, kPlannerFallbackGuardMs)) return false;
            auto it = env->task_pool.find(tid);
            if (it == env->task_pool.end()) continue;
            all.push_back({scheduleCost(*env, map, *provider, traffic, a, it->second, cfg), a, tid});
        }
    }
    std::stable_sort(all.begin(), all.end(), [](const Candidate& x, const Candidate& y) {
        if (std::fabs(x.cost - y.cost) > 1e-9) return x.cost < y.cost;
        if (x.agent != y.agent) return x.agent < y.agent;
        return x.task < y.task;
    });

    std::vector<char> used_agent(env->num_of_agents, 0);
    std::unordered_set<int> used_task;
    for (int t : proposed_schedule) if (t >= 0) used_task.insert(t);
    for (const Candidate& c : all)
    {
        if (c.agent < 0 || c.agent >= env->num_of_agents || used_agent[c.agent]) continue;
        if (proposed_schedule[c.agent] != -1) continue;
        if (used_task.count(c.task)) continue;
        if (!isValidNewTaskForSchedule(*env, c.task, proposed_schedule)) continue;
        proposed_schedule[c.agent] = c.task;
        used_agent[c.agent] = 1;
        used_task.insert(c.task);
    }
    return true;
}

bool onlineExecutorInitialize(SharedEnvironment* env, int)
{
    if (!env || !onlineEnabled() || !onlineAllowedForEnv(*env)) return false;
    ExecutorState& st = executorState(env);
    st.initialized = true;
    st.predicted_states = env->system_states;
    st.previous_locations.resize(env->num_of_agents, -1);
    for (int a = 0; a < env->num_of_agents && a < static_cast<int>(env->system_states.size()); ++a)
        st.previous_locations[a] = env->system_states[a].location;
    return true;
}

bool onlineProcessNewPlan(SharedEnvironment* env, int, Plan& plan, std::vector<std::vector<Action>>& staged_actions, std::vector<State>& predicted_states)
{
    if (!env || !onlineEnabled() || !onlineAllowedForEnv(*env)) return false;
    ExecutorState& st = executorState(env);
    if (!st.initialized && !onlineExecutorInitialize(env, 0)) return false;
    if (staged_actions.size() != static_cast<std::size_t>(env->num_of_agents)) staged_actions.resize(env->num_of_agents);
    for (int a = 0; a < env->num_of_agents; ++a)
    {
        if (a >= static_cast<int>(plan.actions.size())) continue;
        for (Action action : plan.actions[a])
        {
            if (action == Action::NA || action == Action::W) continue;
            staged_actions[a].push_back(action);
        }
    }
    rebuildLocationOrder(*env, st, staged_actions);
    predicted_states = st.predicted_states;
    return true;
}

bool onlineNextCommand(SharedEnvironment* env, int, std::vector<ExecutionCommand>& agent_command)
{
    if (!env || !onlineEnabled() || !onlineAllowedForEnv(*env)) return false;
    ExecutorState& st = executorState(env);
    if (!st.initialized && !onlineExecutorInitialize(env, 0)) return false;
    agent_command.assign(env->num_of_agents, ExecutionCommand::STOP);
    updateLocationOrderFromActual(*env, st);

    for (int a = 0; a < env->num_of_agents; ++a)
    {
        if (a >= static_cast<int>(env->system_states.size())) continue;
        const State& s = env->system_states[a];
        if (s.delay.inDelay) { agent_command[a] = ExecutionCommand::STOP; continue; }
        if (a >= static_cast<int>(env->staged_actions.size()) || env->staged_actions[a].empty())
        {
            agent_command[a] = ExecutionCommand::STOP;
            continue;
        }
        const Action action = inFlight(s) ? s.current_action : env->staged_actions[a].front();
        if (!passableActionTarget(*env, s, action))
        {
            agent_command[a] = ExecutionCommand::STOP;
            continue;
        }
        if (inFlight(s))
        {
            agent_command[a] = ExecutionCommand::GO;
            continue;
        }
        if (!frontIsAgent(st.location_order, s.location, a))
        {
            agent_command[a] = ExecutionCommand::STOP;
            continue;
        }
        if (action == Action::FW)
        {
            const int target = nextLocForAction(*env, s, action);
            if (!frontIsAgent(st.location_order, target, a) || !safeLocalGo(*env, agent_command, a, action, target))
            {
                agent_command[a] = ExecutionCommand::STOP;
                continue;
            }
        }
        agent_command[a] = ExecutionCommand::GO;
    }
    return true;
}

bool isValidNewTaskForSchedule(const SharedEnvironment& env, int tid, const std::vector<int>& schedule_prefix)
{
    auto it = env.task_pool.find(tid);
    if (it == env.task_pool.end()) return false;
    const Task& task = it->second;
    if (!validTaskObject(env, task)) return false;
    if (task.agent_assigned != -1) return false;
    if (taskAlreadyScheduled(tid, schedule_prefix)) return false;
    return true;
}

double guidanceTaskCostForTest(const SharedEnvironment& env, int agent, int task_id, GuidanceMode mode)
{
    OnlineConfig cfg;
    cfg.enabled = true;
    cfg.guidance_mode = mode;
    MapAdapter map(env);
    auto provider = makeGuidanceProvider(env, map, cfg, false);
    auto it = env.task_pool.find(task_id);
    if (it == env.task_pool.end()) return kHugeCost;
    return scheduleCost(env, map, *provider, buildTraffic(env), agent, it->second, cfg);
}

} // namespace sillm
