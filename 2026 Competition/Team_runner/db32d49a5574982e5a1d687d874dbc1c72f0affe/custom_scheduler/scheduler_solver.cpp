#include "scheduler_solver.h"

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <limits>
#include <queue>
#include <unordered_map>
#include <unordered_set>

#include "default_planner/Types.h"
#include "default_planner/heuristics.h"
#include "default_planner/utils.h"
#include "settings.h"

namespace CustomScheduler {
namespace {

constexpr uint64_t kLargeCost = static_cast<uint64_t>(std::numeric_limits<int>::max() / 4);

TimePoint now()
{
    return std::chrono::steady_clock::now();
}

int move_delta(const SharedEnvironment* env, int orientation)
{
    if (orientation == 0)
    {
        return 1;
    }
    if (orientation == 1)
    {
        return env->cols;
    }
    if (orientation == 2)
    {
        return -1;
    }
    return -env->cols;
}

uint64_t clamp_distance(int distance)
{
    if (distance >= MAX_TIMESTEP)
    {
        return kLargeCost;
    }
    if (distance < 0)
    {
        return 0;
    }
    return static_cast<uint64_t>(distance);
}

uint64_t action_duration(Action action, int max_counter)
{
    if (action == Action::NA)
    {
        return 0;
    }
    if (action == Action::W)
    {
        return 1;
    }
    return static_cast<uint64_t>(std::max(1, max_counter));
}

uint64_t front_remaining_ticks(const SharedEnvironment* env, uint32_t agent_id, Action front_action)
{
    if (front_action == Action::NA)
    {
        return 0;
    }
    if (front_action == Action::W)
    {
        return 1;
    }
    if (agent_id >= env->system_states.size())
    {
        return action_duration(front_action, env->max_counter);
    }

    const State& state = env->system_states[agent_id];
    if (state.current_action == front_action && state.current_action != Action::NA && state.counter.count > 0)
    {
        const int max_count = std::max(1, state.counter.maxCount);
        const int remaining = max_count - state.counter.count;
        if (remaining > 0)
        {
            return static_cast<uint64_t>(remaining);
        }
    }
    return action_duration(front_action, env->max_counter);
}

uint64_t remaining_prefix_ticks(const SharedEnvironment* env, uint32_t agent_id)
{
    if (agent_id >= env->staged_actions.size())
    {
        return 0;
    }

    const auto& staged = env->staged_actions[agent_id];
    if (staged.empty())
    {
        return 0;
    }

    uint64_t total = front_remaining_ticks(env, agent_id, staged.front());
    for (size_t i = 1; i < staged.size(); ++i)
    {
        total += action_duration(staged[i], env->max_counter);
    }
    return total;
}

int turn_distance(int current_orientation, int target_orientation)
{
    const int clockwise = (target_orientation - current_orientation + 4) % 4;
    const int counter_clockwise = (current_orientation - target_orientation + 4) % 4;
    return std::min(clockwise, counter_clockwise);
}

uint64_t initial_turn_lb(SharedEnvironment* env, const State& state, int target_location)
{
    if (state.location < 0 || target_location < 0 || state.location == target_location)
    {
        return 0;
    }

    const int current_distance = DefaultPlanner::get_h(env, state.location, target_location);
    if (current_distance <= 0 || current_distance >= MAX_TIMESTEP)
    {
        return 0;
    }

    int best_turns = 3;
    bool found_progress = false;
    for (int direction = 0; direction < 4; ++direction)
    {
        const int next_location = state.location + move_delta(env, direction);
        if (!DefaultPlanner::validateMove(state.location, next_location, env))
        {
            continue;
        }

        const int next_distance = DefaultPlanner::get_h(env, next_location, target_location);
        if (next_distance == current_distance - 1)
        {
            best_turns = std::min(best_turns, turn_distance(state.orientation, direction));
            found_progress = true;
        }
    }
    return found_progress ? static_cast<uint64_t>(best_turns) : 0;
}

uint64_t task_internal_actions(SharedEnvironment* env, const Task& task)
{
    if (task.locations.empty())
    {
        return 0;
    }

    uint64_t total = 0;
    for (size_t i = 0; i + 1 < task.locations.size(); ++i)
    {
        total += clamp_distance(DefaultPlanner::get_h(env, task.locations[i], task.locations[i + 1]));
        if (total >= kLargeCost)
        {
            return kLargeCost;
        }
    }
    return total;
}

double clamp_feedback_score(double value)
{
    return std::clamp(value, 0.0, FEEDBACK_SCORE_MAX);
}

double decay_feedback_score(double value, double factor)
{
    return clamp_feedback_score(value * factor);
}

double normalize_prefix_pressure(uint64_t prefix_ticks, int max_counter)
{
    const double normalizer = static_cast<double>(std::max(1, max_counter));
    return clamp_feedback_score(static_cast<double>(prefix_ticks) / normalizer);
}

bool has_physical_progress(const State& previous, const State& current)
{
    return previous.location != current.location ||
           previous.orientation != current.orientation ||
           previous.counter.count != current.counter.count ||
           previous.current_action != current.current_action;
}

} // namespace

void SchedulerSolver::update()
{
    if (env == nullptr)
    {
        desires.clear();
        free_robots.clear();
        free_tasks.clear();
        dp.clear();
        assignment_instability_basis.clear();
        round_min_assignment_instability = 0.0;
        feedback_snapshots.clear();
        reassignment_guardrail_snapshots.clear();
        reassignment_cooldown_ticks.clear();
        unopened_task_incumbents.clear();
        previous_unopened_task_incumbents.clear();
        unopened_task_incumbent_start_ticks.clear();
        previous_system_states.clear();
        previous_prefix_ticks.clear();
        last_system_timestep = -1;
        return;
    }

    const int num_agents = std::max(0, env->num_of_agents);
    desires.assign(num_agents, -1);
    dp.assign(num_agents, {});
    prefix_ticks.assign(num_agents, 0);
    assignment_instability_basis.assign(num_agents, 0.0);
    round_min_assignment_instability = 0.0;
    free_robots.clear();
    free_tasks.clear();
    if (feedback_snapshots.size() != static_cast<size_t>(num_agents))
    {
        feedback_snapshots.assign(num_agents, AgentFeedbackSnapshot{});
    }
    if (reassignment_guardrail_snapshots.size() != static_cast<size_t>(num_agents))
    {
        reassignment_guardrail_snapshots.resize(num_agents);
    }
    if (reassignment_cooldown_ticks.size() != static_cast<size_t>(num_agents))
    {
        reassignment_cooldown_ticks.resize(num_agents, 0);
    }
    if (previous_system_states.size() != static_cast<size_t>(num_agents))
    {
        previous_system_states.assign(num_agents, State());
        previous_prefix_ticks.assign(num_agents, 0);
        last_system_timestep = -1;
    }

    int max_task_id = -1;
    for (const auto& [task_id, task] : env->task_pool)
    {
        (void)task;
        max_task_id = std::max(max_task_id, task_id);
    }

    task_to_robot.assign(max_task_id + 1, -1);
    task_metric.assign(max_task_id + 1, kLargeCost);
    task_target.assign(max_task_id + 1, -1);
    unopened_task_incumbents.assign(max_task_id + 1, -1);
    unopened_task_incumbent_start_ticks.assign(max_task_id + 1, kLargeCost);
    if (previous_unopened_task_incumbents.size() < unopened_task_incumbents.size())
    {
        previous_unopened_task_incumbents.resize(unopened_task_incumbents.size(), -1);
    }

    for (const auto& [task_id, task] : env->task_pool)
    {
        if (task_id < 0 || task_id >= static_cast<int>(task_metric.size()))
        {
            continue;
        }
        task_metric[task_id] = task_internal_actions(env, task);
        task_target[task_id] = task.locations.empty() ? -1 : task.locations.front();
    }

    for (int robot_id = 0; robot_id < num_agents; ++robot_id)
    {
        prefix_ticks[robot_id] = remaining_prefix_ticks(env, robot_id);
    }

    std::vector<bool> is_new_freeagent(num_agents, false);
    for (int agent_id : env->new_freeagents)
    {
        if (agent_id >= 0 && agent_id < num_agents)
        {
            is_new_freeagent[agent_id] = true;
        }
    }

    const bool has_prior_snapshot = last_system_timestep >= 0;
    const int delta_ticks = has_prior_snapshot ? std::max(0, env->system_timestep - last_system_timestep) : 0;

    if (delta_ticks > 0)
    {
        for (uint32_t& cooldown_ticks : reassignment_cooldown_ticks)
        {
            cooldown_ticks -= std::min<uint32_t>(cooldown_ticks, static_cast<uint32_t>(delta_ticks));
        }
    }

    for (int robot_id = 0; robot_id < num_agents; ++robot_id)
    {
        AgentFeedbackSnapshot& snapshot = feedback_snapshots[robot_id];
        const State& current_state =
            robot_id < static_cast<int>(env->system_states.size()) ? env->system_states[robot_id] : State();
        const State& previous_state = previous_system_states[robot_id];
        const uint64_t current_prefix_ticks = prefix_ticks[robot_id];
        const bool has_pending_prefix =
            current_prefix_ticks > 0 || previous_prefix_ticks[robot_id] > 0 || current_state.current_action != Action::NA;
        const bool active_delay = current_state.delay.inDelay;
        const bool progressed = has_prior_snapshot && has_physical_progress(previous_state, current_state);

        snapshot.prefix_pressure_score = normalize_prefix_pressure(current_prefix_ticks, env->max_counter);

        if (is_new_freeagent[robot_id])
        {
            snapshot.cooldown_ticks = 0;
            snapshot.recent_stop_score =
                decay_feedback_score(snapshot.recent_stop_score, FEEDBACK_ACCELERATED_DECAY);
            snapshot.delay_score =
                decay_feedback_score(snapshot.delay_score, FEEDBACK_ACCELERATED_DECAY);
            snapshot.blockage_proxy =
                decay_feedback_score(snapshot.blockage_proxy, FEEDBACK_ACCELERATED_DECAY);
            snapshot.instability_score =
                decay_feedback_score(snapshot.instability_score, FEEDBACK_ACCELERATED_DECAY);
        }

        if (delta_ticks > 0)
        {
            if (active_delay)
            {
                snapshot.delay_score = clamp_feedback_score(
                    snapshot.delay_score + FEEDBACK_DELAY_INCREMENT * static_cast<double>(delta_ticks));
            }
            else
            {
                snapshot.delay_score = decay_feedback_score(snapshot.delay_score, FEEDBACK_STANDARD_DECAY);
            }

            if (has_pending_prefix && !active_delay && !progressed)
            {
                snapshot.recent_stop_score = clamp_feedback_score(
                    snapshot.recent_stop_score + FEEDBACK_STOP_INCREMENT * static_cast<double>(delta_ticks));
                snapshot.cooldown_ticks = std::min<uint32_t>(
                    FEEDBACK_COOLDOWN_MAX,
                    snapshot.cooldown_ticks + static_cast<uint32_t>(delta_ticks));
            }
            else
            {
                snapshot.recent_stop_score =
                    decay_feedback_score(snapshot.recent_stop_score, FEEDBACK_STANDARD_DECAY);
                if (snapshot.cooldown_ticks > 0)
                {
                    snapshot.cooldown_ticks -= std::min<uint32_t>(
                        snapshot.cooldown_ticks,
                        static_cast<uint32_t>(delta_ticks));
                }
            }
        }
        else if (has_prior_snapshot && progressed)
        {
            snapshot.recent_stop_score =
                decay_feedback_score(snapshot.recent_stop_score, FEEDBACK_STANDARD_DECAY);
        }
        else if (!has_prior_snapshot && active_delay)
        {
            snapshot.delay_score = clamp_feedback_score(FEEDBACK_DELAY_INCREMENT);
        }

        snapshot.blockage_proxy = clamp_feedback_score(
            snapshot.recent_stop_score * FEEDBACK_STOP_WEIGHT +
            snapshot.delay_score * FEEDBACK_DELAY_WEIGHT +
            snapshot.prefix_pressure_score * FEEDBACK_PREFIX_WEIGHT);
        snapshot.instability_score = clamp_feedback_score(
            snapshot.blockage_proxy +
            static_cast<double>(snapshot.cooldown_ticks) * FEEDBACK_INSTABILITY_COOLDOWN_WEIGHT);

        previous_system_states[robot_id] = current_state;
        previous_prefix_ticks[robot_id] = current_prefix_ticks;
    }
    last_system_timestep = env->system_timestep;

    std::unordered_set<int> assigned_task_ids;
    assigned_task_ids.reserve(num_agents);
    std::vector<int> current_unopened_task_by_robot(num_agents, -1);

    for (int robot_id = 0; robot_id < num_agents; ++robot_id)
    {
        const int current_task =
            robot_id < static_cast<int>(env->curr_task_schedule.size()) ? env->curr_task_schedule[robot_id] : -1;
        const auto task_it = env->task_pool.find(current_task);
        if (task_it != env->task_pool.end() &&
            (task_it->second.idx_next_loc > 0 || get_ablation_mode() == AblationMode::BASELINE))
        {
            desires[robot_id] = current_task;
            task_to_robot[current_task] = robot_id;
            assigned_task_ids.insert(current_task);
            continue;
        }
        if (task_it != env->task_pool.end() &&
            current_task >= 0 &&
            current_task < static_cast<int>(unopened_task_incumbents.size()))
        {
            unopened_task_incumbents[current_task] = robot_id;
            unopened_task_incumbent_start_ticks[current_task] =
                get_start_phase_ticks(static_cast<uint32_t>(robot_id), static_cast<uint32_t>(current_task));
            current_unopened_task_by_robot[robot_id] = current_task;
        }
        free_robots.push_back(static_cast<uint32_t>(robot_id));
    }

    for (size_t task_id = 0; task_id < unopened_task_incumbents.size(); ++task_id)
    {
        const int previous_incumbent =
            task_id < previous_unopened_task_incumbents.size() ? previous_unopened_task_incumbents[task_id] : -1;
        const int current_incumbent = unopened_task_incumbents[task_id];
        if (previous_incumbent >= 0 &&
            current_incumbent >= 0 &&
            previous_incumbent != current_incumbent &&
            current_incumbent < static_cast<int>(reassignment_cooldown_ticks.size()))
        {
            reassignment_cooldown_ticks[current_incumbent] = std::max<uint32_t>(
                reassignment_cooldown_ticks[current_incumbent],
                REASSIGNMENT_SHORT_COOLDOWN_TICKS);
            reassignment_guardrail_snapshots[current_incumbent].reassignment_count += 1;
        }
    }

    bool has_free_robot = false;
    round_min_assignment_instability = FEEDBACK_SCORE_MAX;
    for (int robot_id = 0; robot_id < num_agents; ++robot_id)
    {
        const AgentFeedbackSnapshot& snapshot = feedback_snapshots[robot_id];
        assignment_instability_basis[robot_id] = clamp_feedback_score(
            snapshot.instability_score -
            snapshot.prefix_pressure_score * ASSIGNMENT_PREFIX_DEBIAS_WEIGHT);
    }
    for (uint32_t robot_id : free_robots)
    {
        if (robot_id >= assignment_instability_basis.size())
        {
            continue;
        }
        round_min_assignment_instability = std::min(
            round_min_assignment_instability,
            assignment_instability_basis[robot_id]);
        has_free_robot = true;
    }
    if (!has_free_robot)
    {
        round_min_assignment_instability = 0.0;
    }

    for (const auto& [task_id, task] : env->task_pool)
    {
        if (assigned_task_ids.count(task_id) > 0)
        {
            continue;
        }

        free_tasks.push_back(static_cast<uint32_t>(task_id));
    }

    for (int robot_id = 0; robot_id < num_agents; ++robot_id)
    {
        ReassignmentGuardrailSnapshot& snapshot = reassignment_guardrail_snapshots[robot_id];
        snapshot.incumbent_task_id = current_unopened_task_by_robot[robot_id];
        snapshot.cooldown_ticks =
            robot_id < static_cast<int>(reassignment_cooldown_ticks.size()) ? reassignment_cooldown_ticks[robot_id] : 0;
    }

    previous_unopened_task_incumbents = unopened_task_incumbents;
}

uint64_t SchedulerSolver::get_start_phase_ticks(uint32_t robot_id, uint32_t task_id) const
{
    if (env == nullptr)
    {
        return kLargeCost;
    }
    if (robot_id >= static_cast<uint32_t>(env->curr_states.size()) ||
        robot_id >= static_cast<uint32_t>(prefix_ticks.size()) ||
        task_id >= static_cast<uint32_t>(task_target.size()))
    {
        return kLargeCost;
    }

    const int target_location = task_target[task_id];
    if (target_location < 0)
    {
        return kLargeCost;
    }

    SharedEnvironment* mutable_env = env;
    const State& planning_state = env->curr_states[robot_id];
    const uint64_t cell_distance = clamp_distance(DefaultPlanner::get_h(mutable_env, planning_state.location, target_location));
    if (cell_distance >= kLargeCost)
    {
        return kLargeCost;
    }

    const uint64_t approach_actions = cell_distance + initial_turn_lb(mutable_env, planning_state, target_location);
    return prefix_ticks[robot_id] + approach_actions * static_cast<uint64_t>(std::max(1, env->max_counter));
}

uint64_t SchedulerSolver::get_dist(uint32_t robot_id, uint32_t task_id) const
{
    if (env == nullptr)
    {
        return kLargeCost;
    }
    if (task_id >= static_cast<uint32_t>(task_metric.size()))
    {
        return kLargeCost;
    }

    const uint64_t start_phase_ticks = get_start_phase_ticks(robot_id, task_id);
    if (start_phase_ticks >= kLargeCost)
    {
        return kLargeCost;
    }
    const uint64_t task_phase_ticks =
        task_metric[task_id] * static_cast<uint64_t>(std::max(1, env->max_counter));
    const uint64_t base_cost =
        APPROACH_WEIGHT * start_phase_ticks + TASK_LENGTH_WEIGHT * task_phase_ticks;

    const AblationMode ablation_mode = get_ablation_mode();
    if (ablation_mode == AblationMode::BASELINE || robot_id >= assignment_instability_basis.size())
    {
        return base_cost;
    }

    const double relative_instability = std::max(
        0.0,
        assignment_instability_basis[robot_id] - round_min_assignment_instability);
    const double disturbance_surcharge_ticks = std::min(
        static_cast<double>(ASSIGNMENT_INSTABILITY_TICK_CAP),
        relative_instability * ASSIGNMENT_INSTABILITY_TICK_SCALE);
    const uint64_t disturbance_surcharge =
        static_cast<uint64_t>(disturbance_surcharge_ticks);

    if (base_cost >= kLargeCost - disturbance_surcharge)
    {
        return kLargeCost;
    }
    return base_cost + disturbance_surcharge;
}

AgentFeedbackSnapshot SchedulerSolver::get_feedback_snapshot(uint32_t robot_id) const
{
    if (robot_id >= feedback_snapshots.size())
    {
        return AgentFeedbackSnapshot{};
    }
    return feedback_snapshots[robot_id];
}

ReassignmentGuardrailSnapshot SchedulerSolver::get_reassignment_guardrail_snapshot(uint32_t robot_id) const
{
    if (robot_id >= reassignment_guardrail_snapshots.size())
    {
        return ReassignmentGuardrailSnapshot{};
    }
    return reassignment_guardrail_snapshots[robot_id];
}

bool SchedulerSolver::allows_reassignment(uint32_t robot_id, uint32_t task_id)
{
    if (robot_id >= static_cast<uint32_t>(desires.size()) ||
        robot_id >= static_cast<uint32_t>(reassignment_guardrail_snapshots.size()) ||
        task_id >= static_cast<uint32_t>(unopened_task_incumbents.size()) ||
        task_id >= static_cast<uint32_t>(unopened_task_incumbent_start_ticks.size()))
    {
        return false;
    }

    const int incumbent_robot = unopened_task_incumbents[task_id];
    if (incumbent_robot < 0 || incumbent_robot == static_cast<int>(robot_id))
    {
        return true;
    }
    if (incumbent_robot >= static_cast<int>(desires.size()))
    {
        return true;
    }
    if (desires[incumbent_robot] != -1 && desires[incumbent_robot] != static_cast<int>(task_id))
    {
        return true;
    }

    const AblationMode ablation_mode = get_ablation_mode();
    if (ablation_mode == AblationMode::BASELINE || ablation_mode == AblationMode::COSTING_ONLY)
    {
        return true;
    }

    const uint64_t incumbent_start_ticks = unopened_task_incumbent_start_ticks[task_id];
    const uint64_t challenger_start_ticks = get_start_phase_ticks(robot_id, task_id);
    if (incumbent_start_ticks >= kLargeCost || challenger_start_ticks >= kLargeCost)
    {
        return true;
    }

    const double start_advantage = static_cast<double>(incumbent_start_ticks) -
                                   static_cast<double>(challenger_start_ticks);
    const double instability_bonus = std::min(
        REASSIGNMENT_INSTABILITY_BONUS_CAP,
        assignment_instability_basis[incumbent_robot] * REASSIGNMENT_INSTABILITY_BONUS_SCALE);
    const double recent_reassignment_penalty =
        static_cast<double>(reassignment_cooldown_ticks[incumbent_robot]) * REASSIGNMENT_COOLDOWN_PENALTY_SCALE;
    const double required_gain = std::max(
        0.0,
        REASSIGNMENT_START_MARGIN - instability_bonus + recent_reassignment_penalty);

    ReassignmentGuardrailSnapshot& snapshot = reassignment_guardrail_snapshots[incumbent_robot];
    snapshot.incumbent_task_id = static_cast<int>(task_id);
    snapshot.cooldown_ticks = reassignment_cooldown_ticks[incumbent_robot];
    snapshot.last_required_gain = required_gain;
    snapshot.last_start_advantage = start_advantage;
    snapshot.last_instability_bonus = instability_bonus;
    snapshot.last_recent_reassignment_penalty = recent_reassignment_penalty;

    if (start_advantage > required_gain)
    {
        snapshot.allowed_reassignment_count += 1;
        return true;
    }

    if (recent_reassignment_penalty > 0.0)
    {
        snapshot.blocked_by_cooldown_count += 1;
    }
    else
    {
        snapshot.blocked_by_margin_count += 1;
    }
    return false;
}

void SchedulerSolver::rebuild_dp(uint32_t robot_id)
{
    if (robot_id >= dp.size())
    {
        return;
    }

    auto& entries = dp[robot_id];
    entries.clear();
    entries.reserve(free_tasks.size());
    for (uint32_t task_id : free_tasks)
    {
        entries.emplace_back(get_dist(robot_id, task_id), task_id);
    }
    std::sort(entries.begin(), entries.end());
}

void SchedulerSolver::rebuild_dp(TimePoint end_time)
{
    for (uint32_t robot_id : free_robots)
    {
        if (now() > end_time)
        {
            break;
        }
        rebuild_dp(robot_id);
    }
}

void SchedulerSolver::assign(uint32_t robot_id, uint32_t task_id)
{
    if (robot_id >= desires.size() || task_id >= task_to_robot.size())
    {
        return;
    }
    desires[robot_id] = static_cast<int>(task_id);
    task_to_robot[task_id] = static_cast<int>(robot_id);
}

void SchedulerSolver::unassign(uint32_t robot_id)
{
    if (robot_id >= desires.size())
    {
        return;
    }
    const int task_id = desires[robot_id];
    if (task_id < 0)
    {
        return;
    }
    if (task_id < static_cast<int>(task_to_robot.size()))
    {
        task_to_robot[task_id] = -1;
    }
    desires[robot_id] = -1;
}

void SchedulerSolver::lazy_solve(TimePoint end_time)
{
    using Candidate = std::tuple<uint64_t, uint32_t, size_t>;
    std::priority_queue<Candidate, std::vector<Candidate>, std::greater<Candidate>> heap;

    for (uint32_t robot_id : free_robots)
    {
        if (!dp[robot_id].empty())
        {
            heap.emplace(dp[robot_id][0].first, robot_id, 0);
        }
    }

    while (!heap.empty() && now() <= end_time)
    {
        auto [score, robot_id, index] = heap.top();
        heap.pop();

        if (robot_id >= dp.size() || index >= dp[robot_id].size())
        {
            continue;
        }
        if (score != dp[robot_id][index].first)
        {
            continue;
        }

        const uint32_t task_id = dp[robot_id][index].second;
        if (!allows_reassignment(robot_id, task_id))
        {
            const size_t next_index = index + 1;
            if (robot_id < dp.size() && next_index < dp[robot_id].size())
            {
                heap.emplace(dp[robot_id][next_index].first, robot_id, next_index);
            }
            continue;
        }
        if (task_id >= task_to_robot.size() || task_to_robot[task_id] != -1)
        {
            const size_t next_index = index + 1;
            if (robot_id < dp.size() && next_index < dp[robot_id].size())
            {
                heap.emplace(dp[robot_id][next_index].first, robot_id, next_index);
            }
            continue;
        }

        assign(robot_id, task_id);
    }
}

void SchedulerSolver::lns_solve(TimePoint end_time)
{
    (void)end_time;
}

std::vector<int> SchedulerSolver::get_schedule() const
{
    return desires;
}

} // namespace CustomScheduler
