#include "scheduler.h"

#include <algorithm>
#include <chrono>
#include <climits>
#include <cmath>
#include <cstdlib>
#include <deque>
#include <fstream>
#include <limits>
#include <set>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace DefaultPlanner{

namespace {

struct AgentEtaState
{
    int tail_loc = -1;
    long long queue_cost = 0;
    int queue_len = 0;
};

std::vector<std::deque<int>> reserved_queues;
std::unordered_map<int, int> reserved_owner;
std::set<int> unassigned_tasks;
std::vector<int> current_exposure_counts;
std::vector<int> future_reservation_counts;
std::ofstream scheduler_trace;

enum class SchedulerVariant
{
    EtaOnly,
    IdleTaskwise,
    IdleAgentOrder,
};

SchedulerVariant scheduler_variant = SchedulerVariant::IdleAgentOrder;

struct CountStats
{
    double mean = 0;
    double sd = 0;
    int max = 0;
    int zero = 0;
};

struct AssignmentBatch
{
    int count = 0;
    long long cost_sum = 0;
};

long long inf_cost()
{
    return std::numeric_limits<long long>::max() / 4;
}

long long safe_add(long long lhs, long long rhs)
{
    if (lhs >= inf_cost() || rhs >= inf_cost())
    {
        return inf_cost();
    }
    if (lhs > inf_cost() - rhs)
    {
        return inf_cost();
    }
    return lhs + rhs;
}

void ensure_agent_state(const SharedEnvironment* env)
{
    reserved_queues.resize(env->num_of_agents);
    current_exposure_counts.resize(env->num_of_agents);
    future_reservation_counts.resize(env->num_of_agents);
}

SchedulerVariant read_scheduler_variant()
{
    const char* value = std::getenv("LORR_SCHED_VARIANT");
    if (value == nullptr || *value == '\0')
    {
        return SchedulerVariant::IdleAgentOrder;
    }

    const std::string mode(value);
    if (mode == "eta" || mode == "eta_only")
    {
        return SchedulerVariant::EtaOnly;
    }
    if (mode == "idle_taskwise")
    {
        return SchedulerVariant::IdleTaskwise;
    }
    return SchedulerVariant::IdleAgentOrder;
}

const char* scheduler_variant_name()
{
    switch (scheduler_variant)
    {
    case SchedulerVariant::EtaOnly:
        return "eta";
    case SchedulerVariant::IdleTaskwise:
        return "idle_taskwise";
    case SchedulerVariant::IdleAgentOrder:
    default:
        return "idle_agent_order";
    }
}

CountStats count_stats(const std::vector<int>& values)
{
    CountStats stats;
    if (values.empty())
    {
        return stats;
    }

    double sum = 0;
    for (int value : values)
    {
        sum += value;
        stats.max = std::max(stats.max, value);
        if (value == 0)
        {
            stats.zero++;
        }
    }

    stats.mean = sum / static_cast<double>(values.size());
    double sq = 0;
    for (int value : values)
    {
        const double diff = value - stats.mean;
        sq += diff * diff;
    }
    stats.sd = std::sqrt(sq / static_cast<double>(values.size()));
    return stats;
}

int count_assigned_slots(const std::vector<int>& proposed_schedule)
{
    int count = 0;
    for (int task_id : proposed_schedule)
    {
        if (task_id != -1)
        {
            count++;
        }
    }
    return count;
}

int reserved_queue_total()
{
    int total = 0;
    for (const auto& queue : reserved_queues)
    {
        total += static_cast<int>(queue.size());
    }
    return total;
}

int reserved_queue_nonempty()
{
    int total = 0;
    for (const auto& queue : reserved_queues)
    {
        if (!queue.empty())
        {
            total++;
        }
    }
    return total;
}

int reserved_queue_max()
{
    int max_size = 0;
    for (const auto& queue : reserved_queues)
    {
        max_size = std::max(max_size, static_cast<int>(queue.size()));
    }
    return max_size;
}

void initialize_scheduler_trace()
{
    if (scheduler_trace.is_open())
    {
        scheduler_trace.close();
    }

    const char* path = std::getenv("LORR_SCHED_TRACE");
    if (path == nullptr || *path == '\0')
    {
        return;
    }

    scheduler_trace.open(path, std::ios::trunc);
    if (!scheduler_trace)
    {
        return;
    }

    scheduler_trace
        << "t,variant,new_tasks,unassigned_start,current_kept,queue_exposed,"
        << "visible_claimed,eta_direct,eta_reserved,assigned_slots,idle_slots,"
        << "reserved_total,reserved_nonempty,reserved_max,unassigned_end,"
        << "queue_exposed_avg_cost,visible_avg_cost,eta_direct_avg_cost,"
        << "eta_reserved_avg_score,"
        << "current_exp_mean,current_exp_sd,current_exp_max,current_exp_zero,"
        << "future_res_mean,future_res_sd,future_res_max,future_res_zero\n";
}

void write_scheduler_trace(
    SharedEnvironment* env,
    int new_tasks,
    int unassigned_start,
    int current_kept,
    int queue_exposed,
    int visible_claimed,
    int eta_direct,
    int eta_reserved,
    long long queue_exposed_cost_sum,
    long long visible_cost_sum,
    long long eta_direct_cost_sum,
    long long eta_reserved_score_sum,
    const std::vector<int>& proposed_schedule)
{
    if (!scheduler_trace)
    {
        return;
    }

    const int assigned_slots = count_assigned_slots(proposed_schedule);
    const CountStats current_stats = count_stats(current_exposure_counts);
    const CountStats future_stats = count_stats(future_reservation_counts);

    scheduler_trace
        << env->system_timestep << ','
        << scheduler_variant_name() << ','
        << new_tasks << ','
        << unassigned_start << ','
        << current_kept << ','
        << queue_exposed << ','
        << visible_claimed << ','
        << eta_direct << ','
        << eta_reserved << ','
        << assigned_slots << ','
        << (env->num_of_agents - assigned_slots) << ','
        << reserved_queue_total() << ','
        << reserved_queue_nonempty() << ','
        << reserved_queue_max() << ','
        << unassigned_tasks.size() << ','
        << (queue_exposed > 0 ? static_cast<double>(queue_exposed_cost_sum) / queue_exposed : 0) << ','
        << (visible_claimed > 0 ? static_cast<double>(visible_cost_sum) / visible_claimed : 0) << ','
        << (eta_direct > 0 ? static_cast<double>(eta_direct_cost_sum) / eta_direct : 0) << ','
        << (eta_reserved > 0 ? static_cast<double>(eta_reserved_score_sum) / eta_reserved : 0) << ','
        << current_stats.mean << ','
        << current_stats.sd << ','
        << current_stats.max << ','
        << current_stats.zero << ','
        << future_stats.mean << ','
        << future_stats.sd << ','
        << future_stats.max << ','
        << future_stats.zero << '\n';
    scheduler_trace.flush();
}

bool has_task(const SharedEnvironment* env, int task_id)
{
    return env->task_pool.find(task_id) != env->task_pool.end();
}

bool has_assignable_task(const SharedEnvironment* env, int task_id)
{
    const auto it = env->task_pool.find(task_id);
    if (it == env->task_pool.end())
    {
        return false;
    }
    return it->second.idx_next_loc >= 0 &&
           it->second.idx_next_loc < static_cast<int>(it->second.locations.size());
}

int current_location(const SharedEnvironment* env, int agent)
{
    if (agent >= 0 && agent < static_cast<int>(env->curr_states.size()))
    {
        return env->curr_states[agent].location;
    }
    return -1;
}

int task_start_loc(const Task& task)
{
    if (task.locations.empty())
    {
        return -1;
    }
    const int idx = std::max(0, std::min(task.idx_next_loc, static_cast<int>(task.locations.size()) - 1));
    return task.locations[idx];
}

int task_end_loc(const Task& task)
{
    if (task.locations.empty())
    {
        return -1;
    }
    return task.locations.back();
}

long long distance_units(SharedEnvironment* env, int source, int target)
{
    if (source < 0 || target < 0)
    {
        return inf_cost();
    }
    return DefaultPlanner::get_h(env, source, target);
}

long long task_suffix_cost(SharedEnvironment* env, int from_loc, const Task& task)
{
    if (task.locations.empty())
    {
        return 0;
    }

    int loc = from_loc;
    long long cost = 0;
    const int first_idx = std::max(0, std::min(task.idx_next_loc, static_cast<int>(task.locations.size())));
    for (int idx = first_idx; idx < static_cast<int>(task.locations.size()); idx++)
    {
        cost = safe_add(cost, distance_units(env, loc, task.locations[idx]));
        loc = task.locations[idx];
    }
    return cost;
}

void append_task_to_eta_state(SharedEnvironment* env, AgentEtaState& state, const Task& task)
{
    state.queue_cost = safe_add(state.queue_cost, task_suffix_cost(env, state.tail_loc, task));
    state.tail_loc = task_end_loc(task);
    state.queue_len++;
}

int seed_current_schedule(
    const SharedEnvironment* env,
    std::vector<int>& proposed_schedule,
    std::unordered_set<int>& exposed_tasks)
{
    proposed_schedule.assign(env->num_of_agents, -1);
    int kept = 0;
    for (int agent = 0;
         agent < env->num_of_agents && agent < static_cast<int>(env->curr_task_schedule.size());
         agent++)
    {
        const int task_id = env->curr_task_schedule[agent];
        if (task_id == -1 || !has_assignable_task(env, task_id) ||
            exposed_tasks.find(task_id) != exposed_tasks.end())
        {
            continue;
        }

        proposed_schedule[agent] = task_id;
        exposed_tasks.insert(task_id);
        kept++;
    }
    return kept;
}

void insert_new_tasks(const SharedEnvironment* env)
{
    for (int task_id : env->new_tasks)
    {
        if (has_assignable_task(env, task_id))
        {
            unassigned_tasks.insert(task_id);
        }
    }
}

void reconcile_reservations(
    const SharedEnvironment* env,
    const std::unordered_set<int>& exposed_tasks)
{
    reserved_owner.clear();
    std::unordered_set<int> seen_hidden;

    for (int agent = 0; agent < static_cast<int>(reserved_queues.size()); agent++)
    {
        auto& queue = reserved_queues[agent];
        for (auto it = queue.begin(); it != queue.end();)
        {
            const int task_id = *it;
            if (!has_assignable_task(env, task_id) ||
                exposed_tasks.find(task_id) != exposed_tasks.end() ||
                seen_hidden.find(task_id) != seen_hidden.end())
            {
                it = queue.erase(it);
                continue;
            }

            seen_hidden.insert(task_id);
            reserved_owner[task_id] = agent;
            ++it;
        }
    }
}

void clean_unassigned_tasks(
    const SharedEnvironment* env,
    const std::unordered_set<int>& exposed_tasks)
{
    for (auto it = unassigned_tasks.begin(); it != unassigned_tasks.end();)
    {
        const int task_id = *it;
        if (!has_assignable_task(env, task_id) ||
            exposed_tasks.find(task_id) != exposed_tasks.end() ||
            reserved_owner.find(task_id) != reserved_owner.end())
        {
            it = unassigned_tasks.erase(it);
        }
        else
        {
            ++it;
        }
    }
}

AssignmentBatch assign_visible_tasks_by_idle_agent_order(
    SharedEnvironment* env,
    std::vector<int>& proposed_schedule,
    std::unordered_set<int>& exposed_tasks,
    const TimePoint& endtime)
{
    AssignmentBatch batch;
    for (int agent = 0; agent < env->num_of_agents; agent++)
    {
        if (std::chrono::steady_clock::now() >= endtime)
        {
            break;
        }

        if (proposed_schedule[agent] != -1)
        {
            continue;
        }

        int best_task = -1;
        long long best_cost = inf_cost();
        const int start_loc = current_location(env, agent);

        for (int task_id : unassigned_tasks)
        {
            if (!has_assignable_task(env, task_id) ||
                exposed_tasks.find(task_id) != exposed_tasks.end() ||
                reserved_owner.find(task_id) != reserved_owner.end())
            {
                continue;
            }

            const Task& task = env->task_pool[task_id];
            const long long cost = task_suffix_cost(env, start_loc, task);
            if (best_task == -1 || cost < best_cost ||
                (cost == best_cost && task_id < best_task))
            {
                best_task = task_id;
                best_cost = cost;
            }
        }

        if (best_task == -1)
        {
            continue;
        }

        proposed_schedule[agent] = best_task;
        exposed_tasks.insert(best_task);
        unassigned_tasks.erase(best_task);
        current_exposure_counts[agent]++;
        batch.count++;
        batch.cost_sum = safe_add(batch.cost_sum, best_cost);
    }
    return batch;
}

AssignmentBatch assign_visible_tasks_taskwise_idle(
    SharedEnvironment* env,
    std::vector<int>& proposed_schedule,
    std::unordered_set<int>& exposed_tasks,
    const TimePoint& endtime)
{
    AssignmentBatch batch;
    for (auto it = unassigned_tasks.begin(); it != unassigned_tasks.end();)
    {
        if (std::chrono::steady_clock::now() >= endtime)
        {
            break;
        }

        const int task_id = *it;
        if (!has_assignable_task(env, task_id) ||
            exposed_tasks.find(task_id) != exposed_tasks.end() ||
            reserved_owner.find(task_id) != reserved_owner.end())
        {
            it = unassigned_tasks.erase(it);
            continue;
        }

        const Task& task = env->task_pool.at(task_id);
        int best_agent = -1;
        long long best_score = inf_cost();
        for (int agent = 0; agent < env->num_of_agents; agent++)
        {
            if (proposed_schedule[agent] != -1)
            {
                continue;
            }

            const long long score = task_suffix_cost(env, current_location(env, agent), task);
            if (score < best_score || (score == best_score && (best_agent == -1 || agent < best_agent)))
            {
                best_agent = agent;
                best_score = score;
            }
        }

        if (best_agent == -1)
        {
            ++it;
            continue;
        }

        proposed_schedule[best_agent] = task_id;
        exposed_tasks.insert(task_id);
        current_exposure_counts[best_agent]++;
        batch.count++;
        batch.cost_sum = safe_add(batch.cost_sum, best_score);
        it = unassigned_tasks.erase(it);
    }
    return batch;
}

AssignmentBatch expose_queue_heads(
    SharedEnvironment* env,
    std::vector<int>& proposed_schedule,
    std::unordered_set<int>& exposed_tasks)
{
    AssignmentBatch batch;
    for (int agent = 0; agent < env->num_of_agents; agent++)
    {
        if (proposed_schedule[agent] != -1)
        {
            continue;
        }

        auto& queue = reserved_queues[agent];
        while (!queue.empty())
        {
            const int task_id = queue.front();
            queue.pop_front();
            reserved_owner.erase(task_id);

            if (!has_assignable_task(env, task_id) ||
                exposed_tasks.find(task_id) != exposed_tasks.end())
            {
                continue;
            }

            proposed_schedule[agent] = task_id;
            exposed_tasks.insert(task_id);
            current_exposure_counts[agent]++;
            batch.count++;
            batch.cost_sum = safe_add(batch.cost_sum, task_suffix_cost(env, current_location(env, agent), env->task_pool[task_id]));
            break;
        }
    }
    return batch;
}

AgentEtaState build_agent_eta_state(
    SharedEnvironment* env,
    const std::vector<int>& proposed_schedule,
    int agent)
{
    AgentEtaState state;
    state.tail_loc = current_location(env, agent);

    if (agent >= 0 && agent < static_cast<int>(proposed_schedule.size()))
    {
        const int current_task = proposed_schedule[agent];
        const auto task_it = env->task_pool.find(current_task);
        if (task_it != env->task_pool.end() && has_assignable_task(env, current_task))
        {
            append_task_to_eta_state(env, state, task_it->second);
        }
    }

    if (agent >= 0 && agent < static_cast<int>(reserved_queues.size()))
    {
        for (int task_id : reserved_queues[agent])
        {
            const auto task_it = env->task_pool.find(task_id);
            if (task_it != env->task_pool.end() && has_assignable_task(env, task_id))
            {
                append_task_to_eta_state(env, state, task_it->second);
            }
        }
    }

    return state;
}

std::vector<AgentEtaState> build_all_agent_eta_states(
    SharedEnvironment* env,
    const std::vector<int>& proposed_schedule)
{
    std::vector<AgentEtaState> states(env->num_of_agents);
    for (int agent = 0; agent < env->num_of_agents; agent++)
    {
        states[agent] = build_agent_eta_state(env, proposed_schedule, agent);
    }
    return states;
}

bool is_better_agent(
    long long score,
    int queue_len,
    int agent,
    long long best_score,
    int best_queue_len,
    int best_agent)
{
    if (score != best_score)
    {
        return score < best_score;
    }
    if (queue_len != best_queue_len)
    {
        return queue_len < best_queue_len;
    }
    return best_agent == -1 || agent < best_agent;
}

int choose_agent_for_task(
    SharedEnvironment* env,
    const std::vector<AgentEtaState>& agent_states,
    const Task& task)
{
    const int start = task_start_loc(task);
    int best_agent = -1;
    int best_queue_len = INT_MAX;
    long long best_score = inf_cost();

    for (int agent = 0; agent < env->num_of_agents; agent++)
    {
        const AgentEtaState& state = agent_states[agent];
        const long long score = safe_add(state.queue_cost, distance_units(env, state.tail_loc, start));
        if (is_better_agent(score, state.queue_len, agent, best_score, best_queue_len, best_agent))
        {
            best_score = score;
            best_queue_len = state.queue_len;
            best_agent = agent;
        }
    }

    return best_agent;
}

} // namespace

std::mt19937 mt;

void schedule_initialize(int preprocess_time_limit, SharedEnvironment* env)
{
    (void)preprocess_time_limit;
    (void)env;
    mt.seed(0);
    scheduler_variant = read_scheduler_variant();
    reserved_queues.clear();
    reserved_owner.clear();
    unassigned_tasks.clear();
    current_exposure_counts.assign(env->num_of_agents, 0);
    future_reservation_counts.assign(env->num_of_agents, 0);
    initialize_scheduler_trace();
}

void schedule_plan(int time_limit, std::vector<int> & proposed_schedule, SharedEnvironment* env)
{
    const TimePoint endtime =
        std::chrono::steady_clock::now() + std::chrono::milliseconds(std::max(0, time_limit));

    ensure_agent_state(env);

    std::unordered_set<int> exposed_tasks;
    const int current_kept = seed_current_schedule(env, proposed_schedule, exposed_tasks);
    insert_new_tasks(env);
    const int new_tasks = static_cast<int>(env->new_tasks.size());
    const int unassigned_start = static_cast<int>(unassigned_tasks.size());

    reconcile_reservations(env, exposed_tasks);
    clean_unassigned_tasks(env, exposed_tasks);
    const AssignmentBatch queue_exposed = expose_queue_heads(env, proposed_schedule, exposed_tasks);
    reconcile_reservations(env, exposed_tasks);
    clean_unassigned_tasks(env, exposed_tasks);

    AssignmentBatch visible_claimed;
    if (scheduler_variant == SchedulerVariant::IdleAgentOrder)
    {
        visible_claimed = assign_visible_tasks_by_idle_agent_order(env, proposed_schedule, exposed_tasks, endtime);
    }
    else if (scheduler_variant == SchedulerVariant::IdleTaskwise)
    {
        visible_claimed = assign_visible_tasks_taskwise_idle(env, proposed_schedule, exposed_tasks, endtime);
    }

    reconcile_reservations(env, exposed_tasks);
    clean_unassigned_tasks(env, exposed_tasks);

    std::vector<AgentEtaState> agent_states = build_all_agent_eta_states(env, proposed_schedule);
    int eta_direct = 0;
    int eta_reserved = 0;
    long long eta_direct_cost_sum = 0;
    long long eta_reserved_score_sum = 0;

    for (auto it = unassigned_tasks.begin(); it != unassigned_tasks.end();)
    {
        if (std::chrono::steady_clock::now() >= endtime)
        {
            break;
        }

        const int task_id = *it;
        if (!has_assignable_task(env, task_id) ||
            exposed_tasks.find(task_id) != exposed_tasks.end() ||
            reserved_owner.find(task_id) != reserved_owner.end())
        {
            it = unassigned_tasks.erase(it);
            continue;
        }

        Task& task = env->task_pool[task_id];
        const int agent = choose_agent_for_task(env, agent_states, task);
        if (agent == -1)
        {
            ++it;
            continue;
        }

        if (proposed_schedule[agent] == -1)
        {
            proposed_schedule[agent] = task_id;
            exposed_tasks.insert(task_id);
            current_exposure_counts[agent]++;
            eta_direct++;
            eta_direct_cost_sum = safe_add(
                eta_direct_cost_sum,
                task_suffix_cost(env, current_location(env, agent), task));
        }
        else
        {
            reserved_queues[agent].push_back(task_id);
            reserved_owner[task_id] = agent;
            future_reservation_counts[agent]++;
            eta_reserved++;
            eta_reserved_score_sum = safe_add(
                eta_reserved_score_sum,
                safe_add(agent_states[agent].queue_cost, distance_units(env, agent_states[agent].tail_loc, task_start_loc(task))));
        }

        append_task_to_eta_state(env, agent_states[agent], task);
        it = unassigned_tasks.erase(it);
    }

    write_scheduler_trace(
        env,
        new_tasks,
        unassigned_start,
        current_kept,
        queue_exposed.count,
        visible_claimed.count,
        eta_direct,
        eta_reserved,
        queue_exposed.cost_sum,
        visible_claimed.cost_sum,
        eta_direct_cost_sum,
        eta_reserved_score_sum,
        proposed_schedule);
}

}
