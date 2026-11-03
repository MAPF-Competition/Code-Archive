#include "CandidateScheduler.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <unordered_map>
#include <unordered_set>

namespace lorr_candidate {
namespace {

constexpr int kInvalidTask = -1;
constexpr int kLargeCost = 1000000000;

int current_time(const SharedEnvironment* env)
{
    if (!env) return 0;
    return std::max(env->system_timestep, env->curr_timestep);
}

int map_cells(const SharedEnvironment* env)
{
    if (!env || env->rows <= 0 || env->cols <= 0) return 0;
    return env->rows * env->cols;
}

bool location_valid(const SharedEnvironment* env, int loc)
{
    return env && loc >= 0 && loc < map_cells(env);
}

int manhattan(const SharedEnvironment* env, int a, int b)
{
    if (!location_valid(env, a) || !location_valid(env, b) || env->cols <= 0) return kLargeCost / 4;
    return std::abs(a / env->cols - b / env->cols) + std::abs(a % env->cols - b % env->cols);
}

const State* agent_state(const SharedEnvironment* env, int agent)
{
    if (!env || agent < 0) return nullptr;
    if (agent < static_cast<int>(env->curr_states.size()) && env->curr_states[agent].location >= 0) return &env->curr_states[agent];
    if (agent < static_cast<int>(env->system_states.size()) && env->system_states[agent].location >= 0) return &env->system_states[agent];
    if (agent < static_cast<int>(env->start_states.size()) && env->start_states[agent].location >= 0) return &env->start_states[agent];
    return nullptr;
}

int agent_location(const SharedEnvironment* env, int agent)
{
    const State* s = agent_state(env, agent);
    return s ? s->location : -1;
}

bool task_done(const Task& task)
{
    return task.t_completed >= 0 || task.idx_next_loc < 0 || task.idx_next_loc >= static_cast<int>(task.locations.size());
}

bool task_revealed(const SharedEnvironment* env, const Task& task)
{
    return task.t_revealed >= 0 && task.t_revealed <= current_time(env);
}

bool task_locations_valid(const SharedEnvironment* env, const Task& task)
{
    if (task.locations.empty()) return false;
    const int start = std::max(0, task.idx_next_loc);
    if (start >= static_cast<int>(task.locations.size())) return false;
    for (int i = start; i < static_cast<int>(task.locations.size()); ++i) {
        if (!location_valid(env, task.locations[i])) return false;
    }
    return true;
}

bool valid_task_for_existing_assignment(const SharedEnvironment* env, int agent, int task_id)
{
    if (!env || agent < 0 || agent >= env->num_of_agents || task_id < 0) return false;
    auto it = env->task_pool.find(task_id);
    if (it == env->task_pool.end()) return false;
    const Task& task = it->second;
    if (task_done(task) || !task_revealed(env, task) || !task_locations_valid(env, task)) return false;
    if (task.idx_next_loc > 0) return task.agent_assigned == agent;
    if (task.agent_assigned >= 0 && task.agent_assigned != agent) return false;
    return true;
}

bool valid_task_for_new_assignment(const SharedEnvironment* env, int task_id, const Task& task)
{
    return env && task_id >= 0 && !task_done(task) && task_revealed(env, task) && task_locations_valid(env, task) && task.idx_next_loc == 0 && task.agent_assigned < 0;
}

int desired_orientation(const SharedEnvironment* env, int from, int to)
{
    if (!location_valid(env, from) || !location_valid(env, to) || from == to || env->cols <= 0) return -1;
    const int fr = from / env->cols;
    const int fc = from % env->cols;
    const int tr = to / env->cols;
    const int tc = to % env->cols;
    if (std::abs(tc - fc) >= std::abs(tr - fr)) return (tc >= fc) ? 0 : 2;
    return (tr >= fr) ? 1 : 3;
}

int estimated_turns(const SharedEnvironment* env, int agent, int target)
{
    const State* state = agent_state(env, agent);
    if (!state || state->orientation < 0 || state->location < 0 || state->location == target) return 0;
    const int desired = desired_orientation(env, state->location, target);
    if (desired < 0) return 0;
    const int diff = std::abs(desired - state->orientation) % 4;
    return std::min(diff, 4 - diff);
}

int chain_distance(const SharedEnvironment* env, const Task& task)
{
    int total = 0;
    const int start = std::max(0, task.idx_next_loc);
    for (int i = start; i + 1 < static_cast<int>(task.locations.size()); ++i) {
        const int d = manhattan(env, task.locations[i], task.locations[i + 1]);
        if (d >= kLargeCost / 4) return kLargeCost / 4;
        total += d;
        if (total >= kLargeCost / 4) return kLargeCost / 4;
    }
    return total;
}

int bucket_size(const SharedEnvironment* env)
{
    if (!env) return 32;
    const int max_dim = std::max(env->rows, env->cols);
    if (env->num_of_agents >= 3000 || max_dim >= 1000) return 64;
    if (env->num_of_agents <= 200 && max_dim <= 128) return 16;
    return 32;
}

int bucket_index(const SharedEnvironment* env, int loc, int bsize, int bucket_cols)
{
    if (!location_valid(env, loc) || bsize <= 0 || bucket_cols <= 0) return -1;
    const int br = (loc / env->cols) / bsize;
    const int bc = (loc % env->cols) / bsize;
    return br * bucket_cols + bc;
}

struct TaskInfo {
    int task_id = -1;
    int first_loc = -1;
    int chain = 0;
    int age = 0;
    int region = -1;
};

struct AgentTaskCost {
    int agent = -1;
    int task_index = -1;
    double cost = 0.0;
};

struct WorkingSchedule {
    std::vector<int> schedule;
    std::vector<unsigned char> preserved;
    std::vector<unsigned char> busy;
    std::unordered_set<int> used_tasks;
    std::unordered_map<int, int> pending_by_region;
    int preserved_count = 0;
    int added_count = 0;
};

void mark_assignment(WorkingSchedule& work, int agent, int task_id, bool preserved)
{
    if (agent < 0 || agent >= static_cast<int>(work.schedule.size()) || task_id < 0) return;
    if (work.schedule[agent] >= 0) work.used_tasks.erase(work.schedule[agent]);
    work.schedule[agent] = task_id;
    work.busy[agent] = 1;
    work.used_tasks.insert(task_id);
    if (preserved) {
        if (!work.preserved[agent]) ++work.preserved_count;
        work.preserved[agent] = 1;
    } else {
        ++work.added_count;
    }
}

void normalize_current_assignments(const SharedEnvironment* env, WorkingSchedule& work)
{
    const int n = env ? std::max(0, env->num_of_agents) : 0;
    work.schedule.assign(n, kInvalidTask);
    work.preserved.assign(n, 0);
    work.busy.assign(n, 0);
    work.used_tasks.clear();
    work.pending_by_region.clear();
    work.preserved_count = 0;
    work.added_count = 0;
    if (!env) return;

    // Opened tasks have an ownership constraint and must remain with their owner.
    for (const auto& kv : env->task_pool) {
        const Task& task = kv.second;
        if (task.idx_next_loc <= 0 || task.agent_assigned < 0 || task.agent_assigned >= n) continue;
        const int owner = task.agent_assigned;
        if (valid_task_for_existing_assignment(env, owner, kv.first) && work.used_tasks.find(kv.first) == work.used_tasks.end()) {
            mark_assignment(work, owner, kv.first, true);
        }
    }

    // Preserve current accepted assignments where they remain valid.
    if (static_cast<int>(env->curr_task_schedule.size()) == n) {
        for (int agent = 0; agent < n; ++agent) {
            const int task_id = env->curr_task_schedule[agent];
            if (task_id < 0 || work.schedule[agent] >= 0) continue;
            if (work.used_tasks.find(task_id) != work.used_tasks.end()) continue;
            if (valid_task_for_existing_assignment(env, agent, task_id)) mark_assignment(work, agent, task_id, true);
        }
    }
}

std::vector<int> collect_agents(const SharedEnvironment* env, const WorkingSchedule& work)
{
    std::vector<int> agents;
    if (!env) return agents;
    std::unordered_set<int> seen;
    for (int agent : env->new_freeagents) {
        if (agent < 0 || agent >= env->num_of_agents || seen.count(agent)) continue;
        if (work.schedule[agent] < 0) {
            agents.push_back(agent);
            seen.insert(agent);
        }
    }
    // Also include currently idle agents. This uses only exposed schedule/state data.
    for (int agent = 0; agent < env->num_of_agents; ++agent) {
        if (seen.count(agent) || work.schedule[agent] >= 0) continue;
        const int current = (agent < static_cast<int>(env->curr_task_schedule.size())) ? env->curr_task_schedule[agent] : -1;
        if (current < 0) {
            agents.push_back(agent);
            seen.insert(agent);
        }
    }
    std::sort(agents.begin(), agents.end());
    return agents;
}

std::vector<TaskInfo> collect_tasks(const SharedEnvironment* env, const WorkingSchedule& work, std::unordered_map<int, int>& task_id_to_index)
{
    std::vector<TaskInfo> tasks;
    if (!env) return tasks;
    tasks.reserve(env->task_pool.size());
    for (const auto& kv : env->task_pool) {
        const int task_id = kv.first;
        const Task& task = kv.second;
        if (work.used_tasks.find(task_id) != work.used_tasks.end()) continue;
        if (!valid_task_for_new_assignment(env, task_id, task)) continue;
        TaskInfo info;
        info.task_id = task_id;
        info.first_loc = task.locations[task.idx_next_loc];
        info.chain = chain_distance(env, task);
        if (info.chain >= kLargeCost / 4) continue;
        info.age = std::max(0, current_time(env) - task.t_revealed);
        tasks.push_back(info);
    }
    std::sort(tasks.begin(), tasks.end(), [](const TaskInfo& a, const TaskInfo& b) {
        if (a.age != b.age) return a.age > b.age;
        return a.task_id < b.task_id;
    });
    task_id_to_index.clear();
    for (int i = 0; i < static_cast<int>(tasks.size()); ++i) task_id_to_index[tasks[i].task_id] = i;
    return tasks;
}

struct Buckets {
    int bucket_size = 32;
    int rows = 1;
    int cols = 1;
    std::vector<std::vector<int>> task_indices;
    std::vector<int> robot_occupancy;
};

Buckets build_buckets(const SharedEnvironment* env, std::vector<TaskInfo>& tasks)
{
    Buckets buckets;
    if (!env || env->rows <= 0 || env->cols <= 0) return buckets;
    buckets.bucket_size = bucket_size(env);
    buckets.rows = std::max(1, (env->rows + buckets.bucket_size - 1) / buckets.bucket_size);
    buckets.cols = std::max(1, (env->cols + buckets.bucket_size - 1) / buckets.bucket_size);
    const int count = buckets.rows * buckets.cols;
    buckets.task_indices.assign(count, {});
    buckets.robot_occupancy.assign(count, 0);
    for (int i = 0; i < static_cast<int>(tasks.size()); ++i) {
        const int b = bucket_index(env, tasks[i].first_loc, buckets.bucket_size, buckets.cols);
        tasks[i].region = b;
        if (b >= 0 && b < count) buckets.task_indices[b].push_back(i);
    }
    const std::vector<State>& states = !env->system_states.empty() ? env->system_states : env->curr_states;
    for (const State& state : states) {
        const int b = bucket_index(env, state.location, buckets.bucket_size, buckets.cols);
        if (b >= 0 && b < count) ++buckets.robot_occupancy[b];
    }
    return buckets;
}

void candidate_indices_for_agent(const SharedEnvironment* env, const Buckets& buckets, const std::vector<TaskInfo>& tasks, int agent, int k, std::vector<int>& out)
{
    out.clear();
    if (!env || tasks.empty() || k <= 0) return;
    const int loc = agent_location(env, agent);
    const int b = bucket_index(env, loc, buckets.bucket_size, buckets.cols);
    std::unordered_set<int> seen;
    if (b >= 0 && b < static_cast<int>(buckets.task_indices.size())) {
        const int br0 = b / buckets.cols;
        const int bc0 = b % buckets.cols;
        const int max_ring = std::max(buckets.rows, buckets.cols);
        for (int ring = 0; ring <= max_ring && static_cast<int>(out.size()) < k; ++ring) {
            const int r0 = std::max(0, br0 - ring);
            const int r1 = std::min(buckets.rows - 1, br0 + ring);
            const int c0 = std::max(0, bc0 - ring);
            const int c1 = std::min(buckets.cols - 1, bc0 + ring);
            for (int br = r0; br <= r1 && static_cast<int>(out.size()) < k; ++br) {
                for (int bc = c0; bc <= c1 && static_cast<int>(out.size()) < k; ++bc) {
                    if (ring > 0 && br != r0 && br != r1 && bc != c0 && bc != c1) continue;
                    const int bucket = br * buckets.cols + bc;
                    if (bucket < 0 || bucket >= static_cast<int>(buckets.task_indices.size())) continue;
                    for (int ti : buckets.task_indices[bucket]) {
                        if (static_cast<int>(out.size()) >= k) break;
                        if (seen.insert(ti).second) out.push_back(ti);
                    }
                }
            }
        }
    }
    for (int ti = 0; ti < static_cast<int>(tasks.size()) && static_cast<int>(out.size()) < k; ++ti) {
        if (seen.insert(ti).second) out.push_back(ti);
    }
}

double assignment_cost(const SharedEnvironment* env, const Buckets& buckets, const WorkingSchedule& work, int agent, const TaskInfo& task)
{
    const int loc = agent_location(env, agent);
    const int path = manhattan(env, loc, task.first_loc);
    if (path >= kLargeCost / 4) return static_cast<double>(kLargeCost);
    const int target_region = task.region;
    const int pending = target_region >= 0 && work.pending_by_region.count(target_region) ? work.pending_by_region.at(target_region) : 0;
    const int occupancy = target_region >= 0 && target_region < static_cast<int>(buckets.robot_occupancy.size()) ? buckets.robot_occupancy[target_region] : 0;
    const int capacity = std::max(1, buckets.bucket_size * buckets.bucket_size);
    const double distance_term = static_cast<double>(path);
    const double chain_term = static_cast<double>(task.chain);
    const double turn_term = 3.0 * static_cast<double>(estimated_turns(env, agent, task.first_loc));
    const double congestion_term = 12.0 * static_cast<double>(occupancy + pending) / static_cast<double>(capacity);
    const double region_balance_term = 8.0 * static_cast<double>(pending);
    const double age_bonus = std::min(25.0, static_cast<double>(task.age) / 30.0);
    return std::max(0.0, distance_term + chain_term + turn_term + congestion_term + region_balance_term - age_bonus);
}

void commit_new_assignment(WorkingSchedule& work, int agent, const TaskInfo& task)
{
    mark_assignment(work, agent, task.task_id, false);
    if (task.region >= 0) ++work.pending_by_region[task.region];
}

bool time_expired(const std::chrono::steady_clock::time_point& deadline)
{
    return std::chrono::steady_clock::now() >= deadline;
}

bool global_time_near_expiry(const SharedEnvironment* env, int time_limit_ms, int required_ms)
{
    if (!env || time_limit_ms <= 0) return false;
    if (env->plan_start_time.time_since_epoch().count() == 0) return false;
    const auto finish_by = env->plan_start_time + std::chrono::milliseconds(time_limit_ms);
    return std::chrono::steady_clock::now() + std::chrono::milliseconds(std::max(1, required_ms)) >= finish_by;
}

void greedy_assign(const SharedEnvironment* env,
                   const CandidateConfig& config,
                   const Buckets& buckets,
                   const std::vector<int>& agents,
                   const std::vector<TaskInfo>& tasks,
                   WorkingSchedule& work,
                   const std::chrono::steady_clock::time_point& deadline,
                   SchedulerFastV1Result& result)
{
    std::vector<AgentTaskCost> edges;
    std::vector<int> candidates;
    edges.reserve(static_cast<size_t>(std::min<long long>(static_cast<long long>(agents.size()) * config.sched_k, 500000LL)));
    for (int agent : agents) {
        if ((result.agents_considered & 31) == 0 && time_expired(deadline)) {
            result.hit_time_guard = true;
            return;
        }
        if (agent < 0 || agent >= static_cast<int>(work.schedule.size()) || work.schedule[agent] >= 0) continue;
        candidate_indices_for_agent(env, buckets, tasks, agent, config.sched_k, candidates);
        int evaluated_for_agent = 0;
        for (int ti : candidates) {
            if (evaluated_for_agent >= config.sched_k) break;
            if (ti < 0 || ti >= static_cast<int>(tasks.size())) continue;
            ++evaluated_for_agent;
            ++result.tasks_evaluated;
            edges.push_back(AgentTaskCost{agent, ti, assignment_cost(env, buckets, work, agent, tasks[ti])});
        }
    }
    std::sort(edges.begin(), edges.end(), [](const AgentTaskCost& a, const AgentTaskCost& b) {
        if (a.cost != b.cost) return a.cost < b.cost;
        if (a.task_index != b.task_index) return a.task_index < b.task_index;
        return a.agent < b.agent;
    });
    std::vector<unsigned char> task_used(tasks.size(), 0);
    for (const AgentTaskCost& edge : edges) {
        if ((result.assignments_added & 31) == 0 && time_expired(deadline)) {
            result.hit_time_guard = true;
            return;
        }
        if (edge.agent < 0 || edge.agent >= static_cast<int>(work.schedule.size()) || edge.task_index < 0 || edge.task_index >= static_cast<int>(tasks.size())) continue;
        if (work.schedule[edge.agent] >= 0 || task_used[edge.task_index]) continue;
        commit_new_assignment(work, edge.agent, tasks[edge.task_index]);
        task_used[edge.task_index] = 1;
        result.assignments_added = work.added_count;
    }
}

double schedule_estimated_cost(const SharedEnvironment* env, const Buckets& buckets, const std::unordered_map<int, int>& task_index_by_id, const std::vector<TaskInfo>& tasks, const std::vector<int>& schedule)
{
    if (!env || static_cast<int>(schedule.size()) != env->num_of_agents) return static_cast<double>(kLargeCost);
    WorkingSchedule neutral;
    neutral.schedule.assign(schedule.size(), -1);
    double total = 0.0;
    int counted = 0;
    for (int agent = 0; agent < static_cast<int>(schedule.size()); ++agent) {
        const int task_id = schedule[agent];
        if (task_id < 0) continue;
        auto hit = task_index_by_id.find(task_id);
        if (hit == task_index_by_id.end()) continue;
        total += assignment_cost(env, buckets, neutral, agent, tasks[hit->second]);
        ++counted;
    }
    return total + static_cast<double>(std::max(0, env->num_of_agents - counted)) * 1000.0;
}

void maybe_pairwise_swap(const SharedEnvironment* env,
                         const CandidateConfig& config,
                         const Buckets& buckets,
                         const std::unordered_map<int, int>& task_index_by_id,
                         const std::vector<TaskInfo>& tasks,
                         WorkingSchedule& work,
                         const std::chrono::steady_clock::time_point& deadline,
                         SchedulerFastV1Result& result)
{
    result.swap_enabled = config.sched_enable_swap;
    if (!config.sched_enable_swap || !env) return;
    WorkingSchedule neutral;
    neutral.schedule.assign(work.schedule.size(), -1);
    std::vector<int> swappable_agents;
    for (int agent = 0; agent < static_cast<int>(work.schedule.size()); ++agent) {
        if (work.schedule[agent] >= 0 && !work.preserved[agent] && task_index_by_id.find(work.schedule[agent]) != task_index_by_id.end()) swappable_agents.push_back(agent);
        if (static_cast<int>(swappable_agents.size()) >= 2048) break;
    }
    for (size_t i = 1; i < swappable_agents.size(); ++i) {
        if ((i & 31) == 0 && time_expired(deadline)) {
            result.hit_time_guard = true;
            return;
        }
        const int a = swappable_agents[i - 1];
        const int b = swappable_agents[i];
        const int ta = work.schedule[a];
        const int tb = work.schedule[b];
        if (ta < 0 || tb < 0 || ta == tb) continue;
        const TaskInfo& task_a = tasks[task_index_by_id.at(ta)];
        const TaskInfo& task_b = tasks[task_index_by_id.at(tb)];
        const double before = assignment_cost(env, buckets, neutral, a, task_a) + assignment_cost(env, buckets, neutral, b, task_b);
        const double after = assignment_cost(env, buckets, neutral, a, task_b) + assignment_cost(env, buckets, neutral, b, task_a);
        if (after + 1.0 < before) {
            std::swap(work.schedule[a], work.schedule[b]);
            result.swap_applied = true;
        }
    }
}

int assigned_count(const std::vector<int>& schedule)
{
    return static_cast<int>(std::count_if(schedule.begin(), schedule.end(), [](int task_id) { return task_id >= 0; }));
}

} // namespace

bool scheduler_schedule_is_valid(const SharedEnvironment* env, const std::vector<int>& proposed_schedule, std::string* reason) noexcept
{
    try {
        if (!env) {
            if (reason) *reason = "no_environment";
            return false;
        }
        if (static_cast<int>(proposed_schedule.size()) != env->num_of_agents) {
            if (reason) *reason = "wrong_schedule_size";
            return false;
        }
        std::unordered_map<int, int> owner;
        owner.reserve(proposed_schedule.size() * 2 + 1);
        for (int agent = 0; agent < static_cast<int>(proposed_schedule.size()); ++agent) {
            const int task_id = proposed_schedule[agent];
            if (task_id < 0) continue;
            auto it = env->task_pool.find(task_id);
            if (it == env->task_pool.end()) {
                if (reason) *reason = "task_not_found";
                return false;
            }
            const Task& task = it->second;
            if (task_done(task) || !task_revealed(env, task) || !task_locations_valid(env, task)) {
                if (reason) *reason = "task_not_assignable";
                return false;
            }
            if (task.idx_next_loc > 0 && task.agent_assigned != agent) {
                if (reason) *reason = "opened_task_owner_mismatch";
                return false;
            }
            if (task.agent_assigned >= 0 && task.agent_assigned != agent) {
                if (reason) *reason = "assigned_task_owner_mismatch";
                return false;
            }
            const auto old = owner.find(task_id);
            if (old != owner.end() && old->second != agent) {
                if (reason) *reason = "duplicate_task";
                return false;
            }
            owner[task_id] = agent;
        }
        if (static_cast<int>(env->curr_task_schedule.size()) == env->num_of_agents) {
            for (int agent = 0; agent < env->num_of_agents; ++agent) {
                const int task_id = env->curr_task_schedule[agent];
                if (task_id < 0) continue;
                if (!valid_task_for_existing_assignment(env, agent, task_id)) continue;
                if (proposed_schedule[agent] != task_id) {
                    if (reason) *reason = "current_assignment_not_preserved";
                    return false;
                }
            }
        }
        if (reason) *reason = "ok";
        return true;
    } catch (...) {
        if (reason) *reason = "exception";
        return false;
    }
}

bool scheduler_fast_v1_plan(const CandidateConfig& config,
                            int time_limit_ms,
                            SharedEnvironment* env,
                            const std::vector<int>& fallback_schedule,
                            std::vector<int>& proposed_schedule,
                            SchedulerFastV1Result* result) noexcept
{
    SchedulerFastV1Result local;
    local.reason = "not_run";
    try {
        if (!env || env->num_of_agents <= 0) {
            local.reason = "invalid_environment";
            if (result) *result = local;
            return false;
        }
        const int guarded_ms = std::max(1, std::min(time_limit_ms, config.sched_max_ms));
        if (guarded_ms <= 1) {
            local.reason = "time_budget_too_small";
            if (result) *result = local;
            return false;
        }
        if (global_time_near_expiry(env, time_limit_ms, guarded_ms + 1)) {
            local.reason = "global_time_budget_near_expiry";
            local.hit_time_guard = true;
            if (result) *result = local;
            return false;
        }
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(guarded_ms);
        WorkingSchedule work;
        normalize_current_assignments(env, work);
        local.preserved_assignments = work.preserved_count;

        std::vector<int> agents = collect_agents(env, work);
        std::unordered_map<int, int> task_index_by_id;
        std::vector<TaskInfo> tasks = collect_tasks(env, work, task_index_by_id);
        local.agents_considered = static_cast<int>(agents.size());
        local.tasks_considered = static_cast<int>(tasks.size());
        if (agents.empty() || tasks.empty()) {
            local.reason = "no_free_agent_or_task";
            if (result) *result = local;
            return false;
        }
        Buckets buckets = build_buckets(env, tasks);
        greedy_assign(env, config, buckets, agents, tasks, work, deadline, local);
        if (local.hit_time_guard) {
            local.reason = "time_guard_hit";
            if (result) *result = local;
            return false;
        }
        maybe_pairwise_swap(env, config, buckets, task_index_by_id, tasks, work, deadline, local);
        if (local.hit_time_guard) {
            local.reason = "time_guard_hit_during_swap";
            if (result) *result = local;
            return false;
        }
        std::string invalid_reason;
        if (!scheduler_schedule_is_valid(env, work.schedule, &invalid_reason)) {
            local.reason = "invalid_schedule:" + invalid_reason;
            if (result) *result = local;
            return false;
        }

        // Require concrete estimated improvement over the already-computed default fallback.
        const int candidate_assigned = assigned_count(work.schedule);
        const int fallback_assigned = assigned_count(fallback_schedule);
        const double candidate_cost = schedule_estimated_cost(env, buckets, task_index_by_id, tasks, work.schedule);
        const double fallback_cost = schedule_estimated_cost(env, buckets, task_index_by_id, tasks, fallback_schedule);
        const bool added_more = candidate_assigned > fallback_assigned;
        const bool lower_cost = candidate_assigned == fallback_assigned && candidate_cost + config.sched_min_improvement < fallback_cost;
        if (!added_more && !lower_cost) {
            local.reason = "insufficient_estimated_improvement";
            if (result) *result = local;
            return false;
        }

        proposed_schedule = work.schedule;
        local.used_candidate = true;
        local.fallback = false;
        local.reason = added_more ? "accepted_more_assignments" : "accepted_lower_estimated_cost";
        if (result) *result = local;
        return true;
    } catch (...) {
        local.reason = "exception";
        if (result) *result = local;
        return false;
    }
}

} // namespace lorr_candidate
