// lorr26_scheduler_nms_v2
// Scheduler-Track-only implementation for the 2026 League of Robot Runners.
//
// Design goals:
//   1. Maximise assignment quality with full remaining-task cost.
//   2. Use safe pre-Pickup rematching only (idx_next_loc == 0).
//   3. Use flexible map-family detection plus agent-count/density adaptation.
//   4. Parallelise independent distance/candidate work to preserve Planner time.
//   5. Bound every cache, candidate set and online phase by memory/time budgets.
//   6. Preserve every opened task and return an atomic, duplicate-free schedule.
//
// Only this participant-editable Scheduler file is required.  The official
// TaskScheduler.h can remain unchanged.

#include "TaskScheduler.h"

#include "const.h"
#include "scheduler.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cctype>
#include <cstdint>
#include <deque>
#include <iostream>
#include <limits>
#include <numeric>
#include <queue>
#include <string>
#include <thread>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include <exception>
#include <memory>
#include <tuple>

namespace maze_last_exact_all {

namespace detail {

std::string lower_copy(std::string value)
{
    std::transform(value.begin(), value.end(), value.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return value;
}

int clamp_orientation(int orientation)
{
    return (orientation >= 0 && orientation < 4) ? orientation : 0;
}

}  // namespace detail

class Engine
{
public:
    explicit Engine(SharedEnvironment* shared_env) : env(shared_env) {}
    ~Engine() = default;

    void initialize(int preprocess_time_limit)
    {
        use_default_scheduler_ = !is_custom_maze();
        oriented_cache_.clear();
        oriented_fifo_.clear();

        if (use_default_scheduler_) {
            const int limit = std::max(
                1,
                preprocess_time_limit / 2 -
                    DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE);
            DefaultPlanner::schedule_initialize(limit, env);
            return;
        }

        const std::size_t oriented_bytes = std::max<std::size_t>(
            1, env->map.size() * 4ULL * sizeof(int));
        max_oriented_tables_ = std::max<std::size_t>(
            16,
            std::min<std::size_t>(
                512,
                (128ULL * 1024ULL * 1024ULL) / oriented_bytes));
    }

    void plan(int time_limit, std::vector<int>& proposed_schedule)
    {
        if (use_default_scheduler_) {
            const int limit = std::max(
                1,
                time_limit / 2 -
                    DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE);
            DefaultPlanner::schedule_plan(limit, proposed_schedule, env);
            return;
        }

        const int usable_ms = std::max(1, time_limit - 2);
        const int budget_ms = std::max(
            1,
            std::min(
                usable_ms,
                static_cast<int>(
                    std::floor(time_limit * kSchedulerTimeFraction))));
        deadline_ = env->plan_start_time +
            std::chrono::milliseconds(budget_ms);

        try {
            custom_plan(proposed_schedule);
        } catch (const std::exception& error) {
            std::cerr << "[NMS_MAZE_LAST][exact_all] exception: "
                      << error.what()
                      << "; incumbent schedule retained\n";
        } catch (...) {
            std::cerr << "[NMS_MAZE_LAST][exact_all] unknown exception; "
                         "incumbent schedule retained\n";
        }
    }

private:
    static constexpr int kInf = 0x1fffffff;
    static constexpr double kHuge = 1.0e12;
    static constexpr int kMaxCustomSide = 199;
    static constexpr std::uint64_t kMaxCustomCells = 40000ULL;
    static constexpr double kSchedulerTimeFraction = 0.35;
    static constexpr int kSwitchPenaltyActions = 4;

    struct RouteResult {
        double cost = kHuge;
        std::array<int, 4> final_cost{{kInf, kInf, kInf, kInf}};
        int terminal_location = -1;
    };

    SharedEnvironment* env = nullptr;
    bool use_default_scheduler_ = true;
    std::chrono::steady_clock::time_point deadline_{};
    std::unordered_map<std::uint64_t, std::vector<int>> oriented_cache_;
    std::deque<std::uint64_t> oriented_fifo_;
    std::size_t max_oriented_tables_ = 64;

    bool valid_cell(int location) const
    {
        return env != nullptr &&
               location >= 0 &&
               location < static_cast<int>(env->map.size()) &&
               env->map[location] == 0;
    }

    bool is_custom_maze() const
    {
        if (env == nullptr || env->rows <= 0 || env->cols <= 0 ||
            env->map.empty()) {
            return false;
        }
        const std::string name = detail::lower_copy(env->map_name);
        if (name.find("maze") == std::string::npos) return false;
        if (env->rows > kMaxCustomSide || env->cols > kMaxCustomSide) {
            return false;
        }
        if (static_cast<std::uint64_t>(env->map.size()) > kMaxCustomCells) {
            return false;
        }
        return true;
    }

    bool time_exhausted(int reserve_ms = 1) const
    {
        return std::chrono::steady_clock::now() +
                   std::chrono::milliseconds(reserve_ms) >=
               deadline_;
    }

    void ensure_schedule_shape(std::vector<int>& schedule) const
    {
        if (env == nullptr) {
            schedule.clear();
            return;
        }
        if (schedule.size() !=
            static_cast<std::size_t>(env->num_of_agents)) {
            if (env->curr_task_schedule.size() ==
                static_cast<std::size_t>(env->num_of_agents)) {
                schedule = env->curr_task_schedule;
            } else {
                schedule.assign(env->num_of_agents, -1);
            }
        }
    }

    const std::vector<int>* oriented_table(
        int target,
        int final_orientation)
    {
        if (!valid_cell(target)) return nullptr;
        final_orientation = detail::clamp_orientation(final_orientation);
        const std::uint64_t key =
            (static_cast<std::uint64_t>(target) << 2U) |
            static_cast<std::uint64_t>(final_orientation);

        auto found = oriented_cache_.find(key);
        if (found != oriented_cache_.end()) return &found->second;
        if (time_exhausted(2)) return nullptr;

        const int state_count = static_cast<int>(env->map.size()) * 4;
        std::vector<int> dist(state_count, kInf);
        std::queue<int> q;
        const int goal_state = target * 4 + final_orientation;
        dist[goal_state] = 0;
        q.push(goal_state);

        std::size_t expanded = 0;
        while (!q.empty()) {
            if ((expanded & 4095U) == 0U && time_exhausted(1)) {
                return nullptr;
            }

            const int state = q.front();
            q.pop();
            const int loc = state / 4;
            const int ori = state % 4;
            const int next_distance = dist[state] + 1;

            const int p1 = loc * 4 + ((ori + 1) & 3);
            const int p2 = loc * 4 + ((ori + 3) & 3);
            if (dist[p1] > next_distance) {
                dist[p1] = next_distance;
                q.push(p1);
            }
            if (dist[p2] > next_distance) {
                dist[p2] = next_distance;
                q.push(p2);
            }

            int previous = -1;
            if (ori == 0) previous = loc - 1;
            else if (ori == 1) previous = loc - env->cols;
            else if (ori == 2) previous = loc + 1;
            else previous = loc + env->cols;

            bool geometrically_valid = false;
            if (valid_cell(previous)) {
                const int lr = loc / env->cols;
                const int lc = loc % env->cols;
                const int pr = previous / env->cols;
                const int pc = previous % env->cols;
                if (ori == 0) geometrically_valid = (pr == lr && pc + 1 == lc);
                else if (ori == 1) geometrically_valid = (pr + 1 == lr && pc == lc);
                else if (ori == 2) geometrically_valid = (pr == lr && pc == lc + 1);
                else geometrically_valid = (pr == lr + 1 && pc == lc);
            }

            if (geometrically_valid) {
                const int predecessor_state = previous * 4 + ori;
                if (dist[predecessor_state] > next_distance) {
                    dist[predecessor_state] = next_distance;
                    q.push(predecessor_state);
                }
            }
            ++expanded;
        }

        while (oriented_cache_.size() >= max_oriented_tables_ &&
               !oriented_fifo_.empty()) {
            oriented_cache_.erase(oriented_fifo_.front());
            oriented_fifo_.pop_front();
        }
        oriented_fifo_.push_back(key);
        auto inserted = oriented_cache_.emplace(key, std::move(dist));
        return &inserted.first->second;
    }

    RouteResult route_cost(int agent_id, const Task& task)
    {
        RouteResult result;
        if (env == nullptr || agent_id < 0 ||
            agent_id >= static_cast<int>(env->curr_states.size())) {
            return result;
        }
        if (task.idx_next_loc < 0 ||
            task.idx_next_loc >= static_cast<int>(task.locations.size())) {
            return result;
        }

        int current_location = env->curr_states[agent_id].location;
        const int current_orientation = detail::clamp_orientation(
            env->curr_states[agent_id].orientation);
        if (!valid_cell(current_location)) return result;

        std::array<int, 4> dp{{kInf, kInf, kInf, kInf}};
        dp[current_orientation] = 0;

        for (int index = task.idx_next_loc;
             index < static_cast<int>(task.locations.size());
             ++index) {
            const int target = task.locations[index];
            if (!valid_cell(target)) return result;

            std::array<int, 4> next{{kInf, kInf, kInf, kInf}};
            for (int final_orientation = 0;
                 final_orientation < 4;
                 ++final_orientation) {
                const std::vector<int>* table = oriented_table(
                    target, final_orientation);
                if (table == nullptr) return result;

                for (int start_orientation = 0;
                     start_orientation < 4;
                     ++start_orientation) {
                    if (dp[start_orientation] >= kInf) continue;
                    const int state_index =
                        current_location * 4 + start_orientation;
                    const int segment = (*table)[state_index];
                    if (segment >= kInf) continue;
                    next[final_orientation] = std::min(
                        next[final_orientation],
                        dp[start_orientation] + segment);
                }
            }
            dp = next;
            current_location = target;
        }

        result.final_cost = dp;
        result.terminal_location = current_location;
        const int best = *std::min_element(dp.begin(), dp.end());
        if (best < kInf) result.cost = static_cast<double>(best);
        return result;
    }

    std::vector<int> eligible_agents(
        const std::vector<int>& incumbent) const
    {
        std::vector<int> agents;
        if (env == nullptr) return agents;

        for (int agent = 0; agent < env->num_of_agents; ++agent) {
            const int task_id = agent < static_cast<int>(incumbent.size())
                ? incumbent[agent]
                : -1;
            if (task_id < 0) {
                agents.push_back(agent);
                continue;
            }

            auto found = env->task_pool.find(task_id);
            if (found == env->task_pool.end() ||
                found->second.idx_next_loc >=
                    static_cast<int>(found->second.locations.size()) ||
                found->second.idx_next_loc == 0) {
                agents.push_back(agent);
            }
        }
        return agents;
    }

    std::vector<int> eligible_tasks() const
    {
        std::vector<int> tasks;
        if (env == nullptr) return tasks;
        tasks.reserve(env->task_pool.size());
        for (const auto& entry : env->task_pool) {
            const Task& task = entry.second;
            if (task.idx_next_loc == 0 &&
                task.idx_next_loc < static_cast<int>(task.locations.size()) &&
                !task.locations.empty()) {
                tasks.push_back(entry.first);
            }
        }
        std::sort(tasks.begin(), tasks.end());
        return tasks;
    }

    static std::vector<int> hungarian(
        const std::vector<std::vector<double>>& input)
    {
        const int n = static_cast<int>(input.size());
        if (n == 0) return {};
        const int original_m = static_cast<int>(input.front().size());
        const int m = std::max(n, original_m);

        std::vector<std::vector<double>> a(
            n, std::vector<double>(m, kHuge / 2.0));
        for (int i = 0; i < n; ++i) {
            for (int j = 0; j < original_m; ++j) a[i][j] = input[i][j];
        }

        std::vector<double> u(n + 1, 0.0), v(m + 1, 0.0);
        std::vector<int> p(m + 1, 0), way(m + 1, 0);
        for (int i = 1; i <= n; ++i) {
            p[0] = i;
            int j0 = 0;
            std::vector<double> minv(m + 1, kHuge);
            std::vector<char> used(m + 1, false);
            do {
                used[j0] = true;
                const int i0 = p[j0];
                double delta = kHuge;
                int j1 = 0;
                for (int j = 1; j <= m; ++j) {
                    if (used[j]) continue;
                    const double cur = a[i0 - 1][j - 1] - u[i0] - v[j];
                    if (cur < minv[j]) {
                        minv[j] = cur;
                        way[j] = j0;
                    }
                    if (minv[j] < delta) {
                        delta = minv[j];
                        j1 = j;
                    }
                }
                if (!std::isfinite(delta) || delta >= kHuge / 4.0) break;
                for (int j = 0; j <= m; ++j) {
                    if (used[j]) {
                        u[p[j]] += delta;
                        v[j] -= delta;
                    } else {
                        minv[j] -= delta;
                    }
                }
                j0 = j1;
            } while (p[j0] != 0);

            do {
                const int j1 = way[j0];
                p[j0] = p[j1];
                j0 = j1;
            } while (j0 != 0);
        }

        std::vector<int> assignment(n, -1);
        for (int j = 1; j <= m; ++j) {
            if (p[j] > 0 && p[j] <= n) assignment[p[j] - 1] = j - 1;
        }
        return assignment;
    }

    void custom_plan(std::vector<int>& proposed_schedule)
    {
        ensure_schedule_shape(proposed_schedule);
        const std::vector<int> incumbent = proposed_schedule;
        const std::vector<int> agents = eligible_agents(incumbent);
        const std::vector<int> tasks = eligible_tasks();
        if (agents.empty() || tasks.empty()) return;

        std::vector<std::vector<double>> cost(
            agents.size(), std::vector<double>(tasks.size(), kHuge));

        for (std::size_t agent_index = 0;
             agent_index < agents.size();
             ++agent_index) {
            for (std::size_t task_index = 0;
                 task_index < tasks.size();
                 ++task_index) {
                if (time_exhausted(3)) return;
                auto found = env->task_pool.find(tasks[task_index]);
                if (found == env->task_pool.end()) continue;

                const RouteResult route = route_cost(
                    agents[agent_index], found->second);
                if (route.cost >= kHuge / 2.0) continue;

                double value = route.cost;
                const int old_task =
                    agents[agent_index] < static_cast<int>(incumbent.size())
                        ? incumbent[agents[agent_index]]
                        : -1;
                if (old_task >= 0 && old_task != tasks[task_index]) {
                    value += kSwitchPenaltyActions;
                }
                cost[agent_index][task_index] = value;
            }
        }

        if (time_exhausted(3)) return;
        const std::vector<int> assignment = hungarian(cost);
        if (assignment.size() != agents.size()) return;

        std::vector<int> candidate = incumbent;
        ensure_schedule_shape(candidate);
        for (int agent : agents) candidate[agent] = -1;

        std::unordered_set<int> used_tasks;
        used_tasks.reserve(tasks.size() * 2U + 1U);
        for (std::size_t agent_index = 0;
             agent_index < agents.size();
             ++agent_index) {
            const int column = assignment[agent_index];
            if (column < 0 || column >= static_cast<int>(tasks.size())) continue;
            if (cost[agent_index][column] >= kHuge / 4.0) continue;
            const int task_id = tasks[column];
            if (!used_tasks.insert(task_id).second) return;
            candidate[agents[agent_index]] = task_id;
        }

        proposed_schedule.swap(candidate);
    }
};

}  // namespace maze_last_exact_all

namespace maze_last_v5_t4 {

namespace detail {

constexpr int kInf = 268435455;
constexpr double kLarge = 1.0e20;

bool valid_cell(const SharedEnvironment* env, int loc)
{
    return env != nullptr && loc >= 0 &&
           loc < static_cast<int>(env->map.size()) && env->map[loc] == 0;
}

std::vector<int> neighbors(const SharedEnvironment* env, int loc)
{
    std::vector<int> out;
    if (!valid_cell(env, loc) || env->cols <= 0) return out;
    const int row = loc / env->cols;
    const int col = loc % env->cols;
    out.reserve(4);
    if (col + 1 < env->cols && valid_cell(env, loc + 1)) out.push_back(loc + 1);
    if (row + 1 < env->rows && valid_cell(env, loc + env->cols)) out.push_back(loc + env->cols);
    if (col > 0 && valid_cell(env, loc - 1)) out.push_back(loc - 1);
    if (row > 0 && valid_cell(env, loc - env->cols)) out.push_back(loc - env->cols);
    return out;
}

int manhattan(const SharedEnvironment* env, int a, int b)
{
    if (env == nullptr || env->cols <= 0 || a < 0 || b < 0) return kInf;
    return std::abs(a / env->cols - b / env->cols) +
           std::abs(a % env->cols - b % env->cols);
}

bool is_maze(const SharedEnvironment* env)
{
    if (env == nullptr || env->map_name.empty()) return false;
    std::string value = env->map_name;
    std::transform(value.begin(), value.end(), value.begin(),
        [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return value.find("maze") != std::string::npos;
}

int direction_for_transition(int from, int to, int cols)
{
    const int delta = to - from;
    if (delta == 1) return 0;
    if (delta == cols) return 1;
    if (delta == -1) return 2;
    if (delta == -cols) return 3;
    return -1;
}

int quarter_turns(int from, int to)
{
    if (from < 0 || to < 0) return 0;
    const int diff = std::abs(((to - from) % 4 + 4) % 4);
    return std::min(diff, 4 - diff);
}

void sort_unique(std::vector<int>& values)
{
    std::sort(values.begin(), values.end());
    values.erase(std::unique(values.begin(), values.end()), values.end());
}

}  // namespace detail

class Engine
{
public:
    explicit Engine(SharedEnvironment* shared_env) : env(shared_env) {}
    ~Engine() = default;

    void initialize(int preprocess_time_limit)
    {
        use_default_ = env == nullptr || !detail::is_maze(env) ||
            env->rows >= 200 || env->cols >= 200 ||
            static_cast<std::uint64_t>(env->map.size()) >= 40000ULL;

        if (use_default_) {
            const int limit = std::max(1, preprocess_time_limit / 2 -
                DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE);
            if (env != nullptr) DefaultPlanner::schedule_initialize(limit, env);
            return;
        }

        const int oracle_budget = std::max(
            1, std::min(preprocess_time_limit / 10, 10000));
        oracle_.reset(env, 512, oracle_budget);
        stat_calls_ = 0;
        stat_total_ms_ = 0.0;
        stat_max_ms_ = 0.0;
        stat_pairs_ = 0;
        stat_fallbacks_ = 0;
        std::cerr << "[NMS_MAZE_LAST] v5_t4 initialized threads=4\n";
    }

    void plan(int time_limit, std::vector<int>& schedule)
    {
        ensure_shape(schedule);
        if (use_default_) {
            const int limit = std::max(1, time_limit / 2 -
                DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE);
            DefaultPlanner::schedule_plan(limit, schedule, env);
            return;
        }

        const std::vector<int> incumbent = schedule;
        const auto now = std::chrono::steady_clock::now();
        auto start = now;
        if (env != nullptr && env->plan_start_time.time_since_epoch().count() != 0) {
            start = env->plan_start_time;
        }
        const int budget_ms = std::max(
            2, static_cast<int>(std::floor(std::max(1, time_limit) * 0.25)));
        deadline_ = start + std::chrono::milliseconds(budget_ms);

        try {
            rematch(schedule);
        } catch (const std::exception& error) {
            schedule = incumbent;
            std::cerr << "[NMS_MAZE_LAST][v5_t4] exception: " << error.what()
                      << "; incumbent retained\n";
        } catch (...) {
            schedule = incumbent;
            std::cerr << "[NMS_MAZE_LAST][v5_t4] unknown exception; incumbent retained\n";
        }
        deadline_ = {};
    }

private:
    struct Route {
        double pickup_steps = detail::kLarge;
        double tail_steps = detail::kLarge;
        std::vector<int> pickup_cells;
        std::vector<int> pickup_adjacent;
        std::vector<int> tail_cells;
        std::vector<int> tail_adjacent;
    };

    struct Candidate {
        int task_id = -1;
        double predicted = detail::kLarge;
        Route route;
    };

    class DistanceOracle {
    public:
        void reset(SharedEnvironment* env,
                   std::size_t requested_sources,
                   int /*preprocess_budget_ms*/)
        {
            env_ = env;
            cache_.clear();
            fifo_.clear();
            const std::size_t cells = env_ == nullptr ? 0 : env_->map.size();
            const std::size_t bytes = std::max<std::size_t>(1, cells * sizeof(int));
            const std::size_t memory_limit = std::max<std::size_t>(
                1, (128ULL * 1024ULL * 1024ULL) / bytes);
            max_sources_ = std::max<std::size_t>(
                1, std::min(requested_sources, memory_limit));
        }

        bool prepare_sources(const std::vector<int>& sources,
                             std::chrono::steady_clock::time_point deadline)
        {
            std::vector<int> unique;
            unique.reserve(sources.size());
            for (int source : sources) {
                if (detail::valid_cell(env_, source)) unique.push_back(source);
            }
            detail::sort_unique(unique);
            if (unique.size() > max_sources_) return false;

            for (int source : unique) {
                if (cache_.find(source) != cache_.end()) continue;
                if (std::chrono::steady_clock::now() +
                        std::chrono::milliseconds(1) >= deadline) {
                    return false;
                }
                std::vector<int> table;
                if (!bfs_until(source, deadline, table)) return false;
                if (cache_.size() >= max_sources_ && !fifo_.empty()) {
                    cache_.erase(fifo_.front());
                    fifo_.pop_front();
                }
                fifo_.push_back(source);
                cache_.emplace(source, std::move(table));
            }
            return true;
        }

        int distance(int source, int target)
        {
            if (!detail::valid_cell(env_, source) ||
                !detail::valid_cell(env_, target)) return detail::kInf;
            const auto& table = distances_from(target);
            return table[source];
        }

        std::vector<int> shortest_path(int source, int target)
        {
            std::vector<int> path;
            if (!detail::valid_cell(env_, source) ||
                !detail::valid_cell(env_, target)) return path;
            if (source == target) return {source};

            const auto& table = distances_from(target);
            if (table[source] >= detail::kInf) return path;
            int current = source;
            path.push_back(current);
            while (current != target) {
                int best = -1;
                int best_distance = table[current];
                for (int next : detail::neighbors(env_, current)) {
                    if (table[next] < best_distance ||
                        (table[next] == best_distance && (best < 0 || next < best))) {
                        best = next;
                        best_distance = table[next];
                    }
                }
                if (best < 0 || best_distance >= table[current]) {
                    path.clear();
                    return path;
                }
                current = best;
                path.push_back(current);
            }
            return path;
        }

    private:
        SharedEnvironment* env_ = nullptr;
        std::size_t max_sources_ = 1;
        std::unordered_map<int, std::vector<int>> cache_;
        std::deque<int> fifo_;

        bool bfs_until(int source,
                       std::chrono::steady_clock::time_point deadline,
                       std::vector<int>& dist) const
        {
            dist.assign(env_->map.size(), detail::kInf);
            std::queue<int> q;
            dist[source] = 0;
            q.push(source);
            std::size_t expanded = 0;
            while (!q.empty()) {
                if ((expanded & 4095U) == 0U &&
                    std::chrono::steady_clock::now() >= deadline) {
                    dist.clear();
                    return false;
                }
                const int current = q.front();
                q.pop();
                const int next_distance = dist[current] + 1;
                for (int next : detail::neighbors(env_, current)) {
                    if (dist[next] <= next_distance) continue;
                    dist[next] = next_distance;
                    q.push(next);
                }
                ++expanded;
            }
            return true;
        }

        std::vector<int> bfs(int source) const
        {
            std::vector<int> dist(env_->map.size(), detail::kInf);
            std::queue<int> q;
            dist[source] = 0;
            q.push(source);
            while (!q.empty()) {
                const int current = q.front();
                q.pop();
                const int next_distance = dist[current] + 1;
                for (int next : detail::neighbors(env_, current)) {
                    if (dist[next] <= next_distance) continue;
                    dist[next] = next_distance;
                    q.push(next);
                }
            }
            return dist;
        }

        const std::vector<int>& distances_from(int source)
        {
            auto found = cache_.find(source);
            if (found != cache_.end()) return found->second;
            if (cache_.size() >= max_sources_ && !fifo_.empty()) {
                cache_.erase(fifo_.front());
                fifo_.pop_front();
            }
            fifo_.push_back(source);
            auto inserted = cache_.emplace(source, bfs(source));
            return inserted.first->second;
        }
    };

    SharedEnvironment* env = nullptr;
    bool use_default_ = false;
    DistanceOracle oracle_;
    std::chrono::steady_clock::time_point deadline_{};
    std::uint64_t stat_calls_ = 0;
    std::uint64_t stat_pairs_ = 0;
    std::uint64_t stat_fallbacks_ = 0;
    double stat_total_ms_ = 0.0;
    double stat_max_ms_ = 0.0;

    bool deadline_near(int guard_ms = 2) const
    {
        return deadline_.time_since_epoch().count() != 0 &&
               std::chrono::steady_clock::now() +
                   std::chrono::milliseconds(std::max(0, guard_ms)) >=
                   deadline_;
    }

    void ensure_shape(std::vector<int>& schedule) const
    {
        if (env == nullptr) {
            schedule.clear();
            return;
        }
        if (schedule.size() == static_cast<std::size_t>(env->num_of_agents)) return;
        if (env->curr_task_schedule.size() ==
            static_cast<std::size_t>(env->num_of_agents)) {
            schedule = env->curr_task_schedule;
        } else {
            schedule.assign(env->num_of_agents, -1);
        }
    }

    std::vector<int> reoptimizable_agents(
        const std::vector<int>& schedule) const
    {
        std::vector<int> agents;
        agents.reserve(env->num_of_agents);
        for (int agent = 0; agent < env->num_of_agents; ++agent) {
            const int task_id = agent < static_cast<int>(schedule.size())
                ? schedule[agent]
                : -1;
            if (task_id < 0) {
                agents.push_back(agent);
                continue;
            }
            auto found = env->task_pool.find(task_id);
            if (found != env->task_pool.end() &&
                found->second.idx_next_loc == 0) {
                agents.push_back(agent);
            }
        }
        return agents;
    }

    std::vector<int> unopened_tasks() const
    {
        std::vector<int> tasks;
        tasks.reserve(env->task_pool.size());
        for (const auto& item : env->task_pool) {
            const Task& task = item.second;
            if (task.t_completed >= 0 || task.idx_next_loc != 0 ||
                task.locations.empty()) continue;
            tasks.push_back(item.first);
        }
        std::sort(tasks.begin(), tasks.end());
        return tasks;
    }

    bool prepare_sources(const std::vector<int>& agents,
                         const std::vector<int>& tasks)
    {
        std::vector<int> sources;
        sources.reserve(agents.size() + tasks.size() * 3U);
        for (int agent : agents) {
            if (agent >= 0 && agent < static_cast<int>(env->curr_states.size())) {
                sources.push_back(env->curr_states[agent].location);
            }
        }
        for (int task_id : tasks) {
            auto found = env->task_pool.find(task_id);
            if (found == env->task_pool.end()) continue;
            sources.insert(sources.end(), found->second.locations.begin(),
                           found->second.locations.end());
        }
        return oracle_.prepare_sources(sources, deadline_);
    }

    double primitive_steps(const std::vector<int>& path, int& orientation) const
    {
        if (path.size() < 2U) return 0.0;
        double steps = 0.0;
        for (std::size_t index = 1; index < path.size(); ++index) {
            const int direction = detail::direction_for_transition(
                path[index - 1], path[index], env->cols);
            if (direction < 0) return detail::kLarge;
            steps += detail::quarter_turns(orientation, direction);
            steps += 1.0;
            orientation = direction;
        }
        return steps;
    }

    void parallel_lane_cells(const std::vector<int>& path,
                             std::vector<int>& adjacent) const
    {
        for (std::size_t index = 1; index < path.size(); ++index) {
            const int from = path[index - 1];
            const int to = path[index];
            const int fr = from / env->cols;
            const int fc = from % env->cols;
            const int tr = to / env->cols;
            const int tc = to % env->cols;
            if (fr == tr && std::abs(fc - tc) == 1) {
                for (int row : {fr - 1, fr + 1}) {
                    if (row < 0 || row >= env->rows) continue;
                    const int a = row * env->cols + fc;
                    const int b = row * env->cols + tc;
                    if (detail::valid_cell(env, a) && detail::valid_cell(env, b)) {
                        adjacent.push_back(a);
                        adjacent.push_back(b);
                    }
                }
            } else if (fc == tc && std::abs(fr - tr) == 1) {
                for (int col : {fc - 1, fc + 1}) {
                    if (col < 0 || col >= env->cols) continue;
                    const int a = fr * env->cols + col;
                    const int b = tr * env->cols + col;
                    if (detail::valid_cell(env, a) && detail::valid_cell(env, b)) {
                        adjacent.push_back(a);
                        adjacent.push_back(b);
                    }
                }
            }
        }
    }

    Route route(int agent, int task_id)
    {
        Route result;
        auto found = env->task_pool.find(task_id);
        if (found == env->task_pool.end() || agent < 0 ||
            agent >= static_cast<int>(env->curr_states.size())) return result;
        const Task& task = found->second;
        if (task.idx_next_loc < 0 ||
            task.idx_next_loc >= static_cast<int>(task.locations.size())) {
            return result;
        }

        int current = env->curr_states[agent].location;
        int orientation = ((env->curr_states[agent].orientation % 4) + 4) % 4;
        result.pickup_steps = 0.0;
        result.tail_steps = 0.0;

        for (int index = task.idx_next_loc;
             index < static_cast<int>(task.locations.size());
             ++index) {
            const std::vector<int> path = oracle_.shortest_path(
                current, task.locations[index]);
            if (path.empty()) {
                result.pickup_steps = detail::kLarge;
                result.tail_steps = detail::kLarge;
                return result;
            }
            const double segment = primitive_steps(path, orientation);
            if (!std::isfinite(segment) || segment >= detail::kLarge / 2.0) {
                result.pickup_steps = detail::kLarge;
                result.tail_steps = detail::kLarge;
                return result;
            }
            std::vector<int> adjacent;
            parallel_lane_cells(path, adjacent);
            if (index == task.idx_next_loc) {
                result.pickup_steps += segment;
                result.pickup_cells.insert(result.pickup_cells.end(),
                                           path.begin(), path.end());
                result.pickup_adjacent.insert(result.pickup_adjacent.end(),
                                              adjacent.begin(), adjacent.end());
            } else {
                result.tail_steps += segment;
                result.tail_cells.insert(result.tail_cells.end(),
                                         path.begin(), path.end());
                result.tail_adjacent.insert(result.tail_adjacent.end(),
                                            adjacent.begin(), adjacent.end());
            }
            current = task.locations[index];
        }

        detail::sort_unique(result.pickup_cells);
        detail::sort_unique(result.pickup_adjacent);
        detail::sort_unique(result.tail_cells);
        detail::sort_unique(result.tail_adjacent);
        auto erase_primary = [](std::vector<int>& adjacent,
                                const std::vector<int>& primary) {
            adjacent.erase(std::remove_if(adjacent.begin(), adjacent.end(),
                [&](int loc) {
                    return std::binary_search(primary.begin(), primary.end(), loc);
                }), adjacent.end());
        };
        erase_primary(result.pickup_adjacent, result.pickup_cells);
        erase_primary(result.tail_adjacent, result.tail_cells);
        return result;
    }

    double route_density(int agent,
                         const std::vector<int>& primary,
                         const std::vector<int>& adjacent) const
    {
        if (primary.empty()) return 0.0;
        constexpr double adjacent_weight = 0.5;
        constexpr double waiting_extra = 2.0;
        const double denominator = std::max(
            1.0,
            static_cast<double>(primary.size()) +
                adjacent_weight * static_cast<double>(adjacent.size()));

        const std::vector<State>* physical = &env->curr_states;
        if (env->system_states.size() ==
            static_cast<std::size_t>(env->num_of_agents)) {
            physical = &env->system_states;
        }

        double load = 0.0;
        for (int other = 0;
             other < env->num_of_agents &&
             other < static_cast<int>(physical->size());
             ++other) {
            if (other == agent) continue;
            const State& state = (*physical)[other];
            const bool on_primary = std::binary_search(
                primary.begin(), primary.end(), state.location);
            const bool on_adjacent = !on_primary && std::binary_search(
                adjacent.begin(), adjacent.end(), state.location);
            if (!on_primary && !on_adjacent) continue;
            const double weight = on_primary ? 1.0 : adjacent_weight;
            load += weight;
            if (state.delay.inDelay || state.current_action == Action::W) {
                load += waiting_extra * weight;
            }
        }
        return load / denominator;
    }

    double predicted_cost(int agent, const Route& route_value) const
    {
        constexpr double threshold = 0.10;
        constexpr double pickup_alpha = 10.0;
        constexpr double tail_alpha = 4.0;
        const double pickup_density = route_density(
            agent, route_value.pickup_cells, route_value.pickup_adjacent);
        const double tail_density = route_density(
            agent, route_value.tail_cells, route_value.tail_adjacent);
        const double pickup_excess = std::max(0.0, pickup_density - threshold);
        const double tail_excess = std::max(0.0, tail_density - threshold);
        return route_value.pickup_steps * (1.0 + pickup_alpha * pickup_excess) +
               route_value.tail_steps * (1.0 + tail_alpha * tail_excess);
    }

    double exact_freeflow_cost(int agent, int task_id)
    {
        auto found = env->task_pool.find(task_id);
        if (found == env->task_pool.end() || agent < 0 ||
            agent >= static_cast<int>(env->curr_states.size())) {
            return detail::kLarge;
        }
        const Task& task = found->second;
        int current = env->curr_states[agent].location;
        long long total = 0;
        for (int index = task.idx_next_loc;
             index < static_cast<int>(task.locations.size());
             ++index) {
            const int distance = oracle_.distance(current, task.locations[index]);
            if (distance >= detail::kInf) return detail::kLarge;
            total += distance;
            if (total >= detail::kInf) return detail::kLarge;
            current = task.locations[index];
        }
        return static_cast<double>(total);
    }

    static std::vector<int> hungarian(
        const std::vector<std::vector<double>>& cost)
    {
        const int rows = static_cast<int>(cost.size());
        if (rows == 0) return {};
        const int cols = static_cast<int>(cost.front().size());
        if (cols < rows) return std::vector<int>(rows, -1);

        const double inf = 1.0e100;
        std::vector<double> u(rows + 1, 0.0), v(cols + 1, 0.0);
        std::vector<int> p(cols + 1, 0), way(cols + 1, 0);
        for (int row = 1; row <= rows; ++row) {
            p[0] = row;
            int col0 = 0;
            std::vector<double> minv(cols + 1, inf);
            std::vector<char> used(cols + 1, false);
            do {
                used[col0] = true;
                const int row0 = p[col0];
                double delta = inf;
                int col1 = 0;
                for (int col = 1; col <= cols; ++col) {
                    if (used[col]) continue;
                    const double current =
                        cost[row0 - 1][col - 1] - u[row0] - v[col];
                    if (current < minv[col]) {
                        minv[col] = current;
                        way[col] = col0;
                    }
                    if (minv[col] < delta) {
                        delta = minv[col];
                        col1 = col;
                    }
                }
                if (!std::isfinite(delta)) break;
                for (int col = 0; col <= cols; ++col) {
                    if (used[col]) {
                        u[p[col]] += delta;
                        v[col] -= delta;
                    } else {
                        minv[col] -= delta;
                    }
                }
                col0 = col1;
            } while (p[col0] != 0);

            do {
                const int col1 = way[col0];
                p[col0] = p[col1];
                col0 = col1;
            } while (col0 != 0);
        }

        std::vector<int> assignment(rows, -1);
        for (int col = 1; col <= cols; ++col) {
            if (p[col] > 0 && p[col] <= rows) {
                assignment[p[col] - 1] = col - 1;
            }
        }
        return assignment;
    }

    void record(double elapsed_ms, std::uint64_t pairs, bool fallback)
    {
        ++stat_calls_;
        stat_total_ms_ += elapsed_ms;
        stat_max_ms_ = std::max(stat_max_ms_, elapsed_ms);
        stat_pairs_ += pairs;
        if (fallback) ++stat_fallbacks_;
        if (stat_calls_ % 100U == 0U) {
            std::cerr << "[NMS_MAZE_LAST][v5_t4] calls=" << stat_calls_
                      << " avg_ms=" << stat_total_ms_ / stat_calls_
                      << " max_ms=" << stat_max_ms_
                      << " pairs=" << stat_pairs_
                      << " fallbacks=" << stat_fallbacks_ << '\n';
        }
    }

    void rematch(std::vector<int>& schedule)
    {
        const auto started = std::chrono::steady_clock::now();
        const std::vector<int> original = schedule;
        const std::vector<int> agents = reoptimizable_agents(original);
        const std::vector<int> tasks = unopened_tasks();
        if (agents.empty() || tasks.empty()) {
            record(0.0, 0, false);
            return;
        }

        const bool parallel_safe = prepare_sources(agents, tasks);
        if (deadline_near()) {
            schedule = original;
            record(std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - started).count(), 0, true);
            return;
        }

        const int rows = static_cast<int>(agents.size());
        const int task_cols = static_cast<int>(tasks.size());
        const int dummy_cols = std::max(0, rows - task_cols);
        const int cols = task_cols + dummy_cols;
        constexpr double blocked = 1.0e12;
        constexpr double dummy = 1.0e11;

        std::unordered_map<int, int> task_column;
        task_column.reserve(tasks.size() * 2U + 1U);
        for (int col = 0; col < task_cols; ++col) task_column[tasks[col]] = col;

        std::vector<int> old_assignment(env->num_of_agents, -1);
        for (int agent : agents) old_assignment[agent] = original[agent];

        std::vector<std::vector<double>> cost(
            rows, std::vector<double>(cols, blocked));
        std::vector<std::vector<Candidate>> candidates(
            rows, std::vector<Candidate>(task_cols));
        std::atomic<int> next_row{0};
        std::atomic<bool> aborted{false};
        std::atomic<std::uint64_t> pair_count{0};

        auto worker = [&]() {
            try {
                while (!aborted.load(std::memory_order_relaxed)) {
                    const int row = next_row.fetch_add(1);
                    if (row >= rows) break;
                    if (deadline_near()) {
                        aborted.store(true);
                        break;
                    }

                    const int agent = agents[row];
                    const int old_task = old_assignment[agent];
                    std::vector<std::pair<double, int>> ranked;
                    ranked.reserve(tasks.size());
                    for (int task_id : tasks) {
                        ranked.emplace_back(
                            exact_freeflow_cost(agent, task_id), task_id);
                    }
                    std::sort(ranked.begin(), ranked.end(),
                        [](const auto& lhs, const auto& rhs) {
                            if (lhs.first != rhs.first) return lhs.first < rhs.first;
                            return lhs.second < rhs.second;
                        });

                    std::vector<int> shortlist;
                    shortlist.reserve(33);
                    for (int index = 0;
                         index < 32 && index < static_cast<int>(ranked.size());
                         ++index) {
                        if (ranked[index].first < detail::kLarge / 2.0) {
                            shortlist.push_back(ranked[index].second);
                        }
                    }
                    if (old_task >= 0 && task_column.count(old_task) &&
                        std::find(shortlist.begin(), shortlist.end(), old_task) ==
                            shortlist.end()) {
                        shortlist.push_back(old_task);
                    }

                    for (int task_id : shortlist) {
                        if (deadline_near()) {
                            aborted.store(true);
                            break;
                        }
                        const int col = task_column[task_id];
                        Candidate evaluation;
                        evaluation.task_id = task_id;
                        evaluation.route = route(agent, task_id);
                        evaluation.predicted = predicted_cost(
                            agent, evaluation.route);
                        if (old_task >= 0 && task_id != old_task) {
                            evaluation.predicted += 4.0;
                        }
                        if (std::isfinite(evaluation.predicted) &&
                            evaluation.predicted < blocked / 2.0) {
                            cost[row][col] = evaluation.predicted;
                            candidates[row][col] = std::move(evaluation);
                            pair_count.fetch_add(1);
                        }
                    }
                    for (int col = task_cols; col < cols; ++col) {
                        cost[row][col] = dummy +
                            static_cast<double>(row) * 1.0e-6;
                    }
                }
            } catch (...) {
                aborted.store(true);
            }
        };

        const int worker_count = parallel_safe ? std::min(4, rows) : 1;
        std::vector<std::thread> workers;
        workers.reserve(worker_count > 1 ? worker_count - 1 : 0);
        for (int index = 1; index < worker_count; ++index) {
            workers.emplace_back(worker);
        }
        worker();
        for (std::thread& thread : workers) {
            if (thread.joinable()) thread.join();
        }

        if (aborted.load() || deadline_near()) {
            schedule = original;
            record(std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - started).count(),
                pair_count.load(), true);
            return;
        }

        const std::vector<int> assignment = hungarian(cost);
        if (deadline_near()) {
            schedule = original;
            record(std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - started).count(),
                pair_count.load(), true);
            return;
        }

        std::vector<int> candidate_schedule = original;
        for (int agent : agents) candidate_schedule[agent] = -1;
        std::unordered_set<int> claimed;
        claimed.reserve(tasks.size() * 2U + 1U);
        for (int row = 0; row < rows; ++row) {
            const int col = row < static_cast<int>(assignment.size())
                ? assignment[row]
                : -1;
            const int agent = agents[row];
            if (col >= 0 && col < task_cols &&
                candidates[row][col].task_id >= 0) {
                const int task_id = candidates[row][col].task_id;
                if (claimed.insert(task_id).second) {
                    candidate_schedule[agent] = task_id;
                }
            }
        }

        for (int agent : agents) {
            if (candidate_schedule[agent] >= 0) continue;
            const int old_task = old_assignment[agent];
            if (old_task < 0 || claimed.count(old_task)) continue;
            auto found = env->task_pool.find(old_task);
            if (found == env->task_pool.end() ||
                found->second.idx_next_loc != 0) continue;
            candidate_schedule[agent] = old_task;
            claimed.insert(old_task);
        }

        schedule.swap(candidate_schedule);
        record(std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - started).count(),
            pair_count.load(), false);
    }
};

}  // namespace maze_last_v5_t4


namespace maze_last_dispatch {

enum class Choice { None, ExactAll, V5T4 };

struct Runtime {
    SharedEnvironment* env = nullptr;
    Choice choice = Choice::None;
    maze_last_exact_all::Engine* exact = nullptr;
    maze_last_v5_t4::Engine* v5 = nullptr;
    std::string reason;
};

Runtime runtime;

std::string lower_ascii(std::string value)
{
    std::transform(value.begin(), value.end(), value.begin(),
        [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return value;
}

std::string compact_alnum(const std::string& value)
{
    std::string result;
    result.reserve(value.size());
    for (unsigned char c : value) {
        if (std::isalnum(c)) result.push_back(static_cast<char>(std::tolower(c)));
    }
    return result;
}

bool is_maze_family(const SharedEnvironment* env)
{
    return env != nullptr && lower_ascii(env->map_name).find("maze") != std::string::npos;
}

Choice classify(const SharedEnvironment* env, std::string& reason)
{
    if (!is_maze_family(env)) {
        reason = "not-maze";
        return Choice::None;
    }
    const std::string lower = lower_ascii(env->map_name);
    const std::string compact = compact_alnum(env->map_name);
    const bool explicit_a =
        lower.find("maze-a") != std::string::npos ||
        lower.find("maze_a") != std::string::npos ||
        lower.find("maze a") != std::string::npos ||
        compact.find("mazea") != std::string::npos;
    const bool explicit_b =
        lower.find("maze-b") != std::string::npos ||
        lower.find("maze_b") != std::string::npos ||
        lower.find("maze b") != std::string::npos ||
        compact.find("mazeb") != std::string::npos;

    if (explicit_a && !explicit_b) {
        reason = "explicit-maze-A";
        return Choice::ExactAll;
    }
    if (explicit_b && !explicit_a) {
        reason = "explicit-maze-B";
        return Choice::V5T4;
    }
    reason = explicit_a && explicit_b
        ? "conflicting-label-default-v5_t4"
        : "generic-maze-default-v5_t4";
    return Choice::V5T4;
}

bool initialize_if_maze(SharedEnvironment* env, int preprocess_time_limit)
{
    if (!is_maze_family(env)) return false;

    runtime.env = env;
    runtime.choice = classify(env, runtime.reason);
    // Intentionally leak prior private engines. Each evaluator process handles
    // one instance; deleting an engine would also delete the borrowed env in the
    // original production class contract. The bounded one-instance leak is safer.
    runtime.exact = nullptr;
    runtime.v5 = nullptr;

    if (runtime.choice == Choice::ExactAll) {
        runtime.exact = new maze_last_exact_all::Engine(env);
        runtime.exact->initialize(preprocess_time_limit);
    } else {
        runtime.choice = Choice::V5T4;
        runtime.v5 = new maze_last_v5_t4::Engine(env);
        runtime.v5->initialize(preprocess_time_limit);
    }

    std::cerr << "[NMS_MAZE_LAST] map=" << env->map_name
              << " selected="
              << (runtime.choice == Choice::ExactAll ? "exact_all" : "v5_t4")
              << " reason=" << runtime.reason << '\n';
    return true;
}

bool plan_if_maze(SharedEnvironment* env,
                  int time_limit,
                  std::vector<int>& proposed_schedule)
{
    if (!is_maze_family(env)) return false;
    if (runtime.env != env || runtime.choice == Choice::None) {
        initialize_if_maze(env, std::max(1, time_limit));
    }
    if (runtime.choice == Choice::ExactAll && runtime.exact != nullptr) {
        runtime.exact->plan(time_limit, proposed_schedule);
        return true;
    }
    if (runtime.v5 != nullptr) {
        runtime.v5->plan(time_limit, proposed_schedule);
        return true;
    }
    if (env != nullptr && env->curr_task_schedule.size() ==
        static_cast<std::size_t>(env->num_of_agents)) {
        proposed_schedule = env->curr_task_schedule;
    }
    return true;
}

}  // namespace maze_last_dispatch

namespace {

using Clock = std::chrono::steady_clock;
using TimePoint = Clock::time_point;

constexpr int kInf = std::numeric_limits<int>::max() / 8;
constexpr long long kInfCost = std::numeric_limits<long long>::max() / 16;
constexpr int kSimulationHorizon = 5000;
constexpr std::size_t kExactMemoryBudget = 160ULL * 1024ULL * 1024ULL;
constexpr std::size_t kLandmarkMemoryBudget = 96ULL * 1024ULL * 1024ULL;
constexpr int kMaxHardwareThreads = 32;
constexpr bool kEnableLog = true;

enum class Family {
    Default,
    Maze,
    Fulfill,
    Orz,
    Iron,
    Bos,
    Random,
    Room
};

enum class ExactMode {
    None,
    Grid,
    Oriented
};

struct Profile {
    Family family = Family::Default;
    ExactMode exact_mode = ExactMode::None;

    int threads = 1;
    int landmarks = 0;
    int candidate_limit = 24;
    int global_short_tasks = 12;
    int bucket_size = 24;

    int budget_percent = 20;
    int hard_cap_ms = 220;
    int guard_ms = 10;

    // Fixed-point weights: 100 == one unit of route distance.
    int pickup_weight = 300;
    int tail_weight = 100;
    int staged_weight = 25;
    int rotation_weight = 25;
    int age_bonus_per_tick = 0;

    int eta_gate_percent = 0;
    bool eta_gate_hard = false;
    double admission_ratio = 1.0;

    bool all_pairs = false;
    bool allow_task_replacement = false;
    int replacement_cap = 0;

    int rematch_cap = 0;
    int rematch_rounds = 1;
    int rematch_margin = 200;
    int rematch_safety = 8;
    int rematch_period = 30;
    int rematch_cooldown = 20;

    int transfer_cap = 0;
    int transfer_candidates = 12;
};

struct TaskMeta {
    int task_id = -1;
    int pickup = -1;
    int tail = kInf;
    int age = 0;
    int row = 0;
    int col = 0;
};

struct Candidate {
    long long cost = kInfCost;
    int task_index = -1;
};

struct TailCacheEntry {
    std::uint64_t signature = 0;
    int tail = kInf;
};

struct SwapProposal {
    long long gain = 0;
    int agent_a = -1;
    int agent_b = -1;
    int task_a = -1;
    int task_b = -1;
};

struct TransferProposal {
    long long gain = 0;
    int old_agent = -1;
    int new_agent = -1;
    int task_id = -1;
};

struct ReplacementProposal {
    long long gain = 0;
    int agent = -1;
    int old_task = -1;
    int new_task_index = -1;
};

std::string lower_copy(std::string value)
{
    std::transform(value.begin(), value.end(), value.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return value;
}

bool contains(const std::string& value, const char* token)
{
    return value.find(token) != std::string::npos;
}

bool valid_cell(const SharedEnvironment* env, int loc)
{
    return env != nullptr && loc >= 0 &&
           loc < static_cast<int>(env->map.size()) && env->map[loc] == 0;
}

int manhattan(const SharedEnvironment* env, int from, int to)
{
    if (env == nullptr || env->cols <= 0 || from < 0 || to < 0 ||
        from >= static_cast<int>(env->map.size()) ||
        to >= static_cast<int>(env->map.size())) {
        return kInf;
    }
    const int fr = from / env->cols;
    const int fc = from % env->cols;
    const int tr = to / env->cols;
    const int tc = to % env->cols;
    return std::abs(fr - tr) + std::abs(fc - tc);
}

std::array<int, 4> raw_neighbors(const SharedEnvironment* env, int loc)
{
    std::array<int, 4> out{{-1, -1, -1, -1}};
    if (!valid_cell(env, loc) || env->cols <= 0) return out;
    const int r = loc / env->cols;
    const int c = loc % env->cols;
    if (c + 1 < env->cols && valid_cell(env, loc + 1)) out[0] = loc + 1;          // east
    if (r + 1 < env->rows && valid_cell(env, loc + env->cols)) out[1] = loc + env->cols; // south
    if (c > 0 && valid_cell(env, loc - 1)) out[2] = loc - 1;                     // west
    if (r > 0 && valid_cell(env, loc - env->cols)) out[3] = loc - env->cols;     // north
    return out;
}

bool deadline_set(const TimePoint& deadline)
{
    return deadline.time_since_epoch().count() != 0;
}

bool expired(const TimePoint& deadline, int reserve_ms = 0)
{
    if (!deadline_set(deadline)) return false;
    return Clock::now() + std::chrono::milliseconds(std::max(0, reserve_ms)) >= deadline;
}

int milliseconds_left(const TimePoint& deadline)
{
    if (!deadline_set(deadline)) return std::numeric_limits<int>::max();
    const auto diff = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - Clock::now()).count();
    if (diff <= 0) return 0;
    if (diff > std::numeric_limits<int>::max()) return std::numeric_limits<int>::max();
    return static_cast<int>(diff);
}

int clamp_orientation(int orientation)
{
    return orientation >= 0 && orientation < 4 ? orientation : 0;
}

template <typename Fn>
bool parallel_for(std::size_t count, int requested_threads,
                  const TimePoint& deadline, Fn fn)
{
    if (count == 0) return true;
    int threads = std::max(1, std::min(requested_threads, kMaxHardwareThreads));
    threads = std::min<int>(threads, static_cast<int>(count));
    if (threads <= 1) {
        try {
            for (std::size_t i = 0; i < count; ++i) {
                if ((i & 31U) == 0U && expired(deadline)) break;
                fn(i);
            }
            return true;
        } catch (...) {
            return false;
        }
    }

    std::atomic<std::size_t> next{0};
    std::atomic<bool> failed{false};
    auto worker = [&]() {
        try {
            while (!failed.load(std::memory_order_relaxed)) {
                const std::size_t i = next.fetch_add(1, std::memory_order_relaxed);
                if (i >= count) break;
                if ((i & 31U) == 0U && expired(deadline)) break;
                fn(i);
            }
        } catch (...) {
            failed.store(true, std::memory_order_relaxed);
        }
    };

    std::vector<std::thread> pool;
    pool.reserve(static_cast<std::size_t>(threads - 1));
    for (int t = 1; t < threads; ++t) pool.emplace_back(worker);
    worker();
    for (auto& thread : pool) thread.join();
    return !failed.load(std::memory_order_relaxed);
}

Family classify_family(const SharedEnvironment* env)
{
    if (env == nullptr) return Family::Default;
    const std::string name = lower_copy(env->map_name);

    if (contains(name, "maze")) return Family::Maze;
    if (contains(name, "orz") || contains(name, "game")) return Family::Orz;
    if (contains(name, "fulfill") || contains(name, "warehouse_long") ||
        contains(name, "long_corridor")) return Family::Fulfill;
    if (contains(name, "iron") || contains(name, "scene_mp")) return Family::Iron;
    if (contains(name, "boston") || contains(name, "bos")) return Family::Bos;
    if (contains(name, "random") || contains(name, "rand")) return Family::Random;
    if (contains(name, "room")) return Family::Room;

    // Conservative dimensional fallback only for unmistakable public-map shapes.
    if (env->rows >= 500 && env->cols >= 1000) return Family::Orz;
    if (env->rows == 140 && env->cols == 500) return Family::Fulfill;
    if (env->rows == 32 && env->cols == 32) return Family::Maze;
    if (env->rows == 64 && env->cols == 64) {
        // Do not guess Room vs Random when the filename is unavailable.
        return Family::Default;
    }
    return Family::Default;
}

const char* family_name(Family family)
{
    switch (family) {
        case Family::Maze: return "maze";
        case Family::Fulfill: return "fulfill";
        case Family::Orz: return "orz";
        case Family::Iron: return "iron";
        case Family::Bos: return "bos";
        case Family::Random: return "random";
        case Family::Room: return "room";
        default: return "default";
    }
}

Profile make_profile(const SharedEnvironment* env, int free_cells)
{
    Profile p;
    p.family = classify_family(env);
    const int agents = env == nullptr ? 0 : std::max(0, env->num_of_agents);
    const double density = free_cells > 0
        ? static_cast<double>(agents) / static_cast<double>(free_cells)
        : 0.0;

    switch (p.family) {
        case Family::Maze:
            // maze-A and maze-B cannot be identified by name or agent count.
            // Use one hybrid: exact oriented pickup cost, full tail, global heap,
            // aggressive safe pre-Pickup rematching, and exactly four workers.
            p.exact_mode = ExactMode::Oriented;
            p.threads = 4;
            p.candidate_limit = 4096;
            p.global_short_tasks = 64;
            p.bucket_size = 8;
            p.budget_percent = 30;
            p.hard_cap_ms = 340;
            p.pickup_weight = 300;
            p.tail_weight = 100;
            p.staged_weight = 20;
            p.rotation_weight = 0;
            p.all_pairs = true;
            p.admission_ratio = 1.0;
            p.eta_gate_percent = 0;
            p.allow_task_replacement = false;
            p.rematch_cap = 2048;
            p.rematch_rounds = 2;
            p.rematch_margin = 100;
            p.rematch_safety = 8;
            p.rematch_period = 0;
            p.rematch_cooldown = 0;
            p.transfer_cap = 512;
            p.transfer_candidates = 64;
            break;

        case Family::Fulfill:
            p.landmarks = 8;
            p.threads = agents <= 3000 ? 8 : (agents <= 6500 ? 16 : 24);
            p.candidate_limit = agents <= 3000 ? 48 : (agents <= 6500 ? 32 : 20);
            p.global_short_tasks = 24;
            p.bucket_size = 16;
            p.budget_percent = 22;
            p.hard_cap_ms = agents <= 3000 ? 280 : 240;
            p.pickup_weight = 500;
            p.tail_weight = 100;
            p.staged_weight = 35;
            p.rotation_weight = 20;
            p.age_bonus_per_tick = 1;
            p.eta_gate_percent = 96;
            p.eta_gate_hard = false;
            p.admission_ratio = agents > 7000 ? 0.97 : 1.0;
            p.allow_task_replacement = true;
            p.replacement_cap = agents <= 3000 ? 256 : 192;
            p.rematch_cap = agents <= 3000 ? 512 : 384;
            p.rematch_margin = 300;
            p.rematch_safety = 10;
            p.rematch_period = 24;
            p.rematch_cooldown = 24;
            p.transfer_cap = 256;
            p.transfer_candidates = 20;
            break;

        case Family::Orz:
            p.landmarks = 12;
            p.threads = 16;
            p.candidate_limit = 32;
            p.global_short_tasks = 24;
            p.bucket_size = 48;
            p.budget_percent = 24;
            p.hard_cap_ms = 300;
            p.pickup_weight = 450;
            p.tail_weight = 100;
            p.staged_weight = 60;
            p.rotation_weight = 25;
            p.age_bonus_per_tick = 1;
            p.eta_gate_percent = 82;
            p.eta_gate_hard = true;
            p.admission_ratio = std::clamp(0.64 + 0.000025 * agents, 0.68, 0.75);
            p.allow_task_replacement = true;
            p.replacement_cap = 192;
            p.rematch_cap = 384;
            p.rematch_margin = 350;
            p.rematch_safety = 12;
            p.rematch_period = 35;
            p.rematch_cooldown = 35;
            p.transfer_cap = 256;
            p.transfer_candidates = 24;
            break;

        case Family::Iron:
            p.landmarks = 8;
            p.threads = 32;
            p.candidate_limit = 16;
            p.global_short_tasks = 12;
            p.bucket_size = 32;
            p.budget_percent = 18;
            p.hard_cap_ms = 230;
            p.pickup_weight = 300;
            p.tail_weight = 100;
            p.staged_weight = 45;
            p.rotation_weight = 15;
            p.age_bonus_per_tick = 1;
            p.eta_gate_percent = 98;
            p.eta_gate_hard = false;
            p.admission_ratio = 1.0;
            p.allow_task_replacement = true;
            p.replacement_cap = 96;
            p.rematch_cap = 192;
            p.rematch_margin = 400;
            p.rematch_safety = 14;
            p.rematch_period = 50;
            p.rematch_cooldown = 50;
            p.transfer_cap = 128;
            p.transfer_candidates = 12;
            break;

        case Family::Bos:
            p.landmarks = 8;
            p.threads = 8;
            p.candidate_limit = 40;
            p.global_short_tasks = 24;
            p.bucket_size = 20;
            p.budget_percent = 24;
            p.hard_cap_ms = 260;
            p.pickup_weight = 300;
            p.tail_weight = 100;
            p.staged_weight = 70;
            p.rotation_weight = 25;
            p.age_bonus_per_tick = 2;
            p.eta_gate_percent = 94;
            p.eta_gate_hard = false;
            p.admission_ratio = 1.0;
            p.allow_task_replacement = true;
            p.replacement_cap = 160;
            p.rematch_cap = 256;
            p.rematch_margin = 300;
            p.rematch_safety = 12;
            p.rematch_period = 30;
            p.rematch_cooldown = 30;
            p.transfer_cap = 160;
            p.transfer_candidates = 20;
            break;

        case Family::Random:
            p.exact_mode = ExactMode::Grid;
            p.threads = agents <= 500 ? 4 : 8;
            p.candidate_limit = agents <= 800 ? 4096 : 64;
            p.global_short_tasks = 32;
            p.bucket_size = 8;
            p.budget_percent = 28;
            p.hard_cap_ms = 280;
            p.pickup_weight = 400;
            p.tail_weight = 100;
            p.staged_weight = 30;
            p.rotation_weight = 25;
            p.age_bonus_per_tick = 1;
            p.all_pairs = agents <= 800;
            p.eta_gate_percent = 96;
            p.eta_gate_hard = false;
            p.admission_ratio = 1.0;
            p.allow_task_replacement = true;
            p.replacement_cap = 192;
            p.rematch_cap = 400;
            p.rematch_margin = 250;
            p.rematch_safety = 6;
            p.rematch_period = 20;
            p.rematch_cooldown = 20;
            p.transfer_cap = 192;
            p.transfer_candidates = 32;
            break;

        case Family::Room:
            p.exact_mode = ExactMode::Grid;
            p.threads = agents <= 250 ? 4 : (agents <= 700 ? 8 : 12);
            p.candidate_limit = agents <= 512 ? 4096 : 64;
            p.global_short_tasks = 32;
            p.bucket_size = 8;
            p.budget_percent = 27;
            p.hard_cap_ms = 280;
            p.pickup_weight = 250;
            p.tail_weight = 100;
            p.staged_weight = 55;
            p.rotation_weight = 25;
            p.age_bonus_per_tick = 2;
            p.all_pairs = agents <= 512;
            p.eta_gate_percent = 94;
            p.eta_gate_hard = false;
            p.admission_ratio = density > 0.16 ? 0.93 : (density > 0.10 ? 0.97 : 1.0);
            p.allow_task_replacement = true;
            p.replacement_cap = 192;
            p.rematch_cap = 512;
            p.rematch_margin = 300;
            p.rematch_safety = 10;
            p.rematch_period = 25;
            p.rematch_cooldown = 25;
            p.transfer_cap = 256;
            p.transfer_candidates = 28;
            break;

        default:
            break;
    }
    return p;
}

class DistanceOracle {
public:
    void reset(SharedEnvironment* env, const Profile& profile,
               const TimePoint& preprocess_deadline)
    {
        env_ = env;
        exact_mode_ = profile.exact_mode;
        components_.clear();
        landmark_sources_.clear();
        landmark_dist_.clear();
        exact_cache_.clear();
        exact_cache_.reserve(1024);
        free_cells_ = 0;

        if (env_ == nullptr || env_->map.empty()) {
            exact_mode_ = ExactMode::None;
            return;
        }

        build_components();

        const std::size_t cells = env_->map.size();
        if (exact_mode_ == ExactMode::Oriented && cells > 20000) exact_mode_ = ExactMode::None;
        if (exact_mode_ == ExactMode::Grid && cells > 100000) exact_mode_ = ExactMode::None;

        const std::size_t states_per_table = exact_mode_ == ExactMode::Oriented
            ? cells * 4ULL : cells;
        const std::size_t bytes_per_table = std::max<std::size_t>(1, states_per_table * sizeof(int));
        max_exact_tables_ = exact_mode_ == ExactMode::None
            ? 0 : std::max<std::size_t>(1, kExactMemoryBudget / bytes_per_table);

        if (exact_mode_ != ExactMode::None) {
            precompute_all_exact(profile.threads, preprocess_deadline);
        } else if (profile.landmarks > 0) {
            build_landmarks(profile.landmarks, profile.threads, preprocess_deadline);
        }
    }

    int free_cells() const { return free_cells_; }
    ExactMode exact_mode() const { return exact_mode_; }

    bool same_component(int a, int b) const
    {
        if (!valid_cell(env_, a) || !valid_cell(env_, b)) return false;
        if (a >= static_cast<int>(components_.size()) || b >= static_cast<int>(components_.size())) return false;
        return components_[a] >= 0 && components_[a] == components_[b];
    }

    int distance(int source, int target, int orientation = -1) const
    {
        if (!same_component(source, target)) return kInf;
        if (source == target) return 0;
        const auto found = exact_cache_.find(target);
        if (found != exact_cache_.end()) {
            const auto& table = found->second;
            if (exact_mode_ == ExactMode::Oriented) {
                if (orientation >= 0 && orientation < 4) {
                    const std::size_t idx = static_cast<std::size_t>(source) * 4ULL +
                                            static_cast<std::size_t>(orientation);
                    return idx < table.size() ? table[idx] : kInf;
                }
                int best = kInf;
                for (int d = 0; d < 4; ++d) {
                    const std::size_t idx = static_cast<std::size_t>(source) * 4ULL +
                                            static_cast<std::size_t>(d);
                    if (idx < table.size()) best = std::min(best, table[idx]);
                }
                return best;
            }
            return source < static_cast<int>(table.size()) ? table[source] : kInf;
        }
        return approximate_distance(source, target);
    }

    void prepare_targets(const std::vector<int>& requested, int threads,
                         const TimePoint& deadline)
    {
        if (exact_mode_ == ExactMode::None || max_exact_tables_ == 0 || expired(deadline, 5)) return;

        std::vector<int> targets;
        targets.reserve(requested.size());
        for (int target : requested) {
            if (valid_cell(env_, target) && exact_cache_.find(target) == exact_cache_.end()) {
                targets.push_back(target);
            }
        }
        std::sort(targets.begin(), targets.end());
        targets.erase(std::unique(targets.begin(), targets.end()), targets.end());

        std::size_t cursor = 0;
        while (cursor < targets.size() && exact_cache_.size() < max_exact_tables_ &&
               !expired(deadline, 5)) {
            const std::size_t capacity = max_exact_tables_ - exact_cache_.size();
            const std::size_t batch_size = std::min<std::size_t>(
                std::min<std::size_t>(capacity, targets.size() - cursor),
                static_cast<std::size_t>(std::max(1, threads * 2)));
            std::vector<std::vector<int>> tables(batch_size);
            const bool ok = parallel_for(batch_size, threads, deadline, [&](std::size_t i) {
                const int target = targets[cursor + i];
                tables[i] = build_exact_table(target, deadline);
            });
            if (!ok) break;
            for (std::size_t i = 0; i < batch_size; ++i) {
                if (!tables[i].empty()) exact_cache_.emplace(targets[cursor + i], std::move(tables[i]));
            }
            cursor += batch_size;
        }
    }

private:
    SharedEnvironment* env_ = nullptr;
    ExactMode exact_mode_ = ExactMode::None;
    int free_cells_ = 0;
    std::size_t max_exact_tables_ = 0;
    std::vector<int> components_;
    std::vector<int> landmark_sources_;
    std::vector<std::vector<int>> landmark_dist_;
    std::unordered_map<int, std::vector<int>> exact_cache_;

    void build_components()
    {
        components_.assign(env_->map.size(), -1);
        std::vector<int> queue;
        queue.reserve(std::min<std::size_t>(env_->map.size(), 1000000ULL));
        int component = 0;

        for (int start = 0; start < static_cast<int>(env_->map.size()); ++start) {
            if (!valid_cell(env_, start)) continue;
            ++free_cells_;
            if (components_[start] >= 0) continue;

            queue.clear();
            queue.push_back(start);
            components_[start] = component;
            for (std::size_t head = 0; head < queue.size(); ++head) {
                const int cur = queue[head];
                for (int next : raw_neighbors(env_, cur)) {
                    if (next < 0 || components_[next] >= 0) continue;
                    components_[next] = component;
                    queue.push_back(next);
                }
            }
            ++component;
        }
    }

    std::vector<int> build_grid_table(int target, const TimePoint& deadline) const
    {
        std::vector<int> dist(env_->map.size(), kInf);
        std::vector<int> queue;
        queue.reserve(std::min<std::size_t>(env_->map.size(), 1000000ULL));
        dist[target] = 0;
        queue.push_back(target);
        for (std::size_t head = 0; head < queue.size(); ++head) {
            if ((head & 4095U) == 0U && expired(deadline)) return {};
            const int cur = queue[head];
            const int nd = dist[cur] + 1;
            for (int next : raw_neighbors(env_, cur)) {
                if (next < 0 || dist[next] <= nd) continue;
                dist[next] = nd;
                queue.push_back(next);
            }
        }
        return dist;
    }

    std::vector<int> build_oriented_table(int target, const TimePoint& deadline) const
    {
        const std::size_t states = env_->map.size() * 4ULL;
        std::vector<int> dist(states, kInf);
        std::vector<int> queue;
        queue.reserve(std::min<std::size_t>(states, 1000000ULL));
        for (int dir = 0; dir < 4; ++dir) {
            const int state = target * 4 + dir;
            dist[static_cast<std::size_t>(state)] = 0;
            queue.push_back(state);
        }

        for (std::size_t head = 0; head < queue.size(); ++head) {
            if ((head & 4095U) == 0U && expired(deadline)) return {};
            const int state = queue[head];
            const int loc = state / 4;
            const int dir = state & 3;
            const int nd = dist[static_cast<std::size_t>(state)] + 1;

            // Reverse predecessors of CR and CCR.
            const int pred_cr = loc * 4 + ((dir + 3) & 3);
            const int pred_ccr = loc * 4 + ((dir + 1) & 3);
            if (dist[static_cast<std::size_t>(pred_cr)] > nd) {
                dist[static_cast<std::size_t>(pred_cr)] = nd;
                queue.push_back(pred_cr);
            }
            if (dist[static_cast<std::size_t>(pred_ccr)] > nd) {
                dist[static_cast<std::size_t>(pred_ccr)] = nd;
                queue.push_back(pred_ccr);
            }

            // Reverse predecessor of FW in the same orientation.
            int pred_loc = -1;
            if (dir == 0 && loc % env_->cols > 0) pred_loc = loc - 1;
            else if (dir == 1 && loc / env_->cols > 0) pred_loc = loc - env_->cols;
            else if (dir == 2 && loc % env_->cols + 1 < env_->cols) pred_loc = loc + 1;
            else if (dir == 3 && loc / env_->cols + 1 < env_->rows) pred_loc = loc + env_->cols;

            if (valid_cell(env_, pred_loc)) {
                const int pred = pred_loc * 4 + dir;
                if (dist[static_cast<std::size_t>(pred)] > nd) {
                    dist[static_cast<std::size_t>(pred)] = nd;
                    queue.push_back(pred);
                }
            }
        }
        return dist;
    }

    std::vector<int> build_exact_table(int target, const TimePoint& deadline) const
    {
        if (!valid_cell(env_, target)) return {};
        return exact_mode_ == ExactMode::Oriented
            ? build_oriented_table(target, deadline)
            : build_grid_table(target, deadline);
    }

    void precompute_all_exact(int threads, const TimePoint& deadline)
    {
        std::vector<int> targets;
        targets.reserve(static_cast<std::size_t>(std::max(0, free_cells_)));
        for (int loc = 0; loc < static_cast<int>(env_->map.size()); ++loc) {
            if (valid_cell(env_, loc)) targets.push_back(loc);
        }
        if (targets.size() > max_exact_tables_) targets.resize(max_exact_tables_);
        prepare_targets(targets, threads, deadline);
    }

    int nearest_free_to(int row, int col) const
    {
        int best = -1;
        int best_dist = kInf;
        for (int loc = 0; loc < static_cast<int>(env_->map.size()); ++loc) {
            if (!valid_cell(env_, loc)) continue;
            const int r = loc / env_->cols;
            const int c = loc % env_->cols;
            const int d = std::abs(r - row) + std::abs(c - col);
            if (d < best_dist || (d == best_dist && loc < best)) {
                best_dist = d;
                best = loc;
            }
        }
        return best;
    }

    void build_landmarks(int requested, int threads, const TimePoint& deadline)
    {
        if (requested <= 0 || env_->map.empty()) return;
        const std::size_t bytes_per_table = env_->map.size() * sizeof(int);
        const int memory_limit = bytes_per_table == 0
            ? 0 : static_cast<int>(kLandmarkMemoryBudget / bytes_per_table);
        const int desired = std::max(0, std::min(requested, memory_limit));
        if (desired <= 0) return;

        static const std::array<std::pair<double, double>, 16> anchors{{
            {0.02, 0.02}, {0.02, 0.98}, {0.98, 0.02}, {0.98, 0.98},
            {0.50, 0.50}, {0.02, 0.50}, {0.98, 0.50}, {0.50, 0.02},
            {0.50, 0.98}, {0.25, 0.25}, {0.25, 0.75}, {0.75, 0.25},
            {0.75, 0.75}, {0.25, 0.50}, {0.75, 0.50}, {0.50, 0.75}
        }};

        for (int i = 0; i < desired && !expired(deadline); ++i) {
            const int row = static_cast<int>(anchors[static_cast<std::size_t>(i)].first *
                                             std::max(0, env_->rows - 1));
            const int col = static_cast<int>(anchors[static_cast<std::size_t>(i)].second *
                                             std::max(0, env_->cols - 1));
            const int source = nearest_free_to(row, col);
            if (source >= 0 && std::find(landmark_sources_.begin(), landmark_sources_.end(), source) ==
                               landmark_sources_.end()) {
                landmark_sources_.push_back(source);
            }
        }

        std::vector<std::vector<int>> tables(landmark_sources_.size());
        parallel_for(landmark_sources_.size(), threads, deadline, [&](std::size_t i) {
            tables[i] = build_grid_table(landmark_sources_[i], deadline);
        });
        for (auto& table : tables) {
            if (!table.empty()) landmark_dist_.push_back(std::move(table));
        }
        if (landmark_dist_.size() < landmark_sources_.size()) {
            landmark_sources_.resize(landmark_dist_.size());
        }
    }

    int approximate_distance(int source, int target) const
    {
        int lower = manhattan(env_, source, target);
        int upper = kInf;
        bool evidence = false;
        for (const auto& table : landmark_dist_) {
            if (source >= static_cast<int>(table.size()) || target >= static_cast<int>(table.size())) continue;
            const int ds = table[source];
            const int dt = table[target];
            if (ds >= kInf || dt >= kInf) continue;
            evidence = true;
            lower = std::max(lower, std::abs(ds - dt));
            if (ds <= kInf - dt) upper = std::min(upper, ds + dt);
        }
        if (!evidence || upper >= kInf) return lower;
        return lower + (upper - lower) / 3;
    }
};

class SpatialBuckets {
public:
    void build(const SharedEnvironment* env, int bucket_size,
               const std::vector<int>& locations)
    {
        env_ = env;
        bucket_size_ = std::max(1, bucket_size);
        rows_ = env_ == nullptr ? 0 : (env_->rows + bucket_size_ - 1) / bucket_size_;
        cols_ = env_ == nullptr ? 0 : (env_->cols + bucket_size_ - 1) / bucket_size_;
        locations_ = locations;
        buckets_.assign(static_cast<std::size_t>(std::max(0, rows_ * cols_)), {});
        if (env_ == nullptr) return;
        for (int i = 0; i < static_cast<int>(locations_.size()); ++i) {
            const int loc = locations_[i];
            if (!valid_cell(env_, loc)) continue;
            const int br = (loc / env_->cols) / bucket_size_;
            const int bc = (loc % env_->cols) / bucket_size_;
            if (br >= 0 && br < rows_ && bc >= 0 && bc < cols_) {
                buckets_[static_cast<std::size_t>(br * cols_ + bc)].push_back(i);
            }
        }
    }

    std::vector<int> gather(int location, int wanted) const
    {
        std::vector<int> out;
        if (env_ == nullptr || locations_.empty() || wanted <= 0 || !valid_cell(env_, location)) return out;
        const int br0 = (location / env_->cols) / bucket_size_;
        const int bc0 = (location % env_->cols) / bucket_size_;
        const int raw_target = std::max(wanted, wanted * 4);
        const int max_radius = std::max(rows_, cols_);

        for (int radius = 0; radius <= max_radius && static_cast<int>(out.size()) < raw_target; ++radius) {
            for (int dr = -radius; dr <= radius; ++dr) {
                for (int dc = -radius; dc <= radius; ++dc) {
                    if (radius > 0 && std::abs(dr) != radius && std::abs(dc) != radius) continue;
                    const int br = br0 + dr;
                    const int bc = bc0 + dc;
                    if (br < 0 || br >= rows_ || bc < 0 || bc >= cols_) continue;
                    const auto& bucket = buckets_[static_cast<std::size_t>(br * cols_ + bc)];
                    out.insert(out.end(), bucket.begin(), bucket.end());
                    if (static_cast<int>(out.size()) >= raw_target) break;
                }
                if (static_cast<int>(out.size()) >= raw_target) break;
            }
            if (radius >= 10 && !out.empty()) break;
        }

        if (static_cast<int>(out.size()) < wanted) {
            const int step = std::max(1, static_cast<int>(locations_.size()) /
                                         std::max(1, wanted - static_cast<int>(out.size())));
            for (int i = 0; i < static_cast<int>(locations_.size()) &&
                            static_cast<int>(out.size()) < raw_target; i += step) {
                out.push_back(i);
            }
        }
        std::sort(out.begin(), out.end());
        out.erase(std::unique(out.begin(), out.end()), out.end());
        return out;
    }

private:
    const SharedEnvironment* env_ = nullptr;
    int bucket_size_ = 1;
    int rows_ = 0;
    int cols_ = 0;
    std::vector<int> locations_;
    std::vector<std::vector<int>> buckets_;
};

struct RuntimeState {
    SharedEnvironment* env = nullptr;
    Profile profile;
    DistanceOracle oracle;
    std::unordered_map<int, TailCacheEntry> tail_cache;
    std::unordered_map<int, int> last_rematch_tick;
    bool initialized = false;
    bool first_plan = true;
    int last_rematch_timestep = std::numeric_limits<int>::min() / 4;
    long long calls = 0;
    long long total_ms = 0;
    long long max_ms = 0;

    void clear()
    {
        env = nullptr;
        profile = Profile{};
        oracle = DistanceOracle{};
        tail_cache.clear();
        last_rematch_tick.clear();
        initialized = false;
        first_plan = true;
        last_rematch_timestep = std::numeric_limits<int>::min() / 4;
        calls = total_ms = max_ms = 0;
    }
};

RuntimeState g;

const std::vector<State>* planning_states(const SharedEnvironment* env)
{
    if (env == nullptr) return nullptr;
    if (env->curr_states.size() == static_cast<std::size_t>(env->num_of_agents)) return &env->curr_states;
    if (env->system_states.size() == static_cast<std::size_t>(env->num_of_agents)) return &env->system_states;
    return nullptr;
}

const std::vector<State>* physical_states(const SharedEnvironment* env)
{
    if (env == nullptr) return nullptr;
    if (env->system_states.size() == static_cast<std::size_t>(env->num_of_agents)) return &env->system_states;
    if (env->curr_states.size() == static_cast<std::size_t>(env->num_of_agents)) return &env->curr_states;
    return nullptr;
}

std::uint64_t task_signature(const Task& task)
{
    std::uint64_t h = 1469598103934665603ULL;
    h ^= static_cast<std::uint64_t>(task.locations.size());
    h *= 1099511628211ULL;
    for (int loc : task.locations) {
        h ^= static_cast<std::uint64_t>(static_cast<std::uint32_t>(loc));
        h *= 1099511628211ULL;
    }
    return h;
}

int task_tail(const Task& task)
{
    const std::uint64_t signature = task_signature(task);
    const auto found = g.tail_cache.find(task.task_id);
    if (found != g.tail_cache.end() && found->second.signature == signature) {
        return found->second.tail;
    }

    long long total = 0;
    for (int i = 1; i < static_cast<int>(task.locations.size()); ++i) {
        const int d = g.oracle.distance(task.locations[i - 1], task.locations[i], -1);
        if (d >= kInf || total > kInf - d) {
            total = kInf;
            break;
        }
        total += d;
    }
    const int result = total >= kInf ? kInf : static_cast<int>(total);
    g.tail_cache[task.task_id] = TailCacheEntry{signature, result};
    return result;
}

int estimated_turns(const SharedEnvironment* env, const State& state, int target)
{
    if (env == nullptr || env->cols <= 0 || !valid_cell(env, state.location) || !valid_cell(env, target)) return 0;
    const int sr = state.location / env->cols;
    const int sc = state.location % env->cols;
    const int tr = target / env->cols;
    const int tc = target % env->cols;
    const int dr = tr - sr;
    const int dc = tc - sc;
    if (dr == 0 && dc == 0) return 0;
    int desired = 0;
    if (std::abs(dc) >= std::abs(dr)) desired = dc >= 0 ? 0 : 2;
    else desired = dr >= 0 ? 1 : 3;
    const int current = clamp_orientation(state.orientation);
    const int delta = std::abs(desired - current);
    return std::min(delta, 4 - delta);
}

int staged_size(const SharedEnvironment* env, int agent)
{
    if (env == nullptr || agent < 0 ||
        agent >= static_cast<int>(env->staged_actions.size())) return 0;
    return static_cast<int>(env->staged_actions[agent].size());
}

long long agent_task_cost(int agent, const TaskMeta& task,
                          bool apply_eta_gate, bool* eta_rejected = nullptr)
{
    if (eta_rejected != nullptr) *eta_rejected = false;
    const auto* states = planning_states(g.env);
    if (states == nullptr || agent < 0 || agent >= static_cast<int>(states->size())) return kInfCost;
    const State& state = states->at(static_cast<std::size_t>(agent));
    const int pickup = g.oracle.distance(state.location, task.pickup,
                                         g.profile.exact_mode == ExactMode::Oriented
                                             ? clamp_orientation(state.orientation) : -1);
    if (pickup >= kInf || task.tail >= kInf) return kInfCost;

    if (apply_eta_gate && g.profile.eta_gate_percent > 0) {
        const int now = std::max(g.env->curr_timestep, g.env->system_timestep);
        const int remaining_ticks = std::max(0, kSimulationHorizon - now);
        const int action_ticks = std::max(1, g.env->max_counter);
        const long long available_actions = remaining_ticks / action_ticks;
        const long long required = static_cast<long long>(pickup) + task.tail;
        const long long gate = available_actions * g.profile.eta_gate_percent / 100;
        if (required > gate) {
            if (eta_rejected != nullptr) *eta_rejected = true;
            if (g.profile.eta_gate_hard) return kInfCost;
        }
    }

    long long cost = static_cast<long long>(g.profile.pickup_weight) * pickup +
                     static_cast<long long>(g.profile.tail_weight) * task.tail;
    cost += static_cast<long long>(g.profile.staged_weight) *
            std::min(64, staged_size(g.env, agent));
    if (g.profile.exact_mode != ExactMode::Oriented) {
        cost += static_cast<long long>(g.profile.rotation_weight) *
                estimated_turns(g.env, state, task.pickup);
    }
    cost -= static_cast<long long>(g.profile.age_bonus_per_tick) *
            std::min(2000, std::max(0, task.age));
    return std::max<long long>(0, cost);
}

TaskMeta make_task_meta(const Task& task)
{
    TaskMeta meta;
    meta.task_id = task.task_id;
    if (!task.locations.empty()) {
        meta.pickup = task.locations.front();
        meta.row = g.env->cols > 0 ? meta.pickup / g.env->cols : 0;
        meta.col = g.env->cols > 0 ? meta.pickup % g.env->cols : 0;
    }
    meta.tail = task_tail(task);
    const int now = std::max(g.env->curr_timestep, g.env->system_timestep);
    meta.age = std::max(0, now - task.t_revealed);
    return meta;
}

std::vector<int> accepted_schedule()
{
    if (g.env == nullptr) return {};
    std::vector<int> result(static_cast<std::size_t>(std::max(0, g.env->num_of_agents)), -1);
    if (g.env->curr_task_schedule.size() == result.size()) result = g.env->curr_task_schedule;
    for (int a = 0; a < static_cast<int>(result.size()); ++a) {
        const int task_id = result[a];
        if (task_id < 0) continue;
        const auto it = g.env->task_pool.find(task_id);
        if (it == g.env->task_pool.end() || it->second.t_completed >= 0 || it->second.is_finished()) {
            result[a] = -1;
        }
    }
    return result;
}

bool validate_schedule(const std::vector<int>& result,
                       const std::vector<int>& incumbent)
{
    if (g.env == nullptr || result.size() != static_cast<std::size_t>(g.env->num_of_agents)) return false;
    std::unordered_map<int, int> owner;
    owner.reserve(result.size() * 2U + 1U);

    for (int a = 0; a < g.env->num_of_agents; ++a) {
        const int old_task = a < static_cast<int>(incumbent.size()) ? incumbent[a] : -1;
        if (old_task >= 0) {
            const auto old_it = g.env->task_pool.find(old_task);
            if (old_it != g.env->task_pool.end() && old_it->second.idx_next_loc > 0 &&
                result[a] != old_task) return false;
        }

        const int task_id = result[a];
        if (task_id < 0) continue;
        const auto it = g.env->task_pool.find(task_id);
        if (it == g.env->task_pool.end() || it->second.t_completed >= 0 || it->second.is_finished()) return false;
        if (!owner.emplace(task_id, a).second) return false;
        if (it->second.idx_next_loc > 0 && it->second.agent_assigned != a) return false;
    }
    return true;
}

std::vector<int> global_short_indices(const std::vector<TaskMeta>& tasks)
{
    std::vector<int> ids(tasks.size());
    std::iota(ids.begin(), ids.end(), 0);
    std::stable_sort(ids.begin(), ids.end(), [&](int lhs, int rhs) {
        const long long a = static_cast<long long>(g.profile.tail_weight) * tasks[lhs].tail -
                            static_cast<long long>(g.profile.age_bonus_per_tick) * tasks[lhs].age;
        const long long b = static_cast<long long>(g.profile.tail_weight) * tasks[rhs].tail -
                            static_cast<long long>(g.profile.age_bonus_per_tick) * tasks[rhs].age;
        if (a != b) return a < b;
        return tasks[lhs].task_id < tasks[rhs].task_id;
    });
    if (ids.size() > static_cast<std::size_t>(g.profile.global_short_tasks)) {
        ids.resize(static_cast<std::size_t>(g.profile.global_short_tasks));
    }
    return ids;
}

std::vector<Candidate> build_agent_candidates(
    int agent,
    const std::vector<TaskMeta>& tasks,
    const SpatialBuckets& buckets,
    const std::vector<int>& global_short,
    const TimePoint& deadline)
{
    std::vector<int> raw;
    if (g.profile.all_pairs ||
        tasks.size() <= static_cast<std::size_t>(std::max(1, g.profile.candidate_limit * 2))) {
        raw.resize(tasks.size());
        std::iota(raw.begin(), raw.end(), 0);
    } else {
        const auto* states = planning_states(g.env);
        if (states == nullptr || agent < 0 || agent >= static_cast<int>(states->size())) return {};
        raw = buckets.gather(states->at(static_cast<std::size_t>(agent)).location,
                             std::max(1, g.profile.candidate_limit));
        raw.insert(raw.end(), global_short.begin(), global_short.end());
        std::sort(raw.begin(), raw.end());
        raw.erase(std::unique(raw.begin(), raw.end()), raw.end());
    }

    const auto* states = planning_states(g.env);
    if (states == nullptr || agent < 0 || agent >= static_cast<int>(states->size())) return {};
    const int loc = states->at(static_cast<std::size_t>(agent)).location;

    std::vector<std::pair<long long, int>> prefiltered;
    prefiltered.reserve(raw.size());
    for (int idx : raw) {
        if (idx < 0 || idx >= static_cast<int>(tasks.size())) continue;
        const int md = manhattan(g.env, loc, tasks[idx].pickup);
        if (md >= kInf || tasks[idx].tail >= kInf) continue;
        const long long score = static_cast<long long>(g.profile.pickup_weight) * md +
                                static_cast<long long>(g.profile.tail_weight) * tasks[idx].tail -
                                static_cast<long long>(g.profile.age_bonus_per_tick) * tasks[idx].age;
        prefiltered.emplace_back(score, idx);
    }
    std::stable_sort(prefiltered.begin(), prefiltered.end(), [&](const auto& lhs, const auto& rhs) {
        if (lhs.first != rhs.first) return lhs.first < rhs.first;
        return tasks[lhs.second].task_id < tasks[rhs.second].task_id;
    });

    const int exact_limit = g.profile.all_pairs
        ? static_cast<int>(prefiltered.size())
        : std::min<int>(static_cast<int>(prefiltered.size()),
                        std::max(g.profile.candidate_limit, g.profile.candidate_limit * 3));

    std::vector<Candidate> out;
    out.reserve(static_cast<std::size_t>(std::min(exact_limit, g.profile.candidate_limit)));
    Candidate soft_gate_fallback;
    for (int i = 0; i < exact_limit; ++i) {
        if ((i & 31) == 0 && expired(deadline, g.profile.guard_ms)) break;
        const int task_index = prefiltered[static_cast<std::size_t>(i)].second;
        bool eta_rejected = false;
        const long long cost = agent_task_cost(agent, tasks[task_index], true, &eta_rejected);
        if (cost < kInfCost) {
            out.push_back(Candidate{cost, task_index});
        } else if (eta_rejected && !g.profile.eta_gate_hard) {
            const long long fallback = agent_task_cost(agent, tasks[task_index], false, nullptr);
            if (fallback < soft_gate_fallback.cost) soft_gate_fallback = Candidate{fallback, task_index};
        }
    }
    if (out.empty() && soft_gate_fallback.task_index >= 0) out.push_back(soft_gate_fallback);

    std::stable_sort(out.begin(), out.end(), [&](const Candidate& lhs, const Candidate& rhs) {
        if (lhs.cost != rhs.cost) return lhs.cost < rhs.cost;
        return tasks[lhs.task_index].task_id < tasks[rhs.task_index].task_id;
    });
    if (!g.profile.all_pairs && out.size() > static_cast<std::size_t>(g.profile.candidate_limit)) {
        out.resize(static_cast<std::size_t>(g.profile.candidate_limit));
    }
    return out;
}

int assign_new_tasks(std::vector<int>& result,
                     const std::vector<int>& free_agents,
                     const std::vector<TaskMeta>& tasks,
                     const TimePoint& deadline,
                     int slots,
                     std::vector<char>& task_taken)
{
    if (free_agents.empty() || tasks.empty() || slots <= 0 || expired(deadline, g.profile.guard_ms)) return 0;

    std::vector<int> task_locations;
    task_locations.reserve(tasks.size());
    for (const auto& task : tasks) task_locations.push_back(task.pickup);
    SpatialBuckets buckets;
    buckets.build(g.env, g.profile.bucket_size, task_locations);
    const std::vector<int> global_short = global_short_indices(tasks);

    std::vector<std::vector<Candidate>> candidate_lists(free_agents.size());
    const bool built = parallel_for(free_agents.size(), g.profile.threads, deadline, [&](std::size_t i) {
        candidate_lists[i] = build_agent_candidates(free_agents[i], tasks, buckets,
                                                     global_short, deadline);
    });
    if (!built) return 0;

    struct HeapItem {
        long long cost;
        int agent_index;
        int candidate_pos;
        int task_index;
    };
    struct Compare {
        bool operator()(const HeapItem& lhs, const HeapItem& rhs) const {
            if (lhs.cost != rhs.cost) return lhs.cost > rhs.cost;
            if (lhs.agent_index != rhs.agent_index) return lhs.agent_index > rhs.agent_index;
            return lhs.task_index > rhs.task_index;
        }
    };

    std::priority_queue<HeapItem, std::vector<HeapItem>, Compare> heap;
    for (int i = 0; i < static_cast<int>(candidate_lists.size()); ++i) {
        if (!candidate_lists[i].empty()) {
            heap.push(HeapItem{candidate_lists[i][0].cost, i, 0,
                               candidate_lists[i][0].task_index});
        }
    }

    std::vector<char> agent_done(free_agents.size(), 0);
    int assigned = 0;
    while (!heap.empty() && assigned < slots && !expired(deadline, g.profile.guard_ms)) {
        HeapItem item = heap.top();
        heap.pop();
        if (agent_done[static_cast<std::size_t>(item.agent_index)]) continue;

        auto& list = candidate_lists[static_cast<std::size_t>(item.agent_index)];
        int pos = item.candidate_pos;
        while (pos < static_cast<int>(list.size()) &&
               task_taken[static_cast<std::size_t>(list[static_cast<std::size_t>(pos)].task_index)]) {
            ++pos;
        }
        if (pos >= static_cast<int>(list.size())) continue;
        if (pos != item.candidate_pos) {
            heap.push(HeapItem{list[static_cast<std::size_t>(pos)].cost,
                               item.agent_index, pos,
                               list[static_cast<std::size_t>(pos)].task_index});
            continue;
        }

        const int agent = free_agents[static_cast<std::size_t>(item.agent_index)];
        const int task_index = item.task_index;
        result[agent] = tasks[static_cast<std::size_t>(task_index)].task_id;
        task_taken[static_cast<std::size_t>(task_index)] = 1;
        agent_done[static_cast<std::size_t>(item.agent_index)] = 1;
        ++assigned;
    }
    return assigned;
}

bool rematch_safe(int agent, int task_id, int threshold)
{
    const auto* states = physical_states(g.env);
    if (states == nullptr || agent < 0 || agent >= static_cast<int>(states->size())) return false;
    const auto it = g.env->task_pool.find(task_id);
    if (it == g.env->task_pool.end() || it->second.idx_next_loc != 0 || it->second.locations.empty()) return false;
    const int dist = g.oracle.distance(states->at(static_cast<std::size_t>(agent)).location,
                                       it->second.locations.front(),
                                       g.profile.exact_mode == ExactMode::Oriented
                                           ? clamp_orientation(states->at(static_cast<std::size_t>(agent)).orientation)
                                           : -1);
    const int required = std::max(threshold, staged_size(g.env, agent) + 2);
    return dist >= required && dist < kInf;
}

std::vector<int> collect_rematch_agents(const std::vector<int>& result, int safety)
{
    std::vector<std::pair<int, int>> ranked; // pickup distance, agent
    const auto* states = planning_states(g.env);
    if (states == nullptr) return {};
    const int now = std::max(g.env->curr_timestep, g.env->system_timestep);

    for (int agent = 0; agent < g.env->num_of_agents; ++agent) {
        if (agent >= static_cast<int>(result.size()) ||
            agent >= static_cast<int>(g.env->curr_task_schedule.size())) continue;
        const int task_id = result[agent];
        if (task_id < 0 || g.env->curr_task_schedule[agent] != task_id) continue;
        const auto it = g.env->task_pool.find(task_id);
        if (it == g.env->task_pool.end() || it->second.idx_next_loc != 0 || it->second.locations.empty()) continue;
        const auto cooldown = g.last_rematch_tick.find(task_id);
        if (cooldown != g.last_rematch_tick.end() &&
            now - cooldown->second < g.profile.rematch_cooldown) continue;
        if (!rematch_safe(agent, task_id, safety)) continue;
        const int dist = g.oracle.distance(states->at(static_cast<std::size_t>(agent)).location,
                                           it->second.locations.front(),
                                           g.profile.exact_mode == ExactMode::Oriented
                                               ? clamp_orientation(states->at(static_cast<std::size_t>(agent)).orientation)
                                               : -1);
        ranked.emplace_back(dist, agent);
    }

    std::stable_sort(ranked.begin(), ranked.end(), [](const auto& lhs, const auto& rhs) {
        if (lhs.first != rhs.first) return lhs.first > rhs.first;
        return lhs.second < rhs.second;
    });
    if (g.profile.rematch_cap > 0 &&
        ranked.size() > static_cast<std::size_t>(g.profile.rematch_cap)) {
        ranked.resize(static_cast<std::size_t>(g.profile.rematch_cap));
    }
    std::vector<int> agents;
    agents.reserve(ranked.size());
    for (const auto& item : ranked) agents.push_back(item.second);
    return agents;
}

long long pickup_only_cost(int agent, int task_id)
{
    const auto* states = planning_states(g.env);
    if (states == nullptr || agent < 0 || agent >= static_cast<int>(states->size())) return kInfCost;
    const auto it = g.env->task_pool.find(task_id);
    if (it == g.env->task_pool.end() || it->second.locations.empty()) return kInfCost;
    const State& state = states->at(static_cast<std::size_t>(agent));
    const int dist = g.oracle.distance(state.location, it->second.locations.front(),
                                       g.profile.exact_mode == ExactMode::Oriented
                                           ? clamp_orientation(state.orientation) : -1);
    if (dist >= kInf) return kInfCost;
    long long cost = static_cast<long long>(g.profile.pickup_weight) * dist;
    if (g.profile.exact_mode != ExactMode::Oriented) {
        cost += static_cast<long long>(g.profile.rotation_weight) *
                estimated_turns(g.env, state, it->second.locations.front());
    }
    return cost;
}

int replace_with_better_unassigned_tasks(
    std::vector<int>& result,
    const std::vector<TaskMeta>& unassigned_tasks,
    std::vector<char>& task_taken,
    const TimePoint& deadline)
{
    if (!g.profile.allow_task_replacement || g.profile.replacement_cap <= 0 ||
        unassigned_tasks.empty() || expired(deadline, g.profile.guard_ms + 10)) return 0;

    std::vector<int> agents = collect_rematch_agents(result, g.profile.rematch_safety);
    if (agents.size() > static_cast<std::size_t>(g.profile.replacement_cap)) {
        agents.resize(static_cast<std::size_t>(g.profile.replacement_cap));
    }
    if (agents.empty()) return 0;

    std::vector<int> task_locations;
    task_locations.reserve(unassigned_tasks.size());
    for (const auto& task : unassigned_tasks) task_locations.push_back(task.pickup);
    SpatialBuckets buckets;
    buckets.build(g.env, g.profile.bucket_size, task_locations);
    const std::vector<int> global_short = global_short_indices(unassigned_tasks);

    std::vector<ReplacementProposal> best(agents.size());
    parallel_for(agents.size(), g.profile.threads, deadline, [&](std::size_t i) {
        const int agent = agents[i];
        const int old_task_id = result[agent];
        const auto old_it = g.env->task_pool.find(old_task_id);
        if (old_it == g.env->task_pool.end()) return;
        const TaskMeta old_meta = make_task_meta(old_it->second);
        const long long old_cost = agent_task_cost(agent, old_meta, false, nullptr);
        if (old_cost >= kInfCost) return;

        const auto* states = planning_states(g.env);
        if (states == nullptr) return;
        std::vector<int> raw = buckets.gather(states->at(static_cast<std::size_t>(agent)).location,
                                              std::max(1, g.profile.candidate_limit));
        raw.insert(raw.end(), global_short.begin(), global_short.end());
        std::sort(raw.begin(), raw.end());
        raw.erase(std::unique(raw.begin(), raw.end()), raw.end());

        ReplacementProposal proposal;
        for (int task_index : raw) {
            if (task_index < 0 || task_index >= static_cast<int>(unassigned_tasks.size()) ||
                task_taken[static_cast<std::size_t>(task_index)]) continue;
            const long long new_cost = agent_task_cost(agent, unassigned_tasks[task_index], true, nullptr);
            if (new_cost >= kInfCost) continue;
            const long long gain = old_cost - new_cost - g.profile.rematch_margin;
            if (gain > proposal.gain ||
                (gain == proposal.gain && gain > 0 &&
                 unassigned_tasks[task_index].task_id <
                 (proposal.new_task_index >= 0 ? unassigned_tasks[proposal.new_task_index].task_id : kInf))) {
                proposal = ReplacementProposal{gain, agent, old_task_id, task_index};
            }
        }
        best[i] = proposal;
    });

    std::stable_sort(best.begin(), best.end(), [](const ReplacementProposal& lhs,
                                                  const ReplacementProposal& rhs) {
        if (lhs.gain != rhs.gain) return lhs.gain > rhs.gain;
        return lhs.agent < rhs.agent;
    });
    int applied = 0;
    const int now = std::max(g.env->curr_timestep, g.env->system_timestep);
    for (const auto& proposal : best) {
        if (proposal.gain <= 0 || proposal.agent < 0 || proposal.new_task_index < 0) continue;
        if (expired(deadline, g.profile.guard_ms)) break;
        if (result[proposal.agent] != proposal.old_task ||
            task_taken[static_cast<std::size_t>(proposal.new_task_index)]) continue;
        result[proposal.agent] = unassigned_tasks[proposal.new_task_index].task_id;
        task_taken[static_cast<std::size_t>(proposal.new_task_index)] = 1;
        g.last_rematch_tick[proposal.old_task] = now;
        g.last_rematch_tick[result[proposal.agent]] = now;
        ++applied;
    }
    return applied;
}

int transfer_to_better_idle_agents(std::vector<int>& result,
                                   const TimePoint& deadline)
{
    if (g.profile.transfer_cap <= 0 || expired(deadline, g.profile.guard_ms + 10)) return 0;
    std::vector<int> rematch_agents = collect_rematch_agents(result, g.profile.rematch_safety);
    if (rematch_agents.size() > static_cast<std::size_t>(g.profile.transfer_cap)) {
        rematch_agents.resize(static_cast<std::size_t>(g.profile.transfer_cap));
    }
    if (rematch_agents.empty()) return 0;

    const auto* states = planning_states(g.env);
    if (states == nullptr) return 0;
    std::vector<int> idle_agents;
    std::vector<int> idle_locations;
    for (int agent = 0; agent < g.env->num_of_agents; ++agent) {
        if (result[agent] == -1) {
            idle_agents.push_back(agent);
            idle_locations.push_back(states->at(static_cast<std::size_t>(agent)).location);
        }
    }
    if (idle_agents.empty()) return 0;

    SpatialBuckets buckets;
    buckets.build(g.env, g.profile.bucket_size, idle_locations);
    std::vector<TransferProposal> best(rematch_agents.size());
    parallel_for(rematch_agents.size(), g.profile.threads, deadline, [&](std::size_t i) {
        const int old_agent = rematch_agents[i];
        const int task_id = result[old_agent];
        const long long old_cost = pickup_only_cost(old_agent, task_id) +
            static_cast<long long>(g.profile.staged_weight) *
            std::min(64, staged_size(g.env, old_agent));
        if (old_cost >= kInfCost) return;

        const auto task_it = g.env->task_pool.find(task_id);
        if (task_it == g.env->task_pool.end() || task_it->second.locations.empty()) return;
        const int pickup = task_it->second.locations.front();
        std::vector<int> raw = buckets.gather(pickup, g.profile.transfer_candidates);
        TransferProposal proposal;
        for (int idle_index : raw) {
            if (idle_index < 0 || idle_index >= static_cast<int>(idle_agents.size())) continue;
            const int new_agent = idle_agents[static_cast<std::size_t>(idle_index)];
            long long new_cost = pickup_only_cost(new_agent, task_id);
            if (new_cost >= kInfCost) continue;
            new_cost += static_cast<long long>(g.profile.staged_weight) *
                        std::min(64, staged_size(g.env, new_agent));
            const long long gain = old_cost - new_cost - g.profile.rematch_margin;
            if (gain > proposal.gain ||
                (gain == proposal.gain && gain > 0 && new_agent < proposal.new_agent)) {
                proposal = TransferProposal{gain, old_agent, new_agent, task_id};
            }
        }
        best[i] = proposal;
    });

    std::stable_sort(best.begin(), best.end(), [](const TransferProposal& lhs,
                                                  const TransferProposal& rhs) {
        if (lhs.gain != rhs.gain) return lhs.gain > rhs.gain;
        if (lhs.old_agent != rhs.old_agent) return lhs.old_agent < rhs.old_agent;
        return lhs.new_agent < rhs.new_agent;
    });

    std::vector<char> used(static_cast<std::size_t>(g.env->num_of_agents), 0);
    const int now = std::max(g.env->curr_timestep, g.env->system_timestep);
    int applied = 0;
    for (const auto& proposal : best) {
        if (proposal.gain <= 0 || proposal.old_agent < 0 || proposal.new_agent < 0) continue;
        if (expired(deadline, g.profile.guard_ms)) break;
        if (used[static_cast<std::size_t>(proposal.old_agent)] ||
            used[static_cast<std::size_t>(proposal.new_agent)]) continue;
        if (result[proposal.old_agent] != proposal.task_id || result[proposal.new_agent] != -1) continue;
        result[proposal.old_agent] = -1;
        result[proposal.new_agent] = proposal.task_id;
        used[static_cast<std::size_t>(proposal.old_agent)] = 1;
        used[static_cast<std::size_t>(proposal.new_agent)] = 1;
        g.last_rematch_tick[proposal.task_id] = now;
        ++applied;
    }
    return applied;
}

int apply_pairwise_pickup_swaps(std::vector<int>& result,
                                const TimePoint& deadline)
{
    if (g.profile.rematch_cap <= 1 || expired(deadline, g.profile.guard_ms + 10)) return 0;
    const std::array<int, 4> maze_thresholds{{8, 4, 2, 1}};
    int total_applied = 0;

    for (int round = 0; round < std::max(1, g.profile.rematch_rounds); ++round) {
        if (expired(deadline, g.profile.guard_ms + 10)) break;
        bool applied_this_round = false;
        const int threshold_count = g.profile.family == Family::Maze ? 4 : 1;

        for (int ti = 0; ti < threshold_count && !applied_this_round; ++ti) {
            const int safety = g.profile.family == Family::Maze
                ? maze_thresholds[static_cast<std::size_t>(ti)]
                : g.profile.rematch_safety;
            std::vector<int> agents = collect_rematch_agents(result, safety);
            if (agents.size() < 2) continue;

            std::vector<SwapProposal> best(agents.size());
            parallel_for(agents.size(), g.profile.threads, deadline, [&](std::size_t i) {
                const int a = agents[i];
                const int task_a = result[a];
                const long long aa = pickup_only_cost(a, task_a);
                if (aa >= kInfCost) return;
                SwapProposal proposal;
                for (std::size_t j = i + 1; j < agents.size(); ++j) {
                    if ((j & 63U) == 0U && expired(deadline, g.profile.guard_ms)) break;
                    const int b = agents[j];
                    const int task_b = result[b];
                    if (task_a == task_b) continue;
                    const long long bb = pickup_only_cost(b, task_b);
                    const long long ab = pickup_only_cost(a, task_b);
                    const long long ba = pickup_only_cost(b, task_a);
                    if (bb >= kInfCost || ab >= kInfCost || ba >= kInfCost) continue;
                    const long long gain = aa + bb - ab - ba - g.profile.rematch_margin;
                    if (gain > proposal.gain ||
                        (gain == proposal.gain && gain > 0 && b < proposal.agent_b)) {
                        proposal = SwapProposal{gain, a, b, task_a, task_b};
                    }
                }
                best[i] = proposal;
            });

            std::stable_sort(best.begin(), best.end(), [](const SwapProposal& lhs,
                                                          const SwapProposal& rhs) {
                if (lhs.gain != rhs.gain) return lhs.gain > rhs.gain;
                if (lhs.agent_a != rhs.agent_a) return lhs.agent_a < rhs.agent_a;
                return lhs.agent_b < rhs.agent_b;
            });

            std::vector<char> used(static_cast<std::size_t>(g.env->num_of_agents), 0);
            const int now = std::max(g.env->curr_timestep, g.env->system_timestep);
            for (const auto& proposal : best) {
                if (proposal.gain <= 0 || proposal.agent_a < 0 || proposal.agent_b < 0) continue;
                if (expired(deadline, g.profile.guard_ms)) break;
                if (used[static_cast<std::size_t>(proposal.agent_a)] ||
                    used[static_cast<std::size_t>(proposal.agent_b)]) continue;
                if (result[proposal.agent_a] != proposal.task_a ||
                    result[proposal.agent_b] != proposal.task_b) continue;
                result[proposal.agent_a] = proposal.task_b;
                result[proposal.agent_b] = proposal.task_a;
                used[static_cast<std::size_t>(proposal.agent_a)] = 1;
                used[static_cast<std::size_t>(proposal.agent_b)] = 1;
                g.last_rematch_tick[proposal.task_a] = now;
                g.last_rematch_tick[proposal.task_b] = now;
                ++total_applied;
                applied_this_round = true;
            }
        }
        if (!applied_this_round) break;
    }
    return total_applied;
}

int safe_default_limit(int time_limit)
{
    return std::max(1, time_limit / 2 - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE);
}

void run_default(int time_limit, std::vector<int>& proposed_schedule)
{
    proposed_schedule = accepted_schedule();
    DefaultPlanner::schedule_plan(safe_default_limit(time_limit), proposed_schedule, g.env);
}

} // namespace

void TaskScheduler::initialize(int preprocess_time_limit)
{
    if (maze_last_dispatch::initialize_if_maze(env, preprocess_time_limit)) {
        return;
    }

    g.clear();
    g.env = env;
    DefaultPlanner::schedule_initialize(
        std::max(1, preprocess_time_limit / 20), env);

    if (env == nullptr || env->map.empty()) return;

    // Build a temporary oracle first to obtain connected components/free-cell count.
    Profile preliminary;
    preliminary.family = classify_family(env);
    preliminary.exact_mode = preliminary.family == Family::Maze
        ? ExactMode::Oriented
        : ((preliminary.family == Family::Random || preliminary.family == Family::Room)
            ? ExactMode::Grid : ExactMode::None);
    preliminary.landmarks = (preliminary.family == Family::Orz ? 12 :
                             (preliminary.family == Family::Default ? 0 : 8));
    preliminary.threads = preliminary.family == Family::Maze ? 4 : 16;

    const int preprocess_budget = std::min(5000,
        std::max(100, preprocess_time_limit / 10));
    const TimePoint deadline = Clock::now() + std::chrono::milliseconds(preprocess_budget);
    g.oracle.reset(env, preliminary, deadline);
    g.profile = make_profile(env, g.oracle.free_cells());

    // Rebuild only when the final profile differs materially from the preliminary one.
    if (g.profile.exact_mode != preliminary.exact_mode ||
        g.profile.landmarks != preliminary.landmarks ||
        g.profile.threads != preliminary.threads) {
        g.oracle.reset(env, g.profile, deadline);
    }

    g.initialized = true;
    g.first_plan = true;
    g.tail_cache.reserve(static_cast<std::size_t>(std::max(1024, env->num_of_agents * 4)));
    g.last_rematch_tick.reserve(static_cast<std::size_t>(std::max(1024, env->num_of_agents * 2)));

    if (kEnableLog) {
        const double density = g.oracle.free_cells() > 0
            ? static_cast<double>(env->num_of_agents) / g.oracle.free_cells() : 0.0;
        std::cerr << "[NMS_SCHED_V2] init map=" << env->map_name
                  << " family=" << family_name(g.profile.family)
                  << " agents=" << env->num_of_agents
                  << " free=" << g.oracle.free_cells()
                  << " density=" << density
                  << " threads=" << g.profile.threads
                  << " candidate_limit=" << g.profile.candidate_limit
                  << " admission=" << g.profile.admission_ratio
                  << std::endl;
    }
}

void TaskScheduler::plan(int time_limit, std::vector<int>& proposed_schedule)
{
    if (maze_last_dispatch::plan_if_maze(env, time_limit, proposed_schedule)) {
        return;
    }

    const TimePoint started = Clock::now();
    ++g.calls;

    if (!g.initialized || g.env != env) {
        g.env = env;
        g.profile.family = Family::Default;
    }

    if (g.profile.family == Family::Default) {
        run_default(time_limit, proposed_schedule);
        return;
    }

    const std::vector<int> incumbent = accepted_schedule();
    std::vector<int> result = incumbent;
    if (result.size() != static_cast<std::size_t>(env->num_of_agents)) {
        proposed_schedule.assign(static_cast<std::size_t>(std::max(0, env->num_of_agents)), -1);
        return;
    }

    const int budget_ms = std::min(g.profile.hard_cap_ms,
        std::max(8, time_limit * g.profile.budget_percent / 100));
    const TimePoint base = env->plan_start_time.time_since_epoch().count() != 0
        ? env->plan_start_time : started;
    const TimePoint deadline = base + std::chrono::milliseconds(budget_ms);

    const int now = std::max(env->curr_timestep, env->system_timestep);
    const bool has_events = g.first_plan || !env->new_tasks.empty() || !env->new_freeagents.empty();
    const bool rematch_due = g.profile.rematch_period == 0 ||
        now - g.last_rematch_timestep >= g.profile.rematch_period;

    if (!has_events && !rematch_due) {
        proposed_schedule = result;
        return;
    }
    if (expired(deadline, g.profile.guard_ms)) {
        proposed_schedule = result;
        return;
    }

    // Prepare exact endpoint tables once, before candidate workers perform only reads.
    std::vector<int> exact_targets;
    if (g.profile.exact_mode != ExactMode::None) {
        for (const auto& item : env->task_pool) {
            const Task& task = item.second;
            if (task.t_completed >= 0 || task.idx_next_loc != 0) continue;
            exact_targets.insert(exact_targets.end(), task.locations.begin(), task.locations.end());
        }
        const TimePoint exact_deadline = deadline - std::chrono::milliseconds(
            std::max(20, g.profile.guard_ms + 10));
        g.oracle.prepare_targets(exact_targets, g.profile.threads, exact_deadline);
    }

    // Collect currently unassigned, unopened tasks.
    std::vector<TaskMeta> tasks;
    tasks.reserve(env->task_pool.size());
    for (const auto& item : env->task_pool) {
        const Task& task = item.second;
        if (task.t_completed >= 0 || task.idx_next_loc != 0 || task.locations.empty()) continue;
        if (task.agent_assigned >= 0) continue;
        TaskMeta meta = make_task_meta(task);
        if (meta.pickup >= 0 && meta.tail < kInf) tasks.push_back(meta);
    }
    std::stable_sort(tasks.begin(), tasks.end(), [](const TaskMeta& lhs, const TaskMeta& rhs) {
        return lhs.task_id < rhs.task_id;
    });

    std::vector<int> free_agents;
    int active = 0;
    for (int agent = 0; agent < env->num_of_agents; ++agent) {
        if (result[agent] < 0) free_agents.push_back(agent);
        else ++active;
    }

    const int max_active = std::max(active, static_cast<int>(
        std::floor(g.profile.admission_ratio * env->num_of_agents + 1e-9)));
    const int slots = std::max(0, std::min<int>(
        std::min<int>(static_cast<int>(free_agents.size()), static_cast<int>(tasks.size())),
        max_active - active));
    std::vector<char> task_taken(tasks.size(), 0);
    const int newly_assigned = assign_new_tasks(result, free_agents, tasks,
                                                 deadline, slots, task_taken);

    int replacements = 0;
    int transfers = 0;
    int swaps = 0;
    if (rematch_due && !expired(deadline, g.profile.guard_ms + 15)) {
        replacements = replace_with_better_unassigned_tasks(result, tasks,
                                                              task_taken, deadline);
        transfers = transfer_to_better_idle_agents(result, deadline);
        swaps = apply_pairwise_pickup_swaps(result, deadline);
        g.last_rematch_timestep = now;
    }

    if (!validate_schedule(result, incumbent)) {
        // Atomic fallback: never publish a partial or invalid custom schedule.
        result = incumbent;
    }
    proposed_schedule = std::move(result);
    g.first_plan = false;

    const long long elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
        Clock::now() - started).count();
    g.total_ms += elapsed;
    g.max_ms = std::max(g.max_ms, elapsed);

    if (kEnableLog && (g.calls == 1 || (g.calls & 63LL) == 0LL)) {
        std::cerr << "[NMS_SCHED_V2] call=" << g.calls
                  << " map=" << env->map_name
                  << " ms=" << elapsed
                  << " new=" << newly_assigned
                  << " replace=" << replacements
                  << " transfer=" << transfers
                  << " swap=" << swaps
                  << " active_before=" << active
                  << " tasks_free=" << tasks.size()
                  << " avg_ms=" << (g.calls > 0 ? static_cast<double>(g.total_ms) / g.calls : 0.0)
                  << " max_ms=" << g.max_ms
                  << std::endl;
    }
}
