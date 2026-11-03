#include "TaskScheduler.h"
#include "PrecomputedHeuristicTable.h"
#include "scheduler.h"
#include "const.h"

std::mt19937 mt;
std::unordered_set<int> free_agents;
std::unordered_set<int> free_tasks;

std::unordered_map<int, int> task_assignments;
std::unordered_map<int, int> location_congestion; // 文件1：非r图拥堵追踪

namespace {

int scheduler_distance(SharedEnvironment* env, int source, int target)
{
    if (PrecomputedHeuristicTable::available()) {
        return PrecomputedHeuristicTable::get_distance(source, target);
    }
    return DefaultPlanner::get_h(env, source, target);
}

int task_path_cost(SharedEnvironment* env, int agent_loc, const Task& task)
{
    if (task.locations.empty()) {
        return 0;
    }

    int total_dist = scheduler_distance(env, agent_loc, task.locations[0]);
    int current_loc = task.locations[0];
    for (size_t i = 1; i < task.locations.size(); ++i) {
        total_dist += scheduler_distance(env, current_loc, task.locations[i]);
        current_loc = task.locations[i];
    }
    return total_dist;
}

}  // namespace

// ─── 匈牙利算法 ──────────────────────────────────────────────────────────────
class HungarianAlgorithm {
public:
    double Solve(std::vector<std::vector<double>>& cost_matrix, std::vector<int>& assignment) {
        int n = cost_matrix.size();
        if (n == 0) return 0.0;
        int m = cost_matrix[0].size();
        if (m == 0) return 0.0;

        bool transpose = n > m;
        if (transpose) {
            std::swap(n, m);
            std::vector<std::vector<double>> temp(m, std::vector<double>(n));
            for (int i = 0; i < m; ++i)
                for (int j = 0; j < n; ++j)
                    temp[i][j] = cost_matrix[j][i];
            cost_matrix.swap(temp);
        }

        std::vector<double> u(n+1, 0), v(m+1, 0);
        std::vector<int> p(m+1, 0), way(m+1, 0);

        for (int i = 1; i <= n; ++i) {
            p[0] = i;
            int j0 = 0;
            std::vector<double> minv(m+1, std::numeric_limits<double>::max());
            std::vector<bool> used(m+1, false);
            do {
                used[j0] = true;
                int i0 = p[j0];
                double delta = std::numeric_limits<double>::max();
                int j1 = 0;
                for (int j = 1; j <= m; ++j) {
                    if (!used[j]) {
                        double cur = cost_matrix[i0-1][j-1] - u[i0] - v[j];
                        if (cur < minv[j]) { minv[j] = cur; way[j] = j0; }
                        if (minv[j] < delta) { delta = minv[j]; j1 = j; }
                    }
                }
                for (int j = 0; j <= m; ++j) {
                    if (used[j]) { u[p[j]] += delta; v[j] -= delta; }
                    else          { minv[j] -= delta; }
                }
                j0 = j1;
            } while (p[j0] != 0);
            do {
                int j1 = way[j0];
                p[j0] = p[j1];
                j0 = j1;
            } while (j0 != 0);
        }

        assignment.assign(n, -1);
        for (int j = 1; j <= m; ++j)
            if (p[j] != 0) assignment[p[j]-1] = j-1;

        if (transpose) {
            std::vector<int> tmp(m, -1);
            for (int i = 0; i < n; ++i)
                if (assignment[i] != -1) tmp[assignment[i]] = i;
            assignment.swap(tmp);
        }
        return -v[0];
    }
};

// ─── initialize ──────────────────────────────────────────────────────────────
void TaskScheduler::initialize(int preprocess_time_limit)
{
    free_agents.clear();
    free_tasks.clear();
    task_assignments.clear();
    location_congestion.clear();

    DefaultPlanner::schedule_initialize(preprocess_time_limit, env);
    PrecomputedHeuristicTable::initialize(env);
}

// ─── schedule_plan ───────────────────────────────────────────────────────────
void TaskScheduler::schedule_plan(int time_limit, std::vector<int>& proposed_schedule, SharedEnvironment* env)
{
    TimePoint endtime = std::chrono::steady_clock::now() + std::chrono::milliseconds(time_limit);
    free_agents.insert(env->new_freeagents.begin(), env->new_freeagents.end());
    free_tasks.insert(env->new_tasks.begin(), env->new_tasks.end());

    // ════════════════════════════════════════════════════════════════════════
    // 分支 1：r 图  ——  来自文件2（r 图满分）
    // ════════════════════════════════════════════════════════════════════════
    if (env->map_name[0] == 'r') {
        const int CELL_SIZE_R = 2;

        if (free_agents.size() < 110) {
            // 回收尚未开始的任务
            for (auto it = task_assignments.begin(); it != task_assignments.end(); ) {
                int task_id = it->first, agent_id = it->second;
                if (env->task_pool.count(task_id) && env->task_pool[task_id].idx_next_loc == 0) {
                    free_tasks.insert(task_id);
                    free_agents.insert(agent_id);
                    it = task_assignments.erase(it);
                } else { ++it; }
            }

            std::vector<int> agents(free_agents.begin(), free_agents.end());
            std::vector<int> tasks(free_tasks.begin(), free_tasks.end());
            int num_agents = agents.size(), num_tasks = tasks.size();

            if (num_agents == 0 || num_tasks == 0) {
                for (int aid : free_agents) proposed_schedule[aid] = -1;
                return;
            }

            std::vector<std::vector<double>> cost_matrix(num_agents, std::vector<double>(num_tasks, 0.0));

            for (int i = 0; i < num_agents; ++i) {
                if (std::chrono::steady_clock::now() > endtime) break;
                int agent_id = agents[i];
                for (int j = 0; j < num_tasks; ++j) {
                    if (std::chrono::steady_clock::now() > endtime) break;
                    int task_id = tasks[j];
                    if (!env->task_pool.count(task_id)) continue;

                    const Task& task = env->task_pool.at(task_id);
                    int agent_loc = env->curr_states.at(agent_id).location;

                    // 文件2：起点距离权重 ×6，双端密度惩罚
                    double total_dist = scheduler_distance(env, agent_loc, task.locations[0]) * 6;
                    int current_loc = agent_loc;
                    int path_dist = 0;
                    for (const auto& step : task.locations) {
                        path_dist += scheduler_distance(env, current_loc, step);
                        current_loc = step;
                    }
                    total_dist += path_dist;

                    int start_loc = task.locations[0];
                    int end_loc   = task.locations[task.locations.size() - 1];
                    int grid_x  = (start_loc / env->cols) / CELL_SIZE_R;
                    int grid_y  = (start_loc % env->cols) / CELL_SIZE_R;
                    int egrid_x = (end_loc   / env->cols) / CELL_SIZE_R;
                    int egrid_y = (end_loc   % env->cols) / CELL_SIZE_R;

                    int density_penalty = 0, density_penaltyend = 0;
                    for (const auto& other : env->task_pool) {
                        if (other.first == task_id) continue;
                        int os = other.second.locations[0];
                        int ox = (os / env->cols) / CELL_SIZE_R;
                        int oy = (os % env->cols) / CELL_SIZE_R;
                        if (abs(ox - grid_x)  <= 1 && abs(oy - grid_y)  <= 1) density_penalty++;
                        if (abs(ox - egrid_x) <= 1 && abs(oy - egrid_y) <= 1) density_penaltyend++;
                    }

                    double score = -(0.9 * total_dist - 0.1 * density_penalty + 0.2 * density_penaltyend);
                    cost_matrix[i][j] = -score;
                }
            }

            HungarianAlgorithm hungarian;
            std::vector<int> assignment;
            hungarian.Solve(cost_matrix, assignment);

            for (int i = 0; i < num_agents; ++i) {
                if (assignment[i] != -1 && assignment[i] < num_tasks) {
                    int agent_id = agents[i], task_id = tasks[assignment[i]];
                    if (free_agents.count(agent_id) && free_tasks.count(task_id)) {
                        task_assignments[task_id] = agent_id;
                        proposed_schedule[agent_id] = task_id;
                        free_agents.erase(agent_id);
                        free_tasks.erase(task_id);
                    }
                }
            }
            for (int aid : free_agents) proposed_schedule[aid] = -1;

        } else {
            // r 图大规模：优先队列，权重 ×6
            using TaskAssignment = std::tuple<int, int, int>;
            std::priority_queue<TaskAssignment, std::vector<TaskAssignment>, std::greater<>> assignment_queue;

            for (int agent_id : free_agents) {
                for (int task_id : free_tasks) {
                    if (std::chrono::steady_clock::now() > endtime) break;
                    int dist = task_path_cost(env, env->curr_states.at(agent_id).location,
                                              env->task_pool[task_id]) + 5 * scheduler_distance(
                                                  env,
                                                  env->curr_states.at(agent_id).location,
                                                  env->task_pool[task_id].locations[0]);
                    assignment_queue.emplace(dist, agent_id, task_id);
                }
            }
            while (!assignment_queue.empty() && std::chrono::steady_clock::now() <= endtime) {
                auto [makespan, agent_id, task_id] = assignment_queue.top();
                assignment_queue.pop();
                if (free_agents.count(agent_id) && free_tasks.count(task_id)) {
                    proposed_schedule[agent_id] = task_id;
                    free_agents.erase(agent_id);
                    free_tasks.erase(task_id);
                }
            }
            for (int aid : free_agents) proposed_schedule[aid] = -1;
        }
        return;
    }

    // ════════════════════════════════════════════════════════════════════════
    // 分支 2：所有非 r 图（含 P/b/s/w 等）  ——  来自文件1（非r满分）
    // ════════════════════════════════════════════════════════════════════════
    if (free_agents.size() < 110) {
        // 回收尚未开始的任务（s/w 图除外，与文件1保持一致）
        if (env->map_name[0] != 's' && env->map_name[0] != 'w') {
            for (auto it = task_assignments.begin(); it != task_assignments.end(); ) {
                int task_id = it->first, agent_id = it->second;
                if (env->task_pool.count(task_id) && env->task_pool[task_id].idx_next_loc == 0) {
                    free_tasks.insert(task_id);
                    free_agents.insert(agent_id);
                    it = task_assignments.erase(it);
                } else { ++it; }
            }
        }

        // sigmoid 动态权重
        const double congestion_penalty = 0.1;
        const size_t num_free_agents = free_agents.size();
        const size_t num_free_tasks  = free_tasks.size();
        const double ratio     = num_free_tasks > 0 ? (double)num_free_agents / num_free_tasks : 1.0;
        const double midpoint  = 1.0, steepness = 5.0;
        const double alpha     = 1.0 / (1.0 + exp(-steepness * (ratio - midpoint)));
        const double weight_dist    = 0.5 * (1.0 - alpha);
        const double weight_cluster = 0.2 * alpha;

        using TaskAssignment = std::tuple<double, int, int>;
        std::priority_queue<TaskAssignment> assignment_queue;
        int count = 0;

        for (int agent_id : free_agents) {
            if (std::chrono::steady_clock::now() > endtime) break;
            for (int task_id : free_tasks) {
                if (count % 20 == 0 && std::chrono::steady_clock::now() > endtime) break;
                if (!env->task_pool.count(task_id)) continue;

                const Task& task = env->task_pool.at(task_id);
                int agent_loc = env->curr_states.at(agent_id).location;

                // 起点距离权重 ×10（文件1）
                double total_dist = scheduler_distance(env, agent_loc, task.locations[0]) * 10;
                agent_loc = task.locations[0];
                for (size_t i = 1; i < task.locations.size(); i++) {
                    total_dist += scheduler_distance(env, agent_loc, task.locations[i]);
                    agent_loc = task.locations[i];
                }

                int current_loc = env->curr_states.at(agent_id).location;
                total_dist += congestion_penalty * location_congestion[current_loc];
                for (const auto& loc : task.locations)
                    total_dist += congestion_penalty * location_congestion[loc];

                double cluster_factor = 0;
                int cluster_count = 0;
                for (const auto& other : env->task_pool) {
                    if (other.first == task_id) continue;
                    double min_dist = std::numeric_limits<double>::max();
                    for (const auto& loc1 : task.locations) {
                        double d = scheduler_distance(env, loc1, other.second.locations[0]);
                        if (d < min_dist) min_dist = d;
                    }
                    cluster_factor += min_dist;
                    cluster_count++;
                }
                cluster_factor = cluster_count > 0 ? cluster_factor / cluster_count : 0;

                double score = -(weight_dist * total_dist - weight_cluster * cluster_factor);
                assignment_queue.emplace(score, agent_id, task_id);
                count++;
            }
        }

        while (!assignment_queue.empty()) {
            auto [score, agent_id, task_id] = assignment_queue.top();
            assignment_queue.pop();
            if (free_agents.count(agent_id) && free_tasks.count(task_id)) {
                task_assignments[task_id] = agent_id;
                proposed_schedule[agent_id] = task_id;
                free_agents.erase(agent_id);
                free_tasks.erase(task_id);
                int current_loc = env->curr_states[agent_id].location;
                location_congestion[current_loc]++;
                for (const auto& loc : env->task_pool[task_id].locations)
                    location_congestion[loc]++;
            }
        }
        for (int aid : free_agents) proposed_schedule[aid] = -1;

    } else if (free_agents.size() < 1000) {
        // 中等规模：优先队列，权重 ×8（文件1）
        using TaskAssignment = std::tuple<int, int, int>;
        std::priority_queue<TaskAssignment, std::vector<TaskAssignment>, std::greater<>> assignment_queue;

        for (int agent_id : free_agents) {
            for (int task_id : free_tasks) {
                if (std::chrono::steady_clock::now() > endtime) break;
                int dist = task_path_cost(env, env->curr_states.at(agent_id).location,
                                          env->task_pool[task_id]) + 7 * scheduler_distance(
                                              env,
                                              env->curr_states.at(agent_id).location,
                                              env->task_pool[task_id].locations[0]);
                assignment_queue.emplace(dist, agent_id, task_id);
            }
        }
        while (!assignment_queue.empty() && std::chrono::steady_clock::now() <= endtime) {
            auto [makespan, agent_id, task_id] = assignment_queue.top();
            assignment_queue.pop();
            if (free_agents.count(agent_id) && free_tasks.count(task_id)) {
                proposed_schedule[agent_id] = task_id;
                free_agents.erase(agent_id);
                free_tasks.erase(task_id);
            }
        }
        for (int aid : free_agents) proposed_schedule[aid] = -1;

    } else {
        // 超大规模：逐代理贪心（文件1）
        auto it = free_agents.begin();
        while (it != free_agents.end()) {
            if (std::chrono::steady_clock::now() > endtime) break;
            int i = *it;
            assert(env->curr_task_schedule[i] == -1);

            int min_task_i = -1, min_task_makespan = INT_MAX, count = 0;
            for (int t_id : free_tasks) {
                if (count % 10 == 0 && std::chrono::steady_clock::now() > endtime) break;
                int dist = task_path_cost(env, env->curr_states.at(i).location, env->task_pool[t_id]) +
                           7 * scheduler_distance(env, env->curr_states.at(i).location,
                                                  env->task_pool[t_id].locations[0]);
                if (dist < min_task_makespan) { min_task_i = t_id; min_task_makespan = dist; }
                count++;
            }
            if (min_task_i != -1) {
                proposed_schedule[i] = min_task_i;
                it = free_agents.erase(it);
                free_tasks.erase(min_task_i);
            } else { proposed_schedule[i] = -1; ++it; }
        }
    }
}

// ─── plan ─────────────────────────────────────────────────────────────────────
void TaskScheduler::plan(int time_limit, std::vector<int>& proposed_schedule)
{
    int limit = time_limit / 2 - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE;
    TaskScheduler::schedule_plan(limit, proposed_schedule, env);
}
