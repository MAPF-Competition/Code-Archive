#include "TaskScheduler.h"

#include "scheduler.h"
#include "const.h"
#include <algorithm>
#include <cassert>
#include <chrono>
#include <climits>
#include <cmath>
#include <limits>
#include <unordered_set>

extern std::unordered_set<int> free_agents;
extern std::unordered_set<int> free_tasks;

std::pair<int, int> TaskScheduler::get_task_location(int task_id) {
    // 获取任务的第一个errand位置作为代表点
    if (env->task_pool.find(task_id) != env->task_pool.end() &&
        !env->task_pool[task_id].locations.empty()) {
        int loc = env->task_pool[task_id].locations[0];
        int row = loc / env->cols;
        int col = loc % env->cols;
        return {row, col};
    }
    return {0, 0}; // 默认位置
}

double TaskScheduler::euclidean_distance(const std::pair<int, int>& a, const std::pair<int, int>& b) {
    double dr = a.first - b.first;
    double dc = a.second - b.second;
    return std::sqrt(dr * dr + dc * dc);
}

void TaskScheduler::cluster_tasks() {
    if (free_tasks.empty()) {
        clusters.clear();
        task_to_cluster.clear();
        return;
    }

    // 计算聚类数量K = max(1, agent数/2)
    int K = std::max(1, static_cast<int>(env->num_of_agents / 2));
    K = std::min(K, static_cast<int>(free_tasks.size())); // K不能超过任务数

    // 收集所有任务的位置
    std::vector<std::pair<int, int>> task_positions;
    std::vector<int> task_ids;
    for (int t_id : free_tasks) {
        task_positions.push_back(get_task_location(t_id));
        task_ids.push_back(t_id);
    }

    // 初始化聚类中心：随机选择K个任务位置作为初始中心
    clusters.clear();
    clusters.resize(K);

    // 随机选择初始中心
    std::vector<int> indices(task_ids.size());
    for (int i = 0; i < static_cast<int>(indices.size()); i++) indices[i] = i;
    std::shuffle(indices.begin(), indices.end(), rng);

    for (int i = 0; i < K; i++) {
        int idx = indices[i];
        clusters[i].center = task_positions[idx];
    }

    // K-means迭代
    const int max_iterations = 10;
    for (int iter = 0; iter < max_iterations; iter++) {
        // 清空聚类
        for (auto& cluster : clusters) {
            cluster.task_ids.clear();
        }

        // 分配每个任务到最近的聚类中心
        for (int i = 0; i < static_cast<int>(task_ids.size()); i++) {
            int t_id = task_ids[i];
            auto pos = task_positions[i];

            int best_cluster = 0;
            double min_dist = std::numeric_limits<double>::max();

            for (int c = 0; c < K; c++) {
                double dist = euclidean_distance(pos, clusters[c].center);
                if (dist < min_dist) {
                    min_dist = dist;
                    best_cluster = c;
                }
            }

            clusters[best_cluster].task_ids.push_back(t_id);
            task_to_cluster[t_id] = best_cluster;
        }

        // 更新聚类中心
        bool converged = true;
        for (int c = 0; c < K; c++) {
            if (clusters[c].task_ids.empty()) continue;

            double sum_row = 0, sum_col = 0;
            for (int t_id : clusters[c].task_ids) {
                auto pos = get_task_location(t_id);
                sum_row += pos.first;
                sum_col += pos.second;
            }

            std::pair<int, int> new_center = {
                static_cast<int>(sum_row / clusters[c].task_ids.size()),
                static_cast<int>(sum_col / clusters[c].task_ids.size())
            };

            if (new_center != clusters[c].center) {
                converged = false;
                clusters[c].center = new_center;
            }
        }

        if (converged) break;
    }

    last_clustered_free_tasks_count = free_tasks.size();
}

int TaskScheduler::find_nearest_cluster(int agent_id) {
    int agent_loc = env->curr_states.at(agent_id).location;
    int agent_row = agent_loc / env->cols;
    int agent_col = agent_loc % env->cols;
    std::pair<int, int> agent_pos = {agent_row, agent_col};

    int best_cluster = 0;
    double min_dist = std::numeric_limits<double>::max();

    for (int c = 0; c < static_cast<int>(clusters.size()); c++) {
        if (clusters[c].task_ids.empty()) continue;

        double dist = euclidean_distance(agent_pos, clusters[c].center);
        if (dist < min_dist) {
            min_dist = dist;
            best_cluster = c;
        }
    }

    return best_cluster;
}

void TaskScheduler::planLargeR(int time_limit, std::vector<int>& proposed_schedule)
{
    //give at most half of the entry time_limit to scheduler;
    //-SCHEDULER_TIMELIMIT_TOLERANCE for timing error tolerance
    int limit = time_limit/2 - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE;
    //use at most half of time_limit to compute schedule, -10 for timing error tolerance
    //so that the remainning time are left for path planner
    TimePoint endtime = std::chrono::steady_clock::now() + std::chrono::milliseconds(limit);

    // the default scheduler keep track of all the free agents and unassigned (=free) tasks across timesteps
    free_agents.insert(env->new_freeagents.begin(), env->new_freeagents.end());
    free_tasks.insert(env->new_tasks.begin(), env->new_tasks.end());

    // 如果free_tasks数量发生变化，重新聚类
    if (free_tasks.size() != static_cast<size_t>(last_clustered_free_tasks_count)) {
        cluster_tasks();
    }

    int min_task_i, min_task_makespan, dist, c_loc, count;

    // iterate over the free agents to decide which task to assign to each of them
    std::unordered_set<int>::iterator it = free_agents.begin();
    while (it != free_agents.end())
    {
        //keep assigning until timeout
        if (std::chrono::steady_clock::now() > endtime)
        {
            break;
        }
        int i = *it;

        assert(env->curr_task_schedule[i] == -1);

        min_task_i = -1;
        min_task_makespan = INT_MAX;
        count = 0;

        // 首先尝试在最近聚类中寻找任务
        if (!clusters.empty()) {
            int nearest_cluster = find_nearest_cluster(i);
            const auto& cluster_tasks = clusters[nearest_cluster].task_ids;

            // 在最近聚类中寻找最佳任务
            for (int t_id : cluster_tasks) {
                // 检查任务是否仍在free_tasks中
                if (free_tasks.find(t_id) == free_tasks.end()) continue;

                // 检查超时
                if (count % 10 == 0 && std::chrono::steady_clock::now() > endtime) {
                    break;
                }

                dist = 0;
                c_loc = env->curr_states.at(i).location;

                // 计算makespan
                for (int loc : env->task_pool[t_id].locations) {
                    dist += DefaultPlanner::get_h(env, c_loc, loc);
                    c_loc = loc;
                }

                // 更新最小makespan
                if (dist < min_task_makespan) {
                    min_task_i = t_id;
                    min_task_makespan = dist;
                }
                count++;
            }
        }

        // 如果在最近聚类中没有找到任务，则在整个free_tasks中搜索（降级处理）
        if (min_task_i == -1) {
            for (int t_id : free_tasks) {
                // 检查超时
                if (count % 10 == 0 && std::chrono::steady_clock::now() > endtime) {
                    break;
                }

                dist = 0;
                c_loc = env->curr_states.at(i).location;

                // 计算makespan
                for (int loc : env->task_pool[t_id].locations) {
                    dist += DefaultPlanner::get_h(env, c_loc, loc);
                    c_loc = loc;
                }

                // 更新最小makespan
                if (dist < min_task_makespan) {
                    min_task_i = t_id;
                    min_task_makespan = dist;
                }
                count++;
            }
        }

        // assign the best free task to the agent i (assuming one exists)
        if (min_task_i != -1){
            proposed_schedule[i] = min_task_i;
            it = free_agents.erase(it);
            free_tasks.erase(min_task_i);

            // 从聚类中移除已分配的任务
            if (task_to_cluster.find(min_task_i) != task_to_cluster.end()) {
                int cluster_id = task_to_cluster[min_task_i];
                auto& cluster = clusters[cluster_id];
                auto it_cluster = std::find(cluster.task_ids.begin(), cluster.task_ids.end(), min_task_i);
                if (it_cluster != cluster.task_ids.end()) {
                    cluster.task_ids.erase(it_cluster);
                }
                task_to_cluster.erase(min_task_i);
            }
        }
        // nothing to assign
        else{
            proposed_schedule[i] = -1;
            it++;
        }
    }
}
