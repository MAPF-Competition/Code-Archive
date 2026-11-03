#pragma once
#include "Tasks.h"
#include "SharedEnv.h"
#include <chrono>
#include <deque>
#include <unordered_map>
#include <vector>


class TaskScheduler
{
    public:
        SharedEnvironment* env;

        TaskScheduler(SharedEnvironment* env): env(env){};
        TaskScheduler(){env = new SharedEnvironment();};
        virtual ~TaskScheduler(){delete env;};
        virtual void initialize(int preprocess_time_limit);
        virtual void plan(int time_limit, std::vector<int> & proposed_schedule);

    private:
        struct CandidateScore
        {
            int task_id = -1;
            double score = 0.0;
        };

        struct OwnerInfo
        {
            int agent_id = -1;
            double score = 0.0;
        };

        struct AgentQueueItem
        {
            int agent_id = -1;
            bool unassigned = false;
            double current_score = 0.0;
        };

        struct TaskMeta
        {
            int first_goal = -1;
            int candidate_square = -1;
            int congestion_square = -1;
            int remaining_chain_dist = 0;
        };

        struct SpatialGrid
        {
            int square_size = 12;
            int square_rows = 0;
            int square_cols = 0;
            std::vector<int> square_id_by_loc;
            std::vector<int> square_free_cells;
        };

        struct MapTopologyStats
        {
            double free_ratio = 1.0;
            double blocked_ratio = 0.0;
            double avg_blocked_neighbors = 0.0;
            double isolated_blocked_ratio = 0.0;
        };

        struct BucketingProfile
        {
            int candidate_square_size = 12;
            int congestion_square_size = 12;
        };

        bool initialized = false;
        double mean_delay_slack = 0.0;
        BucketingProfile bucketing_profile;
        SpatialGrid candidate_grid;
        SpatialGrid congestion_grid;

        std::vector<int> last_task_by_agent;
        std::vector<int> last_assignment_tick;
        std::vector<double> last_expected_cost;

        void ensure_initialized();
        MapTopologyStats analyze_map_topology() const;
        BucketingProfile choose_bucketing_profile() const;
        void build_spatial_index(SpatialGrid& grid, int square_size);
        void update_delay_slack_from_finished_agents();
        int compute_scheduler_budget_ms(int time_limit, int free_agents, int candidate_tasks) const;
        int get_square_id(const SpatialGrid& grid, int location) const;
        int compute_remaining_chain_dist(const Task& task);
        double compute_coarse_score(
            int agent_id,
            const State& state,
            const TaskMeta& meta,
            const std::vector<int>& square_agent_count) const;
        double compute_precise_congestion(
            int agent_id,
            const State& state,
            const TaskMeta& meta,
            const std::vector<int>& square_agent_count,
            const std::vector<int>& goal_square_count) const;
        std::vector<int> collect_candidate_tasks(
            int agent_id,
            const State& state,
            int current_task,
            int total_unopened_tasks,
            const std::unordered_map<int, TaskMeta>& task_meta,
            const std::vector<std::vector<int>>& tasks_by_square,
            const std::chrono::steady_clock::time_point& deadline) const;
};
