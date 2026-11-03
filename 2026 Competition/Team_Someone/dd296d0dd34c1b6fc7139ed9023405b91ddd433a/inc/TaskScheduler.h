#pragma once
#include "Tasks.h"
#include "SharedEnv.h"
#include "SchedulerUtils.h"

#include <unordered_set>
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
        SchedulerUtils::GridInfo grid_info;
        std::vector<int> historical_source_counts;
        std::vector<int> historical_terminal_counts;
        std::vector<int> historical_source_region_counts;
        std::vector<int> historical_terminal_region_counts;
        std::unordered_set<int> accounted_task_ids;
        bool metadata_ready = false;
        std::vector<int> cached_schedule;
        std::vector<int> assignment_set_timestep;
        bool cache_ready = false;
        bool compact_random_like_mode = false;
        bool structured_large_mode = false;
        bool mega_fleet_mode = false;
        bool corridor_dense_mode = false;
        double obstacle_density = 0.0;
        int region_tile_size = 16;
        int region_rows = 1;
        int region_cols = 1;
        int region_count = 1;

        int region_id(int location) const;
        void account_task_if_new(int task_id, const Task& task);
};
