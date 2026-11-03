#pragma once
#include "Tasks.h"
#include "SharedEnv.h"
#include <unordered_set>
#include <unordered_map>
#include <vector>
#include <algorithm>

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
        std::unordered_set<int> free_agents;
        std::unordered_set<int> free_tasks;

        // Congestion tracking: grid region -> number of agents heading there
        std::unordered_map<int, int> region_load;
        int region_size = 8;  // grid cells per region side

        int compute_task_cost(int agent_id, int task_id);
        int get_region(int location);
        int get_congestion_penalty(int task_id);
        void update_region_load(int task_id, int delta);
};
