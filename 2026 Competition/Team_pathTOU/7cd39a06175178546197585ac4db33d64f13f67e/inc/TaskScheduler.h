#pragma once
#include "Tasks.h"
#include "SharedEnv.h"
#include <unordered_map>
#include <unordered_set>
#include <vector>
#include <cmath>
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
        // Spatial hash grid for fast nearest-neighbor task lookup
        int spatial_grid_size;
        int spatial_rows;
        int spatial_cols;
        std::unordered_map<int, std::vector<int>> spatial_grid; // grid cell -> task ids
        std::unordered_map<int, std::vector<int>> task_to_cells; // task id -> grid cells it belongs to
        
        // Cached heuristic values for frequently accessed pairs
        std::unordered_map<int, std::unordered_map<int, int>> heuristic_cache;
        static constexpr int HEURISTIC_CACHE_SIZE = 50000;
        int cache_hits;
        int cache_misses;
        
        // Helper methods
        int get_spatial_hash_cell(int location) const;
        void build_spatial_hash();
        void clear_spatial_hash();
        int get_heuristic_cached(int source, int target);
        std::vector<int> get_nearby_task_candidates(int agent_loc, int search_radius);
};
