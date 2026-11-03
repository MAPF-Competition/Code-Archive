#pragma once
#include "Tasks.h"
#include "SharedEnv.h"
#include <random>
#include <unordered_map>
#include <utility>
#include <vector>
#include <unordered_set>
#include <set>


class TaskScheduler
{
    public:
        SharedEnvironment* env;

        TaskScheduler(SharedEnvironment* env): env(env){};
        TaskScheduler(){env = new SharedEnvironment();};
        virtual ~TaskScheduler();
        virtual void initialize(int preprocess_time_limit);
        virtual void plan(int time_limit, std::vector<int> & proposed_schedule);

    private:
        // 聚类与匹配参数
        static constexpr int MAX_CLUSTER_AGENTS = 5;
        static constexpr int MAX_CLUSTER_TASKS = 10;

        // 动态半径参数
        static constexpr int MIN_RADIUS = 5;
        static constexpr int MAX_RADIUS = 50;
        static constexpr int BASE_RADIUS = 20;
        static constexpr double DENSITY_LOW_THRESHOLD = 0.5;
        static constexpr double DENSITY_HIGH_THRESHOLD = 2.0;

        // 动态半径计算与聚类辅助方法
        int computeDynamicRadius(int num_free_agents, int num_free_tasks);
        int computeMakespanHelper(int agent_id, int task_id);
        int hungarianMinMatch(const std::vector<std::vector<int>>& cost, std::vector<int>& assignment);
        void schedule_plan(int time_limit, std::vector<int> & proposed_schedule, SharedEnvironment* env);
        void schedule_game_with_reclaim(int time_limit, std::vector<int>& proposed_schedule);

        // Game map spatial hash scheduling
        int get_spatial_hash_cell(int location) const;
        void build_spatial_hash();
        void clear_spatial_hash();
        int get_heuristic_cached(int source, int target);
        std::vector<int> get_nearby_task_candidates(int agent_loc, int search_radius);

        // Spatial hash grid state
        std::unordered_map<int, std::vector<int>> spatial_grid;
        std::unordered_map<int, std::vector<int>> task_to_cells;
        int spatial_grid_size = 16;
        int spatial_rows = 1;
        int spatial_cols = 1;

        // Heuristic cache
        static constexpr int HEURISTIC_CACHE_SIZE = 100000;
        std::unordered_map<int, std::unordered_map<int, int>> heuristic_cache;
        int cache_hits = 0;
        int cache_misses = 0;

        // 大规模 r 图聚类调度策略
        struct Cluster {
            std::vector<int> task_ids;
            std::pair<int, int> center;
        };
        std::vector<Cluster> clusters;
        std::unordered_map<int, int> task_to_cluster;
        int last_clustered_free_tasks_count = 0;
        std::mt19937 rng;

        void planLargeR(int time_limit, std::vector<int>& proposed_schedule);
        void cluster_tasks();
        std::pair<int, int> get_task_location(int task_id);
        double euclidean_distance(const std::pair<int, int>& a, const std::pair<int, int>& b);
        int find_nearest_cluster(int agent_id);

        // o/w 图 QuadTree 调度策略
        struct QuadTreeNode {
            int x_min, y_min, x_max, y_max;
            int level;
            std::vector<int> agent_indices;
            std::vector<int> task_ids;
            QuadTreeNode* children[4];
            bool is_leaf;

            QuadTreeNode(int x1, int y1, int x2, int y2, int lvl);
            ~QuadTreeNode();
            bool contains(int loc, int cols) const;
            int getChildIndex(int loc, int cols) const;
            void subdivide(int cols);
        };

        QuadTreeNode* quad_root = nullptr;
        int max_depth = 6;
        int max_items_per_leaf = 8;
        int map_cols = 100;
        int map_rows = 100;

        void planOW(int time_limit, std::vector<int>& proposed_schedule);
        void initQuadTree();
        void rebuildQuadTree();
        void insertAgentInternal(int agent_id, QuadTreeNode* node);
        void insertTaskInternal(int task_id, QuadTreeNode* node);
        void collectTasksInRadius(int agent_loc, int radius, std::vector<int>& nearby_tasks);
        int estimateTaskMakespan(int agent_id, int task_id) const;
        int getLocationX(int loc) const;
        int getLocationY(int loc) const;

        // New W-map auction-based scheduler
        void planNewW(int time_limit, std::vector<int>& proposed_schedule);

        // Zone-based density and auction helpers
        int get_zone_coords(int r, int c) const;
        int get_zone(int loc) const;
        double get_local_density(int loc) const;
        double estimate_path_congestion(int agent_id, int task_id) const;
        void update_density_maps();
        void decay_prices_and_density();
        int compute_cost(int agent_id, int task_id) const;
        double compute_bid(int agent_id, int task_id, double path_cong) const;

        // New W-map state
        std::unordered_map<int, double> task_prices;
        std::vector<double> cell_agent_density;
        std::vector<double> cell_future_density;
        int zone_rows = 0;
        int zone_cols = 0;
        int zone_cell_size = 0;
        bool w_initialized = false;

        static const int AUCTION_ITERS_PER_AGENT = 8;
        static constexpr double PRICE_INCREMENT = 5.0;
        static constexpr double BASE_CONGESTION_WEIGHT = 3.0;
        static constexpr double PATH_CONGESTION_WEIGHT = 2.5;
        static constexpr double PRICE_DECAY = 0.85;
        static constexpr double DENSITY_DECAY = 0.9;
        static constexpr int MIN_ZONE_SIZE = 6;
};
