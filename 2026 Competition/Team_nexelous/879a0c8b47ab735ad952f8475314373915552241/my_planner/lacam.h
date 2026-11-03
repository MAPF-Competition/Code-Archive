#ifndef MY_PLANNER_LACAM_H
#define MY_PLANNER_LACAM_H

#include "SharedEnv.h"
#include "ActionModel.h"
#include <vector>
#include <deque>
#include <unordered_map>
#include <unordered_set>
#include <random>
#include <memory>

namespace MyPlanner
{

using Config = std::vector<int>;

struct ConfigHasher {
    std::size_t operator()(const Config& c) const {
        std::size_t h = 0;
        for (int x : c) h ^= std::hash<int>{}(x) + 0x9e3779b9 + (h << 6) + (h >> 2);
        return h;
    }
};

struct LNode {
    std::vector<int> who;
    std::vector<int> where;
    int depth;
    LNode() : depth(0) {}
    LNode(LNode* parent, int agent, int loc);
};

struct HNode {
    Config config;
    std::vector<int> orientations;
    std::unique_ptr<LNode> current_llnode;  // lives until next get_next_llnode call
    HNode* parent;
    int g, h, f;
    std::vector<int> order;
    std::deque<std::unique_ptr<LNode>> tree;
    std::unordered_set<HNode*> neighbors;

    HNode(const Config& cfg, const std::vector<int>& ori, HNode* p, int gg, int hh)
        : config(cfg), orientations(ori), parent(p), g(gg), h(hh), f(gg + hh) {}

    void add_neighbor(HNode* other);
    LNode* get_next_llnode(std::mt19937& rng, SharedEnvironment* env);
    void expand_llnode(std::mt19937& rng, SharedEnvironment* env);
};

struct LaCAM {
    SharedEnvironment* env;
    std::mt19937 rng;

    std::unordered_map<Config, std::unique_ptr<HNode>, ConfigHasher> explored;
    std::deque<HNode*> open;
    HNode* current_node = nullptr;
    HNode* goal_node = nullptr;
    HNode* prev_node = nullptr;

    std::vector<int> goal_locs;
    std::vector<bool> has_goal;
    int num_agents;
    int map_size;

    // Operation inheritance for ePIBT across LaCAM steps
    std::vector<std::vector<Action>> prev_inherited_ops;

    // Temp buffers for ePIBT inheritance (retained across calls to avoid reallocation)
    std::vector<std::vector<Action>> tmp_inherited_ops;
    std::vector<std::vector<Action>> tmp_inherited_out;

    // Previous local guidance paths for seeding
    std::vector<std::vector<int>> prev_local_guide_paths;

    static constexpr int MAX_LLN_DEPTH = 8;

    LaCAM(SharedEnvironment* e);
    void plan(int time_limit, std::vector<std::vector<Action>>& actions, int num_steps);

private:
    HNode* create_node(const Config& cfg, HNode* parent, int gg);
    void reroot(const Config& current_config);
    void rewrite(HNode* from, HNode* to);
    Config get_next_config(int time_limit);

    // SUO scatter data: per-agent map from location -> preferred next location
    std::unordered_map<int, std::unordered_map<int, int>> scatter_data;
    void build_scatter(int time_limit);

    // Refinement
    std::vector<Config> solution; // current best solution (from goal_node back to start)
    void extract_solution();
    void recursive_refine(int time_limit);
    void lns_refine(int time_limit);
    void lns_per_step(int time_limit_ms, std::vector<std::vector<Action>>& actions,
                      const Config& q_from, const std::vector<int>& q_from_oris);

    // Local guidance (LLLG)
    std::vector<std::vector<int>> local_guide_paths; // per-agent: preferred loc per future step
    bool local_guide_valid = false;
    void build_local_guide(const Config& q_from, int time_limit);
    void seed_local_guide_from_plan();

    // Last config generator output (for seeding next cycle)
    Config last_generated_config;
    std::vector<Action> last_generated_actions;

    int heuristic(const Config& cfg);
    int edge_cost(const Config& a, const Config& b);
    std::vector<int> compute_order(const Config& cfg);
    bool generate_config(HNode* parent, LNode* constraint, Config& result);
};

// Guidance edge usage shared with scheduler
extern std::vector<int> guidance_edge_usage;

}

#endif
