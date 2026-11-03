#include "lacam.h"
#include "pibt.h"
#include "const.h"
#include "default_planner/heuristics.h"
#include "default_planner/pibt.h"
#include <chrono>
#include <cassert>
#include <cmath>
#include <algorithm>
#include <queue>
#include <numeric>
#ifdef __linux__
#include <malloc.h>
#endif

namespace MyPlanner
{

std::vector<int> guidance_edge_usage;

// ---- LNode ----

LNode::LNode(LNode* parent, int agent, int loc)
{
    if (parent) {
        who = parent->who;
        where = parent->where;
        depth = parent->depth + 1;
    }
    who.push_back(agent);
    where.push_back(loc);
}

// ---- HNode ----

void HNode::add_neighbor(HNode* other)
{
    neighbors.insert(other);
    other->neighbors.insert(this);
}
// ---- Get neighbors ----

static void get_neighbors(SharedEnvironment* env, int loc, std::vector<int>& out)
{
    out.clear();
    int cols = env->cols, rows = env->rows;
    int r = loc / cols, c = loc % cols;
    if (c > 0 && env->map[loc - 1] == 0) out.push_back(loc - 1);
    if (c + 1 < cols && env->map[loc + 1] == 0) out.push_back(loc + 1);
    if (r > 0 && env->map[loc - cols] == 0) out.push_back(loc - cols);
    if (r + 1 < rows && env->map[loc + cols] == 0) out.push_back(loc + cols);
}

// ---- SUO / Scatter ----

bool LaCAM::generate_config(HNode* parent, LNode* constraint, Config& result)
{
    // Apply LLN constraints: constrained agents get their assigned locations
    Config cfg = parent->config;
    for (int k = 0; k < constraint->depth; k++)
        cfg[constraint->who[k]] = constraint->where[k];

    // Run ePIBT from the constrained config
    std::vector<int> next_oris;
    std::vector<Action> tmp_actions;
    epibt_single_step_config(cfg, parent->orientations,
        result, next_oris, tmp_actions, tmp_inherited_ops, tmp_inherited_out,
        env, goal_locs, has_goal);
    return true;
}

// ---- DFS low-level node expansion (matches lacam3 hnode.cpp) ----

void HNode::expand_llnode(std::mt19937& rng, SharedEnvironment* env)
{
    if (!tree.empty()) return;
    tree.push_back(std::make_unique<LNode>());
}

LNode* HNode::get_next_llnode(std::mt19937& rng, SharedEnvironment* env)
{
    if (tree.empty()) return nullptr;
    current_llnode = std::move(tree.front());
    tree.pop_front();

    if (current_llnode->depth < (int)config.size()) {
        int agent = order[current_llnode->depth];
        int loc = config[agent];
        std::vector<int> candidates = {loc};
        int cols = env->cols, rows = env->rows;
        int r = loc / cols, c = loc % cols;
        if (c > 0 && env->map[loc - 1] == 0) candidates.push_back(loc - 1);
        if (c + 1 < cols && env->map[loc + 1] == 0) candidates.push_back(loc + 1);
        if (r > 0 && env->map[loc - cols] == 0) candidates.push_back(loc - cols);
        if (r + 1 < rows && env->map[loc + cols] == 0) candidates.push_back(loc + cols);
        std::shuffle(candidates.begin(), candidates.end(), rng);
        for (int v : candidates)
            tree.push_back(std::make_unique<LNode>(current_llnode.get(), agent, v));
    }

    return current_llnode.get();
}

// ---- DFS search loop (matches lacam3 planner.cpp lines 73-145) ----

Config LaCAM::get_next_config(int time_limit)
{
    auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(time_limit);

    // Initialize if first call
    if (current_node == nullptr) {
        goal_locs.resize(num_agents, -1);
        has_goal.resize(num_agents, false);
        for (int i = 0; i < num_agents; i++) {
            if (!env->goal_locations[i].empty()) {
                goal_locs[i] = env->goal_locations[i].front().first;
                has_goal[i] = true;
            }
        }
        Config start_cfg(num_agents);
        std::vector<int> start_ori(num_agents);
        for (int i = 0; i < num_agents; i++) {
            start_cfg[i] = env->curr_states[i].location;
            start_ori[i] = env->curr_states[i].orientation;
        }
        int h = heuristic(start_cfg);
        current_node = create_node(start_cfg, nullptr, 0);
        current_node->orientations = start_ori;
        open.push_front(current_node);
    }

    // Use ePIBT directly for config generation (DFS search not needed —
    // LLN constraints are ignored by ePIBT, making all paths equivalent).
    // The HNode tree is maintained for rerooting and episode sync only.
    {
        // Return current config unchanged if deadline has passed
        if (std::chrono::steady_clock::now() >= deadline) {
            return current_node->config;
        }

        // Build local guidance from current config before PIBT call.
        // Reference: LLLG (SoCS-26) — github.com/allegorywrite/lllg
        // and LG-LaCAM (AAAI-26) — github.com/allegorywrite/lg_lacam
        // Algorithm: build windowed (W=10) collision-aware paths, warm-start
        // from previous step, feed next location into PIBT's successor scoring.
        build_local_guide(current_node->config, 3);
        pibt_guidance_next.assign(num_agents, -1);
        for (int i = 0; i < num_agents; i++)
            if (i < (int)local_guide_paths.size() && !local_guide_paths[i].empty())
                pibt_guidance_next[i] = local_guide_paths[i][0];

        Config q_to(num_agents);
        std::vector<int> next_oris(num_agents);
        std::vector<Action> first_actions(num_agents);
        std::vector<std::vector<Action>> next_inherited;

        epibt_single_step_config(current_node->config, current_node->orientations,
            q_to, next_oris, first_actions, prev_inherited_ops, next_inherited,
            env, goal_locs, has_goal);

        prev_inherited_ops = next_inherited;
        last_generated_actions = first_actions;

        // Add to explored tree for reroot
        auto it = explored.find(q_to);
        if (it == explored.end()) {
            auto* n_new = create_node(q_to, current_node,
                current_node->g + edge_cost(current_node->config, q_to));
            n_new->orientations = next_oris;
        }
        return q_to;
    }
}

// ---- LaCAM core ----

LaCAM::LaCAM(SharedEnvironment* e)
    : env(e), rng(0)
{
    num_agents = env->num_of_agents;
    map_size = env->rows * env->cols;
}

int LaCAM::heuristic(const Config& cfg)
{
    int h = 0;
    for (int i = 0; i < num_agents; i++)
    {
        if (has_goal[i] && goal_locs[i] >= 0)
            h += DefaultPlanner::get_h(env, cfg[i], goal_locs[i]);
    }
    return h;
}

int LaCAM::edge_cost(const Config& a, const Config& b)
{
    int cost = 0;
    for (int i = 0; i < num_agents; i++)
        if (a[i] != b[i]) cost++;
    return cost;
}

std::vector<int> LaCAM::compute_order(const Config& cfg)
{
    std::vector<std::pair<int,int>> order;
    for (int i = 0; i < num_agents; i++)
    {
        int d = (has_goal[i] && goal_locs[i] >= 0)
            ? DefaultPlanner::get_h(env, cfg[i], goal_locs[i])
            : 0;
        order.push_back({-d, i});
    }
    std::sort(order.begin(), order.end());
    std::vector<int> result;
    for (auto& p : order) result.push_back(p.second);
    return result;
}

HNode* LaCAM::create_node(const Config& cfg, HNode* parent, int gg)
{
    int h = heuristic(cfg);
    std::vector<int> ori(num_agents, 0);
    if (parent) ori = parent->orientations;
    auto node = std::make_unique<HNode>(cfg, ori, parent, gg, h);
    node->order = compute_order(cfg);
    node->tree.push_back(std::make_unique<LNode>());
    auto* ptr = node.get();
    explored[cfg] = std::move(node);
    return ptr;
}

void LaCAM::reroot(const Config& current_config)
{
    auto it = explored.find(current_config);
    HNode* new_node;

    if (it != explored.end())
    {
        new_node = it->second.get();
        new_node->parent = nullptr;
    }
    else
    {
        new_node = create_node(current_config, nullptr,
            current_node ? current_node->g + 1 : 0);
    }
    open.clear();
    open.push_front(new_node);

    current_node = new_node;
}

void LaCAM::rewrite(HNode* from, HNode* to)
{
    from->add_neighbor(to);
    std::deque<HNode*> queue = {from};
    std::unordered_set<HNode*> visited = {from};

    while (!queue.empty())
    {
        auto* n = queue.front(); queue.pop_front();
        for (auto* nb : n->neighbors)
        {
            if (visited.count(nb)) continue;
            visited.insert(nb);
            int new_g = n->g + edge_cost(n->config, nb->config);
            if (new_g < nb->g)
            {
                nb->g = new_g;
                nb->f = new_g + nb->h;
                nb->parent = n;
                open.push_front(nb);
            }
            queue.push_back(nb);
        }
    }
}

void LaCAM::plan(int time_limit, std::vector<std::vector<Action>>& actions, int num_steps)
{
    actions.assign(num_agents, std::vector<Action>());

    // Update goals
    goal_locs.resize(num_agents, -1);
    has_goal.resize(num_agents, false);
    for (int i = 0; i < num_agents; i++) {
        if (!env->goal_locations[i].empty()) {
            goal_locs[i] = env->goal_locations[i].front().first;
            has_goal[i] = true;
        }
    }

    // Episode-start sync with actual system state
    open.clear();  // discard stale pointers from previous episode
    if (current_node == nullptr) {
        Config start_cfg(num_agents);
        std::vector<int> start_ori(num_agents);
        for (int i = 0; i < num_agents; i++) {
            start_cfg[i] = env->curr_states[i].location;
            start_ori[i] = env->curr_states[i].orientation;
        }
        current_node = create_node(start_cfg, nullptr, 0);
        current_node->orientations = start_ori;
    } else {
        // Create a fresh HNode from system state instead of modifying
        // current_node->config in-place (which corrupts the explored map
        // key and causes use-after-free crashes).
        Config start_cfg(num_agents);
        std::vector<int> start_ori(num_agents);
        for (int i = 0; i < num_agents; i++) {
            start_cfg[i] = env->curr_states[i].location;
            start_ori[i] = env->curr_states[i].orientation;
        }
        auto it = explored.find(start_cfg);
        if (it != explored.end()) {
            current_node = it->second.get();
        } else {
            current_node = create_node(start_cfg, nullptr, 0);
            current_node->orientations = start_ori;
        }
    }

    auto endtime = std::chrono::steady_clock::now() + std::chrono::milliseconds(time_limit);
    int per_step_limit = std::max(1, time_limit / std::max(1, num_steps));

    // Seed local guidance from previous solution (LLLG warm-start).
    // Reference: LLLG (SoCS-26) — shifts previous guidance by 1 step.
    if (!local_guide_valid || local_guide_paths.empty()) {
        build_local_guide(current_node->config, 10);
    } else {
        seed_local_guide_from_plan();
    }

    for (int step = 0; step < num_steps; step++) {
        if (std::chrono::steady_clock::now() >= endtime) {
            for (int i = 0; i < num_agents; i++) actions[i].push_back(Action::W);
            continue;
        }

        // Use DFS search to find the best next config
        Config q_to = get_next_config(per_step_limit);

        if (q_to.empty()) {
            for (int i = 0; i < num_agents; i++) actions[i].push_back(Action::W);
            continue;
        }

        // Use ePIBT's first_actions (with CR/CCR rotations) instead of
        // position-diff-based FW/W (which gets agents stuck at map edges)
        for (int i = 0; i < num_agents; i++) {
            actions[i].push_back(!last_generated_actions.empty() && i < (int)last_generated_actions.size()
                ? last_generated_actions[i] : Action::W);
        }

        // Per-step LNS: refine inherited ops for the next step.
        // Reference: EPIBT+LNS (AAAI-26) — runs after each step's EPIBT,
        // picks random agents, replans with boosted priority, accepts via SA.
        // Use a small per-step budget (10-50ms per iteration), not the full episode budget.
        int remaining_episode = (int)std::chrono::duration_cast<std::chrono::milliseconds>(
            endtime - std::chrono::steady_clock::now()).count() - 1;
        int remaining_steps = num_steps - step;
        int step_budget = std::max(5, std::min(50, remaining_episode / std::max(1, remaining_steps)));
        if (step_budget > 10 && step < num_steps - 1) {
            // Retrieve orientations from the HNode stored in explored
            auto it = explored.find(q_to);
            std::vector<int> node_oris(num_agents, 0);
            if (it != explored.end())
                node_oris = it->second->orientations;
            lns_per_step(step_budget, actions, q_to, node_oris);
        }

        // Reroot for next step
        reroot(q_to);
    }

    // LNS refinement with SA acceptance — uses remaining time budget.
    // Reference: EPIBT+LNS (AAAI-26), github.com/Straple/LORR24
    // The winning 2024 solver allocates ~950ms per 1s step to LNS refinement.
    int refine_budget = std::max(5, (int)std::chrono::duration_cast<std::chrono::milliseconds>(
        endtime - std::chrono::steady_clock::now()).count() - 3);
    if (refine_budget > 10 && current_node != nullptr) {
        goal_node = current_node;
        extract_solution();
        lns_refine(refine_budget);
    }

    // Clear explored to prevent dangling neighbor pointers.
    // Must happen AFTER LNS refinement since extract_solution walks parent pointers.
    if (explored.size() > 200 || current_node == nullptr) {
        explored.clear();
        open.clear();
    }

#ifdef __linux__
//    malloc_trim(0);  // disabled — can cause slow TCP
#endif
}

// ---- Solution extraction and LNS refinement ----

void LaCAM::extract_solution()
{
    solution.clear();
    if (goal_node == nullptr) return;
    HNode* cur = goal_node;
    std::unordered_set<HNode*> visited;
    while (cur != nullptr && !visited.count(cur) && solution.size() < 10000) {
        visited.insert(cur);
        solution.push_back(cur->config);
        cur = cur->parent;
    }
    std::reverse(solution.begin(), solution.end());
}

void LaCAM::lns_refine(int time_limit)
{
    auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(time_limit);
    if ((int)solution.size() < 2) return;

    int T = (int)solution.size();
    std::vector<std::vector<int>> paths(num_agents, std::vector<int>(T));
    for (int t = 0; t < T; t++)
        for (int i = 0; i < num_agents; i++)
            paths[i][t] = solution[t][i];

    // Precompute obstacle table per timestep (fast O(1) collision check)
    // blocked[t] = set of locations occupied at timestep t
    std::vector<std::unordered_set<int>> blocked(T + 1);
    for (int t = 0; t < T; t++)
        for (int i = 0; i < num_agents; i++)
            blocked[t].insert(paths[i][t]);

    // LNS loop — run until deadline (anytime).
    // Reference: EPIBT+LNS (AAAI-26) and MAPF-LNS2 (AAAI-22)
    // github.com/Straple/LORR24 uses unlimited iterations until time budget exhausted.
    std::unordered_set<int> prev_neighborhood;  // track last neighborhood for diversity
    int iter = 0;
    while (std::chrono::steady_clock::now() < deadline) {
        iter++;

        std::vector<int> agents(num_agents);
        for (int i = 0; i < num_agents; i++) agents[i] = i;
        std::shuffle(agents.begin(), agents.end(), rng);

        int nsize = std::max(1, num_agents / 7);  // ~15% neighborhood
        std::unordered_set<int> neighborhood;
        for (int k = 0; k < nsize && k < (int)agents.size(); k++)
            neighborhood.insert(agents[k]);

        // Skip if this neighborhood is too similar to previous iteration (diversity)
        if (iter > 1) {
            int overlap = 0;
            for (int a : neighborhood)
                if (prev_neighborhood.count(a)) overlap++;
            if (overlap > nsize / 2) continue;  // too similar, reshuffle
        }
        prev_neighborhood = neighborhood;

        bool improved = false;
        for (int a : neighborhood) {
            if (std::chrono::steady_clock::now() >= deadline) break;
            if (!has_goal[a] || goal_locs[a] < 0) continue;

            int start = solution[0][a];
            int goal = goal_locs[a];
            int lns_goal = goal;

            struct AStarNode {
                int loc, g, goal;
                SharedEnvironment* _env;
                bool operator>(const AStarNode& o) const {
                    return (g + DefaultPlanner::get_h(_env, loc, goal)) >
                           (o.g + DefaultPlanner::get_h(_env, o.loc, goal));
                }
            };

            std::priority_queue<AStarNode, std::vector<AStarNode>,
                std::greater<AStarNode>> pq;
            std::unordered_map<int, int> parent;
            std::unordered_map<int, int> g_cost;
            pq.push({start, 0, lns_goal, env});
            parent[start] = -1;
            g_cost[start] = 0;
            bool found = false;
            int expansions = 0;
            const int MAX_EXPANSIONS = 1000;

            while (!pq.empty() && !found && expansions < MAX_EXPANSIONS) {
                if (std::chrono::steady_clock::now() >= deadline) break;
                auto n = pq.top(); pq.pop();
                expansions++;
                if (n.loc == goal) { found = true; break; }
                if (g_cost[n.loc] < n.g) continue;

                std::vector<int> nb;
                get_neighbors(env, n.loc, nb);
                nb.push_back(n.loc);

                for (int u : nb) {
                    // O(1) collision check via precomputed blocked table
                    if (n.g + 1 < (int)blocked.size() && blocked[n.g + 1].count(u))
                        continue;
                    // Swap collision
                    if (n.g + 1 < (int)blocked.size() &&
                        blocked[n.g].count(u) &&
                        blocked[n.g + 1].count(n.loc))
                        continue;

                    int ng = n.g + 1;
                    if (!g_cost.count(u) || ng < g_cost[u]) {
                        g_cost[u] = ng; parent[u] = n.loc;
                        pq.push({u, ng, lns_goal, env});
                    }
                }
            }

            if (found) {
                std::vector<int> new_path;
                int cur = goal;
                while (cur != -1) {
                    new_path.push_back(cur);
                    cur = parent[cur];
                }
                std::reverse(new_path.begin(), new_path.end());
                // SA acceptance: always accept shorter paths, sometimes accept
                // equal or slightly longer paths to escape local minima.
                // Reference: EPIBT+LNS (AAAI-26) — exponential cooling from T=0.5.
                int old_len = (int)paths[a].size();
                int new_len = (int)new_path.size();
                static float temp = 0.5f;  // start temperature
                if (iter == 1) temp = 0.5f;
                temp = std::max(0.001f, temp * 0.999f);  // exponential decay
                float accept_prob = (new_len <= old_len) ? 1.0f
                    : std::exp(-(float)(new_len - old_len) / std::max(1, old_len) / temp);
                if (new_len <= old_len ||
                    std::uniform_real_distribution<float>(0, 1)(rng) < accept_prob) {
                    // Remove old path from blocked, add new path
                    for (int t = 0; t < T; t++)
                        blocked[t].erase(paths[a][t]);
                    paths[a] = new_path;
                    while ((int)paths[a].size() < T)
                        paths[a].push_back(goal);
                    for (int t = 0; t < (int)paths[a].size() && t < (int)blocked.size(); t++)
                        blocked[t].insert(paths[a][t]);
                    improved = true;
                }
            }
        }
        if (!improved) break;
    }

    // Reconstruct solution from improved paths
    std::vector<Config> new_sol(T);
    for (int t = 0; t < T; t++) {
        new_sol[t].resize(num_agents);
        for (int i = 0; i < num_agents; i++)
            new_sol[t][i] = (t < (int)paths[i].size()) ? paths[i][t] : paths[i].back();
    }
    if (new_sol.size() < solution.size())
        solution = new_sol;
}

// ---- Per-step LNS (EPIBT-driven, runs during the step loop) ----
// Reference: EPIBT+LNS (AAAI-26), github.com/Straple/LORR24
// After each step's config is generated, picks a random agent,
// reruns EPIBT with that agent at highest priority, and keeps
// the better result.
void LaCAM::lns_per_step(int time_limit_ms,
    std::vector<std::vector<Action>>& actions,
    const Config& q_from, const std::vector<int>& q_from_oris)
{
    auto deadline = std::chrono::steady_clock::now()
        + std::chrono::milliseconds(time_limit_ms);

    // Save current inherited ops to restore if we reject
    auto saved_inherited = prev_inherited_ops;
    auto saved_actions = last_generated_actions;

    // LNS loop until deadline
    int iter = 0;
    while (std::chrono::steady_clock::now() < deadline) {
        iter++;

        // Pick random agent
        int lns_id = std::uniform_int_distribution<int>(0, num_agents - 1)(rng);
        if (!has_goal[lns_id] || goal_locs[lns_id] < 0) continue;

        // Evaluate current state: sum of distances to goal
        auto eval_state = [&](const std::vector<Action>& test_acts) -> int64_t {
            int64_t total = 0;
            for (int i = 0; i < num_agents; i++) {
                if (!has_goal[i] || goal_locs[i] < 0) continue;
                if (i < (int)test_acts.size() && test_acts[i] == Action::FW && q_from[i] >= 0) {
                    int moves[4] = {1, env->cols, -1, -env->cols};
                    int next_loc = q_from[i] + moves[q_from_oris[i]];
                    total += DefaultPlanner::get_h(env, next_loc, goal_locs[i]);
                } else {
                    total += DefaultPlanner::get_h(env, q_from[i], goal_locs[i]);
                }
            }
            return total;
        };

        int64_t old_cost = eval_state(last_generated_actions);

        // Re-run EPIBT with lns_id at highest priority
        Config trial_next(num_agents);
        std::vector<int> trial_oris(num_agents);
        std::vector<Action> trial_actions(num_agents);
        std::vector<std::vector<Action>> trial_inherited;

        epibt_single_step_config(q_from, q_from_oris,
            trial_next, trial_oris, trial_actions,
            saved_inherited, trial_inherited,
            env, goal_locs, has_goal, lns_id);

        int64_t new_cost = eval_state(trial_actions);

        // SA acceptance
        float temp = std::max(0.001f, 0.5f * std::pow(0.995f, (float)iter));
        float accept_prob = (new_cost <= old_cost) ? 1.0f
            : std::exp(-(float)(new_cost - old_cost) / std::max(1.0f, (float)old_cost) / temp);

        if (new_cost <= old_cost ||
            std::uniform_real_distribution<float>(0, 1)(rng) < accept_prob) {
            // Accept: update inherited ops and store trial actions
            saved_inherited = trial_inherited;
            saved_actions = trial_actions;
        }
    }

    // Apply the best found solution
    prev_inherited_ops = saved_inherited;
    last_generated_actions = saved_actions;
}

// ---- Local guidance (LLLG-style) ----

void LaCAM::build_local_guide(const Config& q_from, int time_limit)
{
    auto deadline = std::chrono::steady_clock::now()
        + std::chrono::milliseconds(time_limit);
    const int WINDOW = 10;

    local_guide_paths.assign(num_agents, std::vector<int>(WINDOW, -1));

    // Collision-aware greedy guidance with a single pass.
    // The collision table tracks how many paths use each cell per step,
    // guiding agents away from congested areas (LLLG-style).
    std::vector<std::unordered_map<int,int>> col_table(WINDOW + 1);

    std::vector<int> agent_order(num_agents);
    std::iota(agent_order.begin(), agent_order.end(), 0);
    std::shuffle(agent_order.begin(), agent_order.end(), rng);

    for (int _i = 0; _i < num_agents; _i++) {
        if (std::chrono::steady_clock::now() >= deadline) break;
        int i = agent_order[_i];
        if (!has_goal[i] || goal_locs[i] < 0) continue;

        int cur = q_from[i];
        int goal = goal_locs[i];

        for (int t = 0; t < WINDOW; t++) {
            if (std::chrono::steady_clock::now() >= deadline) break;

            std::vector<int> nb;
            get_neighbors(env, cur, nb);
            nb.push_back(cur);

            int best = cur;
            int best_h = DefaultPlanner::get_h(env, cur, goal);
            int best_coll = INT_MAX;

            for (int u : nb) {
                int coll = col_table[t+1].count(u) ? col_table[t+1][u] : 0;
                if (coll > best_coll) continue;
                int h = DefaultPlanner::get_h(env, u, goal);
                if (coll < best_coll || h < best_h || (h == best_h && u != cur)) {
                    best_coll = coll;
                    best_h = h;
                    best = u;
                }
            }

            local_guide_paths[i][t] = best;
            col_table[t+1][best]++;
            cur = best;
            if (cur == goal) break;
        }
    }

    // Save for seeding on next call
    prev_local_guide_paths = local_guide_paths;
    local_guide_valid = true;
}

void LaCAM::seed_local_guide_from_plan()
{
    if (solution.size() < 2) return;
    const int WINDOW = 10;
    local_guide_paths.assign(num_agents, std::vector<int>(WINDOW, -1));
    for (int i = 0; i < num_agents; i++)
        for (int t = 0; t < WINDOW && t + 1 < (int)solution.size(); t++)
            local_guide_paths[i][t] = solution[t + 1][i];
    local_guide_valid = true;
}

}
