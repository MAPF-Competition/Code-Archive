// LaCAM implementation. See lacam.h for the algorithm overview.
//
// Session 2: depth-K windowed search with proper DFS, explored-set
// deduplication, and per-node constraint stack for backtracking. Built on
// the session-1 foundation: same constraint_aware_pibt, same score_config,
// same precommit handling.
//
// At each lacam_step call we run a DFS over joint configurations of depth
// up to LACAM_MAX_DEPTH. Each node holds:
//   - the joint configuration at that depth
//   - the cumulative cost from root (sum of step scores)
//   - a stack of alternative constraint sets to try (lazy generation)
//
// When we expand a node N we pop the next constraint set, call
// constraint_aware_pibt from N's config with that constraint, and create a
// child node if the resulting config is new. Before creating the child we
// also push the next alternative constraint set onto N's stack, so when we
// eventually backtrack we'll try a different perturbation.
//
// The first move of the best K-step path found within the time budget is
// what we commit. Multi-step plan replay across inner-rollout ticks is a
// possible future optimization but not needed for the gain.

#include "lacam.h"

#include <algorithm>
#include <chrono>
#include <climits>
#include <cstdint>
#include <unordered_map>
#include <utility>
#include <vector>

#include "pibt.h"
#include "utils.h"

namespace DefaultPlanner {

namespace {

struct Constraint {
    int agent_id;
    int forced_loc;
};

// Custom hash for vector<int> joint configurations.
struct ConfigHash {
    std::size_t operator()(const std::vector<int>& v) const noexcept {
        std::size_t h = 0x9e3779b97f4a7c15ULL ^ v.size();
        for (int x : v) {
            h ^= static_cast<std::size_t>(x) + 0x9e3779b9 + (h << 6) + (h >> 2);
        }
        return h;
    }
};

struct LacamNode {
    std::vector<int> config;
    int parent_id;
    int depth;
    long long cumulative_cost;
    // Stack of alternative constraint sets to try at this node, lazily
    // generated as the search expands.
    std::vector<std::vector<Constraint>> alt_constraints;
};

LacamStats g_stats;

// Scratch buffers — reused across calls.
std::vector<int> g_baseline_locs;
std::vector<int> g_best_first_step;
std::vector<int> g_agent_order;
std::vector<int> g_precommit_locs;

// Cap on how many alternative constraint sets we lazily generate per node.
// At depth 0 we want breadth (matches session-1's per-agent enumeration);
// at deeper levels we tighten so the search doesn't combinatorially explode.
static constexpr int LACAM_ALTS_AT_ROOT  = 200;
static constexpr int LACAM_ALTS_AT_DEPTH = 4;

bool constraint_aware_pibt(
    SharedEnvironment* env,
    std::vector<State>& sim_states,
    std::vector<State>& next_states,
    std::vector<int>& prev_decision,
    std::vector<int>& decision,
    std::vector<bool>& occupied,
    TrajLNS& lns,
    const std::vector<double>& local_priority,
    const std::vector<int>& precommit_locs,
    const std::vector<Constraint>& constraints,
    std::vector<int>& out_locs)
{
    const int n = env->num_of_agents;

    std::fill(occupied.begin(), occupied.end(), false);
    for (int i = 0; i < n; ++i) {
        if (precommit_locs[i] < 0) next_states[i] = State();
    }

    for (const Constraint& c : constraints) {
        if (c.forced_loc < 0) continue;
        if (precommit_locs[c.agent_id] >= 0) continue;
        if (decision[c.forced_loc] != -1) {
            // Roll back what we placed from this constraint set.
            for (const Constraint& cc : constraints) {
                if (cc.forced_loc < 0) continue;
                if (precommit_locs[cc.agent_id] >= 0) continue;
                if (next_states[cc.agent_id].location == cc.forced_loc) {
                    decision[cc.forced_loc] = -1;
                    next_states[cc.agent_id] = State();
                }
            }
            return false;
        }
        decision[c.forced_loc] = c.agent_id;
        next_states[c.agent_id] = State(c.forced_loc, -1, -1);
    }

    g_agent_order.resize(n);
    for (int i = 0; i < n; ++i) g_agent_order[i] = i;
    std::sort(g_agent_order.begin(), g_agent_order.end(),
              [&](int a, int b) { return local_priority[a] > local_priority[b]; });

    for (int id : g_agent_order) {
        if (next_states[id].location != -1) continue;
        assert(sim_states[id].location >= 0 &&
               sim_states[id].location < (int)env->map.size());
        causalPIBT(id, -1, sim_states, next_states,
                   prev_decision, decision, occupied, lns);
    }

    for (int i = 0; i < n; ++i) {
        out_locs[i] = (next_states[i].location >= 0)
                      ? next_states[i].location
                      : sim_states[i].location;
    }

    // Clean up non-precommit reservations. Pre-commit reservations stay
    // live so other constraint_aware_pibt calls in the same search see
    // the obstacle.
    for (int i = 0; i < n; ++i) {
        if (precommit_locs[i] >= 0) continue;
        int c = next_states[i].location;
        if (c >= 0 && decision[c] == i) decision[c] = -1;
        next_states[i] = State();
    }
    return true;
}

long long score_config(const std::vector<int>& locs, TrajLNS& lns) {
    long long s = 0;
    for (int i = 0; i < (int)locs.size(); ++i) {
        s += get_gp_h(lns, i, locs[i]);
    }
    return s;
}

// Step-progress score for depth-K LaCAM. The lesson from Holographic PIBT
// Stage 1 (commit cd84ca1) was that sum-of-h alone misses the lifelong-MAPF
// throughput objective: it rewards short-term agent proximity to goals
// regardless of whether downstream gridlock results. Progress-count primary
// (agents whose h decreased going from PARENT to CHILD config), sum-of-h
// secondary, captures throughput directly. We minimize this score so a
// negative weight on progress beats any plausible sum-of-h.
long long score_step_progress(const std::vector<int>& child_locs,
                              const std::vector<int>& parent_locs,
                              TrajLNS& lns) {
    long long progress = 0;
    long long sum_h    = 0;
    for (int i = 0; i < (int)child_locs.size(); ++i) {
        int h_child  = get_gp_h(lns, i, child_locs[i]);
        int h_parent = get_gp_h(lns, i, parent_locs[i]);
        if (h_child < h_parent) progress++;
        sum_h += h_child;
    }
    return -progress * 1000000000LL + sum_h;
}

// Build an alternative constraint set that extends `base` by forcing one
// additional agent to wait at `cur_config[agent]`. Returns the new set, or
// empty if the agent is already constrained or already waiting.
std::vector<Constraint> extend_with_wait(
    const std::vector<Constraint>& base,
    const std::vector<int>& cur_config,
    int agent)
{
    for (const Constraint& c : base) {
        if (c.agent_id == agent) return {};  // already constrained
    }
    std::vector<Constraint> out = base;
    out.push_back({agent, cur_config[agent]});
    return out;
}

// Push up to LACAM_ALTS_PER_NODE alternative constraint sets onto node N's
// stack. Each alternative extends the just-applied constraint set by
// forcing one moving agent to wait, picking from highest priority down.
//
// We process moving agents in *ascending* priority (lowest first) and push
// them, so that the stack pops them in *descending* priority (highest
// first) — that's the priority order we want to explore.
void generate_alternatives(
    LacamNode& N,
    const std::vector<Constraint>& applied,
    const std::vector<int>& child_config,
    const std::vector<int>& precommit_locs)
{
    std::vector<std::pair<double, int>> movers;  // (priority, agent)
    movers.reserve(g_agent_order.size());
    for (int agent : g_agent_order) {
        if (precommit_locs[agent] >= 0) continue;
        if (child_config[agent] == N.config[agent]) continue;
        movers.push_back({0.0, agent});  // priority set by g_agent_order order
    }
    // g_agent_order is descending priority; iterate it backward to push
    // lowest priority first.
    const int cap = (N.depth == 0) ? LACAM_ALTS_AT_ROOT : LACAM_ALTS_AT_DEPTH;
    int pushed = 0;
    for (auto it = movers.rbegin(); it != movers.rend() && pushed < cap; ++it) {
        int agent = it->second;
        auto alt = extend_with_wait(applied, N.config, agent);
        if (alt.empty()) continue;
        N.alt_constraints.push_back(std::move(alt));
        pushed++;
    }
}

// Run depth-K LaCAM DFS starting from root_locs. Returns true if at least
// one leaf at LACAM_MAX_DEPTH was found, in which case best_first_step is
// the depth-1 configuration on the lowest-cost path.
bool lacam_search_depthk(
    SharedEnvironment* env,
    std::vector<State>& prev_states_for_ori,
    std::vector<State>& next_states,
    std::vector<int>& prev_decision,
    std::vector<int>& decision,
    std::vector<bool>& occupied,
    TrajLNS& lns,
    const std::vector<double>& local_priority,
    const std::vector<int>& precommit_locs,
    const std::vector<int>& root_locs,
    int max_depth,
    int max_nodes,
    std::chrono::steady_clock::time_point deadline,
    std::vector<int>& best_first_step)
{
    const int n = env->num_of_agents;

    std::vector<LacamNode> nodes;
    nodes.reserve(max_nodes);
    std::unordered_map<std::vector<int>, int, ConfigHash> explored;
    explored.reserve(max_nodes);
    std::vector<int> dfs_stack;
    dfs_stack.reserve(max_nodes);

    nodes.push_back({root_locs, -1, 0, 0, {{}}});  // start with empty constraint set
    explored[root_locs] = 0;
    dfs_stack.push_back(0);

    int best_leaf = -1;
    long long best_cost = LLONG_MAX;

    std::vector<State> sim_states(n);
    std::vector<int> child_locs(n);

    g_agent_order.resize(n);
    for (int i = 0; i < n; ++i) g_agent_order[i] = i;
    std::sort(g_agent_order.begin(), g_agent_order.end(),
              [&](int a, int b) { return local_priority[a] > local_priority[b]; });

    while (!dfs_stack.empty()
           && (int)nodes.size() < max_nodes
           && std::chrono::steady_clock::now() < deadline) {
        int N_id = dfs_stack.back();

        // Terminal: record if best.
        if (nodes[N_id].depth >= max_depth) {
            if (nodes[N_id].cumulative_cost < best_cost) {
                best_cost = nodes[N_id].cumulative_cost;
                best_leaf = N_id;
            }
            dfs_stack.pop_back();
            continue;
        }

        // Exhausted alternatives? Backtrack.
        if (nodes[N_id].alt_constraints.empty()) {
            dfs_stack.pop_back();
            continue;
        }

        std::vector<Constraint> applied = std::move(nodes[N_id].alt_constraints.back());
        nodes[N_id].alt_constraints.pop_back();

        // Configure sim_states to N's joint configuration. Orientations are
        // approximated by the root's prev_states orientation (only used by
        // PIBT for tie-breaking, not for correctness).
        // Note: State ctor is (location, timestep, orientation) — easy to
        // swap by accident.
        for (int i = 0; i < n; ++i) {
            sim_states[i] = State(nodes[N_id].config[i],
                                  /*timestep=*/0,
                                  /*orientation=*/prev_states_for_ori[i].orientation);
        }

        bool ok = constraint_aware_pibt(env, sim_states, next_states,
                                        prev_decision, decision, occupied,
                                        lns, local_priority,
                                        precommit_locs, applied, child_locs);
        g_stats.nodes_expanded++;
        g_stats.constraint_pops++;
        if (!ok) continue;
        g_stats.configs_visited++;

        // Generate next-priority alternatives for N before we may push
        // child onto the stack. Lazy enumeration spreads the work over
        // expansions instead of doing it all up front.
        generate_alternatives(nodes[N_id], applied, child_locs, precommit_locs);

        auto it = explored.find(child_locs);
        if (it != explored.end()) continue;  // already discovered at this/lower depth

        // Progress-count scoring against parent config — the HOLO Stage 1 lesson.
        long long step_cost = score_step_progress(child_locs, nodes[N_id].config, lns);
        long long child_cost = nodes[N_id].cumulative_cost + step_cost;

        // Pruning: if this branch already costs more than the best leaf,
        // there is no point exploring further (cost only grows).
        if (best_leaf != -1 && child_cost >= best_cost) continue;

        int child_id = (int)nodes.size();
        nodes.push_back({child_locs, N_id, nodes[N_id].depth + 1,
                         child_cost, {{}}});  // child starts with empty constraints
        explored[nodes[child_id].config] = child_id;
        dfs_stack.push_back(child_id);
    }

    if (best_leaf == -1) {
        // Time/node budget exhausted before any leaf reached max_depth.
        // Use the best DEPTH-1 child we have explored.
        long long best_d1 = LLONG_MAX;
        int best_d1_id = -1;
        for (int i = 0; i < (int)nodes.size(); ++i) {
            if (nodes[i].depth == 1 && nodes[i].cumulative_cost < best_d1) {
                best_d1 = nodes[i].cumulative_cost;
                best_d1_id = i;
            }
        }
        if (best_d1_id == -1) return false;
        best_first_step = nodes[best_d1_id].config;
        return true;
    }

    // Walk up from the best leaf to depth 1.
    int cur = best_leaf;
    while (nodes[cur].depth > 1) {
        cur = nodes[cur].parent_id;
    }
    best_first_step = nodes[cur].config;
    return true;
}

}  // anonymous namespace

bool lacam_episode_search(
    SharedEnvironment* env,
    std::vector<State>& start_states,
    std::vector<State>& next_states,
    std::vector<int>& prev_decision,
    std::vector<int>& decision,
    std::vector<bool>& occupied,
    TrajLNS& lns,
    std::vector<double>& local_priority,
    int target_depth,
    int max_nodes,
    int time_budget_ms,
    std::vector<std::vector<int>>& joint_plan)
{
    const int n = env->num_of_agents;
    const auto t_end = std::chrono::steady_clock::now()
                       + std::chrono::milliseconds(time_budget_ms);

    // No pre-commits at the outer episode level — refresh_multistep_step_state
    // hasn't run yet. Pre-commits only matter inside the inner-tick rollout.
    std::vector<int> precommit_locs(n, -1);

    // Root config = current locations (start_states).
    std::vector<int> root_locs(n);
    for (int i = 0; i < n; ++i) root_locs[i] = start_states[i].location;

    // Run a depth-K DFS rooted at root_locs. We keep the full nodes vector so
    // we can walk back from the best leaf to root and extract the full path.
    std::vector<LacamNode> nodes;
    nodes.reserve(max_nodes);
    std::unordered_map<std::vector<int>, int, ConfigHash> explored;
    explored.reserve(max_nodes);
    std::vector<int> dfs_stack;
    dfs_stack.reserve(max_nodes);

    nodes.push_back({root_locs, -1, 0, 0, {{}}});
    explored[root_locs] = 0;
    dfs_stack.push_back(0);

    int best_leaf = -1;
    long long best_cost = LLONG_MAX;

    std::vector<State> sim_states(n);
    std::vector<int> child_locs(n);

    g_agent_order.resize(n);
    for (int i = 0; i < n; ++i) g_agent_order[i] = i;
    std::sort(g_agent_order.begin(), g_agent_order.end(),
              [&](int a, int b) { return local_priority[a] > local_priority[b]; });

    while (!dfs_stack.empty()
           && (int)nodes.size() < max_nodes
           && std::chrono::steady_clock::now() < t_end) {
        int N_id = dfs_stack.back();

        if (nodes[N_id].depth >= target_depth) {
            if (nodes[N_id].cumulative_cost < best_cost) {
                best_cost = nodes[N_id].cumulative_cost;
                best_leaf = N_id;
            }
            dfs_stack.pop_back();
            continue;
        }

        if (nodes[N_id].alt_constraints.empty()) {
            dfs_stack.pop_back();
            continue;
        }

        std::vector<Constraint> applied =
            std::move(nodes[N_id].alt_constraints.back());
        nodes[N_id].alt_constraints.pop_back();

        for (int i = 0; i < n; ++i) {
            sim_states[i] = State(nodes[N_id].config[i],
                                  /*timestep=*/0,
                                  /*orientation=*/start_states[i].orientation);
        }

        bool ok = constraint_aware_pibt(env, sim_states, next_states,
                                        prev_decision, decision, occupied,
                                        lns, local_priority,
                                        precommit_locs, applied, child_locs);
        g_stats.nodes_expanded++;
        g_stats.constraint_pops++;
        if (!ok) continue;
        g_stats.configs_visited++;

        generate_alternatives(nodes[N_id], applied, child_locs, precommit_locs);

        auto it = explored.find(child_locs);
        if (it != explored.end()) continue;

        long long step_cost = score_step_progress(child_locs, nodes[N_id].config, lns);
        long long child_cost = nodes[N_id].cumulative_cost + step_cost;

        if (best_leaf != -1 && child_cost >= best_cost) continue;

        int child_id = (int)nodes.size();
        nodes.push_back({child_locs, N_id, nodes[N_id].depth + 1,
                         child_cost, {{}}});
        explored[nodes[child_id].config] = child_id;
        dfs_stack.push_back(child_id);
    }

    // Pick a leaf. Prefer deepest-and-cheapest, fall back to any depth-1 child.
    if (best_leaf == -1) {
        long long best_d1 = LLONG_MAX;
        int best_d1_id = -1;
        for (int i = 0; i < (int)nodes.size(); ++i) {
            if (nodes[i].depth >= 1 && nodes[i].cumulative_cost < best_d1) {
                best_d1 = nodes[i].cumulative_cost;
                best_d1_id = i;
            }
        }
        if (best_d1_id == -1) return false;
        best_leaf = best_d1_id;
    }

    // Walk up from best leaf to root, building the path in depth order.
    std::vector<int> path_ids;
    for (int cur = best_leaf; cur != -1; cur = nodes[cur].parent_id) {
        path_ids.push_back(cur);
    }
    std::reverse(path_ids.begin(), path_ids.end());

    joint_plan.clear();
    joint_plan.reserve(path_ids.size());
    for (int id : path_ids) {
        joint_plan.push_back(nodes[id].config);
    }
    return true;
}

void lacam_initialize(SharedEnvironment* env) {
    const int n = env->num_of_agents;
    g_baseline_locs.assign(n, -1);
    g_best_first_step.assign(n, -1);
    g_agent_order.assign(n, 0);
    g_precommit_locs.assign(n, -1);
    g_stats = LacamStats{};
}

void lacam_step(
    SharedEnvironment* env,
    std::vector<State>& prev_states,
    std::vector<State>& next_states,
    std::vector<int>& prev_decision,
    std::vector<int>& decision,
    std::vector<bool>& occupied,
    TrajLNS& lns,
    std::vector<double>& local_priority,
    std::vector<Action>& one_step_actions,
    int time_budget_ms)
{
    const int n = env->num_of_agents;
    const auto t_start = std::chrono::steady_clock::now();
    const auto t_end   = t_start + std::chrono::milliseconds(time_budget_ms);

    // Capture pre-commitments from refresh_multistep_step_state.
    g_precommit_locs.assign(n, -1);
    for (int i = 0; i < n; ++i) {
        if (next_states[i].location != -1) {
            g_precommit_locs[i] = next_states[i].location;
        }
    }

    // Root config: precommit agents at their target cell (treated as
    // already arrived for search purposes), others at current location.
    std::vector<int> root_locs(n);
    for (int i = 0; i < n; ++i) {
        root_locs[i] = (g_precommit_locs[i] >= 0)
                       ? g_precommit_locs[i]
                       : prev_states[i].location;
    }

    // Run depth-K search.
    g_best_first_step = root_locs;  // fallback: no movement
    bool found = lacam_search_depthk(env, prev_states, next_states,
                                     prev_decision, decision, occupied,
                                     lns, local_priority, g_precommit_locs,
                                     root_locs, LACAM_MAX_DEPTH,
                                     LACAM_MAX_NODES, t_end,
                                     g_best_first_step);

    // Emit actions and stamp next_states.
    one_step_actions.assign(n, Action::W);
    for (int i = 0; i < n; ++i) {
        int target;
        if (g_precommit_locs[i] >= 0) {
            target = g_precommit_locs[i];
        } else {
            target = found ? g_best_first_step[i] : prev_states[i].location;
        }

        if (g_precommit_locs[i] < 0) {
            decision[target] = i;
        }

        Action a = getAction(prev_states[i], target, env);
        one_step_actions[i] = a;
        int ori = prev_states[i].orientation;
        if (a == Action::CR)       ori = (ori + 1) % 4;
        else if (a == Action::CCR) ori = (ori + 3) % 4;
        next_states[i] = State(target, -1, ori);
    }

    // Clear our decision[] reservations.
    for (int i = 0; i < n; ++i) {
        int c = next_states[i].location;
        if (c >= 0 && decision[c] == i) decision[c] = -1;
    }
}

LacamStats lacam_last_stats() { return g_stats; }

}  // namespace DefaultPlanner
