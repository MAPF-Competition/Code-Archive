// True LaCAM* — Phase 2 redux. Faithful port of Okumura's reference C++
// implementation (https://github.com/Kei18/lacam), adapted for LoRR's
// lifelong MAPF with oriented agents.
//
// Critical design insights from reading the reference (which my earlier
// Phase 2 attempts failed to recognise):
//
//   1. The Config is JUST LOCATIONS. The reference is undirected MAPF; no
//      orientation in the search state. For LoRR I keep this — orientation
//      only matters at action emission time (where the kit's getAction()
//      already converts (prev_state, target_loc) to FW/CR/CCR/W correctly).
//
//   2. The Constraint is a TARGET LOCATION constraint (agent_i → loc_v),
//      NOT a forced action. This sidesteps every action-vs-target tangle
//      I hit in Phase 2 attempt 1.
//
//   3. The LowLevel is a per-HighNode queue of Constraint*. Lazily
//      extended: when we pop M from the queue, if M->depth < N we push
//      one new Constraint per neighbour of agent[order[M->depth]] to the
//      same queue. The queue thus enumerates all (agent, location) pairs
//      systematically.
//
//   4. PIBT in the reference uses 5 candidates per agent (4 neighbours +
//      self), sorted by D.get(i,v) + tie_breaker. Returns false if no
//      candidate works (caller retries with different constraint set).
//
//   5. Rotation timing in LoRR is handled by the outer rollout's
//      decided[] mechanism, NOT in the search. The search just produces
//      a location trajectory; the inner rollout reserves the target via
//      next_states[i].location and the agent rotates over multiple ticks.
//
// Phase 2 redux scope (this session): the foundational port — Constraint,
// HighNode, funcPIBT, get_new_config. Validated at depth-1 against
// baseline PIBT (must be parity). Multi-step depth-K + episode replay are
// the next session.

#include "lacam_true.h"

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <queue>
#include <unordered_map>
#include <vector>

#include "pibt.h"
#include "utils.h"
#include "lanes.h"

namespace DefaultPlanner {
namespace lacam_true {

// Runtime-tunable parameters (session 28). Override via env vars
// LT_MAX_DEPTH and LT_MAX_NODES read in initialize().
int LT_MAX_DEPTH = 2;
int LT_MAX_NODES = 64;

namespace {

// Constraint = partial assignment of agents to forced target locations.
// Lazily-shared via a parent pointer; constructor copies parent's vectors
// and appends one element. This matches the reference's design.
struct Constraint {
    std::vector<int> who;     // agent IDs constrained
    std::vector<int> where;   // their forced target locations
    int depth;
    Constraint() : depth(0) {}
    Constraint(const Constraint* parent, int i, int v)
        : who(parent->who), where(parent->where), depth(parent->depth + 1) {
        who.push_back(i);
        where.push_back(v);
    }
};

// Per-high-level-node state. The search_tree queue is the LowLevel.
// Priorities are computed from local_priority at construction; not as
// sophisticated as the reference's dynamic per-node priorities (which
// require knowing distance-to-goal — fine for one-shot MAPF, but the
// "goal" in lifelong is the next task). For now we use the kit's
// local_priority directly.
struct HighNode {
    std::vector<int> C;                       // joint location config
    int parent_id;                            // -1 = root
    int depth;                                // depth from root
    long long cum_cost;                       // for ranking leaves later
    std::vector<int> order;                   // agent IDs sorted by priority
    std::queue<Constraint*> search_tree;      // LowLevel pending constraints
    HighNode() : parent_id(-1), depth(0), cum_cost(0) {}
};

// Module scratch buffers, reused across calls.
std::vector<int>  g_v_next;          // [agent] = next location (-1 = unplanned)
std::vector<int>  g_occupied_now;    // [loc] = agent currently there (prev_decision)
std::vector<int>  g_occupied_next;   // [loc] = agent reserving for next tick
std::vector<int>  g_agent_order;
std::vector<char> g_in_recursion;
// Side channel: each agent's orientation at this PIBT call (set once per
// step() before any funcPIBT call). Used for the forward-direction
// tie-break — depth-1 only; deeper depths need orientation tracking in
// the search state itself, which is Phase 4 work.
std::vector<int>  g_agent_ori;

// Episode-mode cache. The multi-step search runs ONCE per outer planning
// episode and the K-step plan is replayed across inner ticks. New
// episodes detected via env->curr_timestep continuity: same episode has
// curr_timestep incrementing by 1 between step() calls; a non-+1 jump
// (or first call) means new episode → re-search.
std::vector<std::vector<int>> g_cached_plan;   // [depth][agent] = loc
std::vector<int>              g_agent_plan_depth; // [agent] = current plan depth reached
int                           g_last_call_ts = INT_MIN;

inline int forward_loc_from(int loc, int ori, const SharedEnvironment* env) {
    switch (ori) {
        case 0: return loc + 1;
        case 1: return loc + env->cols;
        case 2: return loc - 1;
        case 3: return loc - env->cols;
        default: return loc;
    }
}

// funcPIBT — reference port. Picks a next location for agent `ai` from
// 5 candidates (4 neighbours + self), respecting reservations and
// recursing into displaced agents. Returns false if no candidate works
// and the agent falls back to staying.
bool funcPIBT(int ai, int higher_id, const std::vector<int>& C_now,
              std::vector<bool>& occupied,
              TrajLNS& lns, SharedEnvironment* env)
{
    g_in_recursion[ai] = 1;
    const int v_now = C_now[ai];

    // Chain head marks its own location as occupied — cyclic prevention.
    // Mirrors the kit's causalPIBT for MAPF-T behavior. Without this,
    // multi-agent cycles cascade through dense maps (iron-10000 regressed
    // -36% before this fix).
    if (higher_id == -1) occupied[v_now] = true;

    // Build the 5-candidate list: 4 neighbours of v_now + v_now itself.
    int neighbors[4];
    getNeighborLocs(&lns.neighbors, neighbors, v_now);

    // Filter out invalid neighbours (-1 from the kit's helper means wall
    // or off-grid).
    // FW direction tie-break — prefer the neighbour in the agent's
    // current orientation (matches the kit's PIBT). Only valid at depth
    // 1 since orientations aren't tracked in the search state.
    const int fw_loc = forward_loc_from(v_now, g_agent_ori[ai], env);

    // Session 6 finding: uniform directional bias regresses warehouse
    // because round-trip traffic needs OPPOSITE flows for outbound vs
    // return. A "this cell flows east" bias forces agents heading west
    // to detour. The right approach is per-agent corridor selection
    // based on goal direction (phantom waypoint routing) — implemented
    // in a later session. For now we keep the lane score as a soft
    // tiebreak only.
    struct Cand { int loc; int h; int fw_bonus; int neg_lane; int tie; };
    std::array<Cand, 5> cands;
    int n_cands = 0;
    for (int k = 0; k < 4; ++k) {
        int u = neighbors[k];
        if (u < 0) continue;
        cands[n_cands++] = {u, get_gp_h(lns, ai, u),
                            (u == fw_loc) ? 0 : 1,
                            -lanes::score(u), std::rand()};
    }
    cands[n_cands++] = {v_now, get_gp_h(lns, ai, v_now), 1,
                        -lanes::score(v_now), std::rand()};

    std::sort(cands.begin(), cands.begin() + n_cands,
              [](const Cand& a, const Cand& b) {
                  if (a.h != b.h) return a.h < b.h;
                  if (a.fw_bonus != b.fw_bonus) return a.fw_bonus < b.fw_bonus;
                  if (a.neg_lane != b.neg_lane) return a.neg_lane < b.neg_lane;
                  return a.tie < b.tie;
              });

    for (int k = 0; k < n_cands; ++k) {
        const int u = cands[k].loc;

        // Cyclic block from chain head — skip cells marked occupied unless
        // this is the chain head waiting at its own cell.
        if (occupied[u] && !(higher_id == -1 && u == v_now)) continue;

        // Vertex conflict.
        if (g_occupied_next[u] != -1) continue;

        // Swap conflict: if some agent ak is currently at u and ak's
        // v_next is our v_now, swap. Skip.
        int ak = g_occupied_now[u];
        if (ak != -1 && ak != ai && g_v_next[ak] == v_now) continue;

        // Reserve.
        g_occupied_next[u] = ai;
        g_v_next[ai] = u;

        // Stay-in-place — done.
        if (u == v_now) {
            g_in_recursion[ai] = 0;
            return true;
        }

        // If no agent currently at u, done.
        if (ak == -1 || ak == ai) {
            g_in_recursion[ai] = 0;
            return true;
        }

        // Priority inheritance: push the displaced agent.
        if (g_v_next[ak] == -1 && !g_in_recursion[ak]) {
            if (!funcPIBT(ak, ai, C_now, occupied, lns, env)) {
                // Roll back.
                g_occupied_next[u] = -1;
                g_v_next[ai] = -1;
                continue;
            }
        }
        g_in_recursion[ai] = 0;
        return true;
    }

    // No candidate worked — fall back to v_now (stay).
    g_occupied_next[v_now] = ai;
    g_v_next[ai] = v_now;
    g_in_recursion[ai] = 0;
    return false;
}

// Variant for step() — applies pre-commits but silently drops any that
// conflict instead of failing the whole call. At warehouse/iron scale a
// single bad pre-commit would otherwise zero-out planning for thousands
// of agents.
bool get_new_config_with_precommits(
    const HighNode& S,
    const std::vector<int>& pc_who,
    const std::vector<int>& pc_where,
    std::vector<int>& out_C,
    std::vector<bool>& occupied,
    TrajLNS& lns, SharedEnvironment* env)
{
    const int n = (int)S.C.size();

    std::fill(g_v_next.begin(), g_v_next.end(), -1);
    std::fill(g_occupied_now.begin(), g_occupied_now.end(), -1);
    std::fill(g_occupied_next.begin(), g_occupied_next.end(), -1);
    std::fill(g_in_recursion.begin(), g_in_recursion.end(), 0);
    std::fill(occupied.begin(), occupied.end(), false);

    for (int i = 0; i < n; ++i) g_occupied_now[S.C[i]] = i;

    // Apply pre-commits, skip any that conflict.
    for (size_t k = 0; k < pc_who.size(); ++k) {
        const int i = pc_who[k];
        const int l = pc_where[k];
        if (g_occupied_next[l] != -1) continue;  // conflict — drop this one
        // Swap check skipped here on purpose; baseline path doesn't
        // re-validate pre-commits either (they were validated last tick).
        g_v_next[i] = l;
        g_occupied_next[l] = i;
    }

    // PIBT for everyone else in priority order.
    for (int i : S.order) {
        if (g_v_next[i] != -1) continue;
        if (!funcPIBT(i, -1, S.C, occupied, lns, env)) {
            // Don't fail the whole call — funcPIBT already falls back to
            // wait, so the agent just stays.
        }
    }

    out_C.assign(n, -1);
    for (int i = 0; i < n; ++i) out_C[i] = g_v_next[i];
    return true;
}

// Original reference-style variant (kept for Phase 4 multi-step use where
// constraint conflicts mean the search has to back-track).
bool get_new_config(const HighNode& S, const Constraint* M,
                    std::vector<int>& out_C,
                    std::vector<bool>& occupied,
                    TrajLNS& lns, SharedEnvironment* env)
{
    const int n = (int)S.C.size();

    // Reset working state.
    std::fill(g_v_next.begin(), g_v_next.end(), -1);
    std::fill(g_occupied_now.begin(), g_occupied_now.end(), -1);
    std::fill(g_occupied_next.begin(), g_occupied_next.end(), -1);
    std::fill(g_in_recursion.begin(), g_in_recursion.end(), 0);
    std::fill(occupied.begin(), occupied.end(), false);

    for (int i = 0; i < n; ++i) g_occupied_now[S.C[i]] = i;

    // Apply constraints from M. Each forces an agent to a target location.
    if (M != nullptr) {
        for (int k = 0; k < M->depth; ++k) {
            const int i = M->who[k];
            const int l = M->where[k];

            // Vertex collision among constraints.
            if (g_occupied_next[l] != -1) return false;
            // Swap collision.
            const int l_pre = S.C[i];
            if (g_occupied_next[l_pre] != -1 && g_occupied_now[l] != -1 &&
                g_occupied_next[l_pre] == g_occupied_now[l]) {
                return false;
            }
            g_v_next[i] = l;
            g_occupied_next[l] = i;
        }
    }

    // PIBT for unconstrained agents in priority order.
    for (int i : S.order) {
        if (g_v_next[i] != -1) continue;
        if (!funcPIBT(i, -1, S.C, occupied, lns, env)) {
            return false;
        }
    }

    out_C.assign(n, -1);
    for (int i = 0; i < n; ++i) out_C[i] = g_v_next[i];
    return true;
}

// Hash for vector<int> joint Configs.
struct ConfigHash {
    std::size_t operator()(const std::vector<int>& v) const noexcept {
        std::size_t h = 0x9e3779b97f4a7c15ULL ^ v.size();
        for (int x : v) {
            h ^= (std::size_t)x + 0x9e3779b9 + (h << 6) + (h >> 2);
        }
        return h;
    }
};

// Progress-count + sum-h leaf score (HOLO Stage 1 lesson). Negative
// progress dominates so a leaf with more progressing agents always
// beats one with fewer.
long long score_step_progress(const std::vector<int>& parent_locs,
                              const std::vector<int>& child_locs,
                              TrajLNS& lns) {
    long long progress = 0;
    long long sum_h    = 0;
    for (int i = 0; i < (int)parent_locs.size(); ++i) {
        int h_after  = get_gp_h(lns, i, child_locs[i]);
        int h_before = get_gp_h(lns, i, parent_locs[i]);
        if (h_after < h_before) progress++;
        sum_h += h_after;
    }
    return -progress * 1000000000LL + sum_h;
}

// Multi-step LaCAM* DFS — port of the reference's solve() loop, adapted
// for lifelong MAPF (no fixed goal): terminate at LT_MAX_DEPTH and pick
// the lowest-cost leaf. Returns the depth-1 joint config along the best
// path. On exhaustion of nodes or time, falls back to whatever depth-1
// child was found.
bool solve_step_k(const std::vector<int>& root_locs,
                  const std::vector<int>& root_order,
                  const std::vector<int>& pc_who,
                  const std::vector<int>& pc_where,
                  std::vector<bool>& occupied,
                  TrajLNS& lns,
                  SharedEnvironment* env,
                  std::chrono::steady_clock::time_point deadline,
                  std::vector<int>& out_first_step,
                  std::vector<std::vector<int>>* out_full_plan = nullptr)
{
    const int n = (int)root_locs.size();

    // Owned high-level nodes; index-stable across pushes.
    std::vector<HighNode*> nodes;
    nodes.reserve(LT_MAX_NODES);
    std::unordered_map<std::vector<int>, int, ConfigHash> closed;
    closed.reserve(LT_MAX_NODES);
    std::vector<int> stack;
    stack.reserve(LT_MAX_NODES);
    std::vector<Constraint*> gc;  // garbage collection for constraints

    // Root.
    {
        auto* root = new HighNode();
        root->C      = root_locs;
        root->order  = root_order;
        root->parent_id = -1;
        root->depth     = 0;
        root->cum_cost  = 0;
        // Seed the LowLevel queue with the empty constraint — its
        // expansion will lazily push (agent, neighbour) extensions.
        auto* empty_c = new Constraint();
        gc.push_back(empty_c);
        root->search_tree.push(empty_c);
        nodes.push_back(root);
        closed[root->C] = 0;
        stack.push_back(0);
    }

    int best_leaf_id  = -1;
    long long best_cost = LLONG_MAX;
    int best_d1_id    = -1;
    long long best_d1_cost = LLONG_MAX;

    int neighbor_buf[4];
    std::vector<int> child(n, -1);

    while (!stack.empty() && (int)nodes.size() < LT_MAX_NODES
           && std::chrono::steady_clock::now() < deadline) {
        int S_id = stack.back();
        HighNode* S = nodes[S_id];

        // Terminal: max depth reached. Score and pop.
        if (S->depth >= LT_MAX_DEPTH) {
            if (S->cum_cost < best_cost) {
                best_cost   = S->cum_cost;
                best_leaf_id = S_id;
            }
            stack.pop_back();
            continue;
        }

        // No more pending constraints — done with this node.
        if (S->search_tree.empty()) {
            stack.pop_back();
            continue;
        }

        Constraint* M = S->search_tree.front();
        S->search_tree.pop();

        // Lazy LowLevel extension — when this constraint hasn't yet
        // forced every agent, push children that fix the next agent in
        // priority order to each of its neighbours (+ self).
        if (M->depth < n) {
            int i = S->order[M->depth];
            int v_now = S->C[i];
            getNeighborLocs(&lns.neighbors, neighbor_buf, v_now);
            for (int k = 0; k < 4; ++k) {
                int u = neighbor_buf[k];
                if (u < 0) continue;
                auto* c = new Constraint(M, i, u);
                gc.push_back(c);
                S->search_tree.push(c);
            }
            auto* c_stay = new Constraint(M, i, v_now);
            gc.push_back(c_stay);
            S->search_tree.push(c_stay);
        }

        // For the ROOT only, the search must respect the LoRR pre-commits.
        // Apply them in addition to whatever M imposes.
        bool ok;
        if (S->depth == 0) {
            // Build a combined pre-commit set: pc_* + M.
            // Use the soft variant so a single bad pre-commit doesn't
            // zero out the whole expansion.
            std::vector<int> w = pc_who;
            std::vector<int> wh = pc_where;
            for (int k = 0; k < M->depth; ++k) {
                w.push_back(M->who[k]);
                wh.push_back(M->where[k]);
            }
            HighNode tmp;
            tmp.C = S->C;
            tmp.order = S->order;
            ok = get_new_config_with_precommits(tmp, w, wh, child, occupied, lns, env);
        } else {
            // Deeper than root — no LoRR pre-commits exist for this
            // sub-tick. Use the strict reference variant; if it fails we
            // just don't push the child (search backs up).
            ok = get_new_config(*S, M, child, occupied, lns, env);
        }
        if (!ok) continue;

        long long step_cost = score_step_progress(S->C, child, lns);
        long long child_cost = S->cum_cost + step_cost;

        // Track best depth-1 child as a fallback (if no leaf reached).
        if (S->depth + 1 == 1 && child_cost < best_d1_cost) {
            best_d1_cost = child_cost;
            best_d1_id   = (int)nodes.size();
        }

        // Closed-list / dup check.
        auto it = closed.find(child);
        if (it != closed.end()) continue;

        if (best_leaf_id != -1 && child_cost >= best_cost) continue;

        auto* child_node = new HighNode();
        child_node->C         = child;
        child_node->parent_id = S_id;
        child_node->depth     = S->depth + 1;
        child_node->cum_cost  = child_cost;
        // Inherit priority order from parent — for lifelong we don't
        // recompute. Worth revisiting in Phase 5.
        child_node->order = S->order;
        auto* empty_c = new Constraint();
        gc.push_back(empty_c);
        child_node->search_tree.push(empty_c);
        int child_id = (int)nodes.size();
        nodes.push_back(child_node);
        closed[child_node->C] = child_id;
        stack.push_back(child_id);
    }

    int leaf = (best_leaf_id != -1) ? best_leaf_id : best_d1_id;
    bool found = leaf != -1;
    if (found) {
        // Walk up to depth 1 for the immediate-tick output.
        int cur = leaf;
        while (nodes[cur]->depth > 1) cur = nodes[cur]->parent_id;
        out_first_step = nodes[cur]->C;

        // Optional: build the full root→leaf path for episode-mode replay.
        if (out_full_plan != nullptr) {
            std::vector<std::vector<int>> path;
            int p = leaf;
            while (p != -1) {
                path.push_back(nodes[p]->C);
                p = nodes[p]->parent_id;
            }
            std::reverse(path.begin(), path.end());
            *out_full_plan = std::move(path);
        }
    }

    // Cleanup.
    for (auto* c : gc) delete c;
    for (auto* nd : nodes) delete nd;

    return found;
}

}  // anonymous namespace

void initialize(SharedEnvironment* env) {
    // Session 28: read env-var overrides for parameter sweep.
    if (const char* s = std::getenv("LT_MAX_DEPTH")) {
        int v = std::atoi(s);
        if (v > 0) LT_MAX_DEPTH = v;
    }
    if (const char* s = std::getenv("LT_MAX_NODES")) {
        int v = std::atoi(s);
        if (v > 0) LT_MAX_NODES = v;
    }
    std::fprintf(stderr,
                 "[lacam_true] init: LT_MAX_DEPTH=%d, LT_MAX_NODES=%d\n",
                 LT_MAX_DEPTH, LT_MAX_NODES);

    const int n = env->num_of_agents;
    const int v = (int)env->map.size();
    g_v_next.assign(n, -1);
    g_occupied_now.assign(v, -1);
    g_occupied_next.assign(v, -1);
    g_agent_order.assign(n, 0);
    g_in_recursion.assign(n, 0);
    g_agent_ori.assign(n, 0);
    g_cached_plan.clear();
    g_agent_plan_depth.assign(n, 0);
    g_last_call_ts = INT_MIN;
    lanes::load_for_map(env);
}

void reset_episode_cache() {
    g_cached_plan.clear();
    if (!g_agent_plan_depth.empty()) {
        std::fill(g_agent_plan_depth.begin(), g_agent_plan_depth.end(), 0);
    }
    g_last_call_ts = INT_MIN;
}

void step(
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
    (void)time_budget_ms;
    (void)prev_decision;
    (void)decision;
    (void)occupied;
    const int n = env->num_of_agents;

    // Build root config from prev_states (location only).
    HighNode root;
    root.C.assign(n, -1);
    g_agent_ori.resize(n);
    for (int i = 0; i < n; ++i) {
        root.C[i] = prev_states[i].location;
        g_agent_ori[i] = prev_states[i].orientation;
    }
    // Priority-sorted order — descending priority first.
    root.order.assign(n, 0);
    for (int i = 0; i < n; ++i) root.order[i] = i;
    std::sort(root.order.begin(), root.order.end(),
              [&](int a, int b) { return local_priority[a] > local_priority[b]; });

    // Pre-committed agents (NOT_DONE from refresh_multistep_step_state)
    // arrive here with next_states[i].location set to their decided target.
    // Apply them BEFORE the priority loop — but only the ones that don't
    // conflict (silently drop conflicting ones rather than failing the
    // whole call). This avoids cascading failure at warehouse scale where
    // a single pre-commit conflict would zero-out planning for 10000+
    // agents.
    std::vector<int> pc_who;
    std::vector<int> pc_where;
    pc_who.reserve(n);
    pc_where.reserve(n);
    for (int i = 0; i < n; ++i) {
        if (next_states[i].location != -1) {
            pc_who.push_back(i);
            pc_where.push_back(next_states[i].location);
        }
    }

    // Session 30: VALIDITY-AWARE episode replay. The session 25 attempt
    // replayed unconditionally; staleness regressed -2.7%. Now: replay
    // only when cached plan still matches physical reality. If ANY agent's
    // current location doesn't match its plan-depth cell, the plan is
    // stale → re-search. This bypasses the staleness penalty while still
    // gaining when plans hold.
    // Override via env var LT_FORCE_RESEARCH=1 to disable replay entirely.
    bool new_episode;
    {
        static int force_research = -1;
        if (force_research < 0) {
            const char* s = std::getenv("LT_FORCE_RESEARCH");
            force_research = (s && std::atoi(s) > 0) ? 1 : 0;
        }
        if (force_research) {
            new_episode = true;
        } else if (g_cached_plan.empty()) {
            new_episode = true;
        } else {
            // Validate plan vs current physical positions.
            bool stale = false;
            const int K_plan = (int)g_cached_plan.size();
            for (int i = 0; i < n; ++i) {
                int d = g_agent_plan_depth[i];
                if (d < 0 || d >= K_plan) { stale = true; break; }
                if (prev_states[i].location != g_cached_plan[d][i]) {
                    stale = true;
                    break;
                }
            }
            // Also stale if any agent reached end-of-plan and still has goal
            // to pursue (early-finisher case from session 24).
            if (!stale) {
                for (int i = 0; i < n; ++i) {
                    if (g_agent_plan_depth[i] >= K_plan - 1) {
                        // This agent's plan is exhausted; tasks haven't changed
                        // but the plan can't tell us where to go next.
                        stale = true;
                        break;
                    }
                }
            }
            new_episode = stale;
        }
    }
    (void)g_last_call_ts;

    std::vector<int> C_next(n, -1);
    bool ok = false;

    if (new_episode) {
        // Re-run multi-step search and refresh the cache. Give it a
        // generous budget since the cost is amortised over inner ticks.
        const int budget = (time_budget_ms > 0 ? time_budget_ms : 30);
        const auto deadline = std::chrono::steady_clock::now()
                              + std::chrono::milliseconds(budget);
        ok = solve_step_k(root.C, root.order, pc_who, pc_where,
                          occupied, lns, env, deadline, C_next,
                          &g_cached_plan);
        if (ok) {
            g_agent_plan_depth.assign(n, 0);
        }
        if (!ok) {
            // Fall back to single-step PIBT.
            ok = get_new_config_with_precommits(
                root, pc_who, pc_where, C_next, occupied, lns, env);
            g_cached_plan.clear();
        }
    } else if (!g_cached_plan.empty()) {
        // Replay: for each agent, target = plan[depth+1][agent]. Advance
        // depth when the agent's physical loc matches the planned cell.
        const int K_plan = (int)g_cached_plan.size();
        for (int i = 0; i < n; ++i) {
            int& d = g_agent_plan_depth[i];
            if (d < K_plan - 1 && root.C[i] == g_cached_plan[d + 1][i]) {
                d++;
            }
            int next_d = std::min(d + 1, K_plan - 1);
            int target = g_cached_plan[next_d][i];
            // Defensive: if the agent has drifted off-plan (rare —
            // happens if the simulator overrides our action), fall back
            // to current location.
            if (root.C[i] != g_cached_plan[d][i]) target = root.C[i];
            C_next[i] = target;
        }
        ok = true;
    } else {
        // No cache and not a new episode — shouldn't happen, but fall
        // back safely.
        ok = get_new_config_with_precommits(
            root, pc_who, pc_where, C_next, occupied, lns, env);
    }

    // Emit actions. The action that transitions (prev_state, target) is
    // computed by the kit's getAction, which correctly handles FW vs
    // rotation based on current orientation.
    one_step_actions.assign(n, Action::W);
    for (int i = 0; i < n; ++i) {
        const int target = ok && C_next[i] >= 0 ? C_next[i] : prev_states[i].location;
        Action a = getAction(prev_states[i], target, env);
        one_step_actions[i] = a;
        int ori = prev_states[i].orientation;
        if (a == Action::CR)       ori = (ori + 1) & 3;
        else if (a == Action::CCR) ori = (ori + 3) & 3;
        next_states[i] = State(target, /*timestep=*/0, /*orientation=*/ori);
    }
}

// Session 37: LNS2 hook. Re-run PIBT on a subset of agents while pinning
// all other agents' next-tick locations as fixed reservations. The
// guts are essentially get_new_config_with_precommits but exposed at the
// module boundary so lns2.cpp can call it.
//
// Why this is the real LNS2 step (vs the greedy single-cell repair the
// LNS2 module did in sessions 34-36): funcPIBT's priority inheritance
// lets subset agent A try to move into a cell currently held by subset
// agent B, and if B can shuffle elsewhere the chain resolves. The
// session 34-36 versions only looked at one cell per bad agent in
// isolation, which is why the 3-cycle case never fired — most stuck
// agents are blocked by other stuck agents in chains of 4-10, not
// tight rotational triples.
bool subset_pibt_repair(
    SharedEnvironment* env,
    const std::vector<State>& prev_states,
    const std::vector<int>& fixed_targets,
    const std::vector<int>& subset_agents,
    TrajLNS& lns,
    const std::vector<double>& local_priority,
    std::vector<int>& out_new_locations)
{
    const int n = env->num_of_agents;
    const int V = (int)env->map.size();

    // Lazy size — initialize() may not have been called if this map didn't
    // route through lacam_true::step. Match the buffer sizes to whatever
    // the env reports right now.
    if ((int)g_v_next.size()       != n) g_v_next.assign(n, -1);
    if ((int)g_occupied_now.size() != V) g_occupied_now.assign(V, -1);
    if ((int)g_occupied_next.size()!= V) g_occupied_next.assign(V, -1);
    if ((int)g_in_recursion.size() != n) g_in_recursion.assign(n, 0);
    if ((int)g_agent_ori.size()    != n) g_agent_ori.assign(n, 0);

    // Build the search root: current locations as the "now" config.
    HighNode root;
    root.C.assign(n, 0);
    for (int i = 0; i < n; ++i) {
        int l = prev_states[i].location;
        // Defensive: clamp invalid (e.g. -1 agents not yet placed) to 0.
        root.C[i] = (l >= 0 && l < V) ? l : 0;
        g_agent_ori[i] = prev_states[i].orientation & 3;
    }

    // Priority order: subset agents FIRST (so they get the best picks
    // among the relaxed cells), then everyone else by local_priority.
    // The non-subset agents are pre-committed so they never reach the
    // PIBT loop, but their position in `order` matters for funcPIBT's
    // displacement recursion (which only triggers on agents with
    // g_v_next == -1, i.e. unconstrained ones).
    std::vector<char> in_subset(n, 0);
    for (int a : subset_agents) {
        if (a >= 0 && a < n) in_subset[a] = 1;
    }
    root.order.assign(n, 0);
    for (int i = 0; i < n; ++i) root.order[i] = i;
    std::sort(root.order.begin(), root.order.end(),
              [&](int a, int b) {
                  // Subset agents first.
                  if (in_subset[a] != in_subset[b]) return in_subset[a] > in_subset[b];
                  return local_priority[a] > local_priority[b];
              });

    // Pre-commits: every non-subset agent's fixed_targets entry.
    std::vector<int> pc_who;
    std::vector<int> pc_where;
    pc_who.reserve(n);
    pc_where.reserve(n);
    for (int i = 0; i < n; ++i) {
        if (in_subset[i]) continue;
        int t = fixed_targets[i];
        if (t < 0 || t >= V) continue;  // skip invalid
        pc_who.push_back(i);
        pc_where.push_back(t);
    }

    // Run constrained PIBT. The lacam_true variant silently drops any
    // pre-commits that conflict (rather than failing the whole call) —
    // which is what we want here.
    std::vector<bool> occupied(V, false);
    std::vector<int> new_locs;
    bool ok = get_new_config_with_precommits(
        root, pc_who, pc_where, new_locs, occupied, lns, env);
    if (!ok) return false;

    out_new_locations = new_locs;

    // Determine whether any subset agent actually moved.
    bool changed = false;
    for (int a : subset_agents) {
        if (a < 0 || a >= n) continue;
        if (new_locs[a] != root.C[a]) {
            changed = true;
            break;
        }
    }
    return changed;
}

}  // namespace lacam_true
}  // namespace DefaultPlanner
