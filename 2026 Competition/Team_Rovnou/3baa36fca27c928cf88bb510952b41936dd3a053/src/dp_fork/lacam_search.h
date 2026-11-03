#pragma once
// ============================================================================
// src/dp_fork/lacam_search.h -- the LaCAM(loc,ori) high-level search loop.
//
// This is the systematic configuration-space search that greedy PIBT/EPIBT
// structurally lack: it pops a configuration, asks its low-level constraint
// tree for the next constraint, completes it with constrained PIBT, dedups
// against the explored set, and -- when a configuration's constraint tree is
// exhausted -- BACKTRACKS by dropping it. The result is completeness on
// instances (corridor swaps, dense bottlenecks) where one-shot PIBT livelocks.
//
// This file is the basic LaCAM (Okumura AAAI-23): stop at the first solution,
// skip already-explored configurations. The anytime LaCAM* rewrite + refiners
// and the windowed/lifelong/delay wrappers are layered on in later files.
// Header-only, framework-independent; a wall-clock deadline OR an expansion cap
// bounds the search.
// ============================================================================

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <deque>
#include <queue>
#include <unordered_map>
#include <vector>

#include "lacam_grid.h"
#include "lacam_node.h"
#include "lacam_pibt.h"
#include "lacam_state.h"

namespace DPFork {
namespace Lacam {

// A plan is a sequence of joint configurations (timestep 0..makespan).
using Solution = std::vector<Config>;

struct ConfigHash {
    size_t operator()(const Config& c) const {
        size_t h = 1469598103934665603ull;  // FNV-1a offset basis
        for (const auto& s : c) {
            h ^= static_cast<size_t>(state_key(s));
            h *= 1099511628211ull;
        }
        return h;
    }
};

struct LacamResult {
    Solution solution;  // empty if no solution within the budget
    bool solved = false;
    long long expansions = 0;
    int cost = -1;  // sum-of-loss g of the returned plan (anytime: best found)
};

// Result of a bounded-horizon (windowed) solve, used by the lifelong wrapper:
// the best-progress partial plan found within `window` timesteps.
struct WindowedResult {
    Solution plan;             // root..best config (length <= window+1)
    int best_h = -1;           // sum of remaining cost-to-go at the plan's end
    int init_h = -1;           // sum of remaining cost-to-go at the start
    bool all_reached = false;  // every agent reached its goal within the window
    long long expansions = 0;
    long long first_full_depth_exp = -1;
    long long first_full_depth_us = -1;
    long long hint_checks = 0;
    long long hint_hits = 0;
};

class LacamSearch {
   public:
    LacamSearch(const Grid& grid, const std::vector<int>& goals,
                uint32_t seed = 0, PibtConfig pcfg = {},
                std::vector<uint8_t> frozen = {}, CostToGo h = {})
        : grid_(grid),
          goals_(goals),
          rng_(seed),
          frozen_(frozen.empty() ? std::vector<uint8_t>(goals.size(), 0)
                                  : std::move(frozen)),
          h_(h ? std::move(h) : grid.make_self_heuristic()),
          pibt_(grid, goals, h_, seed, pcfg) {
        pibt_.set_frozen(&frozen_);
    }

    // Replace the per-agent freeze flags (lifelong wrapper, per tick). The
    // PIBT already aliases the internal buffer, so this takes effect at once.
    void update_frozen(const std::vector<uint8_t>& frozen) { frozen_ = frozen; }

    // Solve start -> goals (classic MAPF: every agent must rest on its goal
    // cell simultaneously). `max_expansions` bounds the search (0 = unbounded).
    // anytime=false stops at the first solution (basic LaCAM); anytime=true
    // keeps searching to the budget, propagating cheaper paths via rewrite and
    // pruning f-dominated nodes (LaCAM*), returning the lowest-cost solution.
    LacamResult solve(const Config& starts, long long max_expansions = 0,
                      bool anytime = false, long long budget_us = 0) {
        LacamResult res;
        const int N = static_cast<int>(starts.size());
        const auto t0 = std::chrono::steady_clock::now();
        pibt_.set_hint_plan(nullptr);
        pibt_.reset_hint_stats();

        std::unordered_map<Config, HNode*, ConfigHash> explored;
        std::deque<HNode*> open;

        HNode* H_init = new HNode(starts, goals_, h_, nullptr, 0);
        explored[starts] = H_init;
        open.push_front(H_init);
        HNode* H_goal = nullptr;

        while (!open.empty()) {
            if (max_expansions > 0 && res.expansions >= max_expansions) break;
            // Stop at 80% of the budget: an arena/framework overrun (even 1us)
            // forces ALL agents to wait for ceil((elapsed-budget)/tick) ticks
            // (arena_sim.h:328-335), so we MUST finish strictly under budget,
            // leaving headroom for H_init + backtrack + check granularity.
            if (budget_us > 0 && (res.expansions & 3) == 0 &&
                elapsed_us(t0) * 5 >= budget_us * 4)
                break;
            HNode* H = open.front();

            // LaCAM*: drop nodes that cannot beat the incumbent solution.
            if (anytime && H_goal != nullptr && H->f >= H_goal->f) {
                open.pop_front();
                continue;
            }

            if (is_goal(H->C)) {
                if (H_goal == nullptr || H->g < H_goal->g) {
                    H_goal = H;
                    res.solved = true;
                }
                if (!anytime) break;
                open.pop_front();  // a solved config has no useful successors
                continue;
            }

            LNode* L = H->get_next_lowlevel_node(grid_, rng_, &frozen_);
            if (L == nullptr) {  // constraint tree exhausted -> backtrack
                open.pop_front();
                continue;
            }
            ++res.expansions;

            // build the constrained successor configuration
            Config Q_to(N, State{-1, 0});
            for (int d = 0; d < L->depth; ++d) Q_to[L->who[d]] = L->where[d];
            const bool ok = pibt_.set_new_config(H->C, Q_to, H->order);
            delete L;
            if (!ok) continue;

            auto it = explored.find(Q_to);
            if (it != explored.end()) {  // known configuration
                if (anytime) {
                    rewrite(H, it->second, H_goal, open);
                    open.push_front(it->second);
                }
                continue;
            }

            const int g = H->g + edge_cost(H->C, Q_to);
            HNode* H_new = new HNode(Q_to, goals_, h_, H, g);
            explored[Q_to] = H_new;
            open.push_front(H_new);
        }

        if (H_goal != nullptr) {
            res.solution = backtrack(H_goal);
            res.cost = H_goal->g;
        }
        for (auto& kv : explored) delete kv.second;
        return res;
    }

    // Bounded-horizon solve for the lifelong wrapper: search at most `window`
    // timesteps deep and return the path to the best-progress configuration
    // (minimum sum-of-remaining-cost-to-go) found, which the caller commits a
    // prefix of before re-planning. This is the receding-horizon control
    // structure LLLG uses; full goal-reaching is not required (RELAX_GOAL: an
    // agent resting on its goal already contributes 0 to h).
    WindowedResult solve_windowed(const Config& starts, int window,
                                  long long max_expansions = 0,
                                  long long budget_us = 0,
                                  const Solution* hint_plan = nullptr,
                                  bool stop_at_first_full_depth = false) {
        WindowedResult res;
        const int N = static_cast<int>(starts.size());
        const auto t0 = std::chrono::steady_clock::now();
        pibt_.set_hint_plan(hint_plan);
        pibt_.reset_hint_stats();

        std::unordered_map<Config, HNode*, ConfigHash> explored;
        std::deque<HNode*> open;

        HNode* H_init = new HNode(starts, goals_, h_, nullptr, 0);
        explored[starts] = H_init;
        open.push_front(H_init);
        HNode* best = H_init;  // best-progress config seen within the horizon
        double best_score = window_score(H_init);
        res.init_h = H_init->h;

        while (!open.empty()) {
            if (max_expansions > 0 && res.expansions >= max_expansions) break;
            // Stop at 80% of the budget: an arena/framework overrun (even 1us)
            // forces ALL agents to wait for ceil((elapsed-budget)/tick) ticks
            // (arena_sim.h:328-335), so we MUST finish strictly under budget,
            // leaving headroom for H_init + backtrack + check granularity.
            if (budget_us > 0 && (res.expansions & 3) == 0 &&
                elapsed_us(t0) * 5 >= budget_us * 4)
                break;
            HNode* H = open.front();

            const double sc = window_score(H);
            if (sc < best_score) {
                best_score = sc;
                best = H;
            }
            // Full progress = every agent ACTUALLY resting on its goal cell.
            // Do NOT infer this from h==0 alone: an unreachable goal clamps its
            // per-agent cost-to-go to 0 (lacam_node.h), so h==0 can hold while
            // an agent sits off an unreachable goal (audit HIGH). Gate on
            // is_goal so the unreachable case keeps searching for best progress.
            if (H->h == 0 && is_goal(H->C)) {
                best = H;
                res.all_reached = true;
                break;
            }
            if (H->depth >= window) {  // horizon leaf: do not expand deeper
                open.pop_front();
                continue;
            }

            LNode* L = H->get_next_lowlevel_node(grid_, rng_, &frozen_,
                                                 hint_plan);
            if (L == nullptr) {
                open.pop_front();
                continue;
            }
            ++res.expansions;

            Config Q_to(N, State{-1, 0});
            for (int d = 0; d < L->depth; ++d) Q_to[L->who[d]] = L->where[d];
            pibt_.set_hint_depth(H->depth);
            const bool ok = pibt_.set_new_config(H->C, Q_to, H->order);
            delete L;
            if (!ok) continue;

            if (explored.find(Q_to) != explored.end()) continue;

            const int g = H->g + edge_cost(H->C, Q_to);
            HNode* H_new = new HNode(Q_to, goals_, h_, H, g);
            const bool full_depth = H_new->depth >= window;
            if (full_depth && res.first_full_depth_exp < 0) {
                res.first_full_depth_exp = res.expansions;
                res.first_full_depth_us = elapsed_us(t0);
            }
            if (stop_at_first_full_depth && full_depth) {
                best = H_new;
                best_score = window_score(H_new);
            }
            explored[Q_to] = H_new;
            open.push_front(H_new);
            if (stop_at_first_full_depth && full_depth) break;
        }

        res.best_h = best->h;
        res.plan = backtrack(best);
        res.hint_checks = pibt_.hint_checks();
        res.hint_hits = pibt_.hint_hits();
        pibt_.set_hint_plan(nullptr);
        for (auto& kv : explored) delete kv.second;
        return res;
    }

   private:
    bool is_goal(const Config& C) const {
        for (size_t i = 0; i < C.size(); ++i)
            if (C[i].loc != goals_[i]) return false;
        return true;
    }

    // sum-of-loss edge cost: an agent resting on its goal is free; every other
    // agent costs 1 for the timestep.
    int edge_cost(const Config& C_from, const Config& C_to) const {
        int cost = 0;
        for (size_t i = 0; i < C_to.size(); ++i) {
            const bool rest_at_goal = (C_to[i].loc == goals_[i]) &&
                                      (C_from[i].loc == goals_[i]) &&
                                      (C_to[i].loc == C_from[i].loc);
            if (!rest_at_goal) ++cost;
        }
        return cost;
    }

    // LaCAM* rewrite: record the explored-graph edge H_from -> H_to and
    // Dijkstra-propagate any cost decrease through the explored graph,
    // re-opening nodes that newly beat the incumbent goal's f.
    void rewrite(HNode* H_from, HNode* H_to, HNode* H_goal,
                 std::deque<HNode*>& open) {
        H_from->neighbor.insert(H_to);
        H_to->neighbor.insert(H_from);
        std::queue<HNode*> q;
        q.push(H_from);
        while (!q.empty()) {
            HNode* n = q.front();
            q.pop();
            for (HNode* m : n->neighbor) {
                const int gv = n->g + edge_cost(n->C, m->C);
                if (gv < m->g) {
                    m->g = gv;
                    m->f = m->g + m->h;
                    m->parent = n;
                    q.push(m);
                    if (H_goal != nullptr && m->f < H_goal->f) open.push_front(m);
                }
            }
        }
    }

    static Solution backtrack(HNode* H) {
        Solution plan;
        for (HNode* h = H; h != nullptr; h = h->parent) plan.push_back(h->C);
        std::reverse(plan.begin(), plan.end());
        return plan;
    }

    static long long elapsed_us(const std::chrono::steady_clock::time_point& t0) {
        return std::chrono::duration_cast<std::chrono::microseconds>(
                   std::chrono::steady_clock::now() - t0)
            .count();
    }

    // Windowed objective (adopted from the arena wlacam reference): minimize the
    // remaining cost-to-go h, but REWARD depth (a config reached after more
    // committed steps represents real progress, so prefer it among similar h)
    // and lightly penalize path cost g. Lower is better.
    static double window_score(const HNode* H) {
        return static_cast<double>(H->h) -
               1e-3 * static_cast<double>(H->depth) +
               1e-6 * static_cast<double>(H->g);
    }

    const Grid& grid_;
    const std::vector<int>& goals_;
    std::mt19937 rng_;
    std::vector<uint8_t> frozen_;  // per-agent freeze flags (aliased by pibt_)
    CostToGo h_;                   // rotation-aware cost-to-go provider
    LacamPibt pibt_;
};

}  // namespace Lacam
}  // namespace DPFork
