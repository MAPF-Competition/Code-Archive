#pragma once
// ============================================================================
// src/dp_fork/lacam_lns.h -- the ANYTIME windowed Large-Neighborhood-Search
// improvement loop: the single biggest architectural lever the winning LMAPF
// teams (RAPID / SYSU / Kitty / NMS-Solution2) have and a one-shot planner
// (PIBT, EPIBT, basic LaCAM) lacks. They burn ~95% of the per-tick budget
// (cutoffTime=0.95) DESTROYING a small congested neighbourhood and REPAIRING it
// against the frozen rest, keeping the best windowed solution found -- so more
// budget keeps buying quality, where a one-shot planner leaves it on the table.
//
// This is a framework-independent (loc,ori)-native, single-threaded MAPF-LNS2:
//   * INIT     : a feasible windowed plan from a PIBT rollout (fast).
//   * DESTROY  : pick K agents -- the most-delayed agent + a random walk through
//                the cells it shares with others, and an intersection cluster.
//   * REPAIR   : prioritised planning (PP) -- re-plan the K agents one by one
//                with a time-expanded (loc,ori,t) BFS that avoids the frozen
//                reservation (vertex + swap), minimising end-of-window cost.
//   * ACCEPT   : keep the repair iff the windowed score (sum of end cost-to-go)
//                strictly improves; always retain the best-so-far.
// Header-only, std-only, reuses lacam_grid.h / lacam_pibt.h. Frozen (delayed)
// agents are never destroyed and stay pinned in the reservation.
// ============================================================================

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <numeric>
#include <random>
#include <vector>

#include "lacam_grid.h"
#include "lacam_pibt.h"
#include "lacam_state.h"

namespace DPFork {
namespace Lacam {

using Plan = std::vector<Config>;  // plan[t][i] = agent i's State at timestep t

enum class LnsPriorityMode {
    Static = 0,          // legacy: compute the rollout priority order once
    Step = 1,            // recompute by current h every rollout step
    StepStuckBoost = 2,  // Step + lift agents that made no recent progress
};

struct LnsConfig {
    int neighbor_size = 8;  // K agents destroyed per iteration
    PibtConfig pibt;        // init-rollout PIBT config
    LnsPriorityMode priority_mode = LnsPriorityMode::Static;
};

struct LnsResult {
    Plan plan;
    long long iters = 0;
    long long accepts = 0;
    long long init_cost = -1;
    long long best_cost = -1;
};

class WindowedLns {
   public:
    WindowedLns(const Grid& grid, const std::vector<int>& goals, CostToGo h,
                const std::vector<uint8_t>& frozen, uint32_t seed,
                LnsConfig cfg = {})
        : grid_(grid),
          goals_(goals),
          h_(std::move(h)),
          frozen_(frozen),
          cfg_(cfg),
          N_(static_cast<int>(goals.size())),
          rng_(seed),
          pibt_(grid, goals, h_, seed, cfg.pibt, &frozen_) {}

    // A feasible windowed plan (window+1 configs) via a PIBT rollout from
    // `starts`. Each step is one constrained-PIBT pass over the rolled config.
    Plan init_plan(const Config& starts, int window) {
        Plan plan;
        plan.reserve(window + 1);
        plan.push_back(starts);
        Config cur = starts;
        pibt_.reset_push_intents();
        pibt_.reset_push_intent_stats();
        std::vector<int> stuck_ticks(N_, 0);
        std::vector<int> last_rank(N_, 0);
        std::vector<int> order =
            cfg_.priority_mode == LnsPriorityMode::Static
                ? priority_order(cur)
                : priority_order(cur, stuck_ticks, last_rank);
        for (int t = 0; t < window; ++t) {
            if (cfg_.priority_mode != LnsPriorityMode::Static)
                order = priority_order(cur, stuck_ticks, last_rank);
            record_priority_rank(order, last_rank);
            Config nxt(N_, State{-1, 0});
            if (!pibt_.set_new_config(cur, nxt, order)) {
                // PIBT always succeeds for a feasible config; defensively wait.
                nxt = cur;
            }
            plan.push_back(nxt);
            if (cfg_.priority_mode == LnsPriorityMode::StepStuckBoost)
                update_stuck_ticks(cur, nxt, stuck_ticks);
            cur = nxt;
        }
        return plan;
    }

    PushIntentStats push_intent_stats() const {
        return pibt_.push_intent_stats();
    }

    // Anytime destroy-repair improvement of `plan` until the budget. Returns the
    // best windowed plan found (never worse than the input).
    LnsResult improve(Plan plan, int window, long long budget_us) {
        const auto t0 = std::chrono::steady_clock::now();
        LnsResult res;
        res.init_cost = plan_cost(plan);
        Plan best = plan;
        long long best_cost = res.init_cost;

        // non-frozen agents are the destroy candidates
        std::vector<int> movable;
        for (int i = 0; i < N_; ++i)
            if (!frozen_[i]) movable.push_back(i);

        long long iters = 0;
        while (true) {
            if ((iters & 7) == 0 && budget_us > 0 &&
                elapsed_us(t0) * 10 >= budget_us * 9)
                break;  // stop at 90% (the cutoffTime=0.95 idea, with headroom)
            if (movable.empty()) break;
            ++iters;

            const std::vector<int> nbhd = select_neighborhood(best, window, movable);
            if (nbhd.empty()) continue;

            Plan cand = best;
            if (!repair(cand, window, nbhd)) continue;  // PP failed: discard
            const long long c = plan_cost(cand);
            if (c < best_cost) {
                best = std::move(cand);
                best_cost = c;
                ++res.accepts;
            }
        }
        res.iters = iters;
        res.best_cost = best_cost;
        res.plan = std::move(best);
        return res;
    }

    // Public sum-of-loss cost of a plan under THIS tick's goals/heuristic. Used
    // by the gate to choose the lower-cost incumbent between the fresh EPIBT
    // init and the carried-over (warm-started) previous plan.
    long long cost(const Plan& plan) const { return plan_cost(plan); }

    // Install an optional per-AGENT heuristic (agent, loc, ori) -> distance that
    // overrides the per-goal CostToGo in cellh. Used by the gate to feed the LNS
    // the flow-guided get_gp_h instead of raw orient_cost_to_go. Pass an empty
    // std::function to clear.
    void set_agent_heuristic(std::function<int(int, int, int)> f) {
        gp_h_ = std::move(f);
        pibt_.set_agent_heuristic(gp_h_);
    }

    // Install a per-agent CELL heuristic and make it safe for the (loc,ori)
    // successor space by adding the minimum turn distance to a best descent
    // heading. This preserves cell-level fields such as get_gp_h while breaking
    // CR/CCR/W ties that otherwise make a blocked agent spin forever.
    void set_agent_cell_heuristic(std::function<int(int, int)> f) {
        cell_h_ = std::move(f);
        if (!cell_h_) {
            set_agent_heuristic({});
            return;
        }
        set_agent_heuristic([this](int agent, int loc, int ori) -> int {
            return oriented_cell_heuristic(agent, loc, ori);
        });
    }

    // Reconcile a partially-built WARM-START plan: hold the agents NOT in
    // `replan` fixed (their rows become the reservation) and re-route the
    // `replan` agents -- the warm-start's diverted/unmatched ones, which cannot
    // continue the shifted reference because they were delayed or reassigned --
    // against that reservation via prioritised planning. Returns true with a
    // valid joint plan in `plan`, or false if any replan agent cannot be routed
    // (the gate then drops the warm candidate). plan[0] must hold the true
    // current config so each repaired path starts from the agent's real cell.
    bool reconcile(Plan& plan, int window, const std::vector<int>& replan) {
        if (replan.empty()) return true;
        return repair(plan, window, replan);
    }

   private:
    static long long elapsed_us(const std::chrono::steady_clock::time_point& t0) {
        return std::chrono::duration_cast<std::chrono::microseconds>(
                   std::chrono::steady_clock::now() - t0)
            .count();
    }

    int cellh(int agent, int loc, int ori) const {
        // Optional per-AGENT flow-guided heuristic (gp_h_, e.g. get_gp_h =
        // distance to the agent's frank_wolfe flow-optimised guide path) takes
        // precedence over the per-GOAL raw (loc,ori) distance h_. The line-by-
        // line RAPID diff + the warehouse experiment (raw-distance rollout =
        // total gridlock) point to flow-blindness, not the objective, as the
        // congested-map killer; gp_h_ lets the SAME destroy-repair rank moves by
        // the congestion-aware field the strong default planner uses.
        const int d = gp_h_ ? gp_h_(agent, loc, ori) : h_(goals_[agent], loc, ori);
        return d < 0 ? kInf : d;
    }

    int cell_only_h(int agent, int loc) const {
        if (!cell_h_) return kInf;
        const int d = cell_h_(agent, loc);
        return d < 0 ? kInf : d;
    }

    static int turn_steps(int from, int to) {
        const int d = (to - from) & 3;
        return std::min(d, 4 - d);
    }

    int oriented_cell_heuristic(int agent, int loc, int ori) const {
        const int base = cell_only_h(agent, loc);
        if (base >= kInf) return kInf;
        int best_next = kInf;
        int best_turn = 3;
        bool has_candidate = false;
        for (int dir = 0; dir < 4; ++dir) {
            const int next = grid_.forward_cell(loc, dir);
            if (next < 0) continue;
            const int nd = cell_only_h(agent, next);
            if (nd >= kInf) continue;
            const bool better_cell = nd < best_next;
            const bool same_cell_better_turn =
                nd == best_next && turn_steps(ori, dir) < best_turn;
            if (better_cell || same_cell_better_turn) {
                best_next = nd;
                best_turn = turn_steps(ori, dir);
                has_candidate = true;
            }
        }
        if (!has_candidate) return base;
        return base + best_turn;
    }

    // Windowed objective: SUM-OF-LOSS = sum over agents AND every step of the
    // remaining cost-to-go. Summing over ALL steps (not just the window end)
    // rewards EARLY arrival -- an agent that reaches its goal at step 2 pays 0
    // for steps 2..W, while one that defers movement to after the committed
    // prefix pays its distance every step. The end-only objective let agents
    // wait through the committed window and move later (measured: window-end
    // cost -86% but throughput -17%); sum-of-loss aligns the loop with
    // throughput.
    long long plan_cost(const Plan& plan) const {
        long long s = 0;
        for (std::size_t t = 1; t < plan.size(); ++t)
            for (int i = 0; i < N_; ++i) {
                const int d = cellh(i, plan[t][i].loc, plan[t][i].ori);
                s += (d >= kInf) ? kCap : d;
            }
        return s;
    }

    // PIBT priority order: agents farther from goal first (ties by id).
    std::vector<int> priority_order(const Config& cur) const {
        std::vector<int> order(N_);
        std::iota(order.begin(), order.end(), 0);
        std::vector<int> key(N_);
        for (int i = 0; i < N_; ++i) key[i] = cellh(i, cur[i].loc, cur[i].ori);
        std::sort(order.begin(), order.end(), [&](int a, int b) {
            if (key[a] != key[b]) return key[a] > key[b];
            return a < b;
        });
        return order;
    }

    std::vector<int> priority_order(const Config& cur,
                                    const std::vector<int>& stuck_ticks,
                                    const std::vector<int>& last_rank) const {
        std::vector<int> order(N_);
        std::iota(order.begin(), order.end(), 0);
        std::vector<int> key(N_);
        for (int i = 0; i < N_; ++i) key[i] = cellh(i, cur[i].loc, cur[i].ori);
        std::sort(order.begin(), order.end(), [&](int a, int b) {
            if (cfg_.priority_mode == LnsPriorityMode::StepStuckBoost) {
                const int sa = stuck_priority(a, stuck_ticks);
                const int sb = stuck_priority(b, stuck_ticks);
                if (sa != sb) return sa > sb;
                if (sa > 0 && last_rank[a] != last_rank[b])
                    return last_rank[a] > last_rank[b];
            }
            if (key[a] != key[b]) return key[a] > key[b];
            return a < b;
        });
        return order;
    }

    int stuck_priority(int agent, const std::vector<int>& stuck_ticks) const {
        if (agent < 0 || agent >= N_) return 0;
        if (frozen_[agent]) return 0;
        return stuck_ticks[agent];
    }

    static void record_priority_rank(const std::vector<int>& order,
                                     std::vector<int>& rank) {
        for (int r = 0; r < static_cast<int>(order.size()); ++r)
            rank[order[static_cast<std::size_t>(r)]] = r;
    }

    void update_stuck_ticks(const Config& cur, const Config& nxt,
                            std::vector<int>& stuck_ticks) const {
        for (int i = 0; i < N_; ++i) {
            if (frozen_[i]) {
                stuck_ticks[i] = 0;
                continue;
            }
            const bool moved_cell = nxt[i].loc != cur[i].loc;
            if (moved_cell) {
                stuck_ticks[i] = 0;
            } else if (stuck_ticks[i] < kStuckCap) {
                ++stuck_ticks[i];
            }
        }
    }

    // Destroy heuristic: seed at the most-delayed agent (largest path length
    // beyond its shortest distance), then random-walk through the cells it
    // shares time-space with other movable agents, collecting up to K.
    std::vector<int> select_neighborhood(const Plan& plan, int window,
                                         const std::vector<int>& movable) {
        const int K = std::min(cfg_.neighbor_size, static_cast<int>(movable.size()));
        std::vector<int> nbhd;
        std::vector<uint8_t> in(N_, 0);

        // most-delayed seed: end cost-to-go is highest among movable.
        int seed = movable[rng_() % movable.size()];
        int worst = -1;
        for (int i : movable) {
            const int d = cellh(i, plan.back()[i].loc, plan.back()[i].ori);
            if (d > worst) {
                worst = d;
                seed = i;
            }
        }
        nbhd.push_back(seed);
        in[seed] = 1;

        // random walk: from a random timestep on the seed's path, hop to an
        // agent occupying an adjacent cell, repeat.
        int cur_agent = seed;
        int guard = 0;
        while (static_cast<int>(nbhd.size()) < K && guard++ < 4 * K) {
            const int t = rng_() % (window + 1);
            const int loc = plan[t][cur_agent].loc;
            std::vector<int> nb;
            grid_.cell_neighbors(loc, nb);
            if (nb.empty()) {
                cur_agent = nbhd[rng_() % nbhd.size()];
                continue;
            }
            const int nc = nb[rng_() % nb.size()];
            // find an agent occupying nc at time t
            int found = -1;
            for (int i : movable) {
                if (in[i]) continue;
                if (plan[t][i].loc == nc) {
                    found = i;
                    break;
                }
            }
            if (found >= 0) {
                nbhd.push_back(found);
                in[found] = 1;
                cur_agent = found;
            } else {
                cur_agent = nbhd[rng_() % nbhd.size()];
            }
        }
        return nbhd;
    }

    // Build the reservation (vertex + move) of all agents NOT in `destroyed`.
    void build_reservation(const Plan& plan, int window,
                           const std::vector<uint8_t>& destroyed) {
        const int C = grid_.cells();
        occ_.assign(static_cast<size_t>(window + 1),
                    std::vector<int>(static_cast<size_t>(C), -1));
        moveto_.assign(static_cast<size_t>(window + 1),
                       std::vector<int>(static_cast<size_t>(C), -1));
        for (int i = 0; i < N_; ++i) {
            if (destroyed[i]) continue;
            for (int t = 0; t <= window; ++t) {
                const int loc = plan[t][i].loc;
                occ_[t][loc] = i;
                if (t < window) moveto_[t][loc] = plan[t + 1][i].loc;
            }
        }
    }

    // Add agent a's repaired path into the reservation (for subsequent PP).
    void reserve_path(int a, const std::vector<State>& path, int window) {
        for (int t = 0; t <= window; ++t) {
            occ_[t][path[t].loc] = a;
            if (t < window) moveto_[t][path[t].loc] = path[t + 1].loc;
        }
    }

    // Prioritised-planning repair of the destroyed neighbourhood in-place on
    // `cand`. Returns false if any agent cannot be re-planned (collision-free).
    bool repair(Plan& cand, int window, const std::vector<int>& nbhd) {
        std::vector<uint8_t> destroyed(N_, 0);
        for (int a : nbhd) destroyed[a] = 1;
        build_reservation(cand, window, destroyed);

        std::vector<int> order = nbhd;
        std::shuffle(order.begin(), order.end(), rng_);

        std::vector<State> path;
        for (int a : order) {
            if (!repair_agent(a, cand[0][a], window, path)) return false;
            reserve_path(a, path, window);
            for (int t = 0; t <= window; ++t) cand[t][a] = path[t];
        }
        return true;
    }

    // Time-expanded (loc,ori,t) accumulated-cost DP for one agent: the path from
    // s0 over [0,window] avoiding occ_/moveto_ (vertex + swap) that MINIMISES
    // the agent's sum-of-loss = sum over steps of cost-to-go, rewarding EARLY
    // arrival (then resting at 0) -- which is what makes the committed prefix
    // actually progress. Returns the path (window+1 states).
    bool repair_agent(int a, const State& s0, int window,
                      std::vector<State>& out) {
        const int C4 = grid_.cells() * 4;
        const std::size_t sz = static_cast<std::size_t>((window + 1) * C4);
        if (cost_.size() != sz) {
            cost_.assign(sz, kInf2);
            par_.assign(sz, -2);
        } else {
            std::fill(cost_.begin(), cost_.end(), kInf2);
            std::fill(par_.begin(), par_.end(), -2);
        }
        auto idx = [C4](int t, int sk) { return t * C4 + sk; };

        const int s0k = s0.loc * 4 + (s0.ori & 3);
        cost_[idx(0, s0k)] = 0;  // step 0 (= the start) is not charged
        par_[idx(0, s0k)] = -1;
        std::vector<int> frontier = {s0k};
        std::vector<Succ> succ;
        int last_t = 0;
        for (int t = 0; t < window; ++t) {
            std::vector<int> next;
            for (int sk : frontier) {
                const State s{sk / 4, sk % 4};
                const long long base = cost_[idx(t, sk)];
                grid_.successors(s, succ);
                for (const auto& sc : succ) {
                    const int nl = sc.to.loc;
                    const int nk = nl * 4 + sc.to.ori;
                    if (occ_[t + 1][nl] != -1 && occ_[t + 1][nl] != a)
                        continue;  // vertex conflict at t+1
                    if (nl != s.loc && occ_[t][nl] != -1 && occ_[t][nl] != a &&
                        moveto_[t][nl] == s.loc)
                        continue;  // head-on swap
                    const int hh = cellh(a, nl, sc.to.ori);
                    const long long nc = base + (hh >= kInf ? kCap : hh);
                    const std::size_t v = idx(t + 1, nk);
                    if (nc < cost_[v]) {
                        if (cost_[v] >= kInf2) next.push_back(nk);  // first touch
                        cost_[v] = nc;
                        par_[v] = sk;
                    }
                }
            }
            if (next.empty()) break;
            frontier = std::move(next);
            last_t = t + 1;
        }
        if (last_t < window) return false;  // could not fill the window

        // pick the minimum accumulated sum-of-loss state at the window end.
        int best_sk = -1;
        long long best_c = kInf2;
        for (int sk : frontier) {
            const long long c = cost_[idx(window, sk)];
            if (c < best_c) {
                best_c = c;
                best_sk = sk;
            }
        }
        if (best_sk < 0) return false;

        out.assign(static_cast<std::size_t>(window + 1), State{-1, 0});
        int sk = best_sk;
        for (int t = window; t >= 0; --t) {
            out[t] = State{sk / 4, sk % 4};
            sk = par_[idx(t, sk)];
            if (sk < 0 && t > 0) return false;  // broken chain (shouldn't happen)
        }
        return true;
    }

    static constexpr int kInf = 1 << 29;
    static constexpr int kCap = 1 << 20;  // capped unreachable contribution
    static constexpr int kStuckCap = 1 << 20;
    static constexpr long long kInf2 = 1LL << 60;  // unreached DP state

    const Grid& grid_;
    const std::vector<int>& goals_;
    CostToGo h_;
    std::function<int(int, int, int)> gp_h_;  // optional per-agent flow heuristic
    std::function<int(int, int)> cell_h_;      // optional per-agent cell heuristic
    std::vector<uint8_t> frozen_;
    LnsConfig cfg_;
    int N_;
    std::mt19937 rng_;
    LacamPibt pibt_;
    std::vector<std::vector<int>> occ_;     // [t][cell] -> agent or -1
    std::vector<std::vector<int>> moveto_;  // [t][cell] -> next cell or -1
    std::vector<int> par_;                  // time-expanded DP parent buffer
    std::vector<long long> cost_;           // time-expanded sum-of-loss buffer
};

}  // namespace Lacam
}  // namespace DPFork
