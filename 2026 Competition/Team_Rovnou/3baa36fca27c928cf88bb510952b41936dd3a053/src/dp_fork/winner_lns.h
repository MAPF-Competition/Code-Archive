#pragma once
// ============================================================================
// src/dp_fork/winner_lns.h -- a faithful (loc,ori) port of the WINNING 2024
// production LNS core (RAPID/SYSU LocalOptimizer + TimeSpaceAStarPlanner +
// PathTable). This is ARCHITECTURE B, the thing every prior windowed-cost-to-go
// attempt was NOT (see memory project_winner_parallel_racing): it does NOT
// minimise a windowed sum-of-loss; it plans REAL space-time paths TO THE GOAL
// and minimises (number-of-collisions, then sum-of-path-costs) -- the
// throughput-aligned objective, with the winners' two anti-gridlock devices:
//   * SOFT collisions: the single-agent A* never hard-blocks on other agents
//     (only static walls); it COUNTS collisions (a CAT) and minimises them, so
//     a repair always returns a path and the LNS converges instead of stalling.
//   * arrived -> h=0: once a path reaches its goal it pays no more cost-to-go,
//     so the objective rewards EARLY arrival (= completing tasks) rather than
//     "being close on average" (the windowed-min trap that gridlocks).
// Repair is sequential PRIORITISED PLANNING (one agent at a time vs the rest's
// reservation), NOT a joint multi-agent DP -- so agents do not all descend the
// same corridor at once (the WindowedLns gridlock cause).
//
// Framework-independent: a Grid + a CostToGo + goals + frozen, so it is unit-
// and arena-testable. Header-only, std-only, reuses lacam_grid.h primitives.
// Commit horizon is short (the gate emits num_steps); the rest is lookahead.
// ============================================================================

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <numeric>
#include <queue>
#include <random>
#include <vector>

#include "lacam_grid.h"
#include "lacam_pibt.h"
#include "lacam_state.h"
#include "neighbor_generator.h"
#include "path_table.h"
#include "../../inc/SolverStats.h"
#include "time_space_astar.h"

namespace DPFork {
namespace WLns {

namespace L = ::DPFork::Lacam;
using Path = std::vector<L::State>;  // path[t] for t in [0, window]

struct WLnsConfig {
    int window = 16;    // space-time horizon (RAPID window_size_for_PATH ~ 10)
    int neighbor = 8;   // K agents destroyed per iteration
    bool pp_repair = false;  // hard prioritized-PP repair (LORR_WLNS_REPAIR=pp)
    int deadline_check_stride = 4;
};

struct WLnsResult {
    std::vector<Path> paths;
    long long iters = 0, accepts = 0;
    long long rejects = 0, reject_rebuilds = 0, delta_updates = 0;
    long long pp_repairs = 0, pp_failures = 0;
    long long init_conf = 0, best_conf = 0;
    long long init_cost = 0, best_cost = 0;
    // Simulated annealing (LORR_WLNS_SA): how many WORSENING destroy-repair
    // moves were probabilistically accepted to escape the greedy plateau. 0
    // under strict greedy; >0 proves SA actually annealed.
    long long sa_worse_accepts = 0;
    long long bandit_shadow_observations = 0;
    long long bandit_shadow_reward = 0;
    int bandit_shadow_best_op = -1;
    int bandit_shadow_next_op = -1;
};

enum ShadowOp {
    kShadowConflict = 0,
    kShadowRandom = 1,
    kShadowCost = 2,
    kShadowOpCount = 3,
};

struct BanditShadow {
    void note_suggestion(int op) {
        if (valid(op)) ++suggested_[op];
    }

    void observe(int op, long long reward) {
        if (!valid(op)) return;
        ++pulls_[op];
        reward_[op] += reward > 0 ? reward : 0;
    }

    int choose_next() const {
        for (int op = 0; op < kShadowOpCount; ++op)
            if (pulls_[op] == 0) return op;
        const long long total = total_observations();
        int best = 0;
        double best_score = -1.0;
        for (int op = 0; op < kShadowOpCount; ++op) {
            const double mean =
                static_cast<double>(reward_[op]) / static_cast<double>(pulls_[op]);
            const double bonus = std::sqrt(
                2.0 * std::log(static_cast<double>(total + 1)) /
                static_cast<double>(pulls_[op]));
            const double score = mean + bonus;
            if (score > best_score) {
                best_score = score;
                best = op;
            }
        }
        return best;
    }

    int best_observed() const {
        int best = -1;
        double best_mean = -1.0;
        for (int op = 0; op < kShadowOpCount; ++op) {
            if (pulls_[op] == 0) continue;
            const double mean =
                static_cast<double>(reward_[op]) / static_cast<double>(pulls_[op]);
            if (mean > best_mean) {
                best_mean = mean;
                best = op;
            }
        }
        return best;
    }

    long long total_observations() const {
        long long total = 0;
        for (int op = 0; op < kShadowOpCount; ++op) total += pulls_[op];
        return total;
    }

    long long total_reward() const {
        long long total = 0;
        for (int op = 0; op < kShadowOpCount; ++op) total += reward_[op];
        return total;
    }

    long long suggestions(int op) const {
        return valid(op) ? suggested_[op] : 0;
    }

    static long long reward_delta(long long before_conf, long long before_cost,
                                  long long after_conf, long long after_cost) {
        const long long before =
            before_conf * kConflictWeight + before_cost;
        const long long after = after_conf * kConflictWeight + after_cost;
        return before > after ? before - after : 0;
    }

 private:
    static constexpr long long kConflictWeight = 1000000000LL;

    static bool valid(int op) {
        return op >= 0 && op < kShadowOpCount;
    }

    long long pulls_[kShadowOpCount] = {0, 0, 0};
    long long reward_[kShadowOpCount] = {0, 0, 0};
    long long suggested_[kShadowOpCount] = {0, 0, 0};
};

class WinnerLns {
   public:
    WinnerLns(const L::Grid& grid, const std::vector<int>& goals, L::CostToGo h,
              const std::vector<std::uint8_t>& frozen, std::uint32_t seed,
              WLnsConfig cfg = {})
        : grid_(grid), C_(grid.cells()), astar_(grid) {
        reset_problem(goals, std::move(h), frozen, seed, cfg);
    }

    void reset_problem(const std::vector<int>& goals, L::CostToGo h,
                       const std::vector<std::uint8_t>& frozen,
                       std::uint32_t seed, WLnsConfig cfg) {
        goals_ = goals;
        h_ = std::move(h);
        frozen_ = frozen;
        N_ = static_cast<int>(goals_.size());
        W_ = cfg.window;
        cfg_ = cfg;
        rng_.seed(seed);
        pibt_ = std::make_unique<L::LacamPibt>(grid_, goals_, h_, seed,
                                               L::PibtConfig{}, &frozen_);
        if (gp_h_) pibt_->set_agent_heuristic(gp_h_);
        ptab_.reset(grid_, W_, N_);
        astar_.reset(W_);
        ensure_buffers();
    }

    // ---- INIT (review S2): a COLLISION-FREE PIBT rollout, so the LNS starts at
    //      conf=0 and spends the whole budget reducing COST instead of first
    //      clawing collisions down (the soft-PP init started conf>0 and 400
    //      agents could not reach 0 in-budget -> committed=0). PIBT's priority
    //      inheritance + push gives a valid joint plan every step.
    void init(const L::Config& starts) {
        paths_.assign(N_, Path(static_cast<std::size_t>(W_ + 1), L::State{0, 0}));
        for (int i = 0; i < N_; ++i) paths_[i][0] = starts[i];
        std::vector<int> order = priority_order(starts);
        L::Config cur = starts;
        for (int t = 0; t < W_; ++t) {
            L::Config nxt(N_, L::State{-1, 0});
            if (!pibt_->set_new_config(cur, nxt, order)) nxt = cur;  // defensive
            for (int i = 0; i < N_; ++i) paths_[i][t + 1] = nxt[i];
            cur = nxt;
        }
        rebuild_cat();
    }

    // ---- PERSISTENCE warm init (winners' LNSSolver.cpp:177): seed paths_ with
    //      the carried (shifted) solution -- matched agents keep their refined
    //      conf=0 sub-plan -- then soft-route only the FEW `replan` agents
    //      (goal changed / delayed / diverged) against the rest. Per-tick cost
    //      is O(replan), not O(N) PIBT, so a 2500-agent map stays in budget and
    //      refinement COMPOUNDS across ticks. `seed[i][0]` must be the true
    //      current start of agent i.
    void init_from(const std::vector<Path>& seed, const std::vector<int>& replan) {
        paths_ = seed;
        rebuild_cat();
        for (int a : replan) {
            if (frozen_[a]) continue;  // pinned: keep its wait placeholder
            remove_from_cat(a, paths_[a]);
            // HARD (conf=0) repair when pp_repair is on, so the WARM seed is
            // collision-free BY CONSTRUCTION and the gate's valid_seed conf=0
            // safety net KEEPS it -- instead of discarding to a cold PIBT rollout
            // that loses all cross-tick refinement (the measured warm=0 on 90/94
            // ticks). Hard PP can fail (boxed); fall back to the soft repair,
            // which always returns a path, so a stubborn agent never corrupts the
            // seed (it stays the only residual conflict for improve() to clear).
            TimeSpaceAStarResult r = repair_path(a, paths_[a][0], cfg_.pp_repair);
            if (cfg_.pp_repair && !r.found)
                r = repair_path(a, paths_[a][0], false);
            paths_[a] = std::move(r.path);
            add_to_cat(a, paths_[a]);
        }
    }

    // PIBT priority order: farthest-from-goal first (high-contention agents pick
    // first), ties by id for determinism.
    std::vector<int> priority_order(const L::Config& cur) const {
        std::vector<int> order(N_);
        std::iota(order.begin(), order.end(), 0);
        std::vector<int> key(N_);
        for (int i = 0; i < N_; ++i) key[i] = hcost(i, cur[i].loc, cur[i].ori);
        std::sort(order.begin(), order.end(), [&](int a, int b) {
            return key[a] != key[b] ? key[a] > key[b] : a < b;
        });
        return order;
    }

    // ---- ANYTIME destroy-repair. Each iteration: pull K movable agents out of
    //      the reservation, re-plan them (PP order) against the rest, and accept
    //      the new joint solution iff (total collisions, then total path cost)
    //      improves lexicographically. Keeps the best-so-far.
    WLnsResult improve(long long budget_us, long long maximum_iterations = 0) {
        const auto t0 = std::chrono::steady_clock::now();
        WLnsResult res;
        res.init_conf = total_conflicts();
        res.init_cost = total_cost();
        long long best_conf = res.init_conf, best_cost = res.init_cost;

        // ---- SIMULATED ANNEALING (LORR_WLNS_SA). Strict greedy hill-climbs the
        //      (collisions, cost) objective and stalls on the conf=0 plateau
        //      (memory: "4x iters don't accumulate"). SA accepts a WORSENING
        //      destroy-repair with probability exp(-delta/T), T cooled linearly
        //      T0 -> 0 over the budget, so early iterations explore and late
        //      ones converge. `cur_*` is the SA incumbent (may worsen); `best_*`
        //      + `best_paths` is the best-ever, restored at the end so the
        //      RETURNED plan is never worse than the start. Gate OFF => behaviour
        //      is byte-identical to the prior strict greedy (no `s_sa` branch).
        static const bool s_sa = [] {
            const char* p = std::getenv("LORR_WLNS_SA");
            return p && (std::strcmp(p, "on") == 0 || std::strcmp(p, "1") == 0);
        }();
        static const double s_sa_t0 = [] {
            const char* p = std::getenv("LORR_WLNS_SA_T0");
            const double v = p ? std::atof(p) : 0.0;
            return v > 0.0 ? v : 1000.0;  // default temperature (cost units)
        }();
        const auto obj = [](long long cf, long long ct) -> double {
            // collisions dominate any cost difference (cost < 1e9 in-window).
            return static_cast<double>(cf) * 1e9 + static_cast<double>(ct);
        };
        long long cur_conf = best_conf, cur_cost = best_cost;  // SA incumbent
        std::vector<Path> best_paths;          // best-ever snapshot (SA only)
        if (s_sa) best_paths = paths_;
        std::uniform_real_distribution<double> u01(0.0, 1.0);
        BanditShadow bandit_shadow;

        std::vector<int> movable;
        for (int i = 0; i < N_; ++i)
            if (!frozen_[i]) movable.push_back(i);

        long long iters = 0;
        const long long deadline_check_stride =
            std::max(1, cfg_.deadline_check_stride);
        while (!movable.empty()) {
            if (maximum_iterations > 0 && iters >= maximum_iterations) break;
            if ((iters % deadline_check_stride) == 0 && budget_us > 0 &&
                elapsed_us(t0) * 10 >= budget_us * 9)
                break;
            ++iters;
#if ENABLE_TICK_DUMP
            SolverStats::inc(SolverStats::kLnsCandidates);
#endif
            const bool have_conf = best_conf > 0;
            const int actual_shadow_op =
                have_conf ? kShadowConflict : kShadowRandom;
            const int suggested_shadow_op = bandit_shadow.choose_next();
            bandit_shadow.note_suggestion(suggested_shadow_op);
            const long long before_conf = total_conflicts();
            const long long before_cost = total_cost();

            const std::vector<int> nbhd = select(movable, have_conf);

            // remove the neighbourhood from the reservation, re-plan in a random
            // priority order, re-insert.
            std::vector<Path> old_paths;
            old_paths.reserve(nbhd.size());
            for (int a : nbhd) {
                old_paths.push_back(paths_[a]);
                remove_from_cat(a, paths_[a]);
                ++res.delta_updates;
            }
            std::vector<int> ord = nbhd;
            std::shuffle(ord.begin(), ord.end(), rng_);
            std::vector<int> inserted;
            bool repair_ok = true;
            for (int a : ord) {
                TimeSpaceAStarResult path_result =
                    repair_path(a, paths_[a][0], cfg_.pp_repair);
                if (cfg_.pp_repair && !path_result.found) {
                    repair_ok = false;
                    ++res.pp_failures;
                    break;
                }
                paths_[a] = std::move(path_result.path);
                add_to_cat(a, paths_[a]);
                inserted.push_back(a);
                ++res.delta_updates;
            }

            const long long c = total_conflicts(), k = total_cost();
#if ENABLE_TICK_DUMP
            const long long prev_cost = s_sa ? cur_cost : best_cost;
#endif
            bool accept;
            if (!s_sa) {
                // ---- strict greedy (lexicographic conf-then-cost) UNCHANGED.
                accept = c < best_conf || (c == best_conf && k < best_cost);
                if (cfg_.pp_repair) {
                    ++res.pp_repairs;
                    accept =
                        repair_ok && c == 0 && (best_conf > 0 || k < best_cost);
                }
                if (accept) {
                    best_conf = c;
                    best_cost = k;
                    ++res.accepts;
                }
            } else {
                // ---- SA: accept vs the incumbent; worse moves pass with
                //      probability exp(-delta/T), T cooled to 0 by the budget.
                if (cfg_.pp_repair) ++res.pp_repairs;
                const bool valid = !cfg_.pp_repair || (repair_ok && c == 0);
                if (!valid) {
                    accept = false;
                } else {
                    const double delta = obj(c, k) - obj(cur_conf, cur_cost);
                    if (delta <= 0.0) {
                        accept = true;  // never reject an improvement
                    } else {
                        const double denom =
                            static_cast<double>(budget_us) * 0.9;
                        const double frac =
                            denom > 0.0
                                ? std::min(1.0,
                                           static_cast<double>(elapsed_us(t0)) /
                                               denom)
                                : 1.0;
                        const double T = s_sa_t0 * (1.0 - frac);
                        accept =
                            (T > 1e-9) && (u01(rng_) < std::exp(-delta / T));
                        if (accept) ++res.sa_worse_accepts;  // annealed past it
                    }
                }
                if (accept) {
                    cur_conf = c;
                    cur_cost = k;
                    ++res.accepts;
                    if (obj(c, k) < obj(best_conf, best_cost)) {
                        best_conf = c;
                        best_cost = k;
                        best_paths = paths_;  // snapshot the new best-ever
                    }
                }
            }
            bandit_shadow.observe(
                actual_shadow_op,
                accept ? BanditShadow::reward_delta(
                             before_conf, before_cost, c, k)
                       : 0);
#if ENABLE_TICK_DUMP
            if (accept) {
                SolverStats::inc(SolverStats::kLnsAccepted);
                if (k < prev_cost) {
                    SolverStats::inc(SolverStats::kLnsCostGain, prev_cost - k);
                }
            }
#endif
            if (!accept) {
                // Revert only the touched agents; no O(N*W) CAT rebuild.
                for (int a : inserted) {
                    remove_from_cat(a, paths_[a]);
                    ++res.delta_updates;
                }
                for (std::size_t i = 0; i < nbhd.size(); ++i) {
                    const int a = nbhd[i];
                    paths_[a] = old_paths[i];
                    add_to_cat(a, paths_[a]);
                    ++res.delta_updates;
                }
                ++res.rejects;
#if ENABLE_TICK_DUMP
                SolverStats::inc(SolverStats::kLnsRejected);
#endif
            }
        }
        res.iters = iters;
        // SA may have drifted paths_ to a worse accepted state -- restore the
        // best-ever snapshot and rebuild the CAT so paths()/conflicts()/cost()
        // are CONSISTENT with the reported best (the returned plan is the best).
        if (s_sa) {
            paths_ = std::move(best_paths);
            rebuild_cat();
        }
        res.best_conf = best_conf;
        res.best_cost = best_cost;
        res.bandit_shadow_observations =
            bandit_shadow.total_observations();
        res.bandit_shadow_reward = bandit_shadow.total_reward();
        res.bandit_shadow_best_op = bandit_shadow.best_observed();
        res.bandit_shadow_next_op = bandit_shadow.choose_next();
        res.paths = paths_;
        return res;
    }

    const std::vector<Path>& paths() const { return paths_; }
    long long conflicts() const { return total_conflicts(); }  // for tests/logs
    long long cost() const { return total_cost(); }
    std::size_t edge_table_slots() const { return ptab_.edge_slots(); }
    std::size_t edge_hash_tables() const { return 0; }
    std::size_t dp_buffer_slots() const { return astar_.buffer_slots(); }

   private:
    static constexpr int kInf = 1 << 29;

    int hcost(int a, int loc, int ori) const {
        // Optional per-AGENT flow-guided heuristic (gp_h_ = get_gp_h, distance to
        // the agent's frank_wolfe flow-optimised guide path). #5: whether flow
        // guidance helps SEQUENTIAL-PP repair where it gridlocked joint-DP (194).
        const int d = gp_h_ ? gp_h_(a, loc, ori) : h_(goals_[a], loc, ori);
        return d < 0 ? kInf : d;
    }

   public:
    void set_agent_heuristic(std::function<int(int, int, int)> f) {
        if (pibt_) pibt_->set_agent_heuristic(f);  // flow-guide the INIT rollout
        gp_h_ = std::move(f);          // flow-guide the REPAIR astar
    }
    // The winners' actual flow mechanism (NOT gp_h attraction): a per-MOVE
    // congestion weight cw_(from_loc, dir, to_loc) baked into the objective's
    // edge cost, so minimising the path cost itself REPELS agents off congested
    // edges (head-on + vertex traffic) and SPREADS them -- the structural cure
    // for "sum-of-loss concentrates". Source = a frozen frank_wolfe flow field.
    void set_congestion(std::function<long long(int, int, int)> f) {
        cw_ = std::move(f);
    }

   private:
    static long long elapsed_us(const std::chrono::steady_clock::time_point& t0) {
        return std::chrono::duration_cast<std::chrono::microseconds>(
                   std::chrono::steady_clock::now() - t0)
            .count();
    }
    std::size_t at(int t, int cell) const {
        return static_cast<std::size_t>(t) * C_ + cell;
    }

    void ensure_buffers() {
        astar_.reset(W_);
    }

    void add_to_cat(int a, const Path& p) {
        current_cost_ += path_cost(a, p);
        ptab_.insert_path(a, p);
    }
    void remove_from_cat(int a, const Path& p) {
        current_cost_ -= path_cost(a, p);
        ptab_.delete_path(a, p);
    }
    void rebuild_cat() {
        ptab_.clear();
        current_cost_ = 0;
        for (int i = 0; i < N_; ++i) add_to_cat(i, paths_[i]);
    }

    // collisions on agent a's path against everyone ELSE (vertex, self
    // subtracted) + head-on swaps (the OTHER agent at the cell a is entering is
    // moving back into a's cell). a is never at p[t+1].loc at step t, so mv_
    // there belongs to another agent -- no self-exclusion needed.
    long long total_conflicts() const {
        return ptab_.total_conflicts();
    }
    // path cost = SUM-OF-LOSS: the remaining cost-to-go at EVERY step (review
    // #1). cellh is 0 at the goal cell, so an agent that arrives early pays 0
    // for the rest of the window -- early arrival (= completing the task) is
    // rewarded, unlike the end-only cost that lacam_lns.h already measured at
    // throughput -17% and discarded. No explicit "arrived" flag is needed: the
    // 0-at-goal heuristic makes resting at the goal free (this also dissolves
    // review #4 -- dominance on (conf, sum-of-loss) already prefers arrival).
    long long path_cost(int a, const Path& p) const {
        long long s = 0;
        for (int t = 1; t <= W_; ++t) {
            const int hh = (p[t].loc == goals_[a]) ? 0 : hcost(a, p[t].loc, p[t].ori);
            s += (hh >= kInf) ? (1 << 20) : hh;
            if (cw_ && p[t].loc != p[t - 1].loc && p[t].loc != goals_[a])  // edge
                s += cw_(p[t - 1].loc, p[t - 1].ori, p[t].loc);
        }
        return s;
    }
    long long total_cost() const {
        return current_cost_;
    }

    TimeSpaceAStarResult repair_path(int a, const L::State& start, bool hard) {
        auto h = [&](int loc, int ori) { return hcost(a, loc, ori); };
        auto move_penalty = [&](int from, int ori, int to) -> long long {
            return cw_ ? cw_(from, ori, to) : 0;
        };
        return astar_.search(start, goals_[a], ptab_, hard, h, move_penalty);
    }

    // Destroy heuristic: when collisions remain, seed at the most-collided agent
    // and add random movable agents; once collision-free, a random cluster keeps
    // shortening paths. Returns up to K agents.
    std::vector<int> select(const std::vector<int>& movable, bool have_conf) {
        return neighbor_gen_.select(movable, paths_, ptab_, cfg_.neighbor, rng_,
                                    have_conf);
    }

    const L::Grid& grid_;
    std::vector<int> goals_;
    L::CostToGo h_;
    std::function<int(int, int, int)> gp_h_;  // optional per-agent flow heuristic
    std::function<long long(int, int, int)> cw_;  // optional per-move congestion
    std::vector<std::uint8_t> frozen_;
    int N_, W_, C_;
    WLnsConfig cfg_;
    std::mt19937 rng_;
    std::unique_ptr<L::LacamPibt> pibt_;  // resettable PIBT init state
    PathTable ptab_;
    TimeSpaceAStar astar_;
    NeighborGenerator neighbor_gen_;
    std::vector<Path> paths_;      // current joint solution
    long long current_cost_ = 0;
};

}  // namespace WLns
}  // namespace DPFork
