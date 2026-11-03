#pragma once
// ============================================================================
// src/dp_fork/lacam_pibt.h -- constrained (loc,ori) PIBT successor generator
// with the switchable hindrance + regret tie-break (LLLG, Arita & Okumura).
//
// Given the current configuration and a low-level LNode's pins (some agents
// already assigned their next State), PIBT completes a full collision-free
// successor configuration: every agent takes its best-ranked next State that
// causes no vertex/swap conflict, using priority inheritance (a higher-priority
// agent recursively pushes a lower-priority one out of a cell it wants).
//
// Faithful port of the canonical PIBT (LaCAM3 pibt.cpp) + the LLLG tie-break
// (lllg pibt.cpp:119-167), adapted to (loc,ori):
//   * Occupancy is per CELL (a rotation/wait keeps the agent's cell; only a
//     forward move changes it), so buffers are indexed by loc.
//   * The inheritance guard is `j != i` (another agent holds the target cell),
//     not the orientation-free `u != Q_from[i]`, so a same-cell rotation never
//     self-recurses.
//   * Candidates are ranked by (primary cost-to-go, [hindrance], [regret],
//     random). HINDRANCE(u) = the number of neighbouring agents for whom cell
//     u is a strict-progress cell (taking it would block them) -- the LLLG
//     "practical choice" that, with LNS off, drove its lifelong wins. REGRET is
//     an EWMA of the downstream regret a push induces, accumulated over
//     NUM_REGRET_SAMPLING extra PIBT rounds within the same timestep (0 = off).
//
// Push&swap (is_swap_required/possible) is intentionally deferred: LaCAM's
// high-level backtracking already provides completeness; swap is a later
// quality optimisation. Header-only, framework-independent.
// ============================================================================

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <numeric>
#include <random>
#include <tuple>
#include <utility>
#include <vector>

#include "lacam_grid.h"
#include "lacam_state.h"

namespace DPFork {
namespace Lacam {

// Candidate tie-break order (LLLG --pibt_sort). Default = HindranceRegret.
enum class TieBreak {
    Legacy = 0,           // (cost, random)
    PreferFree = 1,       // (cost, occupied?, random)
    HindranceRegret = 2,  // (cost, hindrance, regret, random)
    RegretHindrance = 3,  // (cost, regret, hindrance, random)
};

struct PibtConfig {
    TieBreak tie_break = TieBreak::HindranceRegret;
    int num_regret_sampling = 0;     // extra PIBT rounds per step (0 = off)
    float new_regret_weight = 0.9f;  // EWMA weight for the regret update
    float hint_bonus = 1000000.0f;   // primary-cost bonus for warm carried moves
    bool swap = true;                // PIBT push&swap (deadlock resolution)
    bool deferred_vacate = false;    // SM1 PushIntent, opt-in for init rollouts
    float push_intent_bonus = 1000000.0f;  // separate from warm hint slots
};

struct PushIntentStats {
    long long deferred = 0;
    long long completed = 0;
    long long expired = 0;
    long long leaked = 0;
};

class LacamPibt {
   public:
    static constexpr int kMaxCand = 5;  // FW + CR + CCR + W (+ slack)

    LacamPibt(const Grid& grid, const std::vector<int>& goals, CostToGo h,
              uint32_t seed, PibtConfig cfg = {},
              const std::vector<uint8_t>* frozen = nullptr)
        : grid_(grid),
          goals_(goals),
          h_(std::move(h)),
          cfg_(cfg),
          frozen_(frozen),
          N_(static_cast<int>(goals.size())),
          NO_AGENT_(-1),
          occupied_now_(grid.cells(), -1),
          occupied_next_(grid.cells(), -1),
          push_intents_(goals.size()),
          regret_(goals.size()),
          rng_(seed),
          u01_(0.0f, 1.0f) {}

    // Point at the per-agent frozen flags (1 = delayed / non-pushable this
    // step). Used by the lifelong wrapper, which refreshes them each tick.
    void set_frozen(const std::vector<uint8_t>* frozen) { frozen_ = frozen; }

    // Optional per-AGENT heuristic (agent, loc, ori) -> distance, overriding the
    // per-GOAL h_ in the PIBT successor ranking. Flow-guides the INIT rollout
    // (get_gp_h = distance along the frank_wolfe guide path) so the init is no
    // longer a raw-distance gridlock -- the sweep showed init-only=29 vs the
    // flow default ~1145. Empty std::function clears it.
    void set_agent_heuristic(std::function<int(int, int, int)> f) {
        gp_h_ = std::move(f);
    }

    // Warm-start hint: a time-major plan where hint_plan[t+1][i] is the carried
    // next State agent i should prefer while expanding a node at depth t. Invalid
    // states (loc < 0) mean "no hint for this agent". The hint is a preference,
    // not a constraint: vertex/swap legality and priority inheritance still win.
    void set_hint_plan(const std::vector<Config>* hint_plan) {
        hint_plan_ = hint_plan;
    }
    void set_hint_depth(int depth) { hint_depth_ = depth; }
    void reset_hint_stats() {
        hint_checks_ = 0;
        hint_hits_ = 0;
    }
    long long hint_checks() const { return hint_checks_; }
    long long hint_hits() const { return hint_hits_; }

    void reset_push_intents() {
        for (auto& intent : push_intents_) intent.active = false;
    }
    void reset_push_intent_stats() { push_stats_ = PushIntentStats{}; }
    PushIntentStats push_intent_stats() const { return push_stats_; }

    // Complete `Q_to` from `Q_from`. Agents with Q_to[i].loc >= 0 are pinned
    // (LNode constraints) and kept fixed; the rest are filled in priority
    // `order`. Returns true on a full collision-free assignment. Occupancy
    // buffers are restored before returning so the instance is reusable.
    bool set_new_config(const Config& Q_from, Config& Q_to,
                        const std::vector<int>& order) {
        bool success = true;
        free_agents_.clear();
        assigned_agents_.clear();
        begin_push_intent_step(Q_from);

        for (int i = 0; i < N_; ++i) {
            occupied_now_[Q_from[i].loc] = i;
            regret_[i].fill(0.0f);
            // A frozen agent is forced to hold its exact (loc,ori) this step;
            // pinning it makes it a non-pushable obstacle the others route
            // around (the priority-inheritance guard skips pinned agents).
            if (frozen_ != nullptr && (*frozen_)[i] && Q_to[i].loc < 0)
                Q_to[i] = State{Q_from[i].loc, Q_from[i].ori};
            if (Q_to[i].loc >= 0) {
                const int cell = Q_to[i].loc;
                if (occupied_next_[cell] != NO_AGENT_) {  // vertex collision
                    success = false;
                    break;
                }
                const int j = occupied_now_[cell];
                if (j != NO_AGENT_ && j != i && Q_to[j].loc == Q_from[i].loc) {
                    success = false;  // swap collision
                    break;
                }
                occupied_next_[cell] = i;
            } else {
                free_agents_.push_back(i);
            }
        }

        if (success) {
            const int samples = std::max(0, cfg_.num_regret_sampling);
            for (int s = 0; s <= samples; ++s) {
                for (int i : order) {
                    if (Q_to[i].loc < 0 && !funcPIBT(i, Q_from, Q_to).first) {
                        success = false;
                        break;
                    }
                }
                if (!success) break;
                // clear the free agents' tentative decisions to resample, the
                // accumulated regret table steering the next round.
                if (s < samples) {
                    for (int j : free_agents_) {
                        if (Q_to[j].loc >= 0) {
                            occupied_next_[Q_to[j].loc] = NO_AGENT_;
                            Q_to[j] = State{-1, 0};
                        }
                    }
                    assigned_agents_.clear();
                }
            }
        }

        finish_push_intent_step(Q_from, Q_to);
        for (int i = 0; i < N_; ++i) {
            occupied_now_[Q_from[i].loc] = NO_AGENT_;
            if (Q_to[i].loc >= 0) occupied_next_[Q_to[i].loc] = NO_AGENT_;
        }
        assigned_agents_.clear();
        return success;
    }

   private:
    using Key = std::tuple<float, float, float, float>;

    struct PushIntent {
        bool active = false;
        bool created_this_step = false;
        int agent = -1;
        int pushed_by = -1;
        State expected_from{-1, 0};
        State escape{-1, 0};
    };

    void begin_push_intent_step(const Config& Q_from) {
        if (!cfg_.deferred_vacate) {
            reset_push_intents();
            return;
        }
        for (auto& intent : push_intents_) {
            if (!intent.active) continue;
            intent.created_this_step = false;
            if (intent.agent < 0 || intent.agent >= N_ ||
                Q_from[intent.agent] != intent.expected_from) {
                intent.active = false;
                ++push_stats_.leaked;
            }
        }
    }

    void finish_push_intent_step(const Config& Q_from, const Config& Q_to) {
        if (!cfg_.deferred_vacate) return;
        for (auto& intent : push_intents_) {
            if (!intent.active) continue;
            if (intent.created_this_step) {
                intent.created_this_step = false;
                continue;
            }
            if (intent.agent < 0 || intent.agent >= N_) {
                intent.active = false;
                ++push_stats_.leaked;
                continue;
            }
            if (Q_from[intent.agent] != intent.expected_from) {
                intent.active = false;
                ++push_stats_.leaked;
                continue;
            }
            if (Q_to[intent.agent] == intent.escape)
                ++push_stats_.completed;
            else
                ++push_stats_.expired;
            intent.active = false;
        }
    }

    State push_intent_target(int agent) const {
        if (!cfg_.deferred_vacate || agent < 0 || agent >= N_)
            return State{-1, 0};
        const PushIntent& intent = push_intents_[agent];
        return intent.active ? intent.escape : State{-1, 0};
    }

    std::size_t assign_mark() const { return assigned_agents_.size(); }

    void assign_next(int agent, const State& state, Config& Q_to) {
        if (Q_to[agent].loc < 0) assigned_agents_.push_back(agent);
        occupied_next_[state.loc] = agent;
        Q_to[agent] = state;
    }

    void rollback_to(std::size_t mark, Config& Q_to) {
        while (assigned_agents_.size() > mark) {
            const int agent = assigned_agents_.back();
            assigned_agents_.pop_back();
            if (Q_to[agent].loc >= 0 &&
                occupied_next_[Q_to[agent].loc] == agent)
                occupied_next_[Q_to[agent].loc] = NO_AGENT_;
            Q_to[agent] = State{-1, 0};
        }
    }

    bool is_free_escape_cell(int cell, int pusher_cell) const {
        return cell >= 0 && cell != pusher_cell &&
               occupied_now_[cell] == NO_AGENT_ &&
               occupied_next_[cell] == NO_AGENT_;
    }

    bool find_deferred_escape(int pusher, int pushee, const Config& Q_from,
                              State& rotate_to, State& escape_to) const {
        const State cur = Q_from[pushee];
        const int turns[2] = {rotate_cw(cur.ori), rotate_ccw(cur.ori)};
        bool found = false;
        int best_cost = kInf;
        State best_rot{-1, 0};
        State best_escape{-1, 0};
        for (int next_ori : turns) {
            const int escape_cell = grid_.forward_cell(cur.loc, next_ori);
            if (!is_free_escape_cell(escape_cell, Q_from[pusher].loc)) continue;
            const int d = gp_h_ ? gp_h_(pushee, escape_cell, next_ori)
                                : h_(goals_[pushee], escape_cell, next_ori);
            const int cost = d < 0 ? kInf : d;
            if (!found || cost < best_cost) {
                found = true;
                best_cost = cost;
                best_rot = State{cur.loc, next_ori};
                best_escape = State{escape_cell, next_ori};
            }
        }
        if (!found) return false;
        rotate_to = best_rot;
        escape_to = best_escape;
        return true;
    }

    bool accept_deferred_vacate(int pusher, int pushee, const Config& Q_from,
                                Config& Q_to) {
        if (!cfg_.deferred_vacate) return false;
        if (pusher < 0 || pusher >= N_ || pushee < 0 || pushee >= N_)
            return false;
        if (Q_to[pusher].loc >= 0 || Q_to[pushee].loc >= 0) return false;
        if (occupied_next_[Q_from[pusher].loc] != NO_AGENT_) return false;

        State rotate_to{-1, 0};
        State escape_to{-1, 0};
        if (!find_deferred_escape(pusher, pushee, Q_from, rotate_to, escape_to))
            return false;

        assign_next(pusher, Q_from[pusher], Q_to);
        assign_next(pushee, rotate_to, Q_to);
        PushIntent& intent = push_intents_[pushee];
        intent.active = true;
        intent.created_this_step = true;
        intent.agent = pushee;
        intent.pushed_by = pusher;
        intent.expected_from = rotate_to;
        intent.escape = escape_to;
        ++push_stats_.deferred;
        return true;
    }

    // Returns (validity, regret) -- regret is how much worse i's chosen cell is
    // than its best candidate, plus any regret bubbled up from a pushed agent.
    std::pair<bool, int> funcPIBT(int i, const Config& Q_from, Config& Q_to) {
        std::array<Succ, kMaxCand> cands{};
        // Reuse a member buffer: successors() is fully consumed into `cands`
        // before any priority-inheritance recursion, so a shared buffer is
        // safe and removes one heap allocation per agent per expansion.
        std::vector<Succ>& tmp = succ_buf_;
        grid_.successors(Q_from[i], tmp);
        const int K = static_cast<int>(tmp.size());
        for (int k = 0; k < K; ++k) cands[k] = tmp[k];

        const auto cost_of = [&](const State& s) -> int {
            // gp_h_ (per-agent flow-guide distance) overrides the per-goal h_ when
            // installed, so the PIBT init routes along the frank_wolfe guide paths
            // (the flow default's mechanism) instead of raw shortest distance.
            const int d = gp_h_ ? gp_h_(i, s.loc, s.ori) : h_(goals_[i], s.loc, s.ori);
            return d < 0 ? kInf : d;
        };

        // best achievable cost-to-go among candidates (regret baseline)
        int dist_best = kInf;
        for (int k = 0; k < K; ++k) dist_best = std::min(dist_best, cost_of(cands[k].to));

        // Regret is a tie-break only; clamp each candidate's cost-to-go to |V|
        // (the reference DistTable's finite K sentinel) so the unreachable kInf
        // sentinel cannot pollute the EWMA, and saturate the chained sum so a
        // deep push chain cannot overflow a signed int (audit medium).
        const int kReg = grid_.cells();
        const int db_clamped = dist_best >= kReg ? kReg : dist_best;
        const auto reg_of = [&](const State& s) {
            const int c = cost_of(s);
            return (c >= kReg ? kReg : c) - db_clamped;
        };
        const auto reg_sat = [&](int total) {
            return total > kReg ? kReg : (total < -kReg ? -kReg : total);
        };

        // neighbouring agents (in cells orthogonally adjacent to i), for hindrance
        const bool use_hindrance =
            (cfg_.tie_break == TieBreak::HindranceRegret ||
             cfg_.tie_break == TieBreak::RegretHindrance);
        nbr_cells_.clear();
        nbr_agents_.clear();
        if (use_hindrance) {
            grid_.cell_neighbors(Q_from[i].loc, nbr_cells_);
            for (int nc : nbr_cells_) {
                const int j = occupied_now_[nc];
                if (j != NO_AGENT_ && j != i) nbr_agents_.push_back(j);
            }
        }

        // build the sort key for each candidate slot
        std::array<Key, kMaxCand> keys{};
        const State hinted = hint_target(i);
        const bool has_hint = hinted.loc >= 0;
        const State intented = push_intent_target(i);
        const bool has_intent = intented.loc >= 0;
        if (has_hint) ++hint_checks_;
        // LORR_LACAM_FWD: forward-progress tie-break -- prefer a MOVE (Forward,
        // u.loc != current cell) over staying put (Rotate/Wait) when the
        // cost-to-go ties. The orientation-blind weighted h gives Forward and
        // Rotate the same primary, and the default tie-breaks (hindrance/regret)
        // carry no forward bias, so agents spin in place (measured F=74 vs the
        // incumbent's 8165). The incumbent's PIBT already prefers the
        // forward-heading move (default_planner/pibt.cpp:84-98); this gives the
        // LaCAM seed the same bias -- a TrajLNS-free fix for the rotation.
        static const bool s_prefer_fwd = [] {
            const char* p = std::getenv("LORR_LACAM_FWD");
            return p != nullptr &&
                   (std::strcmp(p, "on") == 0 || std::strcmp(p, "1") == 0);
        }();
        for (int k = 0; k < K; ++k) {
            const State u = cands[k].to;
            const bool hint_match = has_hint && u == hinted;
            const bool intent_match = has_intent && u == intented;
            if (hint_match) ++hint_hits_;
            const float primary = static_cast<float>(cost_of(u)) -
                                  (hint_match ? cfg_.hint_bonus : 0.0f) -
                                  (intent_match ? cfg_.push_intent_bonus : 0.0f);
            const float inheri =
                (occupied_now_[u.loc] != NO_AGENT_) ? 1.0f : 0.0f;
            const float hin = use_hindrance ? hindrance(i, u.loc, Q_from) : 0.0f;
            const float reg = regret_[i][k];
            const float tie = u01_(rng_);
            // 1.0 = stayed (Rotate/Wait keep the cell), 0.0 = moved (Forward).
            const float stayed = (u.loc == Q_from[i].loc) ? 1.0f : 0.0f;
            switch (cfg_.tie_break) {
                case TieBreak::PreferFree:
                    keys[k] = s_prefer_fwd ? Key{primary, stayed, inheri, tie}
                                           : Key{primary, inheri, tie, 0.0f};
                    break;
                case TieBreak::HindranceRegret:
                    keys[k] = s_prefer_fwd ? Key{primary, stayed, hin, reg}
                                           : Key{primary, hin, reg, tie};
                    break;
                case TieBreak::RegretHindrance:
                    keys[k] = s_prefer_fwd ? Key{primary, stayed, reg, hin}
                                           : Key{primary, reg, hin, tie};
                    break;
                case TieBreak::Legacy:
                default:
                    keys[k] = s_prefer_fwd ? Key{primary, stayed, tie, 0.0f}
                                           : Key{primary, tie, 0.0f, 0.0f};
                    break;
            }
        }

        std::array<int, kMaxCand> idx{};
        std::iota(idx.begin(), idx.begin() + K, 0);
        std::sort(idx.begin(), idx.begin() + K,
                  [&](int a, int b) { return keys[a] < keys[b]; });

        // PIBT push&swap: if a swap with the agent now occupying i's best cell
        // is required AND possible, reverse i's candidate preference so i yields
        // back toward the puller -- this is what unwinds a corridor deadlock
        // that plain push cannot. After committing the (reversed) top choice we
        // PULL the swap agent into i's vacated cell when it can step there.
        const int target_cell = cands[idx[0]].to.loc;
        const int swap_agent = swap_agent_for(i, Q_from, Q_to, target_cell);
        if (swap_agent != NO_AGENT_)
            std::reverse(idx.begin(), idx.begin() + K);
        const auto swap_operation = [&]() {
            if (swap_agent != NO_AGENT_ && Q_to[swap_agent].loc < 0 &&
                occupied_next_[Q_from[i].loc] == NO_AGENT_) {
                const State sj = Q_from[swap_agent];
                // (loc,ori): the pull is a single FW only if j already faces
                // i's cell; otherwise normal PIBT rotates j toward it next step.
                if (grid_.forward_cell(sj.loc, sj.ori) == Q_from[i].loc) {
                    assign_next(swap_agent, State{Q_from[i].loc, sj.ori}, Q_to);
                }
            }
        };

        for (int t = 0; t < K; ++t) {
            const std::size_t mark = assign_mark();
            const int k = idx[t];
            const State u = cands[k].to;
            const int cell = u.loc;

            if (occupied_next_[cell] != NO_AGENT_) continue;  // vertex conflict

            const int j = occupied_now_[cell];
            if (j != NO_AGENT_ && j != i && Q_to[j].loc == Q_from[i].loc)
                continue;  // swap conflict

            const bool root_can_defer =
                occupied_next_[Q_from[i].loc] == NO_AGENT_;
            assign_next(i, u, Q_to);

            int pushed_regret = 0;
            if (j != NO_AGENT_ && j != i && Q_to[j].loc < 0) {
                const auto res = funcPIBT(j, Q_from, Q_to);
                pushed_regret = res.second;
                regret_[i][k] = (1.0f - cfg_.new_regret_weight) * regret_[i][k] +
                                cfg_.new_regret_weight *
                                    static_cast<float>(pushed_regret);
                if (!res.first) {
                    rollback_to(mark, Q_to);
                    if (root_can_defer &&
                        accept_deferred_vacate(i, j, Q_from, Q_to))
                        return {true, reg_of(Q_from[i])};
                    continue;  // j could not vacate; try i's next
                }
            }

            if (swap_agent != NO_AGENT_ && t == 0) swap_operation();
            return {true, reg_sat(pushed_regret + reg_of(u))};
        }

        // failed to secure any move: stay in place
        assign_next(i, State{Q_from[i].loc, Q_from[i].ori}, Q_to);
        return {false, reg_of(Q_to[i])};
    }

    // HINDRANCE of cell `c` for agent i: how many of i's neighbouring agents
    // would be blocked, i.e. for whom `c` is a strict-progress cell they are not
    // already on.
    float hindrance(int i, int c, const Config& Q_from) const {
        (void)i;
        float h = 0.0f;
        for (int j : nbr_agents_) {
            if (Q_from[j].loc == c) continue;  // j already on c (== u check)
            const int dj_c = cell_cost_to_go(h_, goals_[j], c);
            const int dj_now = cell_cost_to_go(h_, goals_[j], Q_from[j].loc);
            if (dj_c >= 0 && dj_now >= 0 && dj_c < dj_now) h += 1.0f;
        }
        return h;
    }

    // ---- PIBT push&swap (cell-level (loc,ori) port of LaCAM3 pibt.cpp) ------
    // Cell-level cost-to-go for an agent (kInf if unreachable), used for the
    // distance comparisons the swap rule needs.
    int cellD(int agent, int cell) const {
        const int d = cell_cost_to_go(h_, goals_[agent], cell);
        return d < 0 ? kInf : d;
    }
    int cell_degree(int cell) const {
        std::vector<int> nb;
        grid_.cell_neighbors(cell, nb);
        return static_cast<int>(nb.size());
    }
    // A swap is REQUIRED when the pusher is strictly better off at the puller's
    // cell, following the pull chain while it stays a 1-wide corridor.
    bool is_swap_required(int pusher, int puller, int c_pusher_o,
                          int c_puller_o) const {
        int c_pusher = c_pusher_o, c_puller = c_puller_o, tmp = -1;
        std::vector<int> nb;
        while (cellD(pusher, c_puller) < cellD(pusher, c_pusher)) {
            grid_.cell_neighbors(c_puller, nb);
            int n = static_cast<int>(nb.size());
            for (int u : nb) {
                const int ag = occupied_now_[u];
                if (u == c_pusher ||
                    (cell_degree(u) == 1 && ag != NO_AGENT_ && goals_[ag] == u))
                    --n;
                else
                    tmp = u;
            }
            if (n >= 2) return false;
            if (n <= 0) break;
            c_pusher = c_puller;
            c_puller = tmp;
        }
        return (cellD(puller, c_pusher) < cellD(puller, c_puller)) &&
               (cellD(pusher, c_pusher) == 0 ||
                cellD(pusher, c_puller) < cellD(pusher, c_pusher));
    }
    // A swap is POSSIBLE when the pull chain reaches a vertex with >= 2 free
    // branches (room to step aside) before looping.
    bool is_swap_possible(int c_pusher_o, int c_puller_o) const {
        int c_pusher = c_pusher_o, c_puller = c_puller_o, tmp = -1;
        std::vector<int> nb;
        while (c_puller != c_pusher_o) {
            grid_.cell_neighbors(c_puller, nb);
            int n = static_cast<int>(nb.size());
            for (int u : nb) {
                const int ag = occupied_now_[u];
                if (u == c_pusher ||
                    (cell_degree(u) == 1 && ag != NO_AGENT_ && goals_[ag] == u))
                    --n;
                else
                    tmp = u;
            }
            if (n >= 2) return true;
            if (n <= 0) return false;
            c_pusher = c_puller;
            c_puller = tmp;
        }
        return false;
    }
    // The agent i should swap with (NO_AGENT_ if none): the undecided occupant
    // of i's target cell when a swap is required+possible, or the push&swap
    // "clear" case (an occupant of i's own cell wanting to come through).
    int swap_agent_for(int i, const Config& Q_from, const Config& Q_to,
                       int target_cell) const {
        if (!cfg_.swap) return NO_AGENT_;
        const int j = occupied_now_[target_cell];
        if (j != NO_AGENT_ && j != i && Q_to[j].loc < 0 &&
            is_swap_required(i, j, Q_from[i].loc, Q_from[j].loc) &&
            is_swap_possible(Q_from[j].loc, Q_from[i].loc))
            return j;
        if (target_cell != Q_from[i].loc) {
            std::vector<int> nb;
            grid_.cell_neighbors(Q_from[i].loc, nb);
            for (int u : nb) {
                const int k = occupied_now_[u];
                if (k != NO_AGENT_ && target_cell != Q_from[k].loc &&
                    is_swap_required(k, i, Q_from[i].loc, target_cell) &&
                    is_swap_possible(target_cell, Q_from[i].loc))
                    return k;
            }
        }
        return NO_AGENT_;
    }

    State hint_target(int agent) const {
        if (hint_plan_ == nullptr || hint_depth_ + 1 < 0 ||
            static_cast<std::size_t>(hint_depth_ + 1) >= hint_plan_->size())
            return State{-1, 0};
        const Config& next = (*hint_plan_)[static_cast<std::size_t>(hint_depth_ + 1)];
        if (agent < 0 || static_cast<std::size_t>(agent) >= next.size())
            return State{-1, 0};
        return next[static_cast<std::size_t>(agent)];
    }

    static constexpr int kInf = 1 << 29;

    const Grid& grid_;
    const std::vector<int>& goals_;
    CostToGo h_;  // rotation-aware cost-to-go (self-BFS in tests, OrientH in prod)
    std::function<int(int, int, int)> gp_h_;  // optional per-agent flow heuristic
    const std::vector<Config>* hint_plan_ = nullptr;
    int hint_depth_ = 0;
    long long hint_checks_ = 0;
    long long hint_hits_ = 0;
    PibtConfig cfg_;
    const std::vector<uint8_t>* frozen_;  // per-agent freeze flags (or nullptr)
    int N_;
    int NO_AGENT_;
    std::vector<int> occupied_now_;
    std::vector<int> occupied_next_;
    std::vector<PushIntent> push_intents_;
    PushIntentStats push_stats_;
    std::vector<std::array<float, kMaxCand>> regret_;  // per-agent regret EWMA
    std::vector<int> free_agents_;
    std::vector<int> assigned_agents_;
    std::vector<int> nbr_cells_;
    std::vector<int> nbr_agents_;
    std::vector<Succ> succ_buf_;  // reused successor scratch (per funcPIBT call)
    std::mt19937 rng_;
    std::uniform_real_distribution<float> u01_;
};

}  // namespace Lacam
}  // namespace DPFork
