#pragma once
// ============================================================================
// planners/pibt1.h -- "pibt1": the CURRENT-SYSTEM PROXY planner.
//
// Role in the arena: CALIBRATION INSTRUMENT. This planner deliberately
// reproduces the production 1-step PIBT behavior, including its documented
// jam pathology. DO NOT IMPROVE IT -- every "fix" here silently moves the
// baseline that all contender planners are measured against.
//
// Algorithm
//   * One PIBT pass decides one committed op (FW/CR/CCR/W) per agent.
//   * Successor ranking: rotation-aware BFS lower bound over (cell, ori)
//     states to the agent's current errand cell -- the exact same metric the
//     arena uses for the Metrics stretch lower bound (arena_types.h:280-284).
//     The W successor participates in the ranking like any other (its lb is
//     the lb of standing still, so it wins only at the goal or in dead ties).
//   * Random tie-break among equal lower bounds, driven by RAW std::mt19937
//     output seeded from PlannerInput::rng_seed. No std::shuffle and no
//     std::uniform_int_distribution anywhere: their outputs are
//     implementation-defined across stdlibs (arena_types.h:188-192).
//   * Priority aging: agents are processed in order of (episodes spent on the
//     current errand, descending; agent index ascending). Age resets whenever
//     the goal cell changes (errand completed / task switched).
//   * Multi-step rollout: per episode the planner emits up to
//     episode_commit_len ops per agent by RE-RUNNING the 1-step pass against
//     its own predicted positions, mirroring the production multi-step
//     rollout. Chosen ops are applied to a private copy of the configuration
//     and the next pass plans from there. Priorities are fixed for the whole
//     episode (aging advances once per plan() call).
//   * Delay handling (V6 at horizon 0 only): an observed-delayed agent is a
//     forced-W, unpushable wall for rollout step 0. The observation is a 0/1
//     flag (arena_types.h:117-125), so steps >= 1 optimistically assume the
//     delay is over -- the production system is exactly this optimistic.
//   * Irreversible ops: an in-progress op (counter > 0) cannot be cancelled
//     (arena_types.h:101-103), so the rollout starts from the SETTLED state,
//     i.e. the (loc, ori) the in-progress op will land in.
//
// THE PRESERVED PATHOLOGY (normative for this file)
//   Ranking uses ONLY the static BFS lower bound plus a seeded random
//   tie-break: no congestion term, no blocked-cell memory, no yield/backoff.
//   Inside a single pass, vanilla PIBT falls back to the next-ranked
//   successor when the preferred cell cannot be taken or its occupant cannot
//   be pushed (delayed wall, agent already decided to stay, dependency
//   cycle). But the next pass re-ranks FROM SCRATCH, so the same blocked
//   cell wins again: the agent parks in front of the jam and re-requests the
//   same entry step after step instead of detouring, and corridor jams
//   self-sustain. The arena exists to measure how much better contenders do
//   against exactly this behavior, so the pathology must survive refactors.
//
// Standalone note: the rotation-aware BFS oracle is implemented locally (in
// namespace arena::pibt1_detail) so this header compiles against
// arena_types.h alone. If a shared arena_grid.h oracle lands later it must
// produce the identical step counts (FW/CR/CCR each cost 1 step).
// ============================================================================

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <numeric>
#include <random>
#include <unordered_map>
#include <vector>

#include "../arena_types.h"

namespace arena {
namespace pibt1_detail {

// Unreachable sentinel; small enough that lb arithmetic can never overflow.
constexpr std::int32_t kUnreach = 0x3FFFFFFF;

// ----------------------------------------------------------------------------
// LbOracle -- rotation-aware BFS lower-bound tables, one per goal cell.
// dist[(cell << 2) | ori] = minimum number of planner steps (FW/CR/CCR, each
// cost 1) from (cell, ori) to the goal cell with any arrival orientation.
// Built by backward BFS over the reversed (cell, ori) graph. Tables are
// cached per goal with deterministic LRU eviction (stamps are unique, so the
// arg-min scan does not depend on unordered_map iteration order).
// ----------------------------------------------------------------------------
class LbOracle {
 public:
  void attach(const Grid* grid, std::size_t capacity) {
    if (grid_ != grid) {
      grid_ = grid;
      cache_.clear();
      tick_ = 0;
    }
    cap_ = capacity < 2 ? 2 : capacity;
  }

  bool attached_to(const Grid* grid) const { return grid_ == grid; }

  // Returns the table for `goal`, building it on a miss. Pointer stability:
  // std::unordered_map nodes are address-stable and only OTHER entries can
  // be evicted, so a returned pointer stays valid as long as fewer than
  // (capacity - 1) other tables are requested afterwards.
  const std::int32_t* table(int goal) {
    auto it = cache_.find(goal);
    if (it == cache_.end()) {
      if (cache_.size() >= cap_) {
        auto victim = cache_.begin();
        for (auto jt = cache_.begin(); jt != cache_.end(); ++jt) {
          if (jt->second.stamp < victim->second.stamp) victim = jt;
        }
        cache_.erase(victim);
      }
      Entry e;
      build(goal, e.dist);
      it = cache_.emplace(goal, std::move(e)).first;
    }
    it->second.stamp = ++tick_;
    return it->second.dist.data();
  }

  std::int32_t at(const std::int32_t* t, int loc, int ori) const {
    return t[(static_cast<std::size_t>(loc) << 2) |
             static_cast<std::size_t>(ori & 3)];
  }

 private:
  struct Entry {
    std::vector<std::int32_t> dist;
    std::uint64_t stamp = 0;
  };

  void build(int goal, std::vector<std::int32_t>& d) const {
    const Grid& g = *grid_;
    d.assign(static_cast<std::size_t>(g.size()) * 4u, kUnreach);
    if (!g.walkable(goal)) return;  // table stays all-unreachable
    std::vector<std::int32_t> q;
    q.reserve(d.size());
    for (int o = 0; o < 4; ++o) {
      d[static_cast<std::size_t>((goal << 2) | o)] = 0;
      q.push_back(static_cast<std::int32_t>((goal << 2) | o));
    }
    for (std::size_t head = 0; head < q.size(); ++head) {
      const int s = q[head];
      const int c = s >> 2;
      const int o = s & 3;
      const std::int32_t nd = d[static_cast<std::size_t>(s)] + 1;
      // Rotation predecessors: (c, o-1) --CR--> (c, o), (c, o+1) --CCR-->.
      relax(d, q, (c << 2) | ((o + 3) & 3), nd);
      relax(d, q, (c << 2) | ((o + 1) & 3), nd);
      // FW predecessor: cell p with neighbor(p, o) == c (handles walls and
      // the east/west row-wrap guards inside Grid::neighbor).
      const int p = c - move_delta(o, g.cols);
      if (g.in_bounds(p) && g.walkable(p) && g.neighbor(p, o) == c) {
        relax(d, q, (p << 2) | o, nd);
      }
    }
  }

  static void relax(std::vector<std::int32_t>& d, std::vector<std::int32_t>& q,
                    int s, std::int32_t nd) {
    if (d[static_cast<std::size_t>(s)] > nd) {
      d[static_cast<std::size_t>(s)] = nd;
      q.push_back(static_cast<std::int32_t>(s));
    }
  }

  const Grid* grid_ = nullptr;
  std::size_t cap_ = 2;
  std::uint64_t tick_ = 0;
  std::unordered_map<int, Entry> cache_;
};

// Settle an agent's start state through its irreversible in-progress op:
// once counter > 0 the op WILL complete (arena_types.h:101-103), so planning
// starts from the post-completion (loc, ori).
inline void settle_start(const Grid& g, const AgentState& s, int& loc,
                         int& ori) {
  loc = s.loc;
  ori = s.ori & 3;
  if (!s.mid_action()) return;
  switch (s.current_action) {
    case FW: {
      const int nb = g.neighbor(loc, ori);
      if (nb >= 0) loc = nb;  // nb < 0 cannot happen for a committed FW
      break;
    }
    case CR:
      ori = (ori + 1) & 3;
      break;
    case CCR:
      ori = (ori + 3) & 3;
      break;
    default:
      break;  // W / NA: no displacement
  }
}

}  // namespace pibt1_detail

// ----------------------------------------------------------------------------
// Pibt1Planner
// ----------------------------------------------------------------------------
class Pibt1Planner final : public Planner {
 public:
  const char* name() const override { return "pibt1"; }

  void init(const Grid& grid, int num_agents, const SimConfig& cfg) override {
    (void)cfg;  // pibt1 plans in unit steps; no kinematic constants needed
    bind(grid, num_agents);
  }

  PlannerOutput plan(const PlannerInput& in) override {
    const auto t0 = std::chrono::steady_clock::now();
    const Grid& g = *in.grid;
    const std::vector<AgentState>& st = *in.states;
    const std::vector<int>& goals = *in.goals;
    const int n = static_cast<int>(st.size());
    if (!oracle_.attached_to(&g) || static_cast<int>(age_.size()) != n) {
      bind(g, n);  // defensive re-bind if init() was skipped or n changed
    }

    // The ONLY entropy source (arena_types.h:225-226); raw draws only.
    std::mt19937 rng(
        static_cast<std::uint32_t>(in.rng_seed ^ (in.rng_seed >> 32)));

    PlannerOutput out;
    out.ops.assign(static_cast<std::size_t>(n), {});
    if (n == 0) return out;

    // Start configuration (settled) + observed delay flags.
    for (int i = 0; i < n; ++i) {
      pibt1_detail::settle_start(g, st[i], cur_loc_[i], cur_ori_[i]);
      delayed_[i] = static_cast<std::uint8_t>(st[i].delay_remaining > 0);
    }

    // Priority aging + per-agent lb tables. Cache capacity is 2n+16 >= n+1,
    // so building this episode's <= n tables only evicts past-episode
    // entries; pointers fetched below stay valid for the whole call.
    for (int i = 0; i < n; ++i) {
      const int gl = i < static_cast<int>(goals.size()) ? goals[i] : -1;
      if (gl != last_goal_[i]) {
        age_[i] = 0;  // new errand: aged priority resets (goal changed)
        last_goal_[i] = gl;
      } else if (gl >= 0) {
        ++age_[i];  // still chasing the same errand: priority grows
      }
      tab_[i] = (gl >= 0 && g.walkable(gl)) ? oracle_.table(gl) : nullptr;
    }

    // Fixed processing order for all passes of this episode.
    std::iota(order_.begin(), order_.end(), 0);
    std::sort(order_.begin(), order_.end(), [this](int a, int b) {
      if (age_[a] != age_[b]) return age_[a] > age_[b];
      return a < b;
    });

    // Multi-step rollout: commit_len repetitions of the 1-step pass against
    // our own predicted positions (the production-style rollout).
    const int commit = in.episode_commit_len < 1 ? 1 : in.episode_commit_len;
    for (int step = 0; step < commit; ++step) {
      if (step > 0 && in.budget_us > 0) {
        const std::int64_t el = elapsed_us(t0);
        if (el * 10 >= in.budget_us * 9) break;  // 90% guard: keep partials
      }
      run_pass(g, step, rng);
      for (int i = 0; i < n; ++i) {
        out.ops[static_cast<std::size_t>(i)].push_back(act_[i]);
        switch (act_[i]) {
          case FW:
            cur_loc_[i] = target_[i];
            break;
          case CR:
            cur_ori_[i] = (cur_ori_[i] + 1) & 3;
            break;
          case CCR:
            cur_ori_[i] = (cur_ori_[i] + 3) & 3;
            break;
          default:
            break;  // W: no change
        }
      }
    }
    return out;
  }

 private:
  struct Cand {
    Action act;
    int cell;
    std::int32_t lb;
    std::uint32_t tie;
  };

  void bind(const Grid& grid, int n) {
    grid_ref_ = &grid;
    oracle_.attach(&grid, static_cast<std::size_t>(2 * n + 16));
    const std::size_t un = static_cast<std::size_t>(n);
    age_.assign(un, 0);
    last_goal_.assign(un, -2);  // -2 differs from any cell and from idle (-1)
    cur_loc_.assign(un, -1);
    cur_ori_.assign(un, 0);
    delayed_.assign(un, 0);
    tab_.assign(un, nullptr);
    order_.assign(un, 0);
    phase_.assign(un, 0);
    act_.assign(un, W);
    target_.assign(un, -1);
    occupant_.assign(static_cast<std::size_t>(grid.size()), -1);
    claimed_.assign(static_cast<std::size_t>(grid.size()), -1);
  }

  static std::int64_t elapsed_us(
      const std::chrono::steady_clock::time_point& t0) {
    return std::chrono::duration_cast<std::chrono::microseconds>(
               std::chrono::steady_clock::now() - t0)
        .count();
  }

  std::int32_t lb_at(const std::int32_t* t, int loc, int ori) const {
    return t != nullptr ? oracle_.at(t, loc, ori) : 0;
  }

  // Idle agents (goal == -1) hold still deterministically (no rng draws);
  // they move only when pushed by a prioritized agent.
  static std::uint32_t idle_rank(Action a) {
    switch (a) {
      case W:
        return 0;
      case CR:
        return 1;
      case CCR:
        return 2;
      default:
        return 3;  // FW last: do not wander
    }
  }

  // One 1-step PIBT pass over the current predicted configuration.
  void run_pass(const Grid& g, int step, std::mt19937& rng) {
    (void)g;
    const int n = static_cast<int>(cur_loc_.size());
    std::fill(occupant_.begin(), occupant_.end(), -1);
    std::fill(claimed_.begin(), claimed_.end(), -1);
    for (int i = 0; i < n; ++i) {
      occupant_[static_cast<std::size_t>(cur_loc_[i])] = i;
      phase_[i] = 0;
      act_[i] = W;
      target_[i] = cur_loc_[i];
    }
    // V6 at horizon 0: observed-delayed agents are forced-W, unpushable
    // walls for THIS step only (0/1 observation, arena_types.h:117-125).
    if (step == 0) {
      for (int i = 0; i < n; ++i) {
        if (delayed_[i] != 0) {
          phase_[i] = 2;
          claimed_[static_cast<std::size_t>(cur_loc_[i])] = i;
        }
      }
    }
    for (int k = 0; k < n; ++k) {
      const int i = order_[static_cast<std::size_t>(k)];
      if (phase_[i] == 0) pibt_rec(i, /*pusher=*/-1, rng);
    }
  }

  // Vanilla PIBT recursion. Returns true iff agent i committed a candidate
  // (possibly after pushing a lower-priority occupant out of the way).
  bool pibt_rec(int i, int pusher, std::mt19937& rng) {
    const Grid& g = *grid_ref_;
    phase_[i] = 1;  // in recursion: encountering this agent again = cycle
    const int c = cur_loc_[i];
    const int o = cur_ori_[i];
    const std::int32_t* t = tab_[i];

    Cand cands[4];
    int nc = 0;
    const int nb = g.neighbor(c, o);
    if (nb >= 0) cands[nc++] = Cand{FW, nb, lb_at(t, nb, o), 0u};
    cands[nc++] = Cand{CR, c, lb_at(t, c, (o + 1) & 3), 0u};
    cands[nc++] = Cand{CCR, c, lb_at(t, c, (o + 3) & 3), 0u};
    cands[nc++] = Cand{W, c, lb_at(t, c, o), 0u};
    if (t != nullptr) {
      // Seeded random tie-break, raw mt19937 output, fixed draw order.
      for (int x = 0; x < nc; ++x) {
        cands[x].tie = static_cast<std::uint32_t>(rng());
      }
    } else {
      for (int x = 0; x < nc; ++x) cands[x].tie = idle_rank(cands[x].act);
    }
    // PATHOLOGY ANCHOR: ranking is (static lb, random tie) and NOTHING else.
    std::sort(cands, cands + nc, [](const Cand& a, const Cand& b) {
      if (a.lb != b.lb) return a.lb < b.lb;
      if (a.tie != b.tie) return a.tie < b.tie;
      return static_cast<int>(a.act) < static_cast<int>(b.act);
    });

    for (int x = 0; x < nc; ++x) {
      const int tc = cands[x].cell;
      if (claimed_[static_cast<std::size_t>(tc)] != -1) continue;
      if (pusher >= 0 && tc == cur_loc_[pusher]) continue;  // no swap (V2)
      const int j = occupant_[static_cast<std::size_t>(tc)];
      if (j != -1 && j != i) {
        if (phase_[j] == 1) continue;  // dependency cycle: reject candidate
        if (phase_[j] == 2) {
          if (target_[j] == cur_loc_[j]) continue;  // decided stayer blocks
          // Decided mover vacates tc this step: same-step following (V3).
        } else {
          claimed_[static_cast<std::size_t>(tc)] = i;  // reserve, then push j
          if (!pibt_rec(j, i, rng)) {
            // Push failed. NO jam memory is recorded anywhere: the next
            // pass/episode will rank and request this exact cell again.
            claimed_[static_cast<std::size_t>(tc)] = -1;
            continue;
          }
        }
      }
      claimed_[static_cast<std::size_t>(tc)] = i;
      act_[i] = cands[x].act;
      target_[i] = tc;
      phase_[i] = 2;
      return true;
    }
    // Every candidate rejected: forced stay (vanilla PIBT failure mode).
    // occupant_ plus phase==2 keeps this cell blocked for everyone else.
    act_[i] = W;
    target_[i] = cur_loc_[i];
    phase_[i] = 2;
    return false;
  }

  pibt1_detail::LbOracle oracle_;
  // bind() records the grid here so pibt_rec avoids an extra parameter.
  const Grid* grid_ref_ = nullptr;

  // Cross-episode state (the proxy is stateful, like the real system).
  std::vector<std::int64_t> age_;
  std::vector<int> last_goal_;

  // Per-episode rollout state.
  std::vector<int> cur_loc_;
  std::vector<int> cur_ori_;
  std::vector<std::uint8_t> delayed_;
  std::vector<const std::int32_t*> tab_;
  std::vector<int> order_;

  // Per-pass scratch.
  std::vector<std::uint8_t> phase_;  // 0 undecided, 1 in recursion, 2 done
  std::vector<Action> act_;
  std::vector<int> target_;
  std::vector<int> occupant_;  // cell -> agent at cell this pass, or -1
  std::vector<int> claimed_;   // cell -> agent that reserved it, or -1
};

}  // namespace arena
