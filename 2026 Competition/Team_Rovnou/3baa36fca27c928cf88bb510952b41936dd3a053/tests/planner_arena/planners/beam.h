#pragma once
// ============================================================================
// planners/beam.h -- "beam": joint macro beam search baseline (AHC-style).
//
// Design choices (kept simple but honest):
//
//  * SEARCH SPACE: joint configurations ((loc, ori) for every agent) at
//    planner-step granularity. Depth = episode_commit_len, beam width 64.
//
//  * EXPANSION: a node cannot enumerate 4^n joint moves, so each node
//    generates kCandPerNode candidate joint moves with a sequential
//    randomized-greedy pass: agents are placed one at a time (candidate 0 in
//    agent-index order, the others in a seeded-shuffled order); each agent
//    picks its best FEASIBLE action ranked by the rotation-aware BFS lower
//    bound with a seeded random tie-break. Two diversity sources feed the
//    beam: (1) placement-order shuffling -- different orders resolve
//    contested cells differently -- and (2) epsilon-exploration in the
//    second half of the candidates (kExploreFrom..), where an agent takes
//    its SECOND-best feasible action with probability 1/8. Without (2) a
//    pure greedy pass can never start a detour whose first step worsens the
//    lower bound; the beam's cumulative scoring is what decides whether
//    such a detour pays off within the horizon.
//
//  * FEASIBILITY (predictive, conservative): FW may only enter a cell that
//    (a) is not occupied by an agent that has not yet vacated it in this
//    candidate, and (b) is not already claimed as another agent's target.
//    Same-step trains are allowed when the leader happens to be placed
//    earlier in the order; swaps are structurally impossible under (a).
//    Rotations and waits are always placeable. The arena's kinematic layer
//    (V1-V6, arena_types.h:369-426) is stricter than this model -- being
//    conservative on FW is the honest side of that gap, and residual
//    optimism (e.g. trains the sim later vetoes) just costs the plan a
//    vetoed tick, never a crash.
//
//  * SCORING (lower-bound deltas + collision penalties, nothing else):
//    node score = parent score
//               + sum over agents of (lb(before) - lb(after)) in steps
//               - kConflictPenalty for each agent whose TOP-ranked move was
//                 blocked by another agent (collision pressure signal).
//
//  * DEDUP: Zobrist-style 64-bit hash of the joint configuration -- XOR of
//    splitmix64-mixed (agent index, cell, ori) keys -- prunes duplicate
//    nodes within a layer (function-mixed, no tables: zero memory, exactly
//    as deterministic).
//
//  * BUDGET: steady_clock is checked before every node expansion; cutoff at
//    85% of budget_us. On cutoff the partially built layer is discarded and
//    the best node of the last COMPLETED layer is returned (best-so-far).
//    If not even depth 1 completes, every agent gets {W}.
//
//  * DELAY (V6 at horizon 0): observed-delayed agents are pinned to W at
//    depth 1 only -- the observation is a 0/1 flag (arena_types.h:117-125).
//
//  * IRREVERSIBLE OPS: start states are settled through any in-progress op
//    (arena_types.h:101-103) before the search.
//
//  * DETERMINISM: single mt19937 seeded from PlannerInput::rng_seed, raw
//    output only (no std::shuffle / std distributions), consumed in a fixed
//    order; stable_sort on scores; unordered containers used for membership
//    only, never iterated.
//
// Standalone note: the rotation-aware BFS oracle is implemented locally (in
// namespace arena::beam_detail) so this header compiles against
// arena_types.h alone, and stays ODR-separate from pibt1.h's copy.
// ============================================================================

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <numeric>
#include <random>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "../arena_types.h"

namespace arena {
namespace beam_detail {

constexpr std::int32_t kUnreach = 0x3FFFFFFF;

// splitmix64 finalizer (same shape as arena_types.h split_seed; local copy
// so the hash domain is independent of the seed-derivation domain).
inline std::uint64_t mix64(std::uint64_t z) {
  z += 0x9E3779B97F4A7C15ull;
  z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
  z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
  return z ^ (z >> 31);
}

// Fisher-Yates with raw mt19937 draws (std::shuffle is implementation-
// defined across stdlibs; modulo bias is irrelevant for ordering diversity).
inline void det_shuffle(std::vector<int>& v, std::mt19937& rng) {
  for (std::size_t k = v.size(); k > 1; --k) {
    const std::size_t j = static_cast<std::size_t>(rng() % k);
    std::swap(v[k - 1], v[j]);
  }
}

// Rotation-aware BFS lower-bound tables, one per goal cell (see pibt1.h for
// the twin implementation; both must produce identical step counts).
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
    if (!g.walkable(goal)) return;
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
      relax(d, q, (c << 2) | ((o + 3) & 3), nd);
      relax(d, q, (c << 2) | ((o + 1) & 3), nd);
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

// Settle through the irreversible in-progress op (arena_types.h:101-103).
inline void settle_start(const Grid& g, const AgentState& s, int& loc,
                         int& ori) {
  loc = s.loc;
  ori = s.ori & 3;
  if (!s.mid_action()) return;
  switch (s.current_action) {
    case FW: {
      const int nb = g.neighbor(loc, ori);
      if (nb >= 0) loc = nb;
      break;
    }
    case CR:
      ori = (ori + 1) & 3;
      break;
    case CCR:
      ori = (ori + 3) & 3;
      break;
    default:
      break;
  }
}

}  // namespace beam_detail

// ----------------------------------------------------------------------------
// BeamPlanner
// ----------------------------------------------------------------------------
class BeamPlanner final : public Planner {
 public:
  const char* name() const override { return "beam"; }

  void init(const Grid& grid, int num_agents, const SimConfig& cfg) override {
    (void)cfg;  // beam plans in unit steps; no kinematic constants needed
    bind(grid, num_agents);
  }

  PlannerOutput plan(const PlannerInput& in) override {
    const auto t0 = std::chrono::steady_clock::now();
    const Grid& g = *in.grid;
    const std::vector<AgentState>& st = *in.states;
    const std::vector<int>& goals = *in.goals;
    const int n = static_cast<int>(st.size());
    if (!oracle_.attached_to(&g) || static_cast<int>(delayed_.size()) != n) {
      bind(g, n);  // defensive re-bind if init() was skipped or n changed
    }

    PlannerOutput out;
    out.ops.assign(static_cast<std::size_t>(n), {});
    if (n == 0) return out;

    std::mt19937 rng(
        static_cast<std::uint32_t>(in.rng_seed ^ (in.rng_seed >> 32)));

    // Root node: settled start configuration; observed delay flags; tables.
    Node root;
    root.loc.resize(static_cast<std::size_t>(n));
    root.ori.resize(static_cast<std::size_t>(n));
    root.act.assign(static_cast<std::size_t>(n),
                    static_cast<std::uint8_t>(W));
    root.parent = -1;
    root.score = 0.0;
    for (int i = 0; i < n; ++i) {
      int lc = -1;
      int oo = 0;
      beam_detail::settle_start(g, st[i], lc, oo);
      root.loc[static_cast<std::size_t>(i)] = lc;
      root.ori[static_cast<std::size_t>(i)] = static_cast<std::int8_t>(oo);
      delayed_[static_cast<std::size_t>(i)] =
          static_cast<std::uint8_t>(st[i].delay_remaining > 0);
    }
    root.hash = joint_hash(root);
    for (int i = 0; i < n; ++i) {
      const int gl = i < static_cast<int>(goals.size()) ? goals[i] : -1;
      // Capacity 2n+16 >= n+1: this episode's table builds can only evict
      // past-episode entries, so the pointers stay valid for this call.
      tab_[static_cast<std::size_t>(i)] =
          (gl >= 0 && g.walkable(gl)) ? oracle_.table(gl) : nullptr;
    }

    const int depth_max = in.episode_commit_len < 1 ? 1
                                                    : in.episode_commit_len;
    const auto time_up = [&]() -> bool {
      if (in.budget_us <= 0) return false;  // unset budget: bounded by depth
      const std::int64_t el =
          std::chrono::duration_cast<std::chrono::microseconds>(
              std::chrono::steady_clock::now() - t0)
              .count();
      return el * 100 >= in.budget_us * 85;  // 85% cutoff: leave headroom
    };

    // Beam layers; layers[d] holds the (sorted, truncated) frontier at
    // depth d. layers[0] = {root}.
    std::vector<std::vector<Node>> layers;
    layers.reserve(static_cast<std::size_t>(depth_max) + 1);
    layers.emplace_back();
    layers.back().push_back(std::move(root));

    std::unordered_set<std::uint64_t> seen;
    for (int d = 1; d <= depth_max; ++d) {
      if (time_up()) break;
      const std::vector<Node>& cur = layers.back();
      std::vector<Node> next;
      next.reserve(cur.size() * static_cast<std::size_t>(kCandPerNode));
      seen.clear();
      bool aborted = false;
      for (std::size_t pi = 0; pi < cur.size(); ++pi) {
        if (time_up()) {  // checked once per node expansion batch
          aborted = true;
          break;
        }
        for (int ci = 0; ci < kCandPerNode; ++ci) {
          Node nd;
          gen_candidate(g, cur[pi], static_cast<int>(pi), d, ci, rng, nd);
          if (!seen.insert(nd.hash).second) continue;  // duplicate config
          next.push_back(std::move(nd));
        }
      }
      if (aborted || next.empty()) break;  // best-so-far = last full layer
      std::stable_sort(next.begin(), next.end(),
                       [](const Node& a, const Node& b) {
                         return a.score > b.score;
                       });
      if (static_cast<int>(next.size()) > kBeamWidth) {
        next.resize(static_cast<std::size_t>(kBeamWidth));
      }
      layers.push_back(std::move(next));
    }

    // Reconstruct the best completed plan (best node of deepest layer is
    // index 0 because layers are sorted by score, descending).
    const int depth_done = static_cast<int>(layers.size()) - 1;
    if (depth_done < 1) {
      for (int i = 0; i < n; ++i) {
        out.ops[static_cast<std::size_t>(i)].push_back(W);
      }
      return out;
    }
    std::vector<const Node*> chain(static_cast<std::size_t>(depth_done) + 1,
                                   nullptr);
    int idx = 0;
    for (int d = depth_done; d >= 1; --d) {
      chain[static_cast<std::size_t>(d)] =
          &layers[static_cast<std::size_t>(d)][static_cast<std::size_t>(idx)];
      idx = chain[static_cast<std::size_t>(d)]->parent;
    }
    for (int d = 1; d <= depth_done; ++d) {
      const Node* nd = chain[static_cast<std::size_t>(d)];
      for (int i = 0; i < n; ++i) {
        out.ops[static_cast<std::size_t>(i)].push_back(
            static_cast<Action>(nd->act[static_cast<std::size_t>(i)]));
      }
    }
    return out;
  }

 private:
  struct Node {
    std::vector<std::int32_t> loc;  // per-agent cell
    std::vector<std::int8_t> ori;   // per-agent orientation
    std::vector<std::uint8_t> act;  // action taken from parent (depth >= 1)
    int parent = -1;                // index into the previous layer
    double score = 0.0;             // cumulative lb deltas - penalties
    std::uint64_t hash = 0;         // Zobrist-style joint-config hash
  };

  struct Cand {
    Action act;
    int cell;
    std::int32_t lb;
    std::uint32_t tie;
  };

  static constexpr int kBeamWidth = 64;
  static constexpr int kCandPerNode = 8;
  static constexpr int kExploreFrom = kCandPerNode / 2;  // epsilon candidates
  static constexpr double kConflictPenalty = 0.25;

  void bind(const Grid& grid, int n) {
    oracle_.attach(&grid, static_cast<std::size_t>(2 * n + 16));
    const std::size_t un = static_cast<std::size_t>(n);
    delayed_.assign(un, 0);
    tab_.assign(un, nullptr);
    order_.assign(un, 0);
    const std::size_t cells = static_cast<std::size_t>(grid.size());
    now_ver_.assign(cells, 0);
    now_agent_.assign(cells, -1);
    next_ver_.assign(cells, 0);
    ver_ = 0;
  }

  std::int32_t lb_at(const std::int32_t* t, int loc, int ori) const {
    return t != nullptr ? oracle_.at(t, loc, ori) : 0;
  }

  static std::uint32_t idle_rank(Action a) {
    switch (a) {
      case W:
        return 0;
      case CR:
        return 1;
      case CCR:
        return 2;
      default:
        return 3;  // idle agents do not wander
    }
  }

  static std::uint64_t joint_hash(const Node& nd) {
    std::uint64_t h = 0x9E3779B97F4A7C15ull;
    for (std::size_t k = 0; k < nd.loc.size(); ++k) {
      const std::uint64_t key =
          (static_cast<std::uint64_t>(k) << 40) ^
          (static_cast<std::uint64_t>(static_cast<std::uint32_t>(nd.loc[k]))
           << 2) ^
          static_cast<std::uint64_t>(static_cast<std::uint8_t>(nd.ori[k]) & 3);
      h ^= beam_detail::mix64(key);
    }
    return h;
  }

  // Build one candidate joint move from `par` via a sequential randomized-
  // greedy pass. Versioned cell maps avoid O(cells) clearing per candidate.
  void gen_candidate(const Grid& g, const Node& par, int parent_idx, int depth,
                     int cand_idx, std::mt19937& rng, Node& out) {
    const int n = static_cast<int>(par.loc.size());
    out.loc = par.loc;
    out.ori = par.ori;
    out.act.assign(static_cast<std::size_t>(n), static_cast<std::uint8_t>(W));
    out.parent = parent_idx;
    double score = par.score;

    ++ver_;
    for (int k = 0; k < n; ++k) {
      const std::size_t c = static_cast<std::size_t>(par.loc[k]);
      now_ver_[c] = ver_;
      now_agent_[c] = k;
    }

    std::iota(order_.begin(), order_.end(), 0);
    if (cand_idx > 0) beam_detail::det_shuffle(order_, rng);

    for (int oi = 0; oi < n; ++oi) {
      const int k = order_[static_cast<std::size_t>(oi)];
      const std::size_t uk = static_cast<std::size_t>(k);
      const int c = par.loc[uk];
      const int o = par.ori[uk] & 3;
      const std::int32_t* t = tab_[uk];
      const std::int32_t lb_here = lb_at(t, c, o);

      Action chosen = W;
      int new_loc = c;
      int new_ori = o;
      bool conflict = false;

      if (depth == 1 && delayed_[uk] != 0) {
        chosen = W;  // V6 pin: forced W on the first predicted step only
      } else {
        Cand cands[4];
        int nc = 0;
        const int nb = g.neighbor(c, o);
        if (nb >= 0) cands[nc++] = Cand{FW, nb, lb_at(t, nb, o), 0u};
        cands[nc++] = Cand{CR, c, lb_at(t, c, (o + 1) & 3), 0u};
        cands[nc++] = Cand{CCR, c, lb_at(t, c, (o + 3) & 3), 0u};
        cands[nc++] = Cand{W, c, lb_at(t, c, o), 0u};
        if (t != nullptr) {
          for (int x = 0; x < nc; ++x) {
            cands[x].tie = static_cast<std::uint32_t>(rng());
          }
        } else {
          for (int x = 0; x < nc; ++x) cands[x].tie = idle_rank(cands[x].act);
        }
        std::sort(cands, cands + nc, [](const Cand& a, const Cand& b) {
          if (a.lb != b.lb) return a.lb < b.lb;
          if (a.tie != b.tie) return a.tie < b.tie;
          return static_cast<int>(a.act) < static_cast<int>(b.act);
        });
        // Feasible actions in rank order (FW filtered by occupancy/claims;
        // CR/CCR/W are always placeable, so nf >= 3).
        Action feas[4];
        int nf = 0;
        for (int x = 0; x < nc; ++x) {
          if (cands[x].act == FW) {
            const std::size_t tc = static_cast<std::size_t>(cands[x].cell);
            const bool occ_now = now_ver_[tc] == ver_ && now_agent_[tc] >= 0;
            const bool occ_next = next_ver_[tc] == ver_;
            if (occ_now || occ_next) {
              if (x == 0) conflict = true;  // top-ranked move blocked by agent
              continue;
            }
          }
          feas[nf++] = cands[x].act;
        }
        int pick = 0;
        if (t != nullptr && cand_idx >= kExploreFrom && nf > 1 &&
            (rng() & 7u) == 0u) {
          pick = 1;  // epsilon-exploration: take the second-best feasible
        }
        chosen = nf > 0 ? feas[pick] : W;
      }

      switch (chosen) {
        case FW:
          new_loc = g.neighbor(c, o);
          now_agent_[static_cast<std::size_t>(c)] = -1;  // vacated: trains OK
          break;
        case CR:
          new_ori = (o + 1) & 3;
          break;
        case CCR:
          new_ori = (o + 3) & 3;
          break;
        default:
          break;  // W
      }
      next_ver_[static_cast<std::size_t>(new_loc)] = ver_;  // claim target
      out.loc[uk] = new_loc;
      out.ori[uk] = static_cast<std::int8_t>(new_ori);
      out.act[uk] = static_cast<std::uint8_t>(chosen);

      const std::int32_t lb_new = lb_at(t, new_loc, new_ori);
      if (lb_here < beam_detail::kUnreach && lb_new < beam_detail::kUnreach) {
        score += static_cast<double>(lb_here - lb_new);
      }
      if (conflict) score -= kConflictPenalty;
    }
    out.score = score;
    out.hash = joint_hash(out);
  }

  beam_detail::LbOracle oracle_;

  // Per-episode state.
  std::vector<std::uint8_t> delayed_;
  std::vector<const std::int32_t*> tab_;
  std::vector<int> order_;

  // Versioned per-candidate cell maps (no O(cells) clear per candidate).
  std::vector<int> now_ver_;    // cell stamped this candidate
  std::vector<int> now_agent_;  // agent still occupying cell, -1 if vacated
  std::vector<int> next_ver_;   // cell claimed as someone's target
  int ver_ = 0;
};

}  // namespace arena
