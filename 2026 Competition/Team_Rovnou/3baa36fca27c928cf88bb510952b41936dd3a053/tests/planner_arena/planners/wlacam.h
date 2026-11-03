#pragma once
// ============================================================================
// planners/wlacam.h -- "wlacam": Windowed LaCAM with Local Guidance.
//
// W3b arena de-risk: a LaCAM-class systematic configuration search to race
// against the PIBT family (pibt1, epibt) on the SMALL/DENSE archetypes where
// PIBT structurally deadlocks (maze/random/room corridor + 1-cell-door cells).
//
// REFERENCE (decision rules extracted, NOT linked): lllg/ = "Lifelong LaCAM
// with Local Guidance" (arXiv:2605.16855, SoCS-26). We reimplement the
// algorithm the way the arena reimplements kinematics -- from the engine's
// decision rules, against arena_types.h alone:
//   * lacam.hpp / lacam.cpp -- the configuration-search core. High-level node
//     = a full configuration; OPEN is a DEQUE pushed at the FRONT (DFS). Each
//     high-level node owns a LAZY constraint tree (LNode chain): popping a
//     constraint fixes one more agent's next cell (in the node's PIBT priority
//     order) and a PIBT pass completes the rest into a successor configuration.
//     Depth is bounded by STEP_LIMIT == the commit WINDOW. Cost = sum-of-loss
//     (an agent contributes 1 per step while it has moved OR is off its goal).
//   * pibt.cpp funcPIBT -- the one-step successor generator: rank {neighbors,
//     stay} by distance-to-goal, take the best free cell, recursively push the
//     occupant (priority inheritance), reject vertex/swap conflicts.
//   * local_guide.* / global_guide.* -- the LLLG novelty: bias the per-cell
//     successor COST by a spatiotemporal congestion cue so agents route around
//     jams. We keep the cue simple and deterministic (a count of foreign
//     agents on / adjacent to the candidate cell).
//   * lifelong_runner.cpp -- the receding-horizon loop: plan a window, COMMIT
//     the first step(s), replan; seed next window from the previous plan. The
//     arena's per-episode plan() IS that loop's body.
//
// ORIENTATION-FREE + ROTATION REALIZER (the recommended Pikachu-style path,
// per the task brief). LLLG is orientation-free (cell positions, no rotation);
// arena kinematics are 4-orientation (FW/CR/CCR/W, max_counter ticks/action).
// So wlacam searches orientation-free cell configurations, then a ROTATION
// REALIZER converts each committed cell move into "face the move direction
// (CR/CCR), then FW" on emission. A stay becomes W. The (loc,ori) 4x-state
// variant is deliberately NOT built unless this version wins the gate and
// rotation overhead is then shown to dominate.
//
// House rules (arena_types.h): C++17, stdlib only, no framework headers,
// deterministic (all entropy from PlannerInput::rng_seed via raw mt19937
// output -- no std::shuffle, no std distributions), steady_clock budget in us.
// Emits only FW/CR/CCR/W and never an FW into a wall (legal-stream invariant).
// ============================================================================

#include "../arena_types.h"

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <unordered_map>
#include <vector>

namespace arena {
namespace wlacam_detail {

constexpr std::int32_t kUnreach = 0x3FFFFFFF;  // BFS infinity (no overflow)

inline std::size_t uz(int i) { return static_cast<std::size_t>(i); }

// ----------------------------------------------------------------------------
// CellDistCache -- plain 4-neighbor BFS distance-to-goal tables (orientation
// free; the wlacam search plans cell positions only). One table per goal cell,
// cached across episodes (lifelong goal streams revisit cells) with
// deterministic FIFO eviction; a table touched this episode is never evicted.
// dist[cell] = min cell-moves from cell to goal, or kUnreach.
// ----------------------------------------------------------------------------
class CellDistCache {
 public:
  void reset(const Grid* g, std::size_t cap) {
    g_ = g;
    cap_ = cap < 2 ? 2 : cap;
    tabs_.clear();
    fifo_.clear();
    use_ = 0;
  }
  void new_episode() { ++use_; }

  // Returns the table for `goal`, building on a miss. Pointer stability: only
  // entries NOT used this episode are evicted, and we touch <= n tables per
  // episode against capacity > n, so a returned pointer stays valid for the
  // whole plan() call.
  const std::int32_t* table(int goal) {
    auto it = tabs_.find(goal);
    if (it != tabs_.end()) {
      it->second.used = use_;
      return it->second.d.data();
    }
    evict();
    Entry e;
    e.used = use_;
    build(goal, e.d);
    fifo_.push_back(goal);
    auto r = tabs_.emplace(goal, std::move(e));
    return r.first->second.d.data();
  }

 private:
  struct Entry {
    std::vector<std::int32_t> d;
    std::uint64_t used = 0;
  };

  void evict() {
    std::size_t guard = fifo_.size();
    while (tabs_.size() >= cap_ && guard-- > 0 && !fifo_.empty()) {
      const int goal = fifo_.front();
      fifo_.erase(fifo_.begin());
      auto it = tabs_.find(goal);
      if (it == tabs_.end()) continue;
      if (it->second.used == use_) {  // in use this episode: keep, requeue
        fifo_.push_back(goal);
        continue;
      }
      tabs_.erase(it);
    }
  }

  void build(int goal, std::vector<std::int32_t>& d) const {
    const Grid& g = *g_;
    d.assign(uz(g.size()), kUnreach);
    if (!g.walkable(goal)) return;  // all-unreachable table
    std::vector<int> q;
    q.reserve(uz(g.size()));
    d[uz(goal)] = 0;
    q.push_back(goal);
    for (std::size_t head = 0; head < q.size(); ++head) {
      const int c = q[head];
      const std::int32_t nd = d[uz(c)] + 1;
      for (int o = 0; o < 4; ++o) {  // fixed E,S,W,N order: deterministic
        const int nb = g.neighbor(c, o);
        if (nb >= 0 && d[uz(nb)] > nd) {
          d[uz(nb)] = nd;
          q.push_back(nb);
        }
      }
    }
  }

  const Grid* g_ = nullptr;
  std::size_t cap_ = 2;
  std::uint64_t use_ = 0;
  std::unordered_map<int, Entry> tabs_;
  std::vector<int> fifo_;
};

}  // namespace wlacam_detail

// ----------------------------------------------------------------------------
// WLaCAMPlanner
// ----------------------------------------------------------------------------
class WLaCAMPlanner final : public Planner {
  using Clock = std::chrono::steady_clock;
  static std::size_t uz(int i) { return wlacam_detail::uz(i); }

 public:
  // node_budget caps high-level nodes per episode (a second guard beside the
  // wall clock); congestion_w scales the local-guidance congestion cost.
  explicit WLaCAMPlanner(int max_window = 6, float congestion_w = 0.34f,
                         std::size_t dist_cache_cap = 4096)
      : max_window_(max_window < 1 ? 1 : max_window),
        congestion_w_(congestion_w),
        dist_cache_cap_(dist_cache_cap) {}

  const char* name() const override { return "wlacam"; }

  void init(const Grid& grid, int num_agents, const SimConfig& cfg) override {
    (void)cfg;
    grid_ = &grid;
    ncells_ = grid.size();
    cache_.reset(&grid, dist_cache_cap_);
    resize_agents(num_agents);
  }

  PlannerOutput plan(const PlannerInput& in) override {
    const auto t0 = Clock::now();
    const Grid& g = *in.grid;
    const std::vector<AgentState>& st = *in.states;
    const std::vector<int>& goals = *in.goals;
    const int n = static_cast<int>(st.size());
    if (grid_ != &g || ncells_ != g.size()) {
      grid_ = &g;
      ncells_ = g.size();
      cache_.reset(&g, dist_cache_cap_);
    }
    if (n != n_) resize_agents(n);

    PlannerOutput out;
    out.ops.assign(uz(n), {});
    if (n == 0) return out;

    cache_.new_episode();
    rng_state_ =
        static_cast<std::uint64_t>(in.rng_seed) ^ 0x243F6A8885A308D3ull;

    // Window = how many cell-steps to search and (at most) commit. Bounded by
    // commit_len and max_window_. Each emitted cell move costs up to 3 actions
    // (180 turn + FW); commit_len is in ACTIONS, so the realized emission is
    // truncated to commit_len by the harness anyway -- searching a window of
    // ~commit_len cell-steps is the right scope.
    const int window =
        std::max(1, std::min(max_window_,
                             in.episode_commit_len < 1 ? 1
                                                       : in.episode_commit_len));

    // Phase A: settle start cells/orientations through any irreversible
    // in-progress op (arena_types.h:101-103) and snapshot observed delays.
    for (int i = 0; i < n; ++i) {
      settle_start(g, st[uz(i)], start_loc_[uz(i)], start_ori_[uz(i)]);
      delayed_[uz(i)] = static_cast<std::uint8_t>(st[uz(i)].delay_remaining > 0);
      const int gl = i < static_cast<int>(goals.size()) ? goals[uz(i)] : -1;
      goal_[uz(i)] = (gl >= 0 && g.walkable(gl)) ? gl : -1;
      dtab_[uz(i)] = goal_[uz(i)] >= 0 ? cache_.table(goal_[uz(i)]) : nullptr;
    }

    // Budget: leave a small margin for rotation realization + output assembly
    (void)t0;  // wall clock is intentionally NOT consulted inside the search
               // (determinism, below); kept only to mirror the plug-in shape.

    // Phase B: the windowed LaCAM search produces best_path_ (cell config per
    // step, length 1..window+1; [0] is the settled start config). The search
    // is bounded by a DETERMINISTIC node budget derived from budget_us (a
    // deterministic input) so results are bit-identical regardless of machine
    // jitter -- the planner NEVER reads the wall clock during search. A rare
    // overrun (an episode whose work exceeds budget_us) is penalized by the sim
    // and reported, never hidden; node_budget_for() reserves headroom to make
    // overruns rare.
    search(g, n, window, in.budget_us);

    // Phase C: rotation realizer -> action stream per agent, truncated to
    // commit_len by the harness (we emit up to window cell-moves).
    realize(g, n, out);
    return out;
  }

 private:
  // best_path_[s][i] = cell of agent i at search step s. best_path_[0] is the
  // settled start. Length is 1 (no progress found) .. window+1.
  // ------------------------------------------------------------------------

  void resize_agents(int n) {
    n_ = n;
    const std::size_t un = uz(n);
    start_loc_.assign(un, -1);
    start_ori_.assign(un, 0);
    delayed_.assign(un, 0);
    goal_.assign(un, -1);
    dtab_.assign(un, nullptr);
    order_.assign(un, 0);
    occ_now_.assign(uz(std::max(1, ncells_)), -1);
    occ_next_.assign(uz(std::max(1, ncells_)), -1);
    cong_.assign(uz(std::max(1, ncells_)), 0);
    cfrom_.assign(un, -1);
    cto_.assign(un, -1);
    cgoal_.assign(un, -1);
    cdtab_.assign(un, nullptr);
    best_path_.clear();
  }

  // splitmix64 step: the ONLY entropy, raw output (no std distributions).
  std::uint32_t next_rand() {
    std::uint64_t z = (rng_state_ += 0x9E3779B97F4A7C15ull);
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
    return static_cast<std::uint32_t>((z ^ (z >> 31)) & 0xFFFFFFFFull);
  }

  std::int32_t dist_at(const std::int32_t* t, int cell) const {
    if (t == nullptr) return 0;  // idle agent: every cell is equally "at goal"
    const std::int32_t d = t[uz(cell)];
    return d;  // kUnreach for walled-off cells; the search avoids stepping there
  }

  // Settle through an irreversible in-progress op: once counter>0 the op WILL
  // complete (arena_types.h:101-103), so we plan from the post-completion cell.
  static void settle_start(const Grid& g, const AgentState& s, int& loc,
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
      case CR: ori = (ori + 1) & 3; break;
      case CCR: ori = (ori + 3) & 3; break;
      default: break;
    }
  }

  // ------------------------------------------------------------------------
  // Local guidance: congestion cue. cong_[cell] = number of agents whose
  // CURRENT settled cell is `cell` or an immediate (4-neighbor) cell. Built
  // once per episode against the start config; a successor cell with high
  // congestion is penalized in the PIBT ranking so agents route around jams
  // (the LLLG idea, kept to a cheap static cue -- the engine refreshes it per
  // configuration in the reference, but per-episode is enough on tiny maps and
  // keeps the search hot). Deterministic: pure counting, no rng.
  // ------------------------------------------------------------------------
  void build_congestion(const Grid& g, int n) {
    std::fill(cong_.begin(), cong_.end(), 0);
    for (int i = 0; i < n; ++i) {
      const int c = start_loc_[uz(i)];
      if (c < 0) continue;
      cong_[uz(c)] += 2;  // an occupied cell weighs more than a mere neighbor
      for (int o = 0; o < 4; ++o) {
        const int nb = g.neighbor(c, o);
        if (nb >= 0) cong_[uz(nb)] += 1;
      }
    }
  }

  // Cost of placing agent i (cfrom_/cgoal_/cdtab_ set) at candidate cell `u`:
  //   primary = dist-to-goal(u)  (orientation-free cell BFS)
  //   + congestion weight * cong_[u]   (local guidance: avoid jams)
  // Lower is better. Unreachable cells return a saturated huge cost so the
  // PIBT pass never routes through a walled-off region.
  float succ_cost(int i, int u) const {
    const std::int32_t d = dist_at(cdtab_[uz(i)], u);
    if (d >= wlacam_detail::kUnreach) return 1e18f;
    return static_cast<float>(d) + congestion_w_ * static_cast<float>(cong_[uz(u)]);
  }

  // ------------------------------------------------------------------------
  // One PIBT pass: complete Q_to from Q_from (cfrom_) honoring the constraint
  // that the first `fixed` agents in `order_` already have Q_to assigned
  // (cto_). Mirrors pibt.cpp set_new_config + funcPIBT but orientation-free and
  // with the congestion-biased successor cost (local guidance). Returns true
  // iff every agent secured a cell. occ_next_ is the reservation table.
  // ------------------------------------------------------------------------
  bool pibt_pass(const Grid& g, int n) {
    std::fill(occ_now_.begin(), occ_now_.end(), -1);
    std::fill(occ_next_.begin(), occ_next_.end(), -1);
    for (int i = 0; i < n; ++i) occ_now_[uz(cfrom_[uz(i)])] = i;
    // Pre-place the constrained (already-decided) agents into occ_next_.
    for (int i = 0; i < n; ++i) {
      if (cto_[uz(i)] >= 0) {
        if (occ_next_[uz(cto_[uz(i)])] != -1) return false;  // vertex clash
        occ_next_[uz(cto_[uz(i)])] = i;
      }
    }
    // Complete the rest in priority order.
    for (int k = 0; k < n; ++k) {
      const int i = order_[uz(k)];
      if (cto_[uz(i)] == -1) {
        if (!pibt_rec(g, i)) return false;
      }
    }
    return true;
  }

  // funcPIBT, orientation-free. Picks the lowest-cost free cell for agent i,
  // recursively pushing the current occupant (priority inheritance). A delayed
  // agent (observed) is a forced stayer: it never moves and blocks its cell.
  bool pibt_rec(const Grid& g, int i) {
    const int c = cfrom_[uz(i)];

    // Candidate cells: the 4 neighbors + stay. Rank by succ_cost with a seeded
    // random tie-break (raw mt19937-class output; deterministic across stdlibs).
    int cand[5];
    float cost[5];
    std::uint32_t tie[5];
    int nc = 0;
    if (delayed_[uz(i)] == 0) {
      for (int o = 0; o < 4; ++o) {
        const int nb = g.neighbor(c, o);
        if (nb >= 0) {
          cand[nc] = nb;
          cost[nc] = succ_cost(i, nb);
          tie[nc] = next_rand();
          ++nc;
        }
      }
    }
    cand[nc] = c;  // stay is always a candidate (and the only one if delayed)
    cost[nc] = succ_cost(i, c);
    tie[nc] = next_rand();
    ++nc;

    // Insertion sort by (cost, tie): nc <= 5, branch-light, fully ordered.
    int idx[5];
    for (int a = 0; a < nc; ++a) idx[a] = a;
    for (int a = 1; a < nc; ++a) {
      const int key = idx[a];
      int b = a - 1;
      while (b >= 0 && (cost[idx[b]] > cost[key] ||
                        (cost[idx[b]] == cost[key] && tie[idx[b]] > tie[key]))) {
        idx[b + 1] = idx[b];
        --b;
      }
      idx[b + 1] = key;
    }

    for (int a = 0; a < nc; ++a) {
      const int u = cand[idx[a]];
      if (occ_next_[uz(u)] != -1) continue;  // vertex conflict
      const int j = occ_now_[uz(u)];
      // Swap conflict: j currently on u wants i's cell (already decided so).
      if (j != -1 && j != i && cto_[uz(j)] == c) continue;
      occ_next_[uz(u)] = i;
      cto_[uz(i)] = u;
      if (j != -1 && j != i && u != c && cto_[uz(j)] == -1) {
        // priority inheritance: push the occupant out of u
        if (!pibt_rec(g, j)) {
          occ_next_[uz(u)] = -1;
          cto_[uz(i)] = -1;
          continue;  // could not push j: try i's next-best cell
        }
      }
      return true;
    }
    // No cell secured: forced stay (and block our own cell).
    occ_next_[uz(c)] = i;
    cto_[uz(i)] = c;
    return false;
  }

  // ------------------------------------------------------------------------
  // High-level windowed LaCAM search.
  //
  // A high-level node = a configuration (cell vector) at some depth. OPEN is a
  // DEQUE; we push successors at the FRONT (DFS, exactly the reference). Each
  // node lazily expands ONE constraint per pop: a constraint fixes the next
  // priority agent's cell to one of its successor candidates, and a PIBT pass
  // fills the rest. Depth is bounded by `window`. Cost = sum-of-loss (an agent
  // contributes 1 per step while moved-or-off-goal). Goal of the window = a
  // configuration where every agent is ON its goal cell (orientation-free), OR
  // we keep the best (lowest sum-of-loss / deepest) configuration found within
  // budget -- anytime. The committed path is the best chain back to the root.
  // ------------------------------------------------------------------------
  struct HNode {
    std::vector<int> config;   // cell per agent
    int parent;                // index into nodes_ (-1 for root)
    int depth;                 // 0 at root
    std::int64_t g;            // sum-of-loss from root
    std::int64_t h;            // sum of dist-to-goal over agents (progress)
    std::vector<int> order;    // PIBT priority order at this node
    std::vector<std::int64_t> prio;  // dynamic per-agent priority key
    int next_constraint;       // how many low-level constraints expanded so far
  };

  void search(const Grid& g, int n, int window, std::int64_t budget_us) {
    build_congestion(g, n);

    nodes_.clear();
    explored_.clear();
    int budget_nodes = node_budget_for(window, n, budget_us);

    // Root = settled start configuration.
    HNode root;
    root.config.assign(uz(n), 0);
    for (int i = 0; i < n; ++i) root.config[uz(i)] = start_loc_[uz(i)];
    root.parent = -1;
    root.depth = 0;
    root.g = 0;
    root.h = config_h(root.config);
    init_priorities_from(g, n, root, /*parent_prio=*/{});
    root.next_constraint = 0;
    nodes_.push_back(std::move(root));
    explored_[config_key(nodes_[0].config)] = 0;

    open_.clear();
    open_.push_back(0);  // open_ is a DFS stack: BACK == reference deque FRONT

    int best_node = 0;
    double best_score = node_score(nodes_[0]);

    // The node budget is the SOLE, deterministic limit on the search. We do
    // NOT consult the wall clock inside the loop: a clock-gated break would
    // make best_node depend on machine jitter and break bit-identical
    // determinism (house rule, arena_types.h:11-13). node_budget_for() is
    // calibrated from budget_us so the work fits the wall budget; a rare
    // overrun is penalized by the sim and MEASURED, never hidden.
    while (!open_.empty()) {
      if (--budget_nodes < 0) break;  // deterministic primary + only limit

      const int hi = open_.back();
      // NOTE: no long-lived HNode& reference -- generate_child() may push_back
      // into nodes_ and invalidate it. We read fields by index each time.

      // Leaf cases (goal reached OR window depth reached): record best, pop.
      // Anytime: EVERY popped node is a best-so-far candidate (not only leaves)
      // so a budget cutoff mid-search still commits the closest config found.
      {
        const double sc = node_score(nodes_[uz(hi)]);
        if (better(sc, best_score)) {
          best_score = sc;
          best_node = hi;
        }
      }
      const bool at_goal = all_on_goal_idx(hi);
      if (at_goal || nodes_[uz(hi)].depth >= window) {
        open_.pop_back();
        continue;
      }

      // Expand H exactly once: fan out the natural PIBT successor plus one
      // constrained successor per ranked candidate cell of the top-priority
      // agent. This SYSTEMATIC fan-out is what lets LaCAM escape a PIBT
      // deadlock (it tries the agent in each neighbor/stay cell, not one
      // greedy pick). We pop the parent FIRST so children land on top of the
      // DFS stack (reference deque-front order), then enumerate.
      if (nodes_[uz(hi)].next_constraint > 0) {
        open_.pop_back();  // already expanded: nothing more to enumerate
        continue;
      }
      nodes_[uz(hi)].next_constraint = 1;
      open_.pop_back();  // remove parent before pushing its children

      // The top-priority agent and its ranked candidate cells (read BEFORE any
      // generate_child reallocates nodes_).
      const int a = nodes_[uz(hi)].order[0];
      const int a_from = nodes_[uz(hi)].config[uz(a)];
      int cc[5];
      const int m = ranked_candidates(g, a, a_from, cc);

      // Free PIBT successor (no extra constraint) -- the "natural" child.
      generate_child(g, n, hi, /*forced_agent=*/-1, /*forced_cell=*/-1);
      // Constrained children.
      for (int t = 0; t < m; ++t) generate_child(g, n, hi, a, cc[t]);
    }

    // Backtrack best_node -> committed cell path (root first).
    rebuild_path(best_node);
  }

  // DETERMINISTIC node budget derived from budget_us (a deterministic input).
  // Each high-level node costs one PIBT-pass fan-out: ~O(n) per child x ~5
  // children. Empirically (rooms, n=24, this machine) the search processes
  // ~1 node per ~0.6-1.0 us including dist-table reuse; we budget
  // CONSERVATIVELY at nodes_per_us so the wall-clock backstop never fires
  // before the node cap (keeping results bit-identical). The per-node cost
  // grows with n, so divide by a cost factor. A floor keeps tiny-budget
  // (200us) runs productive; a ceiling caps memory on big maps.
  int node_budget_for(int window, int n, std::int64_t budget_us) const {
    (void)window;
    if (budget_us <= 0) return 4096;  // unbudgeted: a fixed generous cap
    // Determinism requires the planner to STAY WITHIN budget_us: an overrun is
    // penalized by the sim with penalty_ticks = ceil((elapsed-budget)/tick_us)
    // computed from the MEASURED wall time, which is jitter-dependent -- so an
    // overrunning planner makes the whole run non-deterministic even though its
    // own output is fixed. We therefore size the node budget to the WORST-CASE
    // per-node wall cost (table-build episodes) with a healthy reserve so
    // wlacam essentially never overruns. Measured worst case this machine:
    // ~0.20 us/node at n=24; cost grows ~linearly with agents.
    const double per_node_us = 0.10 * (1.0 + static_cast<double>(n) / 12.0);
    const double usable = static_cast<double>(budget_us) * 0.65;  // 35% reserve
    long long cap = static_cast<long long>(usable / per_node_us);
    cap = std::max<long long>(cap, 32);      // floor: always explore some
    cap = std::min<long long>(cap, 40000);   // ceiling: memory + time safety
    return static_cast<int>(cap);
  }

  // Anytime objective (the crux of "LaCAM beats PIBT here"): pick the explored
  // configuration that makes the MOST PROGRESS toward goals -- lowest total
  // dist-to-goal h. A pure sum-of-loss min would keep the ROOT (every move
  // raises loss), emitting all-W; what we actually want from a windowed search
  // is the reachable config closest to all goals. Tie-breakers: deeper depth
  // (more committed progress) then lower g (cheaper path). Lower score better;
  // depth/g folded in as small fractional terms so h dominates.
  double node_score(const HNode& H) const {
    return static_cast<double>(H.h) -
           1e-3 * static_cast<double>(H.depth) +
           1e-6 * static_cast<double>(H.g);
  }
  static bool better(double a, double b) { return a < b; }

  // Total dist-to-goal of a config (idle / unreachable agents contribute 0 /
  // a capped penalty). Computed once per node; drives the anytime objective.
  std::int64_t config_h(const std::vector<int>& cfg) const {
    std::int64_t h = 0;
    const int n = static_cast<int>(cfg.size());
    for (int i = 0; i < n; ++i) {
      if (dtab_[uz(i)] == nullptr) continue;  // idle: no goal pressure
      const std::int32_t d = dist_at(dtab_[uz(i)], cfg[uz(i)]);
      h += (d >= wlacam_detail::kUnreach) ? ncells_ : d;
    }
    return h;
  }

  // Index-based goal test (reference-safe: does not hold an HNode& across a
  // possible nodes_ reallocation).
  bool all_on_goal_idx(int hi) const {
    const std::vector<int>& cfg = nodes_[uz(hi)].config;
    const int n = static_cast<int>(cfg.size());
    for (int i = 0; i < n; ++i) {
      if (goal_[uz(i)] >= 0 && cfg[uz(i)] != goal_[uz(i)]) return false;
    }
    return true;
  }

  // Per-node PIBT priorities (akin to lacam.cpp HNode): an agent off its goal
  // ages up (+1 each step), an agent on its goal resets to 0; ties by index.
  // The order drives both the PIBT pass and which agent gets fanned-out. The
  // root uses an empty parent_prio (every off-goal agent starts at age 1).
  void init_priorities_from(const Grid& g, int n, HNode& H,
                            const std::vector<std::int64_t>& parent_prio) {
    (void)g;
    const bool is_root = parent_prio.empty();
    H.prio.assign(uz(n), 0);
    H.order.assign(uz(n), 0);
    for (int i = 0; i < n; ++i) {
      const std::int32_t d =
          dtab_[uz(i)] ? dist_at(dtab_[uz(i)], H.config[uz(i)]) : 0;
      const std::int64_t pk = is_root ? 0 : parent_prio[uz(i)];
      H.prio[uz(i)] = (d > 0) ? pk + 1 : 0;  // off goal: age; on goal: reset
    }
    for (int i = 0; i < n; ++i) H.order[uz(i)] = i;
    std::sort(H.order.begin(), H.order.end(), [&](int a, int b) {
      if (H.prio[uz(a)] != H.prio[uz(b)]) return H.prio[uz(a)] > H.prio[uz(b)];
      return a < b;
    });
  }

  // Rank agent a's candidate cells (neighbors + stay) by succ_cost; returns
  // the count and fills cc[] best-first. Used to fan out constrained children.
  int ranked_candidates(const Grid& g, int a, int from, int* cc) {
    cfrom_[uz(a)] = from;
    cgoal_[uz(a)] = goal_[uz(a)];
    cdtab_[uz(a)] = dtab_[uz(a)];
    int cell[5];
    float cost[5];
    int nc = 0;
    for (int o = 0; o < 4; ++o) {
      const int nb = g.neighbor(from, o);
      if (nb >= 0) {
        cell[nc] = nb;
        cost[nc] = succ_cost(a, nb);
        ++nc;
      }
    }
    cell[nc] = from;
    cost[nc] = succ_cost(a, from);
    ++nc;
    int idx[5];
    for (int i = 0; i < nc; ++i) idx[i] = i;
    for (int i = 1; i < nc; ++i) {
      const int key = idx[i];
      int b = i - 1;
      while (b >= 0 && cost[idx[b]] > cost[key]) {
        idx[b + 1] = idx[b];
        --b;
      }
      idx[b + 1] = key;
    }
    for (int i = 0; i < nc; ++i) cc[i] = cell[idx[i]];
    return nc;
  }

  // Build the PIBT-completed successor of node `hi` with an optional forced
  // cell for one agent, then enqueue it (dedup by config). g increment =
  // sum-of-loss of the transition (moved OR off-goal at the FROM config).
  void generate_child(const Grid& g, int n, int hi, int forced_agent,
                      int forced_cell) {
    const std::vector<int>& from = nodes_[uz(hi)].config;
    // Set up the PIBT pass inputs.
    for (int i = 0; i < n; ++i) {
      cfrom_[uz(i)] = from[uz(i)];
      cgoal_[uz(i)] = goal_[uz(i)];
      cdtab_[uz(i)] = dtab_[uz(i)];
      cto_[uz(i)] = -1;
    }
    if (forced_agent >= 0) {
      // The forced cell must be reachable/free for a meaningful child; the
      // pass still validates vertex/swap conflicts.
      cto_[uz(forced_agent)] = forced_cell;
    }
    // Use the node's priority order for the pass.
    order_ = nodes_[uz(hi)].order;
    if (!pibt_pass(g, n)) return;  // infeasible constraint set: skip

    // Assemble the successor config + sum-of-loss increment.
    std::vector<int> to(uz(n));
    std::int64_t dg = 0;
    for (int i = 0; i < n; ++i) {
      to[uz(i)] = cto_[uz(i)];
      const bool moved = to[uz(i)] != from[uz(i)];
      const bool off_goal = goal_[uz(i)] >= 0 && from[uz(i)] != goal_[uz(i)];
      if (moved || off_goal) ++dg;
    }

    const std::uint64_t key = config_key(to);
    auto it = explored_.find(key);
    if (it != explored_.end()) {
      // Known config: relax g if cheaper (keeps the search admissible-ish).
      HNode& known = nodes_[uz(it->second)];
      const std::int64_t g_new = nodes_[uz(hi)].g + dg;
      if (g_new < known.g) {
        known.g = g_new;
        known.parent = hi;
        open_.push_back(it->second);  // re-open with the cheaper g
      }
      return;
    }
    HNode child;
    child.config = std::move(to);
    child.parent = hi;
    child.depth = nodes_[uz(hi)].depth + 1;
    child.g = nodes_[uz(hi)].g + dg;
    child.h = config_h(child.config);
    child.next_constraint = 0;
    // init_priorities reads parent fields; copy the parent priority vector
    // first so a nodes_ reallocation inside push_back cannot dangle it.
    init_priorities_from(g, n, child, nodes_[uz(hi)].prio);
    const int new_idx = static_cast<int>(nodes_.size());
    nodes_.push_back(std::move(child));
    explored_[key] = new_idx;
    open_.push_back(new_idx);
  }

  std::uint64_t config_key(const std::vector<int>& cfg) const {
    std::uint64_t h = 0xCBF29CE484222325ull;
    for (int c : cfg) {
      h ^= static_cast<std::uint64_t>(c);
      h *= 0x100000001B3ull;
    }
    return h;
  }

  void rebuild_path(int leaf) {
    best_path_.clear();
    std::vector<int> chain;
    int cur = leaf;
    while (cur >= 0) {
      chain.push_back(cur);
      cur = nodes_[uz(cur)].parent;
    }
    std::reverse(chain.begin(), chain.end());
    for (int idx : chain) best_path_.push_back(nodes_[uz(idx)].config);
  }

  // ------------------------------------------------------------------------
  // Rotation realizer: convert the committed cell path into per-agent action
  // streams. For each consecutive cell move c -> c' along the path we emit the
  // minimal turn sequence (CR/CCR, at most 2 for a 180) to face the move
  // direction, then FW. A stay (c == c') emits a single W. We carry each
  // agent's running orientation forward so turns accumulate correctly across
  // window steps. Never emits an FW into a wall: c' is always a 4-neighbor of
  // c reached by exactly one FW in the faced direction (the search only ever
  // moves to walkable neighbors), so the legal-stream invariant holds.
  // ------------------------------------------------------------------------
  void realize(const Grid& g, int n, PlannerOutput& out) {
    const int steps = static_cast<int>(best_path_.size());
    for (int i = 0; i < n; ++i) {
      std::vector<Action>& row = out.ops[uz(i)];
      int ori = start_ori_[uz(i)];
      int cur = start_loc_[uz(i)];
      for (int s = 1; s < steps; ++s) {
        const int nxt = best_path_[uz(s)][uz(i)];
        if (nxt == cur) {
          row.push_back(W);
          continue;
        }
        const int want = move_dir(g, cur, nxt);
        if (want < 0) {  // should not happen; defensive -> wait, keep legal
          row.push_back(W);
          continue;
        }
        const int diff = (want - ori) & 3;
        if (diff == 1) {
          row.push_back(CR);
        } else if (diff == 3) {
          row.push_back(CCR);
        } else if (diff == 2) {
          row.push_back(CR);
          row.push_back(CR);
        }
        row.push_back(FW);
        ori = want;
        cur = nxt;
      }
      if (row.empty()) row.push_back(W);  // contract: each row >= 1 op
    }
  }

  // Orientation that moves cur -> nxt by one FW, or -1 if nxt is not a
  // 4-neighbor reachable cell (defensive; the search guarantees adjacency).
  static int move_dir(const Grid& g, int cur, int nxt) {
    for (int o = 0; o < 4; ++o) {
      if (g.neighbor(cur, o) == nxt) return o;
    }
    return -1;
  }

  // immutable-ish after init()
  const Grid* grid_ = nullptr;
  int ncells_ = 0, n_ = 0;
  int max_window_;
  float congestion_w_;
  std::size_t dist_cache_cap_;

  // per-episode inputs
  std::vector<int> start_loc_, start_ori_, goal_;
  std::vector<std::uint8_t> delayed_;
  std::vector<const std::int32_t*> dtab_;
  std::uint64_t rng_state_ = 0;

  // PIBT-pass scratch
  std::vector<int> order_;
  std::vector<int> occ_now_, occ_next_;
  std::vector<int> cong_;
  std::vector<int> cfrom_, cto_, cgoal_;
  std::vector<const std::int32_t*> cdtab_;

  // high-level search state. open_ is the DFS stack: its BACK is the reference
  // deque's FRONT, so push_back/pop_back == the reference push_front/pop_front.
  std::vector<HNode> nodes_;
  std::vector<int> open_;
  std::unordered_map<std::uint64_t, int> explored_;
  std::vector<std::vector<int>> best_path_;

  wlacam_detail::CellDistCache cache_;
};

}  // namespace arena
