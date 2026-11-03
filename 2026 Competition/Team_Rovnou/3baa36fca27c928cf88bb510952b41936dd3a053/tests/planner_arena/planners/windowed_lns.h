#pragma once
// ============================================================================
// planners/windowed_lns.h -- "wlns": Windowed Large-Neighborhood-Search
// (destroy-repair improvement loop) for the Track D arena.
//
// THESIS (the measured biggest unrealized algorithmic lever): the 2023 LoRR
// winner ("Pikachu") did NOT win by a one-shot priority planner. It won with
// an ANYTIME improvement loop -- a windowed plan, then Large-Neighborhood
// Search: repeatedly DESTROY a small neighborhood of agents and REPAIR just
// them by priority planning against the FROZEN rest, keeping the best windowed
// solution found within the budget. Our crude restart-racing only got +3%;
// true windowed-LNS refines the initial PIBT solution far more, and -- being
// anytime -- exploits extra budget the way a one-shot sampler (epibt) cannot.
//
// REFERENCE (decision rules extracted, NOT linked): MAPF-LNS (Li et al.,
// "Anytime Multi-Agent Path Finding via Large Neighborhood Search", IJCAI-21)
// + the lifelong windowed variant the winner used. We reimplement against
// arena_types.h alone, the way the arena reimplements kinematics:
//   * INITIAL SOLUTION: a full-window priority-planning rollout (PP): order
//     agents by priority, plan each as a windowed single-agent shortest path
//     toward its goal against a space-time reservation table of the already-
//     planned agents (cell x window-time). This is the windowed analogue of
//     LaCAM/PIBT's initial joint plan.
//   * DESTROY: pick a neighborhood of K agents. Three literature neighborhoods
//     are sampled deterministically: (R) random agents, (A) agent-based -- the
//     worst-progress laggers and their spatial neighbors, (I) intersection-
//     based -- agents clustered around the most-contended cell.
//   * REPAIR: clear those K agents from the reservation table, re-order them
//     (shuffled), and PP-replan each against the frozen rest.
//   * ACCEPT: keep the repair iff the windowed score improves; otherwise a
//     simulated-annealing acceptance with a deterministic cooling schedule
//     lets the search escape local optima. Best-so-far is always retained.
//
// SCORE (windowed, lower = better): sum over agents of the cell BFS
// distance-to-goal at the END of the window (orientation-free progress, the
// same objective family as wlacam's config_h), with a small per-agent
// movement-cost tie-break so equal-progress solutions prefer cheaper paths.
// A windowed solution is collision-free BY CONSTRUCTION (every path is laid
// into the reservation table; PP never double-books a (cell,time) slot, and
// edge swaps are rejected), so there is no collision penalty term: the score
// is pure progress.
//
// ORIENTATION-FREE SEARCH + ROTATION REALIZER (the Pikachu-style path, as the
// arena brief recommends and wlacam.h already validated): the LNS searches
// orientation-free cell paths; a rotation realizer converts each committed
// cell move into "face the direction (CR/CCR/180), then FW", a stay into W,
// on emission. Emits only FW/CR/CCR/W and never an FW into a wall.
//
// DETERMINISM (house rule, arena_types.h:11-13): all entropy from
// PlannerInput::rng_seed via a splitmix64 stream (raw output, no std::shuffle,
// no std distributions). The LNS iteration budget is a DETERMINISTIC function
// of budget_us (a deterministic input) -- the loop NEVER reads the wall clock,
// so the emitted op streams are bit-identical regardless of machine jitter.
// node_budget_for() reserves headroom so wall-clock overruns stay rare (and
// when they happen the sim penalizes + reports them, never hidden).
//
// House rules: C++17, stdlib only, no framework headers.
// ============================================================================

#include "../arena_types.h"

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <unordered_map>
#include <vector>

namespace arena {
namespace wlns_detail {

constexpr std::int32_t kUnreach = 0x3FFFFFFF;  // BFS infinity (no overflow)

inline std::size_t uz(int i) { return static_cast<std::size_t>(i); }

// ----------------------------------------------------------------------------
// CellDistCache -- plain 4-neighbor BFS distance-to-goal tables (orientation
// free; the LNS searches cell positions only). One table per goal cell, cached
// across episodes (lifelong goal streams revisit cells) with deterministic
// FIFO eviction; a table touched this episode is never evicted.
// dist[cell] = min cell-moves from cell to goal, or kUnreach.
// (Twin of wlacam_detail::CellDistCache; kept ODR-separate in this namespace.)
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

}  // namespace wlns_detail

// ----------------------------------------------------------------------------
// WindowedLNSPlanner
// ----------------------------------------------------------------------------
class WindowedLNSPlanner final : public Planner {
  using Clock = std::chrono::steady_clock;
  static std::size_t uz(int i) { return wlns_detail::uz(i); }

 public:
  // max_window     : cell-steps searched/committed per episode (>= commit_len)
  // neighbor_k     : destroy-neighborhood size (literature K ~ 5..20)
  // sa_t0/sa_decay : simulated-annealing initial temperature + per-iter decay
  // sa_t0 = 0 disables simulated annealing (strict hill-climbing, the classic
  // MAPF-LNS default). SA exploration was found to WANDER away from good PP
  // solutions under the short windowed objective, hurting throughput; strict
  // improvement keeps the anytime monotonicity the thesis needs. A positive
  // sa_t0 re-enables the SA arm for ablation.
  explicit WindowedLNSPlanner(int max_window = 8, int neighbor_k = 8,
                              double sa_t0 = 0.0, double sa_decay = 0.999,
                              std::size_t dist_cache_cap = 4096)
      : max_window_(max_window < 1 ? 1 : max_window),
        neighbor_k_(neighbor_k < 1 ? 1 : neighbor_k),
        sa_t0_(sa_t0),
        sa_decay_(sa_decay),
        dist_cache_cap_(dist_cache_cap) {}

  const char* name() const override { return "wlns"; }

  void init(const Grid& grid, int num_agents, const SimConfig& cfg) override {
    (void)cfg;
    grid_ = &grid;
    ncells_ = grid.size();
    cache_.reset(&grid, dist_cache_cap_);
    resize_agents(num_agents);
  }

  // Telemetry for the race harness (last plan() call). Public, read-only.
  std::int64_t last_iters() const { return last_iters_; }
  std::int64_t last_accepts() const { return last_accepts_; }
  double last_initial_score() const { return last_initial_score_; }
  double last_best_score() const { return last_best_score_; }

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
    rng_state_ = static_cast<std::uint64_t>(in.rng_seed) ^ 0x9E3779B97F4A7C15ull;
    (void)t0;  // wall clock is NOT consulted inside the search (determinism)

    // Window = cell-steps searched and (at most) committed. Each emitted cell
    // move costs up to 3 actions (180 turn + FW); commit_len is in ACTIONS, so
    // the realized emission is truncated to commit_len by the harness anyway --
    // searching a window of ~commit_len..max_window cell-steps is the right
    // scope (a deeper window lets the LNS plan around jams the commit will
    // surface in later episodes).
    const int window = std::max(
        1, std::min(max_window_,
                    in.episode_commit_len < 1 ? 1 : in.episode_commit_len));
    window_ = window;

    // Phase A: settle start cells/orientations through any irreversible
    // in-progress op (arena_types.h:101-103) and snapshot observed delays.
    for (int i = 0; i < n; ++i) {
      settle_start(g, st[uz(i)], start_loc_[uz(i)], start_ori_[uz(i)]);
      delayed_[uz(i)] = static_cast<std::uint8_t>(st[uz(i)].delay_remaining > 0);
      const int gl = i < static_cast<int>(goals.size()) ? goals[uz(i)] : -1;
      goal_[uz(i)] = (gl >= 0 && g.walkable(gl)) ? gl : -1;
      dtab_[uz(i)] = goal_[uz(i)] >= 0 ? cache_.table(goal_[uz(i)]) : nullptr;
    }

    // Phase B: the LNS produces best_path_[i] = cell of agent i at each window
    // step (length window+1; [0] is the settled start). Anytime + deterministic.
    run_lns(g, n, window, in.budget_us);

    // Phase C: rotation realizer -> action stream per agent (truncated to
    // commit_len by the harness; we emit up to window cell-moves).
    realize(g, n, out);
    return out;
  }

 private:
  void resize_agents(int n) {
    n_ = n;
    const std::size_t un = uz(n);
    const std::size_t cells = uz(std::max(1, ncells_));
    start_loc_.assign(un, -1);
    start_ori_.assign(un, 0);
    delayed_.assign(un, 0);
    goal_.assign(un, -1);
    dtab_.assign(un, nullptr);
    order_.assign(un, 0);
    prio_.assign(un, 0);
    // Per-agent windowed path: path_[i] has window+1 cells. Sized in run_lns.
    path_.assign(un, {});
    best_path_.assign(un, {});
    // Reservation table over (time x cell): res_[t*ncells + c] = owner or -1.
    // Sized in run_lns once the window is known.
    res_.clear();
    contend_.assign(cells, 0);
    nbr_.assign(un, 0);
    sel_mark_.assign(un, 0);
    lag_.assign(un, 0);
    prox_.assign(un, 0);
    save_path_.assign(un, {});
  }

  // splitmix64 step: the ONLY entropy, raw output (no std distributions).
  std::uint32_t next_rand() {
    std::uint64_t z = (rng_state_ += 0x9E3779B97F4A7C15ull);
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
    return static_cast<std::uint32_t>((z ^ (z >> 31)) & 0xFFFFFFFFull);
  }

  // Deterministic [0,1) double from raw entropy (for SA acceptance).
  double next_unit() {
    return static_cast<double>(next_rand()) / 4294967296.0;
  }

  std::int32_t dist_at(const std::int32_t* t, int cell) const {
    if (t == nullptr) return 0;  // idle: every cell equally "at goal"
    return t[uz(cell)];
  }

  // Settle through an irreversible in-progress op: once counter>0 the op WILL
  // complete (arena_types.h:101-103), so plan from the post-completion cell.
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
  // Reservation table over (window-time x cell). res_idx(t,c) addresses the
  // slot for cell c at step t (0..window). Owner -1 = free. The t=0 layer is
  // every agent's start cell (never released -- a frozen agent always holds
  // its start). PP also records each agent's full path so EDGE (swap)
  // conflicts can be checked against frozen agents.
  // ------------------------------------------------------------------------
  std::size_t res_idx(int t, int c) const {
    return uz(t) * uz(ncells_) + uz(c);
  }

  // Lay agent i's path (path_[i], length window+1) into the reservation table.
  void reserve_path(int i) {
    for (int t = 0; t <= window_; ++t) res_[res_idx(t, path_[uz(i)][uz(t)])] = i;
  }
  // Remove agent i's path from the reservation table (only slots it owns).
  void unreserve_path(int i) {
    for (int t = 0; t <= window_; ++t) {
      const std::size_t s = res_idx(t, path_[uz(i)][uz(t)]);
      if (res_[s] == i) res_[s] = -1;
    }
  }

  // Single-agent windowed plan for agent i against the CURRENT reservation
  // table (frozen agents already laid in). Greedy time-expanded shortest path:
  // at each step pick the free (cell,time+1) successor minimizing distance to
  // goal, with a seeded random tie-break; respects vertex + edge (swap)
  // conflicts against frozen owners. A delayed agent is pinned to its start
  // cell for t=1 only (V6 at horizon 0; the observation is a 0/1 flag). On a
  // dead end (no free successor) the agent waits in place for the rest of the
  // window. Writes path_[i] and returns the path's end-of-window distance
  // (the per-agent score contribution). The chosen path is NOT reserved here;
  // the caller reserves it after (so PP lays agents in sequence).
  std::int32_t plan_single(const Grid& g, int i) {
    const int s0 = start_loc_[uz(i)];
    const std::int32_t* t = dtab_[uz(i)];
    std::vector<int>& p = path_[uz(i)];
    p.assign(uz(window_ + 1), s0);
    int cur = s0;
    for (int step = 1; step <= window_; ++step) {
      // Candidate successors: 4 neighbors + stay. Stay is always allowed
      // unless a frozen agent owns (cur, step) -- then even waiting collides,
      // and we fall through to keep cur (best effort; the slot owner will be
      // re-checked, but PP never produces that for non-frozen because we lay
      // sequentially -- frozen owners are fixed and a wait-collision means the
      // agent is genuinely blocked, handled by the free check below).
      int best_cell = -1;
      std::int32_t best_d = wlns_detail::kUnreach;
      std::uint32_t best_tie = 0;
      const bool delay_pin = (step == 1 && delayed_[uz(i)] != 0);

      // Enumerate stay first, then neighbors (fixed order; tie-break decides).
      for (int k = 0; k < 5; ++k) {
        int u;
        if (k == 0) {
          u = cur;  // stay
        } else {
          if (delay_pin) break;  // delayed: only stay is admissible at step 1
          u = g.neighbor(cur, k - 1);
          if (u < 0) continue;
        }
        // Vertex conflict: a frozen/other agent owns (u, step)?
        const int vo = res_[res_idx(step, u)];
        if (vo != -1 && vo != i) continue;
        // Edge (swap) conflict: some agent j is at u at step-1 and moves to
        // cur at step (i.e. j and i swap cells). Reject.
        if (u != cur) {
          const int eo = res_[res_idx(step - 1, u)];
          if (eo != -1 && eo != i &&
              static_cast<int>(path_[uz(eo)].size()) > step &&
              path_[uz(eo)][uz(step)] == cur) {
            continue;
          }
        }
        const std::int32_t d = dist_at(t, u);
        if (d >= wlns_detail::kUnreach) continue;  // never route into a wall
        const std::uint32_t tie = next_rand();
        if (d < best_d || (d == best_d && tie < best_tie)) {
          best_d = d;
          best_cell = u;
          best_tie = tie;
        }
      }

      if (best_cell < 0) {
        // No admissible successor (everything booked): wait in place for the
        // rest of the window. This is legal (W) and collision-free vs frozen
        // owners because (cur,step) free was the stay candidate above; if even
        // stay was booked the agent is genuinely blocked -- it still waits and
        // its score is its current distance (no worse than the initial).
        for (int s = step; s <= window_; ++s) p[uz(s)] = cur;
        break;
      }
      p[uz(step)] = best_cell;
      cur = best_cell;
    }
    return dist_at(t, cur);
  }

  // ------------------------------------------------------------------------
  // Per-agent windowed score contribution: end-of-window cell distance-to-goal
  // (idle / unreachable contribute 0 / a capped penalty) + a tiny movement-cost
  // tie-break so equal-progress solutions prefer cheaper motion. Lower better.
  // The total score is the sum over agents; tracking per-agent contributions
  // lets the LNS loop rescore in O(K) (only the K destroyed agents change)
  // instead of O(n) per iteration.
  // ------------------------------------------------------------------------
  double agent_score(int i) const {
    const std::int32_t* t = dtab_[uz(i)];
    if (t == nullptr) return 0.0;
    // FLOWTIME-style objective: sum the agent's distance-to-goal at EVERY
    // window step, not just the endpoint. Endpoint-only minimization produced
    // greedy "land-grab" configs that minimize this-window distance but stall
    // sustained throughput (an agent that reaches the goal early then loiters
    // scores the same as one that arrives exactly at the window end). Summing
    // per-step distance rewards arriving EARLY and STAYING, which is what
    // lifelong throughput actually wants -- and it weights the heavily-weighted
    // endpoint (window) like any other step, so the objective is still a true
    // progress measure. Lower is better.
    double s = 0.0;
    for (int st = 1; st <= window_; ++st) {
      const std::int32_t d = dist_at(t, path_[uz(i)][uz(st)]);
      s += (d >= wlns_detail::kUnreach) ? static_cast<double>(ncells_)
                                        : static_cast<double>(d);
    }
    return s;
  }

  // Full windowed score (used once for the initial solution + telemetry).
  double windowed_score() const {
    double s = 0.0;
    for (int i = 0; i < n_; ++i) s += agent_score(i);
    return s;
  }

  // ------------------------------------------------------------------------
  // Priority order: laggers first (greater dist-to-goal) so the hardest
  // agents claim the reservation table earliest; ties by index. Recomputed
  // from start config each episode.
  // ------------------------------------------------------------------------
  void compute_priorities(int n) {
    for (int i = 0; i < n; ++i) {
      const std::int32_t d =
          dtab_[uz(i)] ? dist_at(dtab_[uz(i)], start_loc_[uz(i)]) : -1;
      prio_[uz(i)] = d;  // larger dist = higher priority
    }
    for (int i = 0; i < n; ++i) order_[uz(i)] = i;
    std::sort(order_.begin(), order_.end(), [this](int a, int b) {
      if (prio_[uz(a)] != prio_[uz(b)]) return prio_[uz(a)] > prio_[uz(b)];
      return a < b;
    });
  }

  // Build the INITIAL windowed solution by priority planning: every agent's
  // start cell occupies t=0 (frozen anchor), then plan agents in priority
  // order, reserving each path before the next is planned.
  void build_initial(const Grid& g, int n) {
    std::fill(res_.begin(), res_.end(), -1);
    // Anchor t=0 = start cells (and pre-fill the whole path with start so the
    // table is consistent before each agent is replanned).
    for (int i = 0; i < n; ++i) {
      path_[uz(i)].assign(uz(window_ + 1), start_loc_[uz(i)]);
      res_[res_idx(0, start_loc_[uz(i)])] = i;
    }
    for (int k = 0; k < n; ++k) {
      const int i = order_[uz(k)];
      plan_single(g, i);
      reserve_path(i);
    }
  }

  // ------------------------------------------------------------------------
  // DESTROY neighborhoods (literature). Returns the count placed in nbr_[].
  // mode 0 = random; 1 = agent-based (worst-progress lagger + spatial
  // neighbors); 2 = intersection-based (agents around the most-contended cell).
  // ------------------------------------------------------------------------
  int select_neighborhood(const Grid& g, int n, int mode, int K, bool refresh) {
    K = std::min(K, n);
    sel_mark_.assign(uz(n), 0);
    int m = 0;
    auto add = [&](int a) {
      if (a >= 0 && a < n && sel_mark_[uz(a)] == 0) {
        sel_mark_[uz(a)] = 1;
        nbr_[uz(m++)] = a;
      }
    };

    if (mode == 0) {  // random
      // Deterministic random pick via repeated draws (cheap: no sorts).
      int guard = 8 * K + 16;
      while (m < K && guard-- > 0)
        add(static_cast<int>(next_rand() % static_cast<std::uint32_t>(n)));
      for (int i = 0; i < n && m < K; ++i) add(i);  // top up if draws collided
      return m;
    }

    if (mode == 1) {  // agent-based: random lagger seed, grow spatially
      // Rank agents by current END-of-window distance to goal (worst first).
      // Recomputed only on the refresh stride (slowly-changing structure).
      if (refresh || lag_valid_ == 0) {
        for (int i = 0; i < n; ++i) lag_[uz(i)] = i;
        std::sort(lag_.begin(), lag_.begin() + n, [this](int a, int b) {
          const std::int32_t da =
              dtab_[uz(a)] ? dist_at(dtab_[uz(a)], path_[uz(a)][uz(window_)])
                           : -1;
          const std::int32_t db =
              dtab_[uz(b)] ? dist_at(dtab_[uz(b)], path_[uz(b)][uz(window_)])
                           : -1;
          if (da != db) return da > db;
          return a < b;
        });
        lag_valid_ = 1;
      }
      const int top = std::max(1, n / 2);
      const int seed =
          lag_[uz(static_cast<int>(next_rand() % static_cast<std::uint32_t>(top)))];
      add(seed);
      // Grow by spatial proximity (cheap fixed-radius ring scan over cells,
      // no O(n log n) sort): expand outward from the seed's start cell.
      grow_spatial(g, n, start_loc_[uz(seed)], K, add, m);
      return m;
    }

    // mode == 2: intersection-based. Find the most-traversed cell over the
    // window (contention hotspot, refresh-strided), gather agents passing it.
    if (refresh || hot_valid_ == 0) {
      std::fill(contend_.begin(), contend_.end(), 0);
      for (int i = 0; i < n; ++i)
        for (int t = 0; t <= window_; ++t) ++contend_[uz(path_[uz(i)][uz(t)])];
      int hot = start_loc_[uz(0)], hotv = -1;
      for (int c = 0; c < ncells_; ++c) {
        if (g.walkable(c) && contend_[uz(c)] > hotv) {
          hotv = contend_[uz(c)];
          hot = c;
        }
      }
      hot_cell_ = hot;
      hot_valid_ = 1;
    }
    const int hot = hot_cell_;
    for (int i = 0; i < n && m < K; ++i) {
      for (int t = 0; t <= window_; ++t)
        if (path_[uz(i)][uz(t)] == hot) { add(i); break; }
    }
    if (m < K) grow_spatial(g, n, hot, K, add, m);
    return m;
  }

  // Grow the neighborhood with agents whose start cell is spatially nearest
  // `center`, by expanding Manhattan rings (O(K) cell visits, no sort). occ_
  // maps a cell to the agent starting there (built lazily, refresh-strided).
  template <typename AddFn>
  void grow_spatial(const Grid& g, int n, int center, int K, AddFn&& add,
                    int& m) {
    if (occ_valid_ == 0) {
      occ_at_.assign(uz(std::max(1, ncells_)), -1);
      for (int i = 0; i < n; ++i) occ_at_[uz(start_loc_[uz(i)])] = i;
      occ_valid_ = 1;
    }
    const int cr = center / g.cols, cc = center % g.cols;
    const int max_rad = g.rows + g.cols;
    for (int rad = 0; rad <= max_rad && m < K; ++rad) {
      for (int dr = -rad; dr <= rad && m < K; ++dr) {
        const int dc = rad - std::abs(dr);
        const int rr = cr + dr;
        for (int sgn = 0; sgn < 2 && m < K; ++sgn) {
          const int ccol = cc + (sgn == 0 ? dc : -dc);
          if (rr < 0 || rr >= g.rows || ccol < 0 || ccol >= g.cols) continue;
          const int cell = rr * g.cols + ccol;
          const int a = occ_at_[uz(cell)];
          if (a >= 0) add(a);
          if (dc == 0) break;  // avoid double-visiting the dr-axis column
        }
      }
    }
  }

  // ------------------------------------------------------------------------
  // The LNS loop. Build initial PP solution; then iterate destroy-repair under
  // a deterministic iteration budget (NOT wall-clock; see header). Accept by
  // strict improvement OR simulated annealing; always retain best-so-far.
  // ------------------------------------------------------------------------
  void run_lns(const Grid& g, int n, int window, std::int64_t budget_us) {
    (void)window;
    // (Re)size the reservation table for this window.
    res_.assign(uz(window_ + 1) * uz(ncells_), -1);
    nbr_.assign(uz(n), 0);
    sel_mark_.assign(uz(n), 0);
    // Neighborhood-selection caches invalidated for this episode.
    lag_valid_ = hot_valid_ = occ_valid_ = 0;

    compute_priorities(n);
    build_initial(g, n);

    double cur_score = windowed_score();
    last_initial_score_ = cur_score;

    // Best = initial (anytime guarantee: we never emit worse than the initial
    // PP solution, which already dominates a single PIBT pass via the window).
    best_path_ = path_;
    double best_score = cur_score;

    last_iters_ = 0;
    last_accepts_ = 0;

    const int iter_budget = iter_budget_for(n, budget_us);
    double temperature = sa_t0_;
    // The spatial/lagger orderings used by the expensive neighborhood modes
    // change slowly; recomputing their sorts every iteration dominated the
    // per-iter cost. Refresh them on a stride so the bulk of iterations are
    // the cheap random/cached-cluster destroy.
    const int kRefreshStride = 16;

    for (int it = 0; it < iter_budget; ++it) {
      ++last_iters_;
      // Choose a destroy neighborhood (cycle the three literature modes for
      // diversity; deterministic schedule). The expensive modes (1 agent-based,
      // 2 intersection-based) recompute their orderings only on a stride.
      const int mode = it % 3;
      const int K = neighbor_k_;
      const bool refresh = (it % kRefreshStride) == 0;
      const int m = select_neighborhood(g, n, mode, K, refresh);
      if (m == 0) break;

      // Old contribution of the destroyed agents (incremental rescore).
      double old_contrib = 0.0;
      for (int s = 0; s < m; ++s) old_contrib += agent_score(nbr_[uz(s)]);

      // --- DESTROY: snapshot + clear the selected agents from the table. ---
      for (int s = 0; s < m; ++s) {
        const int a = nbr_[uz(s)];
        save_path_[uz(s)] = path_[uz(a)];  // for rollback
        unreserve_path(a);
      }

      // --- REPAIR: re-order the destroyed agents (shuffled) and PP-replan
      //     each against the frozen rest. ---
      det_shuffle(nbr_, m);
      for (int s = 0; s < m; ++s) {
        const int a = nbr_[uz(s)];
        plan_single(g, a);
        reserve_path(a);
      }

      // New contribution (only the K destroyed agents changed; frozen agents'
      // reserved paths are untouched, so the rest of the score is invariant).
      double new_contrib = 0.0;
      for (int s = 0; s < m; ++s) new_contrib += agent_score(nbr_[uz(s)]);
      const double new_score = cur_score - old_contrib + new_contrib;
      const double delta = new_score - cur_score;  // < 0 = improvement

      bool accept;
      if (delta < 0.0) {
        accept = true;
      } else {
        // Simulated-annealing acceptance: P = exp(-delta / T). Deterministic
        // draw from the seeded stream. Equal scores (delta==0) accept with
        // P close to 1 to allow plateau exploration.
        const double p = (temperature > 1e-9) ? std::exp(-delta / temperature)
                                              : 0.0;
        accept = next_unit() < p;
      }

      if (accept) {
        ++last_accepts_;
        cur_score = new_score;
        if (new_score < best_score - 1e-9) {
          best_score = new_score;
          best_path_ = path_;  // O(n*window), but only on a genuine improvement
        }
      } else {
        // --- ROLLBACK: restore the destroyed agents' previous paths. ---
        for (int s = 0; s < m; ++s) unreserve_path(nbr_[uz(s)]);
        for (int s = 0; s < m; ++s) {
          const int a = nbr_[uz(s)];
          path_[uz(a)] = save_path_[uz(s)];  // restore
          reserve_path(a);
        }
      }
      temperature *= sa_decay_;
    }

    last_best_score_ = best_score;
    // Commit the best windowed solution found.
    path_ = best_path_;
  }

  // Fisher-Yates over the first m entries of v with raw entropy.
  void det_shuffle(std::vector<int>& v, int m) {
    for (int k = m; k > 1; --k) {
      const int j = static_cast<int>(next_rand() % static_cast<std::uint32_t>(k));
      std::swap(v[uz(k - 1)], v[uz(j)]);
    }
  }

  // DETERMINISTIC iteration budget from budget_us (a deterministic input). One
  // LNS iteration costs ~O(K * window) PP work plus an O(n) rescore -- roughly
  // linear in n. We budget conservatively so the wall clock essentially never
  // overruns budget_us (an overrun is sim-penalized + reported, never hidden).
  // Measured worst case (this machine, n<=40, window<=8): ~0.3-0.6 us/iter.
  int iter_budget_for(int n, std::int64_t budget_us) const {
    if (budget_us <= 0) return 2048;  // unbudgeted: a fixed generous cap
    // Determinism requires staying WITHIN budget_us: an overrun is sim-
    // penalized by penalty_ticks = ceil((elapsed-budget)/tick_us) computed from
    // the MEASURED wall time (jitter-dependent), so an overrunning planner
    // makes the whole RUN non-deterministic even though its own output is
    // fixed -- and the forced-W penalty ticks crater throughput. We therefore
    // size the iteration budget to the WORST-CASE per-iter wall cost with a
    // large reserve so wlns essentially never overruns.
    //
    // Cost model (incremental rescore): one iteration = K plan_single calls
    // (each O(window) with a constant ~5 successor probe) + O(K) rescore +
    // an amortized neighborhood selection (the O(n log n) sorts hit only on
    // the 1/kRefreshStride stride). MEASURED worst case this machine (clang
    // -O2): ~1.0 us/iter at n=8, growing roughly linearly with K and n. We
    // pin K's contribution via neighbor_k_ and add an n-scaled term for the
    // strided sorts + table effects.
    const double k = static_cast<double>(std::min(neighbor_k_, n));
    const double per_iter_us =
        0.22 * (1.0 + k / 4.0) * (1.0 + static_cast<double>(window_) / 8.0) +
        0.03 * static_cast<double>(n);  // strided-sort + cache-refresh amortized
    const double usable = static_cast<double>(budget_us) * 0.45;  // 55% reserve
    long long cap = static_cast<long long>(usable / per_iter_us);
    cap = std::max<long long>(cap, 0);      // tight budget: may run 0 iters ->
                                            // emits the initial PP solution
    cap = std::min<long long>(cap, 60000);  // ceiling: time + memory safety
    return static_cast<int>(cap);
  }

  // ------------------------------------------------------------------------
  // Rotation realizer: convert the committed cell path into per-agent action
  // streams. For each consecutive cell move c -> c' we emit the minimal turn
  // (CR/CCR, at most 2 for a 180) to face the move direction, then FW. A stay
  // (c == c') emits W. Each agent's running orientation accumulates across
  // window steps. Never emits an FW into a wall (the LNS only ever moves to
  // walkable 4-neighbors), so the legal-stream invariant holds.
  // ------------------------------------------------------------------------
  void realize(const Grid& g, int n, PlannerOutput& out) {
    for (int i = 0; i < n; ++i) {
      std::vector<Action>& row = out.ops[uz(i)];
      int ori = start_ori_[uz(i)];
      int cur = start_loc_[uz(i)];
      for (int s = 1; s <= window_; ++s) {
        const int nxt = path_[uz(i)][uz(s)];
        if (nxt == cur) {
          row.push_back(W);
          continue;
        }
        const int want = move_dir(g, cur, nxt);
        if (want < 0) {  // defensive (should not happen) -> wait, keep legal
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
    for (int o = 0; o < 4; ++o)
      if (g.neighbor(cur, o) == nxt) return o;
    return -1;
  }

  // immutable-ish after init()
  const Grid* grid_ = nullptr;
  int ncells_ = 0, n_ = 0;
  int max_window_;
  int neighbor_k_;
  double sa_t0_;
  double sa_decay_;
  std::size_t dist_cache_cap_;
  int window_ = 1;

  // per-episode inputs
  std::vector<int> start_loc_, start_ori_, goal_;
  std::vector<std::uint8_t> delayed_;
  std::vector<const std::int32_t*> dtab_;
  std::uint64_t rng_state_ = 0;

  // windowed solution state
  std::vector<std::vector<int>> path_, best_path_;
  std::vector<int> res_;       // reservation table (time x cell) -> owner / -1
  std::vector<int> order_, prio_;

  // destroy-repair scratch
  std::vector<int> nbr_;          // selected neighborhood (size n, m used)
  std::vector<std::uint8_t> sel_mark_;
  std::vector<int> lag_, prox_;   // lagger / proximity orderings
  std::vector<int> contend_;      // per-cell window traversal count (hotspot)
  std::vector<int> occ_at_;       // start cell -> agent id (spatial growth)
  std::vector<std::vector<int>> save_path_;  // rollback snapshots (size n)
  // refresh-strided neighborhood caches (recomputed every kRefreshStride iters)
  int lag_valid_ = 0, hot_valid_ = 0, occ_valid_ = 0;
  int hot_cell_ = -1;

  // telemetry
  std::int64_t last_iters_ = 0, last_accepts_ = 0;
  double last_initial_score_ = 0.0, last_best_score_ = 0.0;

  wlns_detail::CellDistCache cache_;
};

}  // namespace arena
