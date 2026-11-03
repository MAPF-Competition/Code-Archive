#pragma once
// ============================================================================
// planners/epibt.h -- EPIBT (Enhanced PIBT) plug-in for the Track D arena.
//
// Paper: Yukhnevich & Andreychuk, "Enhancing PIBT via Multi-Action
// Operations", arXiv:2511.09193v1 (extended AAAI-26 version) = epibt.pdf.
// Mechanism map (paper -> code):
//   * Length-3 multi-action operations deduplicated by occupied-cell
//     sequence (17 ops, Table 1) with terminal-rotation merging and
//     best-heading h (p.3) -> kOpTable / reachable_headings() / op_h().
//   * Ranking w_op = h * alpha + beta_op, beta favoring move > rotate > wait
//     (p.4 + FRW tie-break ablation, appendix) -> exact lexicographic key
//     (h_after_op, first-action class F > R/C > W, fixed table index).
//   * Algorithm 1 (main loop) + Algorithm 2 (selection with priority
//     inheritance over operations, on-stack "hit" flag, revisit limit
//     L = 10, single-collider rebuild, skip of ops colliding with >= 2
//     agents) -> plan() phases C-F and select().
//   * Inheritance of operations (p.4): shift out the executed prefix, pad
//     with W; the INHERIT template switch ablates it ("PIBT+MAO+Revisit").
// Deviations are marked "ARENA:" inline; the paper's LNS and Graph Guidance
// extensions are out of scope. Fully deterministic: PlannerInput::rng_seed
// is unused (the paper's FRW tie-break variant needs no randomness).
// ============================================================================

#include "../arena_types.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <unordered_map>
#include <vector>

namespace arena {
namespace epibt_detail {

constexpr int kOpLen = 3;    // operation length; 3 is the paper's sweet spot
constexpr int kNumOps = 17;  // unique cell sequences at length 3 (Table 1)
constexpr std::uint16_t kUnreach = 0xFFFF;  // BFS "infinity" (saturating)

inline std::size_t uz(int i) { return static_cast<std::size_t>(i); }

// One canonical multi-action operation. Of all {F,R,C,W}^3 strings yielding
// the same occupied-cell sequence exactly one survives (17 total).
// Terminal-rotation merge: trailing rotation choices stay as W "free slots";
// h uses the best reachable final heading and the slots become real
// rotations only at emission time (ARENA: the paper replans every step so
// the merge is lossless there; the arena commits multi-step ops, so we
// materialize the best-heading rotation into the emitted action string --
// the cell sequence, hence every reservation test, is unchanged by this).
struct OpDef {
  Action acts[kOpLen];
  std::uint8_t free_slots;  // trailing slots whose rotation is still free
  std::uint8_t cls;         // first-action class: 0=F, 1=R/C, 2=W (beta_op)
};

inline constexpr std::array<OpDef, kNumOps> kOpTable = {{
    {{FW, FW, FW}, 0, 0},    //  0 FFF
    {{FW, FW, W}, 1, 0},     //  1 FFW  (merges FFR / FFC)
    {{FW, W, FW}, 0, 0},     //  2 FWF
    {{FW, CR, FW}, 0, 0},    //  3 FRF
    {{FW, CCR, FW}, 0, 0},   //  4 FCF
    {{FW, W, W}, 2, 0},      //  5 FWW  (merges F + any in-place tail)
    {{CR, FW, FW}, 0, 1},    //  6 RFF
    {{CCR, FW, FW}, 0, 1},   //  7 CFF
    {{CR, FW, W}, 1, 1},     //  8 RFW  (merges RFR / RFC)
    {{CCR, FW, W}, 1, 1},    //  9 CFW  (merges CFR / CFC)
    {{CR, W, FW}, 0, 1},     // 10 RWF  (== WRF by cell sequence)
    {{CCR, W, FW}, 0, 1},    // 11 CWF  (== WCF by cell sequence)
    {{CR, CR, FW}, 0, 1},    // 12 RRF  (== CCF by cell sequence)
    {{W, FW, FW}, 0, 2},     // 13 WFF
    {{W, FW, W}, 1, 2},      // 14 WFW  (merges WFR / WFC)
    {{W, W, FW}, 0, 2},      // 15 WWF
    {{W, W, W}, 3, 2},       // 16 WWW  (merges every in-place string)
}};
constexpr int kIdxWWW = 16;

// States visited while executing an action string from (loc, ori): cell[t]
// is the cell occupied after t actions; ok=false if any FW hits a wall or
// leaves the grid (Algorithm 2 line 5: such ops are skipped).
struct OpPath {
  int cell[kOpLen + 1] = {-1, -1, -1, -1};
  int ori_final = 0;
  bool ok = false;
};

inline OpPath apply_actions(const Grid& g, int loc, int ori, const Action* a,
                            int len) {
  OpPath p;
  p.cell[0] = loc;
  int c = loc, o = ori;
  for (int t = 0; t < len; ++t) {
    switch (a[t]) {
      case FW:
        c = g.neighbor(c, o);
        if (c < 0) return p;  // ok stays false
        break;
      case CR: o = (o + 1) & 3; break;
      case CCR: o = (o + 3) & 3; break;
      default: break;  // W (NA is never stored in an op)
    }
    p.cell[t + 1] = c;
  }
  p.ori_final = o;
  p.ok = true;
  return p;
}

// Headings reachable by re-purposing `free_slots` trailing W slots as
// rotations. Output order = deterministic tie-break: stay, CR, CCR, 180.
inline int reachable_headings(int ori_final, int free_slots, int out[4]) {
  int m = 0;
  out[m++] = ori_final;
  if (free_slots >= 1) { out[m++] = (ori_final + 1) & 3; out[m++] = (ori_final + 3) & 3; }
  if (free_slots >= 2) out[m++] = (ori_final + 2) & 3;
  return m;
}

// Per-goal backward BFS over (cell, orientation) states; FW/CR/CCR edges
// cost one step each -- identical to the rotation-aware lower bound of the
// arena metrics (arena_types.h, Metrics comment), so h and the priorities
// dist(s_k, g_k) of Algorithm 1 line 5 are true step lower bounds. Tables
// are cached across episodes (lifelong goal streams revisit cells) under a
// byte budget with deterministic FIFO eviction; tables touched in the
// current episode are never evicted (pointer stability for dt_[]).
class DistCache {
 public:
  void reset(const Grid* g, std::size_t max_bytes) {
    g_ = g;
    max_bytes_ = max_bytes;
    tabs_.clear();
    fifo_.clear();
    bytes_ = use_ = 0;
  }
  void new_episode() { ++use_; }

  // nullptr if not cached. Marks the table as used this episode.
  const std::uint16_t* lookup(int goal) {
    auto it = tabs_.find(goal);
    if (it == tabs_.end()) return nullptr;
    it->second.used = use_;
    return it->second.d.data();
  }

  // Builds the table for `goal` (caller guarantees absence + walkability).
  // Cost is O(4 * cells); the planner clock-gates calls to this.
  const std::uint16_t* build(int goal) {
    evict();
    Entry e;
    e.used = use_;
    const std::size_t ns = static_cast<std::size_t>(g_->size()) * 4u;
    e.d.assign(ns, kUnreach);
    std::vector<std::int32_t> q;
    q.reserve(256);
    for (int o = 0; o < 4; ++o) { e.d[uz(goal * 4 + o)] = 0; q.push_back(goal * 4 + o); }
    for (std::size_t head = 0; head < q.size(); ++head) {
      const int s = q[head], c = s >> 2, o = s & 3;
      const std::uint16_t base = e.d[uz(s)];
      if (base + 1 >= kUnreach) continue;  // saturate on pathological maps
      const std::uint16_t nd = static_cast<std::uint16_t>(base + 1);
      auto relax = [&](int cell, int ori) {
        if (e.d[uz(cell * 4 + ori)] <= nd) return;
        e.d[uz(cell * 4 + ori)] = nd;
        q.push_back(cell * 4 + ori);
      };
      relax(c, (o + 1) & 3);                        // predecessor via CCR
      relax(c, (o + 3) & 3);                        // predecessor via CR
      const int pc = g_->neighbor(c, (o + 2) & 3);  // predecessor via FW
      if (pc >= 0) relax(pc, o);
    }
    bytes_ += ns * sizeof(std::uint16_t);
    auto r = tabs_.emplace(goal, std::move(e));
    fifo_.push_back(goal);
    return r.first->second.d.data();
  }

 private:
  void evict() {
    std::size_t guard = fifo_.size();  // each entry inspected at most once
    while (bytes_ > max_bytes_ && guard-- > 0 && !fifo_.empty()) {
      const int goal = fifo_.front();
      fifo_.pop_front();
      auto it = tabs_.find(goal);
      if (it == tabs_.end()) continue;
      if (it->second.used == use_) { fifo_.push_back(goal); continue; }  // in use: keep
      bytes_ -= it->second.d.size() * sizeof(std::uint16_t);
      tabs_.erase(it);
    }
  }

  struct Entry {
    std::vector<std::uint16_t> d;
    std::uint64_t used = 0;
  };
  const Grid* g_ = nullptr;
  std::unordered_map<int, Entry> tabs_;
  std::deque<int> fifo_;
  std::size_t bytes_ = 0, max_bytes_ = 0;
  std::uint64_t use_ = 0;
};

}  // namespace epibt_detail

// ----------------------------------------------------------------------------
// EPIBT planner. INHERIT toggles "Inheritance of Operations" (paper p.4) so
// the tournament can ablate it: EPIBT<false> initializes every agent with
// WWW each episode (the paper's "PIBT+MAO+Revisit" ablation arm).
// ----------------------------------------------------------------------------
template <bool INHERIT>
class EPIBTPlanner final : public Planner {
  using Clock = std::chrono::steady_clock;
  using OpPath = epibt_detail::OpPath;
  static constexpr int kOpLen = epibt_detail::kOpLen;
  static constexpr int kMaxDepth = 2048;  // recursion guard; push chains have
                                          // strictly decreasing priority, so
                                          // depth <= n -- this caps stack use
  static constexpr int kNone = -1, kMulti = -2;
  static std::size_t uz(int i) { return epibt_detail::uz(i); }

 public:
  explicit EPIBTPlanner(int revisit_limit = 10,  // paper: L = 10 (appendix)
                        std::size_t dist_cache_bytes = std::size_t{192} << 20)
      : revisit_limit_(revisit_limit), dist_cache_bytes_(dist_cache_bytes) {}

  const char* name() const override {
    return INHERIT ? "EPIBT3" : "EPIBT3_noIO";
  }

  void init(const Grid& grid, int num_agents, const SimConfig& cfg) override {
    // Expected committed steps per episode; only used to disambiguate the
    // inheritance replay (see build_inherited()).
    steps_per_ep_ = (cfg.max_counter > 0 && cfg.episode_ticks > 0)
                        ? cfg.episode_ticks / cfg.max_counter
                        : -1;
    grid_ = grid;
    ncells_ = grid_.size();
    owner_.assign(uz((kOpLen + 1) * ncells_), -1);
    stamp_.assign(owner_.size(), 0);
    epoch_ = 0;
    dcache_.reset(&grid_, dist_cache_bytes_);
    resize_agents(num_agents);
  }

  PlannerOutput plan(const PlannerInput& in) override {
    const auto t0 = Clock::now();
    const std::vector<AgentState>& st = *in.states;
    const std::vector<int>& goals = *in.goals;
    const int n = static_cast<int>(st.size());
    if (ncells_ == 0 && in.grid != nullptr) init(*in.grid, n, SimConfig{});
    if (n != n_) resize_agents(n);
    PlannerOutput out;
    out.ops.assign(uz(n), {});
    if (n == 0) return out;

    // Budget: keep a small margin for output assembly so the harness-measured
    // wall time stays under budget_us (normative sec. 6).
    // Margin must never consume the whole budget: the original
    // max(budget/20, 200) floor put EPIBT into a budget-honest coma at
    // 200us budgets (tournament G7 root cause) — the BFS deadline became
    // t0 and no distance table was ever built.
    const std::int64_t margin = std::min<std::int64_t>(
        200, std::max<std::int64_t>(20, in.budget_us / 20));
    const std::int64_t usable = std::max<std::int64_t>(in.budget_us - margin, 0);
    deadline_ = t0 + std::chrono::microseconds(usable);
    const auto bfs_deadline = t0 + std::chrono::microseconds(usable / 2);
    ++epoch_;  // invalidates all reservations of the previous episode
    dcache_.new_episode();

    // Phase A: effective start states. ARENA: an agent may carry an
    // irreversible in-progress action at the boundary (mid_action()); new
    // ops execute only after it completes, so plan from the post-completion
    // state and keep a mid-FW's vacated source cell reserved at t = 0. The
    // observed delay flag is deliberately ignored: the paper has no delay
    // model -- making EPIBT's delay blindness measurable is an arena goal.
    for (int k = 0; k < n; ++k) {
      int loc = st[uz(k)].loc, ori = st[uz(k)].ori;
      src_extra_[uz(k)] = -1;
      if (st[uz(k)].mid_action()) {
        const Action a = st[uz(k)].current_action;
        if (a == FW) {
          const int nx = grid_.neighbor(loc, ori);
          if (nx >= 0) { src_extra_[uz(k)] = loc; loc = nx; }
        } else if (a == CR) { ori = (ori + 1) & 3; }
        else if (a == CCR) { ori = (ori + 3) & 3; }
      }
      sloc_[uz(k)] = loc;
      sori_[uz(k)] = ori;
      goal_[uz(k)] =
          (goals[uz(k)] >= 0 && grid_.walkable(goals[uz(k)])) ? goals[uz(k)] : -1;
    }

    // Phase B: distance tables (clock-gated; early episodes warm the cache).
    for (int k = 0; k < n; ++k) {
      dt_[uz(k)] = nullptr;
      if (goal_[uz(k)] < 0) continue;
      dt_[uz(k)] = dcache_.lookup(goal_[uz(k)]);
      if (dt_[uz(k)] == nullptr && Clock::now() < bfs_deadline)
        dt_[uz(k)] = dcache_.build(goal_[uz(k)]);
    }

    // Phase C: inherited operations a'_k (Alg. 1 line 2).
    for (int k = 0; k < n; ++k) {
      build_inherited(k);
      cur_[uz(k)] = inh_[uz(k)];
      chosen_[uz(k)] = -1;
      visited_[uz(k)] = onstack_[uz(k)] = 0;
    }

    // Phase D: priorities (Alg. 1 lines 5-6). p_k = dist(s_k, g_k); the
    // agent index breaks ties (the push test p_l <= p needs a strict total
    // order). Idle agents sort last but stay pushable; agents without a
    // usable distance table cannot rank ops -> frozen on their inherited op
    // and made unpushable via visited = L (checked at Alg. 2 line 12).
    const std::int64_t big_p = static_cast<std::int64_t>(ncells_) * 4 + 8;
    for (int k = 0; k < n; ++k) {
      std::int64_t p = big_p;
      if (goal_[uz(k)] >= 0) {
        const std::uint16_t d =
            dt_[uz(k)] ? dt_[uz(k)][uz(sloc_[uz(k)] * 4 + sori_[uz(k)])]
                       : epibt_detail::kUnreach;
        if (d == epibt_detail::kUnreach)
          visited_[uz(k)] = static_cast<std::uint8_t>(revisit_limit_);
        else
          p = d;
      }
      upri_[uz(k)] = p * static_cast<std::int64_t>(n + 1) + k;
    }

    // Phase E: reservation init (Alg. 1 lines 3-4). t = 0: every agent blocks
    // its start cell (never released). Two effective starts can only clash in
    // a permanent V4 wedge (both mid-FW into the same cell); the later agent
    // then plans from its source cell -- it is frozen forever anyway.
    for (int k = 0; k < n; ++k) {
      if (owner_at(0, sloc_[uz(k)]) != kNone && src_extra_[uz(k)] >= 0) {
        sloc_[uz(k)] = src_extra_[uz(k)];
        src_extra_[uz(k)] = -1;
        build_inherited(k);  // re-derive from the corrected start
        cur_[uz(k)] = inh_[uz(k)];
      }
      res_set(0, sloc_[uz(k)], k);
      if (src_extra_[uz(k)] >= 0 && owner_at(0, src_extra_[uz(k)]) == kNone)
        res_set(0, src_extra_[uz(k)], k);
    }
    // ARENA: delays desynchronize agents, so unlike the paper the inherited
    // set is not guaranteed mutually collision-free. Any agent whose path
    // cannot coexist with the already-reserved set is demoted to WWW; a
    // demoted agent then seizes its own stay cells, cascade-demoting movers
    // that pass through them (each agent demotes at most once -> terminates).
    // Fixpoint invariant: every agent's path is FULLY reserved under its own
    // ownership, which keeps collide() exact during selection.
    work_.clear();
    work_budget_ = n;  // legit cascades demote each agent at most once; the
                       // cap only guards against malformed duplicate starts
    for (int k = 0; k < n; ++k) {
      claim_path(k);
      while (!work_.empty()) {
        const int e = work_.back();
        work_.pop_back();
        claim_path(e);
      }
    }

    // Phase F: main loop (Alg. 1 lines 7-11).
    order_.resize(uz(n));
    for (int k = 0; k < n; ++k) order_[uz(k)] = k;
    std::sort(order_.begin(), order_.end(),
              [this](int a, int b) { return upri_[uz(a)] < upri_[uz(b)]; });
    for (const int k : order_) {
      if (Clock::now() >= deadline_) break;  // budget honesty: stop planning;
                                             // the rest keep inherited ops
      if (visited_[uz(k)] != 0) continue;    // Alg. 1 line 8
      if (goal_[uz(k)] < 0) continue;        // idle: keep (WWW-ish) op
      res_remove(k);                         // Alg. 1 line 9
      if (!select(k, upri_[uz(k)], 0)) res_add(k);  // Alg. 1 lines 10-11
    }

    // Phase G: emission.
    const int emit_len = std::max(1, std::min(kOpLen, in.episode_commit_len));
    prev_emit_len_ = emit_len;
    for (int k = 0; k < n; ++k) {
      concretize(k);  // terminal-rotation merge -> concrete best heading
      record_prev(k);
      out.ops[uz(k)].assign(uz(emit_len), W);
      for (int t = 0; t < emit_len; ++t)
        out.ops[uz(k)][uz(t)] = cur_[uz(k)].acts[t];
    }
    return out;
  }

 private:
  struct AOp {  // a committed-op candidate: actions + occupied-cell path
    Action acts[kOpLen] = {W, W, W};
    int cell[kOpLen + 1] = {-1, -1, -1, -1};
    int ori_final = 0;
  };
  struct PrevPlan {  // last emission + its prefix states (for inheritance)
    Action acts[kOpLen] = {W, W, W};
    int loc[kOpLen + 1] = {-1, -1, -1, -1};
    int ori[kOpLen + 1] = {0, 0, 0, 0};
    bool valid = false;
  };

  void resize_agents(int n) {
    n_ = n;
    const std::size_t un = uz(n);
    cur_.assign(un, AOp{});
    inh_.assign(un, AOp{});
    prev_.assign(un, PrevPlan{});
    visited_.assign(un, 0);
    onstack_.assign(un, 0);
    chosen_.assign(un, -1);
    upri_.assign(un, 0);
    dt_.assign(un, nullptr);
    sloc_.assign(un, -1);
    sori_.assign(un, 0);
    goal_.assign(un, -1);
    src_extra_.assign(un, -1);
  }

  // Reservation table: dense (time x cell) owner array, epoch-stamped so
  // episode resets are O(1) (the dissected reference implementation uses the
  // same layout). The t = 0 layer holds start cells and is never removed.
  int owner_at(int t, int c) const {
    const std::size_t i = uz(t * ncells_ + c);
    return stamp_[i] == epoch_ ? owner_[i] : kNone;
  }
  void res_set(int t, int c, int k) {
    const std::size_t i = uz(t * ncells_ + c);
    stamp_[i] = epoch_;
    owner_[i] = k;
  }
  bool res_probe_free(int k) const {
    for (int t = 1; t <= kOpLen; ++t) {
      const int o = owner_at(t, cur_[uz(k)].cell[t]);
      if (o != kNone && o != k) return false;
    }
    return true;
  }
  void res_add(int k) {  // claims free layers; never steals a foreign one
    for (int t = 1; t <= kOpLen; ++t)
      if (owner_at(t, cur_[uz(k)].cell[t]) == kNone)
        res_set(t, cur_[uz(k)].cell[t], k);
  }
  void res_remove(int k) {
    for (int t = 1; t <= kOpLen; ++t) {
      const std::size_t i = uz(t * ncells_ + cur_[uz(k)].cell[t]);
      if (stamp_[i] == epoch_ && owner_[i] == k) owner_[i] = kNone;
    }
  }
  void demote(int k) {  // inherited op is unusable -> safe WWW fallback
    make_www(k);
    cur_[uz(k)] = inh_[uz(k)];
  }
  // Phase E helper: reserve k's whole path, demoting conflicting agents as
  // needed (see the Phase E comment). If k's path cannot claim a layer, k is
  // a WWW agent and the blocker is a mover crossing k's stay cell: the mover
  // is demoted, unreserved and queued for re-claiming.
  void claim_path(int k) {
    if (!res_probe_free(k)) demote(k);
    for (int t = 1; t <= kOpLen; ++t) {
      const int c = cur_[uz(k)].cell[t];
      const int e = owner_at(t, c);
      if (e == k) continue;
      if (e != kNone) {
        res_remove(e);
        demote(e);
        if (work_budget_-- > 0) work_.push_back(e);
      }
      res_set(t, c, k);
    }
  }

  // getUsed(s_k, op, P): distinct agents colliding with the candidate path.
  // Vertex: same cell at the same step. Edge: same edge traversed in opposite
  // directions (problem statement, p.2). Returns kNone, one agent id, or
  // kMulti for >= 2 distinct agents (Alg. 2 line 10 then skips the op).
  int collide(int k, const int* cell) const {
    int first = kNone;
    for (int t = 1; t <= kOpLen; ++t) {
      const int v = owner_at(t, cell[t]);
      if (v != kNone && v != k) {
        if (first == kNone) first = v;
        else if (v != first) return kMulti;
      }
      if (cell[t] != cell[t - 1]) {
        const int e = owner_at(t - 1, cell[t]);
        if (e != kNone && e != k && cur_[uz(e)].cell[t] == cell[t - 1]) {
          if (first == kNone) first = e;
          else if (e != first) return kMulti;
        }
      }
    }
    return first;
  }

  void make_www(int k) {
    AOp& op = inh_[uz(k)];
    op = AOp{};
    for (int t = 0; t <= kOpLen; ++t) op.cell[t] = sloc_[uz(k)];
    op.ori_final = sori_[uz(k)];
  }

  // Inheritance of operations (paper p.4): drop the executed prefix of the
  // previous op, pad with W. ARENA: the paper's shift is always exactly 1;
  // here delays/vetoes make the consumed count variable, and W ops leave the
  // state unchanged, so plain state matching is ambiguous across W runs. We
  // probe prefix lengths in the deterministic order m, m+1, m-1, ..., 0
  // around the expected consumption m (committed steps per episode; +1
  // covers a boundary inside an op, already advanced past in Phase A) and
  // take the first end-state match. Under delay-free execution this equals
  // the paper's exact shift for every agent, keeping the inherited set
  // mutually collision-free (precondition of the Lemma 1 argument, p.5). No
  // match falls back to WWW -- the paper's no-inheritance initialization.
  void build_inherited(int k) {
    make_www(k);
    if (!INHERIT || !prev_[uz(k)].valid) return;
    const PrevPlan& pv = prev_[uz(k)];
    const int jmax = std::min(kOpLen, prev_emit_len_);
    const int m = steps_per_ep_ >= 0 ? std::min(steps_per_ep_, jmax) : jmax;
    auto match = [&](int t) {
      return t >= 0 && t <= jmax && pv.loc[t] == sloc_[uz(k)] &&
             pv.ori[t] == sori_[uz(k)];
    };
    int j = -1;
    if (match(m)) j = m;
    else if (match(m + 1)) j = m + 1;
    else
      for (int t = m - 1; t >= 0; --t)
        if (match(t)) { j = t; break; }
    if (j < 0) return;
    Action acts[kOpLen] = {W, W, W};
    for (int t = j; t < kOpLen; ++t) acts[t - j] = pv.acts[t];
    const OpPath p = epibt_detail::apply_actions(grid_, sloc_[uz(k)],
                                                 sori_[uz(k)], acts, kOpLen);
    if (!p.ok) return;
    AOp& op = inh_[uz(k)];
    for (int t = 0; t < kOpLen; ++t) op.acts[t] = acts[t];
    for (int t = 0; t <= kOpLen; ++t) op.cell[t] = p.cell[t];
    op.ori_final = p.ori_final;
  }

  // h(s_k, op, g_k): rotation-aware lower bound after the op, minimized over
  // the best reachable final heading (terminal-rotation merge).
  int op_h(const std::uint16_t* tab, int final_cell, int ori_final,
           int free_slots) const {
    int hs[4];
    const int m = epibt_detail::reachable_headings(ori_final, free_slots, hs);
    int best = epibt_detail::kUnreach;
    for (int i = 0; i < m; ++i)
      best = std::min<int>(best, tab[uz(final_cell * 4 + hs[i])]);
    return best;
  }

  // Algorithm 2: operation selection with priority inheritance over
  // operations. `inh_pri` is the priority inherited along the push chain.
  bool select(int k, std::int64_t inh_pri, int depth) {
    ++visited_[uz(k)];
    onstack_[uz(k)] = 1;  // Alg. 2 line 3: visit count + "hit" flag
    if (depth >= kMaxDepth || Clock::now() >= deadline_) return fail(k);

    // Build + rank candidates: w_op = (h_after_op, class F>R>W, table idx).
    // The paper's "alpha set to a high value" == exact lexicographic order;
    // the fixed table index makes ties fully deterministic.
    OpPath paths[epibt_detail::kNumOps];
    std::int32_t keys[epibt_detail::kNumOps];
    int nc = 0;
    for (int i = 0; i < epibt_detail::kNumOps; ++i) {
      const epibt_detail::OpDef& od = epibt_detail::kOpTable[uz(i)];
      OpPath p = epibt_detail::apply_actions(grid_, sloc_[uz(k)],
                                             sori_[uz(k)], od.acts, kOpLen);
      if (!p.ok) continue;  // Alg. 2 line 5
      int h;
      if (goal_[uz(k)] < 0) {
        h = (i == epibt_detail::kIdxWWW) ? 0 : 1;  // idle: prefer staying
      } else if (dt_[uz(k)] == nullptr) {
        // No-table greedy fallback (G7 root-cause fix): Manhattan in
        // action-steps keeps agents productive when the BFS budget is
        // exhausted instead of freezing them on WWW.
        const int er = p.cell[kOpLen] / grid_.cols, ec = p.cell[kOpLen] % grid_.cols;
        const int gr = goal_[uz(k)] / grid_.cols, gc = goal_[uz(k)] % grid_.cols;
        h = std::abs(er - gr) + std::abs(ec - gc);
      } else {
        h = op_h(dt_[uz(k)], p.cell[kOpLen], p.ori_final, od.free_slots);
        if (h >= epibt_detail::kUnreach) continue;  // dead-end end state
      }
      paths[i] = p;
      keys[nc++] = static_cast<std::int32_t>(
          ((static_cast<std::int64_t>(h) * 3 + od.cls) << 5) | i);
    }
    std::sort(keys, keys + nc);  // Alg. 2 line 2

    for (int ci = 0; ci < nc; ++ci) {
      const int i = static_cast<int>(keys[ci] & 31);
      const OpPath& p = paths[i];
      const int who = collide(k, p.cell);
      if (who == kNone) {  // Alg. 2 lines 6-9: collision-free -> adopt
        adopt(k, i, p);
        onstack_[uz(k)] = 0;
        return true;
      }
      if (who == kMulti) continue;  // Alg. 2 line 10: >= 2 agents -> skip
                                    // (the paper's known weakness, kept on
                                    // purpose for the arena to expose)
      const int l = who;            // Alg. 2 line 11
      if (onstack_[uz(l)] != 0 ||
          visited_[uz(l)] >= static_cast<std::uint8_t>(revisit_limit_) ||
          upri_[uz(l)] <= inh_pri)
        continue;  // Alg. 2 lines 12-13
      // Alg. 2 lines 14-17: tentatively adopt op, rebuild l's operation under
      // the inherited priority.
      const AOp saved_op = cur_[uz(l)];
      const int saved_ch = chosen_[uz(l)];
      res_remove(l);
      adopt(k, i, p);
      if (select(l, inh_pri, depth + 1)) { onstack_[uz(k)] = 0; return true; }
      // Alg. 2 line 18. ARENA: the pseudocode literally re-adds
      // getPath(s_l, a_l) after the inner call's line 19 already reset a_l to
      // the inherited op; we restore l's actual previous operation instead so
      // the reservation set returns to exactly its pre-attempt contents
      // (reference-implementation behavior -- a revisited agent may already
      // own a non-inherited op).
      res_remove(k);
      cur_[uz(l)] = saved_op;
      chosen_[uz(l)] = saved_ch;
      res_add(l);
    }
    return fail(k);  // Alg. 2 lines 19-20
  }

  bool fail(int k) {  // a_k <- a'_k; caller restores the path (Alg. 1 l.11)
    cur_[uz(k)] = inh_[uz(k)];
    chosen_[uz(k)] = -1;
    onstack_[uz(k)] = 0;
    return false;
  }

  void adopt(int k, int op_idx, const OpPath& p) {
    const epibt_detail::OpDef& od = epibt_detail::kOpTable[uz(op_idx)];
    for (int t = 0; t < kOpLen; ++t) cur_[uz(k)].acts[t] = od.acts[t];
    for (int t = 0; t <= kOpLen; ++t) cur_[uz(k)].cell[t] = p.cell[t];
    cur_[uz(k)].ori_final = p.ori_final;
    chosen_[uz(k)] = op_idx;
    res_add(k);
  }

  // Terminal-rotation merge, emission half: rewrite the free trailing W slots
  // into the concrete rotation sequence reaching the best heading. Rotations
  // are in-cell, so the reserved cell sequence is untouched.
  void concretize(int k) {
    if (chosen_[uz(k)] < 0) return;  // inherited/fallback ops emit verbatim
    const epibt_detail::OpDef& od = epibt_detail::kOpTable[uz(chosen_[uz(k)])];
    if (od.free_slots == 0 || dt_[uz(k)] == nullptr || goal_[uz(k)] < 0) return;
    AOp& op = cur_[uz(k)];
    const int fc = op.cell[kOpLen], o0 = op.ori_final;
    int hs[4];
    const int m = epibt_detail::reachable_headings(o0, od.free_slots, hs);
    int best_o = o0, best_d = dt_[uz(k)][uz(fc * 4 + o0)];
    for (int i = 1; i < m; ++i) {  // iteration order = deterministic tie-break
      const int d = dt_[uz(k)][uz(fc * 4 + hs[i])];
      if (d < best_d) { best_d = d; best_o = hs[i]; }
    }
    const int diff = (best_o - o0) & 3;
    Action seq[kOpLen] = {W, W, W};
    if (diff == 1) seq[0] = CR;
    else if (diff == 3) seq[0] = CCR;
    else if (diff == 2) { seq[0] = CR; seq[1] = CR; }
    const int start = std::max(0, kOpLen - static_cast<int>(od.free_slots));
    for (int j = 0; start + j < kOpLen; ++j) op.acts[start + j] = seq[j];
    op.ori_final = best_o;
  }

  // Remember what was actually emitted (post-concretization) so the next
  // episode's inheritance replay works against simulator ground truth.
  void record_prev(int k) {
    PrevPlan& pv = prev_[uz(k)];
    int c = sloc_[uz(k)], o = sori_[uz(k)];
    pv.loc[0] = c;
    pv.ori[0] = o;
    pv.valid = true;
    for (int t = 0; t < kOpLen; ++t) {
      const Action a = cur_[uz(k)].acts[t];
      pv.acts[t] = a;
      if (a == FW) {
        const int nx = grid_.neighbor(c, o);
        if (nx >= 0) c = nx; else pv.valid = false;
      } else if (a == CR) { o = (o + 1) & 3; }
      else if (a == CCR) { o = (o + 3) & 3; }
      pv.loc[t + 1] = c;
      pv.ori[t + 1] = o;
    }
  }

  // immutable after init()
  Grid grid_;
  int ncells_ = 0, n_ = 0;
  int revisit_limit_;
  std::size_t dist_cache_bytes_;
  int steps_per_ep_ = -1;  // committed steps per episode (-1 = unknown)
  int prev_emit_len_ = 0;  // ops emitted last episode (caps the replay)
  // reservation table
  std::vector<std::int32_t> owner_;
  std::vector<std::uint32_t> stamp_;
  std::uint32_t epoch_ = 0;
  // per-agent episode state
  std::vector<AOp> cur_, inh_;
  std::vector<PrevPlan> prev_;
  std::vector<std::uint8_t> visited_, onstack_;
  std::vector<int> chosen_;
  std::vector<std::int64_t> upri_;
  std::vector<const std::uint16_t*> dt_;
  std::vector<int> sloc_, sori_, goal_, src_extra_;
  std::vector<int> order_, work_;
  int work_budget_ = 0;
  epibt_detail::DistCache dcache_;
  Clock::time_point deadline_{};
};

// Tournament entries: full EPIBT(3) and the inheritance-ablated arm.
using EPIBT3 = EPIBTPlanner<true>;
using EPIBT3NoIO = EPIBTPlanner<false>;

}  // namespace arena
