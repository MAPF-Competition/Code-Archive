#pragma once
#include "epibt_probe.h"
// ============================================================================
// EPIBT(3) action sampler for the dp_fork planner.
//
// Port of the arena-validated tests/planner_arena/planners/epibt.h
// (Yukhnevich & Andreychuk, "Enhancing PIBT via Multi-Action Operations",
// arXiv:2511.09193 = epibt.pdf). The tournament-winning configuration is
// ported: 17-op length-3 table, revisit limit L = 10, time-expanded
// reservations, budget margin per the arena G7 fix, and inheritance OFF
// (the EPIBT3_noIO arm: inheritance measured zero value in the arena
// tournament, so every round starts from WWW — this also deletes the whole
// demote-cascade machinery, because distinct start cells make the all-WWW
// inherited set trivially collision-free).
//
// Swappable-sampler contract (R4): DPFork::plan() calls Core::plan() to fill
// the SAME `actions` shape the per-step PIBT loop produces — equal-length
// per-agent Action vectors, at most num_steps long (shorter only on budget
// exhaustion, exactly like the PIBT loop's deadline break). The environment
// is never mutated (the PIBT path rolls env->start_states forward and
// restores it; this path simulates rolls internally instead).
//
// Adaptations vs the arena file, each with rationale:
//  * Grid = env->map (rows/cols, walkable = map[loc]==0) via neighbor_cell();
//    row-wrap guards mirror DistOracle::bfs_into / planner.cpp rollout.
//  * h(after-op endpoint -> goal) ranks with the SAME guide-path distance
//    the incumbent PIBT ranks with, then the fork's existing gated direct
//    sources (instead of the arena's private (cell,ori) BFS cache):
//      0. DPFork::get_gp_h       (agents WITH a guide path, i.e.
//         trajLNS.traj_dists[k] nonempty: distance to the flow-optimised
//         guide path + remaining path length — pibt.cpp's ranking signal)
//      1. DistOracle::ap_row     (shipped all-pairs artifact, O(1) exact)
//      2. DistOracle::goal_table (lazily built exact table, LRU-bounded,
//         clock-gated to the first half of the budget like the arena BFS)
//      3. DefaultPlanner::get_h  (small maps: shared global BFS tables —
//         the very tables today's PIBT ranks with; large maps: Manhattan)
//    All sources return grid-step (cell-unit) distances, so every term in
//    the ranking shares one unit (R1); the op-class and table-index terms
//    are strict sub-unit tie-breaks (h*3 + cls, cls < 3, then |idx| < 32).
//    ALT is deliberately NOT used per-op-endpoint: 16 random table reads
//    per candidate was the measured iron cache disaster (dist_oracle.h).
//  * The fork's h sources are heading-agnostic, so the paper's best-heading
//    op_h() merge degenerates to h(end cell). The emission half of the merge
//    (concretize) is kept in cell-only form: trailing free W slots rotate
//    toward the h-min neighbor of the end cell (deterministic E,S,W,N
//    tie-break), aligning the heading for the next round at zero cell cost.
//  * Multi-round horizon: ops are 3 steps but the episode needs num_steps
//    actions, so ceil(num_steps/3) EPIBT rounds run back to back, rolling
//    start states internally. Reservations use ABSOLUTE time layers over
//    the whole horizon — dense owner/stamp vectors over map cells x
//    (rounds*3+1) layers, epoch-stamped per episode, allocated once and
//    reused (round r writes layers r*3 .. r*3+3; round r-1's t=3 endpoint
//    claims ARE round r's start-cell claims, so the layers compose exactly).
//  * Idle agents target their fork dummy goal (spawn cell) instead of the
//    arena's goalless WWW preference — parity with today's PIBT semantics.
//  * Determinism (R5): no RNG anywhere; ranking and tie-breaks are fully
//    lexicographic (the arena's FRW tie-break needs no randomness).
//
// Scope decisions (documented here and at the planner.cpp call site):
//  * Guide-path / Frank-Wolfe flow phase RUNS in EPIBT mode: planner.cpp
//    executes episode setup + the guide-path/flow phase exactly as in the
//    PIBT path (same flow_end_time budget split) BEFORE dispatching here,
//    and EPIBT consumes the per-step PIBT share of the episode budget.
//    plan() receives the episode TrajLNS and h_of() prefers get_gp_h for
//    agents with a guide path. (The original wiring skipped the phase and
//    ranked on direct h — E0 measured that at -44% on warehouse.)
//  * DelayState penalties (LORR_PLANNER_DELAY) and rot-rank (LORR_ROT_RANK)
//    do not apply in EPIBT mode — both knobs default OFF anyway after the
//    I3 unit incident; re-tuning them in op space is explicitly out of
//    scope for this port.
//
// Knob (R2/R3): LORR_EPIBT=on|1 enables, default OFF. enabled() below is
// THE single gate; the [Knobs] banner in src/TaskScheduler.cpp calls it
// directly and scripts/verify_knobs.py KNOB_MAP mirrors it ("epibt",
// opt-in) — registered in the same change set as this file.
// ============================================================================

#include "heuristics.h"    // DefaultPlanner::get_h (shared BFS tables)
#include "congestion.h"    // /*CONG-HOOK*/ live congestion counter
                           // (LORR_CONG) — single source for gate + weight
#include "dist_oracle.h"   // DistOracle::ap_row / goal_table (gated, exact)
#include "orient_h.h"      // OrientH::h (LORR_ORIENT one-source switch)
#include "epibt_ext.h"     // /*EXT-HOOK*/ opt-in DR + JAM extensions
#include "op_gen_var.h"    // OP1 discriminator: distance-tied rotation headroom
#include "epibt_tierot.h"  // OP2 tie-level rotation-aware objective
#include "op_objective.h"  // OP3 compounding op-SA acceptance
#include "pibt.h"          // DPFork::get_gp_h (guide-path distance; defined
                           // in pibt.cpp — the standalone unit test links a
                           // stand-in, mirroring its get_h stand-in)
#include "restart_racing.h" // SA temperature/acceptance helpers
#include "SolverStats.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <vector>

namespace DPFork {
namespace EPIBT {

// Opt-in gate (R3): the eval box sets no env vars, so OFF is production.
inline bool enabled() {
    static const bool env_v = [] {
        const char* p = std::getenv("LORR_EPIBT");
        if (p != nullptr && (std::strcmp(p,"on")==0||std::strcmp(p,"1")==0)) return 1;
        if (p != nullptr && (std::strcmp(p,"off")==0||std::strcmp(p,"0")==0)) return -1;
        return 0;
    }();
    if (env_v != 0) return env_v > 0;
    return DPFork::EpibtProbe::map_ref();  // user-commanded probe pin
}

// E2 starvation breaker (opt-in per R3; see stall_ docs in Core).
inline bool age_enabled() {
    static const bool v = [] {
        const char* p = std::getenv("LORR_EPIBT_AGE");
        return p != nullptr && (std::strcmp(p, "on") == 0 ||
                                std::strcmp(p, "1") == 0);
    }();
    return v;
}

// Opt-in NMS-style annealing over EPIBT round priority tie-breaks. OFF keeps
// the shipped deterministic one-pass EPIBT behavior byte-identical.
inline bool sa_enabled() {
    static const bool v = [] {
        const char* p = std::getenv("LORR_EPIBT_SA");
        return p != nullptr && (std::strcmp(p, "on") == 0 ||
                                std::strcmp(p, "1") == 0);
    }();
    return v;
}

// Opt-in OP-ASSIGNMENT anneal (LORR_EPIBT_OPSA). Unlike LORR_EPIBT_SA (which
// perturbs the PRIORITY order and re-runs the whole greedy pass, re-converging
// to the same WWW joint-freeze = selection-ceiling), this searches the JOINT
// OP-ASSIGNMENT space: each step re-picks ONE robot's op via the inheritance
// cascade (select()) and Metropolis-accepts even net-progress-losing flips, so
// it can shove a chain of jammed agents sideways to escape the high-density
// gridlock that collapses iron above its carrying-capacity. The NMS PIBTS
// engine (Team_No_Man's_Sky), ported onto our DEPTH=3 substrate. Default OFF.
inline bool opsa_enabled() {
    static const bool env_v = [] {
        const char* p = std::getenv("LORR_EPIBT_OPSA");
        return p != nullptr && (std::strcmp(p,"on")==0||std::strcmp(p,"1")==0);
    }();
    return env_v || DPFork::EpibtProbe::map_ref();  // probe = full stack
}

// OP3 (LORR_EPIBT_OPSA_TPUT): swap the op-SA Metropolis acceptance objective
// from weighted_progress (distance-only = the H-B myopia OP0 pinned) to the
// compounding throughput_aligned form (op_objective.h round_throughput_score:
// completions primary, next-window-completable secondary, distance a bounded
// tie-break). Default OFF; only meaningful with LORR_EPIBT_OPSA=on.
inline bool opsa_tput_enabled() {
    static const bool env_v = [] {
        const char* p = std::getenv("LORR_EPIBT_OPSA_TPUT");
        return p != nullptr && (std::strcmp(p,"on")==0||std::strcmp(p,"1")==0);
    }();
    return env_v || DPFork::EpibtProbe::map_ref();  // probe = full stack
}

// Investigation telemetry (LORR_OPSA_LOG). Emits [OPSA] per plan(): rounds /
// flips (attempted op re-selects) / feasible / accepts (Metropolis) / improved
// rounds (best objective > greedy seed objective) / gain_sum. This separates
// "the anneal engages and improves its objective but throughput is flat"
// (a genuine objective!=throughput ceiling) from "the anneal barely engages"
// (a budget/convergence artifact that would make a flat A/B uninformative).
inline bool opsa_log_enabled() {
    static const bool v = [] {
        const char* p = std::getenv("LORR_OPSA_LOG");
        return p != nullptr && (std::strcmp(p, "on") == 0 ||
                                std::strcmp(p, "1") == 0);
    }();
    return v;
}

// Fixed op-assignment flip count (LORR_EPIBT_OPSA_FLIPS). 0 (default) = run to
// the per-tick deadline (production: maximise flips). >0 = run EXACTLY that many
// flips ignoring the wall clock, which makes the anneal reproducible for unit
// tests (the deadline-bounded loop is otherwise non-deterministic in flip count)
// and lets an A/B sweep the flip budget directly.
inline int opsa_max_flips() {
    static const int v = [] {
        const char* p = std::getenv("LORR_EPIBT_OPSA_FLIPS");
        const int x = p != nullptr ? std::atoi(p) : 0;
        return x > 0 ? x : 0;
    }();
    return v;
}

// Opt-in one-action commit: keep length-3 operation lookahead, but commit
// only action[0] before replanning. OFF preserves today's staged EPIBT
// behavior.
inline bool commit1_enabled() {
    static const bool v = [] {
        const char* p = std::getenv("LORR_EPIBT_COMMIT1");
        return p != nullptr && (std::strcmp(p, "on") == 0 ||
                                std::strcmp(p, "1") == 0);
    }();
    return v;
}

// Opt-in flow-aware op scorer: endpoint h still dominates on empty flow fields,
// but saturated guide-flow edges/cells are priced like the FW A* objective.
inline bool flow_op_enabled() {
    static const bool v = [] {
        const char* p = std::getenv("LORR_EPIBT_FLOW_OP");
        return p != nullptr && (std::strcmp(p, "on") == 0 ||
                                std::strcmp(p, "1") == 0);
    }();
    return v;
}

// Opt-in straightness scorer for EPIBT ops. OFF keeps the shipped op ranking
// byte-identical; ON prices real rotation ticks and terminal-merge rotations
// in the same cell-step key used by FLOW_OP.
inline bool straight_op_enabled() {
    static const bool v = [] {
        const char* p = std::getenv("LORR_EPIBT_STRAIGHT_OP");
        return p != nullptr && (std::strcmp(p, "on") == 0 ||
                                std::strcmp(p, "1") == 0);
    }();
    return v;
}

enum class CommitMode {
    kEnv,
    kFullOp,
    kFirstAction,
};

enum class FlowOpMode {
    kEnv,
    kOff,
    kOn,
};

enum class StraightOpMode {
    kEnv,
    kOff,
    kOn,
};

struct PlanOptions {
    bool perturb_priority = false;
    std::uint32_t perturb_seed = 0;
    int race_worker = 0;
};

inline bool use_commit1(CommitMode mode) {
    if (mode == CommitMode::kFirstAction) return true;
    if (mode == CommitMode::kFullOp) return false;
    return commit1_enabled();
}

inline bool use_flow_op(FlowOpMode mode) {
    if (mode == FlowOpMode::kOn) return true;
    if (mode == FlowOpMode::kOff) return false;
    return flow_op_enabled();
}

inline bool use_straight_op(StraightOpMode mode) {
    if (mode == StraightOpMode::kOn) return true;
    if (mode == StraightOpMode::kOff) return false;
    return straight_op_enabled();
}

namespace detail {

constexpr int kOpLen = 3;          // paper sweet spot, fixed per task scope
constexpr int kNumOps = 17;        // unique cell sequences at length 3
constexpr int kRevisitLimit = 10;  // paper appendix: L = 10
constexpr int kMaxDepth = 2048;    // recursion guard (priorities strictly
                                   // decrease along a push chain)
// Unreachable sentinel: above any real grid distance, below MAX_TIMESTEP
// (INT_MAX/2) so get_h's unreachable return also trips the >= test.
constexpr int kUnreachH = 100000000;

// One canonical multi-action operation (arena kOpTable, Table 1 of the
// paper). free_slots = trailing in-place slots concretize() may rewrite
// into rotations; cls = first-action class tie-break (0=F, 1=R/C, 2=W).
struct OpDef {
    Action acts[kOpLen];
    std::uint8_t free_slots;
    std::uint8_t cls;
};

inline constexpr std::array<OpDef, kNumOps> kOpTable = {{
    {{Action::FW, Action::FW, Action::FW}, 0, 0},    //  0 FFF
    {{Action::FW, Action::FW, Action::W}, 1, 0},     //  1 FFW
    {{Action::FW, Action::W, Action::FW}, 0, 0},     //  2 FWF
    {{Action::FW, Action::CR, Action::FW}, 0, 0},    //  3 FRF
    {{Action::FW, Action::CCR, Action::FW}, 0, 0},   //  4 FCF
    {{Action::FW, Action::W, Action::W}, 2, 0},      //  5 FWW
    {{Action::CR, Action::FW, Action::FW}, 0, 1},    //  6 RFF
    {{Action::CCR, Action::FW, Action::FW}, 0, 1},   //  7 CFF
    {{Action::CR, Action::FW, Action::W}, 1, 1},     //  8 RFW
    {{Action::CCR, Action::FW, Action::W}, 1, 1},    //  9 CFW
    {{Action::CR, Action::W, Action::FW}, 0, 1},     // 10 RWF
    {{Action::CCR, Action::W, Action::FW}, 0, 1},    // 11 CWF
    {{Action::CR, Action::CR, Action::FW}, 0, 1},    // 12 RRF
    {{Action::W, Action::FW, Action::FW}, 0, 2},     // 13 WFF
    {{Action::W, Action::FW, Action::W}, 1, 2},      // 14 WFW
    {{Action::W, Action::W, Action::FW}, 0, 2},      // 15 WWF
    {{Action::W, Action::W, Action::W}, 3, 2},       // 16 WWW
}};

// Forward neighbor of `loc` along heading `ori` (0:E 1:S 2:W 3:N); -1 on
// wall / out of grid. Row-wrap guards as in DistOracle::bfs_into.
inline int neighbor_cell(const SharedEnvironment* env, int loc, int ori) {
    const int cols = env->cols;
    const int col = loc % cols;
    int nxt = -1;
    switch (ori) {
        case 0: if (col == cols - 1) return -1; nxt = loc + 1; break;
        case 1: nxt = loc + cols; break;
        case 2: if (col == 0) return -1; nxt = loc - 1; break;
        default: nxt = loc - cols; break;
    }
    if (nxt < 0 || nxt >= static_cast<int>(env->map.size()) ||
        env->map[nxt] != 0) {
        return -1;
    }
    return nxt;
}

// Cells occupied while executing an op from (loc, ori); ok=false if any FW
// hits a wall (such ops are skipped, Alg. 2 line 5).
struct OpPath {
    int cell[kOpLen + 1] = {-1, -1, -1, -1};
    int ori_final = 0;
    bool ok = false;
};

inline OpPath apply_op(const SharedEnvironment* env, int loc, int ori,
                       const Action* acts) {
    OpPath p;
    p.cell[0] = loc;
    int c = loc, o = ori;
    for (int t = 0; t < kOpLen; ++t) {
        if (acts[t] == Action::FW) {
            c = neighbor_cell(env, c, o);
            if (c < 0) return p;  // ok stays false
        } else if (acts[t] == Action::CR) {
            o = (o + 1) & 3;
        } else if (acts[t] == Action::CCR) {
            o = (o + 3) & 3;
        }
        p.cell[t + 1] = c;
    }
    p.ori_final = o;
    p.ok = true;
    return p;
}

inline int advance_orientation(int ori, Action action) {
    if (action == Action::CR) return (ori + 1) & 3;
    if (action == Action::CCR) return (ori + 3) & 3;
    return ori;
}

inline int move_dir(const SharedEnvironment* env, int from, int to) {
    if (from == to) return -1;
    const int diff = to - from;
    if (diff == 1) return 0;
    if (diff == env->cols) return 1;
    if (diff == -1) return 2;
    if (diff == -env->cols) return 3;
    return -1;
}

// Rotation count of an op (CR/CCR actions) — the knob-independent dimension the
// OP1 discriminator (op_gen_var.h) measures among distance-tied candidates.
inline int op_rot_count(const OpDef& od) {
    int r = 0;
    for (int t = 0; t < kOpLen; ++t)
        if (od.acts[t] == Action::CR || od.acts[t] == Action::CCR) ++r;
    return r;
}

inline long long weighted_progress_score(
    const std::vector<int>& h_start,
    const std::vector<int>& h_end,
    const std::vector<long long>& power) {
    const std::size_t n =
        std::min(h_start.size(), std::min(h_end.size(), power.size()));
    long long score = 0;
    for (std::size_t i = 0; i < n; ++i) {
        score += power[i] *
                 (static_cast<long long>(h_start[i]) -
                  static_cast<long long>(h_end[i]));
    }
    return score;
}

}  // namespace detail

// ----------------------------------------------------------------------------
// Core: persistent EPIBT state (reservation table allocated once, reused
// across episodes). One instance lives in planner.cpp via core().
// ----------------------------------------------------------------------------
class Core {
    using Clock = std::chrono::steady_clock;
    static constexpr int kNone = -1, kMulti = -2;
    static constexpr int kOpLen = detail::kOpLen;

 public:
    // Fills `actions` (already cleared+resized by the caller) with up to
    // num_steps actions per agent. dummy_goals = fork spawn-cell goals for
    // agents with an empty goal queue (parity with the PIBT path).
    // lns = the fork's episode TrajLNS, with guide paths / flow ALREADY
    // updated by the caller's shared setup+flow phase; agents whose
    // traj_dists entry is nonempty rank with get_gp_h (the incumbent PIBT
    // signal), everyone else falls back to the direct-h chain. nullptr =
    // direct-h only (standalone unit test).
    void plan(int time_limit_ms, std::vector<std::vector<Action>>& actions,
              SharedEnvironment* env, int num_steps,
              const std::vector<int>& dummy_goals,
              TrajLNS* lns = nullptr,
              CommitMode commit_mode = CommitMode::kEnv,
              FlowOpMode flow_op_mode = FlowOpMode::kEnv,
              StraightOpMode straight_op_mode = StraightOpMode::kEnv,
              PlanOptions plan_options = PlanOptions{}) {
        const auto t0 = Clock::now();
        env_ = env;
        plan_options_ = plan_options;
        const int n = env->num_of_agents;
        if (n <= 0 || num_steps <= 0) return;
        if (OpGenVar::enabled()) OpGenVar::reset();  // OP1 discriminator

        // Budget: per-episode remaining time, margin per the arena G7 fix
        // (margin must never consume the whole budget at tiny budgets).
        const std::int64_t budget_us =
            static_cast<std::int64_t>(std::max(0, time_limit_ms)) * 1000;
        const std::int64_t margin = std::min<std::int64_t>(
            200, std::max<std::int64_t>(20, budget_us / 20));
        const std::int64_t usable =
            std::max<std::int64_t>(budget_us - margin, 0);
        deadline_ = t0 + std::chrono::microseconds(usable);
        const auto bfs_deadline = t0 + std::chrono::microseconds(usable / 2);

        const bool commit1 = use_commit1(commit_mode);
        const int rounds = commit1 ? num_steps
                                   : (num_steps + kOpLen - 1) / kOpLen;
        ensure_capacity(env, n, rounds * kOpLen + 1);
        ++epoch_;  // O(1) reset of the whole reservation table

        // Episode-fixed per-agent state: start pose, goal, h source.
        lns_ = lns;
        flow_op_active_ =
            use_flow_op(flow_op_mode) && lns_ != nullptr &&
            static_cast<int>(lns_->flow.size()) >= ncells_;
        straight_op_active_ = use_straight_op(straight_op_mode);
        tierot_active_ = EpibtTierot::enabled();  // OP2: tie-level rotation
        opsa_tput_ = opsa_tput_enabled();         // OP3: compounding acceptance
        if (opsa_log_enabled()) {
            opsa_rounds_ = opsa_flips_ = opsa_feas_ = 0;
            opsa_accepts_ = opsa_improved_ = opsa_gain_sum_ = 0;
        }
        const bool lns_on = lns != nullptr && !lns->traj_dists.empty();
        for (int k = 0; k < n; ++k) {
            sloc_[k] = env->start_states[k].location;
            sori_[k] = env->start_states[k].orientation;
            int g = env->goal_locations[k].empty()
                        ? (k < static_cast<int>(dummy_goals.size())
                               ? dummy_goals[k]
                               : sloc_[k])
                        : env->goal_locations[k].front().first;
            if (g < 0 || g >= ncells_ || env->map[g] != 0) g = sloc_[k];
            // E2-fix (audit 2026-06-11): stall accrues ONCE per plan()
            // call against REAL env positions (the in-round version ran
            // 2x/episode against planned rolls — execution-starved agents
            // never escalated and at-goal idlers polluted the tier,
            // triggering the s3 mass-escalation avalanche). Gates:
            // valid goal, not at goal, not delay-held; goal change
            // resets; post-move cooldown adds hysteresis.
            if (age_enabled()) {
                const int real_loc = env->curr_states.empty()
                                         ? sloc_[k]
                                         : env->curr_states[k].location;
                const bool at_goal = (g == real_loc);
                const bool held = ext_.dr_active && ext_.hold[k] != 0;
                if (g != last_goal_[k]) {
                    stall_[k] = 0;
                    last_goal_[k] = g;
                } else if (real_loc != last_loc_[k]) {
                    if (stall_[k] >= stall_threshold(k)) cooldown_[k] = 4;
                    stall_[k] = 0;
                } else if (!at_goal && !held) {
                    ++stall_[k];
                }
                if (cooldown_[k] > 0) --cooldown_[k];
                last_loc_[k] = real_loc;
            }
            goal_[k] = g;
            // Guide-path h-mode flag: fixed for the episode (the caller's
            // guide/flow phase ran before plan(); traj_dists cannot change
            // under us). Same per-agent test pibt.cpp's get_gp_h applies.
            gp_[k] = (lns_on && !lns->traj_dists[k].empty()) ? 1 : 0;
        }
        // h sources. goal_table pointers stay valid for the episode only if
        // the LRU cannot evict a table fetched this round: guard on the
        // budget (DistOracle pins nothing, unlike the arena DistCache).
        const bool oracle_on = DistOracle::enabled() && DistOracle::st().ready;
        const bool tables_safe =
            oracle_on &&
            DistOracle::st().budget_tables > static_cast<std::size_t>(n);
        for (int k = 0; k < n; ++k) {
            if (gp_[k] != 0) {
                // get_gp_h serves every query for this agent; don't spend
                // the O(1) row fetch or the BFS-table budget on it.
                ap_[k] = nullptr;
                tab_[k] = nullptr;
                continue;
            }
            ap_[k] = oracle_on ? DistOracle::ap_row(goal_[k]) : nullptr;
            tab_[k] = nullptr;
            if (ap_[k] == nullptr && tables_safe &&
                Clock::now() < bfs_deadline) {
                // May lazily build one BFS table (clock-gated, like the
                // arena's bfs_deadline); nullptr on iron-scale maps.
                tab_[k] = DistOracle::goal_table(env, goal_[k]);
            }
        }

        /*EXT-HOOK*/ // Episode snapshot for the opt-in extensions (both
        // default OFF per R3; zero-cost no-op then): DR holds and jam
        // cells from curr_states + DelayClock, read once (R5).
        Ext::prepare(ext_, env);

        /*CONG-HOOK*/ // Live congestion counter (LORR_CONG, R3 default
        // OFF): rebuild at this rollout's start — reset + seed with the
        // agents' current cells, exactly the planner.cpp rollout hook.
        // select() adds the same gated W * level(op endpoint) term the
        // PIBT ranking uses (single source: congestion.h).
        if (Congestion::cong_w() > 0) {
            Congestion::counter().begin_episode(env);
        }

        int emitted = 0;
        // E2-fix: escalated-tier BUDGET (max 5% of fleet, longest-stalled
        // first) — caps the positive-feedback mass-escalation avalanche.
        if (age_enabled()) {
            std::fill(esc_.begin(), esc_.end(), 0);
            std::vector<int> cand;
            for (int k = 0; k < n; ++k) {
                if (stall_[k] >= stall_threshold(k) && cooldown_[k] == 0)
                    cand.push_back(k);
            }
            const size_t cap = std::max<size_t>(1, n / 20);
            if (cand.size() > cap) {
                std::nth_element(cand.begin(), cand.begin() + cap, cand.end(),
                                 [this](int a, int b) {
                                     return stall_[a] != stall_[b]
                                                ? stall_[a] > stall_[b]
                                                : a < b;
                                 });
                cand.resize(cap);
            }
            for (int k : cand) esc_[k] = 1;
        }

        for (int r = 0; r < rounds; ++r) {
            if (Clock::now() >= deadline_) break;  // budget honesty: emit
                                                   // only complete rounds
            base_ = r * kOpLen;
            run_round(n);
            const int take =
                commit1 ? 1 : std::min(kOpLen, num_steps - emitted);
            for (int k = 0; k < n; ++k) {
                for (int t = 0; t < take; ++t) {
                    actions[k].push_back(cur_[k].acts[t]);
                }
            }
            emitted += take;
            // Roll start states for the next round (internal only; env is
            // never touched — see the R4 contract note in the header).
            for (int k = 0; k < n; ++k) {
                if (commit1) {
                    sloc_[k] = cur_[k].cell[1];
                    sori_[k] =
                        detail::advance_orientation(sori_[k], cur_[k].acts[0]);
                } else {
                    sloc_[k] = cur_[k].cell[kOpLen];
                    sori_[k] = cur_[k].ori_final;
                }
            }
        }
        if (OpGenVar::enabled())
            OpGenVar::emit(std::cerr, env->curr_timestep);  // OP1 discriminator
        if (opsa_log_enabled())
            std::cerr << "[OPSA] tick=" << env->curr_timestep
                      << " rounds=" << opsa_rounds_ << " flips=" << opsa_flips_
                      << " feas=" << opsa_feas_ << " accepts=" << opsa_accepts_
                      << " improved=" << opsa_improved_
                      << " gain_sum=" << opsa_gain_sum_ << '\n';
    }

 private:
    struct AOp {
        Action acts[kOpLen] = {Action::W, Action::W, Action::W};
        int cell[kOpLen + 1] = {-1, -1, -1, -1};
        int ori_final = 0;
    };

    void ensure_capacity(const SharedEnvironment* env, int n, int need_layers) {
        const int cells = static_cast<int>(env->map.size());
        if (cells != ncells_) {
            ncells_ = cells;
            layers_ = 0;
        }
        if (need_layers > layers_) {
            layers_ = need_layers;
            owner_.assign(static_cast<std::size_t>(layers_) * ncells_, kNone);
            stamp_.assign(owner_.size(), 0);
            epoch_ = 0;
        }
        if (static_cast<int>(cur_.size()) != n) {
            cur_.assign(n, AOp{});
            visited_.assign(n, 0);
            onstack_.assign(n, 0);
            chosen_.assign(n, kNone);
            upri_.assign(n, 0);
            stall_.assign(n, 0);
            last_loc_.assign(n, -1);
            last_goal_.assign(n, -1);
            cooldown_.assign(n, 0);
            esc_.assign(n, 0);
            sloc_.assign(n, -1);
            sori_.assign(n, 0);
            goal_.assign(n, -1);
            ap_.assign(n, nullptr);
            tab_.assign(n, nullptr);
            gp_.assign(n, 0);
            h0_.assign(n, 0);
            power_.assign(n, 1);
            jitter_rank_.resize(n);
            best_cur_.assign(n, AOp{});
            best_chosen_.assign(n, kNone);
            order_.resize(n);
        }
    }

    // ---- h adapter: guide-path distance first, then the fork's existing
    // gated direct sources (R1: all cell-unit grid-step lower bounds, the
    // exact unit today's PIBT ranks with). `dir` = heading at `cell`
    // (op endpoint orientation); only the gated orient source reads it.
    int h_of(int k, int cell, int dir) const {
        // The orientation knob owns whole-route guide construction. The
        // legacy local ranker remains compiled but is centrally disabled so
        // guide and successor-order effects cannot be coupled again.
        if (OrientH::enabled() && OrientH::local_ranking_enabled()) {
            return OrientH::h(env_, cell, dir, goal_[k]);
        }
        if (gp_[k] != 0) {
            // The SAME ranking signal the incumbent PIBT uses (pibt.cpp
            // get_gp_h): grid steps to the agent's flow-optimised guide
            // path + remaining path length to goal. Unreachable comes
            // back as MAX_TIMESTEP (+ togo 0) — clamp to the sampler's
            // own sentinel so the >= kUnreachH skip/freeze tests fire.
            const int d = get_gp_h(*lns_, k, cell);
            return d < detail::kUnreachH ? d : detail::kUnreachH;
        }
        if (ap_[k] != nullptr) {
            const int d = DistOracle::row_lookup(ap_[k], cell);
            return d >= 0 ? d : detail::kUnreachH;
        }
        if (tab_[k] != nullptr) {
            const int d = DistOracle::table_lookup(tab_[k], cell);
            return d >= 0 ? d : detail::kUnreachH;
        }
        // Small maps: the shared global BFS tables today's PIBT uses
        // (lazily extended, scheduler-warmed). Large maps: Manhattan —
        // the arena's no-table fallback, in the same cell unit.
        return DefaultPlanner::get_h(env_, cell, goal_[k]);
    }

    // ---- reservation table: dense (absolute time layer x cell) owners,
    // epoch-stamped. Round r touches layers base_ .. base_+3 only; the
    // base_ layer (start cells) is never removed.
    int owner_at(int t, int c) const {
        const std::size_t i = static_cast<std::size_t>(t) * ncells_ + c;
        return stamp_[i] == epoch_ ? owner_[i] : kNone;
    }
    void res_set(int t, int c, int k) {
        const std::size_t i = static_cast<std::size_t>(t) * ncells_ + c;
        stamp_[i] = epoch_;
        owner_[i] = k;
    }
    void res_add(int k) {  // claims free layers; never steals a foreign one
        for (int t = 1; t <= kOpLen; ++t) {
            if (owner_at(base_ + t, cur_[k].cell[t]) == kNone) {
                res_set(base_ + t, cur_[k].cell[t], k);
            }
        }
    }
    void res_remove(int k) {
        for (int t = 1; t <= kOpLen; ++t) {
            const std::size_t i =
                static_cast<std::size_t>(base_ + t) * ncells_ + cur_[k].cell[t];
            if (stamp_[i] == epoch_ && owner_[i] == k) owner_[i] = kNone;
        }
    }

    void make_www(int k) {
        AOp& op = cur_[k];
        op = AOp{};
        for (int t = 0; t <= kOpLen; ++t) op.cell[t] = sloc_[k];
        op.ori_final = sori_[k];
    }

    // getUsed(): distinct agents colliding with a candidate path (vertex +
    // swap-edge); kNone, one id, or kMulti for >= 2 (op then skipped).
    int collide(int k, const int* cell) const {
        int first = kNone;
        for (int t = 1; t <= kOpLen; ++t) {
            const int v = owner_at(base_ + t, cell[t]);
            if (v != kNone && v != k) {
                if (first == kNone) first = v;
                else if (v != first) return kMulti;
            }
            if (cell[t] != cell[t - 1]) {
                const int e = owner_at(base_ + t - 1, cell[t]);
                if (e != kNone && e != k && cur_[e].cell[t] == cell[t - 1]) {
                    if (first == kNone) first = e;
                    else if (e != first) return kMulti;
                }
            }
        }
        return first;
    }

    void adopt(int k, int op_idx, const detail::OpPath& p) {
        const detail::OpDef& od = detail::kOpTable[op_idx];
        for (int t = 0; t < kOpLen; ++t) cur_[k].acts[t] = od.acts[t];
        for (int t = 0; t <= kOpLen; ++t) cur_[k].cell[t] = p.cell[t];
        cur_[k].ori_final = p.ori_final;
        chosen_[k] = op_idx;
        res_add(k);
    }

    void record_candidate_accept(int k, const detail::OpPath& p) {
#if ENABLE_TICK_DUMP
        const int before = h0_[k];
        const int after = h_of(k, p.cell[kOpLen], p.ori_final);
        SolverStats::inc(SolverStats::kCandidateOpsAccepted);
        SolverStats::inc(SolverStats::kCandidateScoreBefore, before);
        SolverStats::inc(SolverStats::kCandidateScoreAfter, after);
        if (after < before) {
            SolverStats::inc(SolverStats::kCandidateScoreGain, before - after);
        }
#else
        (void)k;
        (void)p;
#endif
    }

    void record_candidate_generated(std::int64_t flow_penalty,
                                    std::int64_t turn_penalty) {
#if ENABLE_TICK_DUMP
        SolverStats::inc(SolverStats::kCandidateOpsGenerated);
        if (flow_penalty > 0) {
            SolverStats::inc(SolverStats::kCandidateFlowPenalty,
                             flow_penalty);
        }
        if (turn_penalty > 0) {
            SolverStats::inc(SolverStats::kCandidateTurnPenalty,
                             turn_penalty);
        }
#else
        (void)flow_penalty;
        (void)turn_penalty;
#endif
    }

    void record_candidate_reject() {
#if ENABLE_TICK_DUMP
        SolverStats::inc(SolverStats::kCandidateOpsRejected);
#endif
    }

    std::int64_t flow_op_penalty(const detail::OpPath& p,
                                 const detail::OpDef& od) const {
        if (!flow_op_active_) return 0;
        std::int64_t penalty = 0;
        int last_move_dir = -1;
        for (int t = 1; t <= kOpLen; ++t) {
            const int from = p.cell[t - 1];
            const int to = p.cell[t];
            if (to < 0 || to >= static_cast<int>(lns_->flow.size())) continue;
            const int d = detail::move_dir(env_, from, to);
            if (d >= 0) {
                const int fwd = std::max(0, lns_->flow[from].d[d]);
                const int opp = std::max(0, lns_->flow[to].d[(d + 2) & 3]);
                penalty += static_cast<std::int64_t>(fwd + 1) * opp;
                std::int64_t vertex = 0;
                for (int j = 0; j < 4; ++j) {
                    vertex += std::max(0, lns_->flow[to].d[j]);
                }
                penalty += vertex / 2;
                if (last_move_dir >= 0 && ((last_move_dir + 2) & 3) == d) {
                    penalty += 2;
                }
                last_move_dir = d;
            } else if (od.acts[t - 1] == Action::W) {
                penalty += 1;
            }
            if (od.acts[t - 1] == Action::CR ||
                od.acts[t - 1] == Action::CCR) {
                penalty += 1;
            }
        }
        return penalty;
    }

    static int quarter_turn_distance(int from, int to) {
        const int diff = (to - from) & 3;
        return diff == 3 ? 1 : diff;
    }

    int terminal_alignment_turns(int k, const detail::OpPath& p,
                                 const detail::OpDef& od) const {
        if (od.free_slots == 0) return 0;
        const int fc = p.cell[kOpLen];
        const int h_here = h_of(k, fc, p.ori_final);
        if (h_here <= 0 || h_here >= detail::kUnreachH) return 0;
        int best_o = -1;
        int best_d = h_here;
        for (int o = 0; o < 4; ++o) {
            const int nx = detail::neighbor_cell(env_, fc, o);
            if (nx < 0) continue;
            const int d = h_of(k, nx, o);
            if (d < best_d) {
                best_d = d;
                best_o = o;
            }
        }
        if (best_o < 0 || best_o == p.ori_final) return 0;
        const int turns = quarter_turn_distance(p.ori_final, best_o);
        return turns <= static_cast<int>(od.free_slots) ? turns : 0;
    }

    std::int64_t straight_op_penalty(int k, const detail::OpPath& p,
                                     const detail::OpDef& od) const {
        if (!straight_op_active_) return 0;
        constexpr int kTurnCost = 3;
        constexpr int kDirChangeCost = 2;
        constexpr int kBacktrackCost = 4;
        constexpr int kWaitCost = 2;
        int explicit_turns = 0;
        int dir_changes = 0;
        int backtracks = 0;
        int waits = 0;
        int last_move_dir = -1;
        for (int t = 1; t <= kOpLen; ++t) {
            const Action a = od.acts[t - 1];
            if (a == Action::CR || a == Action::CCR) ++explicit_turns;
            if (a == Action::W) ++waits;
            const int d = detail::move_dir(env_, p.cell[t - 1], p.cell[t]);
            if (d < 0) continue;
            if (last_move_dir >= 0 && d != last_move_dir) {
                ++dir_changes;
                if (((last_move_dir + 2) & 3) == d) ++backtracks;
            }
            last_move_dir = d;
        }
        const int terminal_turns = terminal_alignment_turns(k, p, od);
        return static_cast<std::int64_t>(kTurnCost) *
                   (explicit_turns + terminal_turns) +
               static_cast<std::int64_t>(kDirChangeCost) * dir_changes +
               static_cast<std::int64_t>(kBacktrackCost) * backtracks +
               static_cast<std::int64_t>(kWaitCost) * waits;
    }

    bool fail(int k) {  // a_k <- WWW; caller restores the path reservation
        make_www(k);
        chosen_[k] = kNone;
        onstack_[k] = 0;
        return false;
    }

    // Algorithm 2: operation selection with priority inheritance over ops.
    bool select(int k, std::int64_t inh_pri, int depth) {
        ++visited_[k];
        onstack_[k] = 1;
        if (depth >= detail::kMaxDepth || Clock::now() >= deadline_) {
            return fail(k);
        }
        // Rank candidates lexicographically. Flow/APF remains in the primary
        // cell-step key because congestion can justify a longer endpoint.
        // Straightness is only priced when the candidate set actually has
        // flow pressure; if every flow penalty is zero, rotation price cannot
        // replay the iron failure mode where it alone selects a worse
        // endpoint.
        detail::OpPath paths[detail::kNumOps];
        int ids[detail::kNumOps];
        std::int64_t h_keys[detail::kNumOps];
        std::int64_t turn_penalties[detail::kNumOps];
        std::int64_t keys[detail::kNumOps];
        int nc = 0;
        std::int64_t max_flow_penalty = 0;
        for (int i = 0; i < detail::kNumOps; ++i) {
            const detail::OpDef& od = detail::kOpTable[i];
            detail::OpPath p =
                detail::apply_op(env_, sloc_[k], sori_[k], od.acts);
            if (!p.ok) continue;  // wall hit
            int h = h_of(k, p.cell[kOpLen], p.ori_final);
            if (h >= detail::kUnreachH) continue;  // dead-end end state
            /*EXT-HOOK*/ // LORR_EPIBT_JAM: +2 ACTION-STEPS per distinct
            // long-frozen cell the op ends on or passes through (R1: same
            // unit as h, added before the sub-unit cls/idx encoding).
            if (ext_.jam_active) {
                h += Ext::jam_penalty(ext_.jam, p.cell, kOpLen);
            }
            /*CONG-HOOK*/ // LORR_CONG: W * planned-occupancy level of the
            // op's ENDPOINT cell (R1: same gp_h step unit as h, added
            // before the sub-unit cls/idx encoding below).
            if (Congestion::cong_w() > 0) {
                h += Congestion::cong_w() *
                     Congestion::counter().level(p.cell[kOpLen]);
            }
            std::int64_t h_key = h;
            const std::int64_t flow_penalty = flow_op_penalty(p, od);
            const std::int64_t turn_penalty = straight_op_penalty(k, p, od);
            h_key += flow_penalty;
            max_flow_penalty = std::max(max_flow_penalty, flow_penalty);
            record_candidate_generated(flow_penalty, turn_penalty);
            paths[i] = p;
            ids[nc] = i;
            h_keys[i] = h_key;
            turn_penalties[i] = turn_penalty;
            ++nc;
        }
        const bool use_turn_penalty = max_flow_penalty > 0;
        for (int ci = 0; ci < nc; ++ci) {
            const int i = ids[ci];
            const detail::OpDef& od = detail::kOpTable[i];
            std::int64_t score_key =
                h_keys[i] + (use_turn_penalty ? turn_penalties[i] : 0);
            // OP2 (LORR_EPIBT_TIEROT): break distance ties by rotation. Sub-unit
            // only -> distance still dominates, so a worse endpoint is never
            // chosen (unlike the flow-pressure-gated straight_op arm).
            if (tierot_active_)
                score_key = EpibtTierot::tierot_key(
                    score_key, detail::op_rot_count(od));
            keys[ci] =
                ((score_key * 3 + od.cls) << 5) | i;
        }
        std::sort(keys, keys + nc);

        for (int ci = 0; ci < nc; ++ci) {
            const int i = static_cast<int>(keys[ci] & 31);
            const detail::OpPath& p = paths[i];
            const int who = collide(k, p.cell);
            if (who == kNone) {  // collision-free -> adopt
                adopt(k, i, p);
                record_candidate_accept(k, p);
                if (OpGenVar::enabled()) {
                    // OP1 discriminator: among the reachable candidates that TIE
                    // the adopted op on distance (h_key), is a lower-rotation
                    // alternative available? (rotation is the throughput-
                    // relevant dimension the distance-only objective ignores.)
                    std::vector<OpGenVar::Cand> cs;
                    cs.reserve(static_cast<std::size_t>(nc));
                    for (int cj = 0; cj < nc; ++cj) {
                        const int oi = ids[cj];
                        cs.push_back({h_keys[oi],
                                      detail::op_rot_count(detail::kOpTable[oi])});
                    }
                    OpGenVar::record(OpGenVar::observe(
                        h_keys[i], detail::op_rot_count(detail::kOpTable[i]), cs));
                }
                onstack_[k] = 0;
                return true;
            }
            if (who == kMulti) {
                record_candidate_reject();
                continue;  // >= 2 colliders -> skip op
            }
            const int l = who;
            if (onstack_[l] != 0 ||
                visited_[l] >= static_cast<std::uint8_t>(
                                   detail::kRevisitLimit) ||
                upri_[l] <= inh_pri) {
                record_candidate_reject();
                continue;
            }
            // Tentatively adopt; rebuild l under the inherited priority.
            const AOp saved_op = cur_[l];
            const int saved_ch = chosen_[l];
            res_remove(l);
            adopt(k, i, p);
            if (select(l, inh_pri, depth + 1)) {
                record_candidate_accept(k, p);
                onstack_[k] = 0;
                return true;
            }
            // Roll back to exactly the pre-attempt reservation contents
            // (arena fix over the paper pseudocode: restore l's ACTUAL
            // previous op, not its inherited one).
            res_remove(k);
            cur_[l] = saved_op;
            chosen_[l] = saved_ch;
            res_add(l);
            record_candidate_reject();
        }
        return fail(k);
    }

    // Cell-only terminal-rotation merge, emission half: rewrite trailing
    // free W slots into rotations toward the h-min neighbor of the end
    // cell (deterministic E,S,W,N tie-break). In-place rotations leave the
    // reserved cell sequence untouched.
    void concretize(int k) {
        if (chosen_[k] < 0) return;  // WWW fallback emits verbatim
        const detail::OpDef& od = detail::kOpTable[chosen_[k]];
        if (od.free_slots == 0) return;
        AOp& op = cur_[k];
        const int fc = op.cell[kOpLen];
        const int h_here = h_of(k, fc, op.ori_final);
        if (h_here <= 0 || h_here >= detail::kUnreachH) return;  // at goal
        int best_o = -1;
        int best_d = h_here;  // require strict improvement over staying
        for (int o = 0; o < 4; ++o) {
            const int nx = detail::neighbor_cell(env_, fc, o);
            if (nx < 0) continue;
            // dir after stepping to the o-neighbor is o itself.
            const int d = h_of(k, nx, o);
            if (d < best_d) { best_d = d; best_o = o; }
        }
        if (best_o < 0 || best_o == op.ori_final) return;
        const int diff = (best_o - op.ori_final) & 3;
        if (diff == 2 && od.free_slots < 2) return;  // 180 needs two slots
        Action seq[kOpLen] = {Action::W, Action::W, Action::W};
        if (diff == 1) seq[0] = Action::CR;
        else if (diff == 3) seq[0] = Action::CCR;
        else { seq[0] = Action::CR; seq[1] = Action::CR; }
        const int start = kOpLen - static_cast<int>(od.free_slots);
        for (int j = 0; start + j < kOpLen; ++j) op.acts[start + j] = seq[j];
        op.ori_final = best_o;
    }

    void reset_identity_jitter(int n) {
        if (static_cast<int>(jitter_rank_.size()) != n) jitter_rank_.resize(n);
        for (int k = 0; k < n; ++k) jitter_rank_[k] = k;
    }

    void reset_race_jitter(int n) {
        reset_identity_jitter(n);
        if (!plan_options_.perturb_priority || plan_options_.race_worker <= 0)
            return;
        std::vector<int> order(static_cast<std::size_t>(n));
        for (int k = 0; k < n; ++k) order[static_cast<std::size_t>(k)] = k;
        std::mt19937 rng(plan_options_.perturb_seed ^
                         static_cast<std::uint32_t>(base_ * 2654435761u));
        std::shuffle(order.begin(), order.end(), rng);
        for (int rank = 0; rank < n; ++rank) {
            jitter_rank_[static_cast<std::size_t>(order[rank])] = rank;
        }
    }

    long long round_score(int n) const {
        std::vector<int> h_end(static_cast<std::size_t>(n), 0);
        for (int k = 0; k < n; ++k) {
            h_end[static_cast<std::size_t>(k)] =
                h_of(k, cur_[k].cell[kOpLen], cur_[k].ori_final);
        }
        return detail::weighted_progress_score(h0_, h_end, power_);
    }

    // OP3 compounding acceptance (LORR_EPIBT_OPSA_TPUT): completion-primary
    // throughput_aligned score over the current op assignment. Next-window
    // budget = kOpLen (an agent whose endpoint is within one more op of its
    // goal is "completable next window"). h0_ is sized to the FULL agent count
    // (Phase D), so slice it to n to match h_end.
    long long round_score_tput(int n) const {
        std::vector<int> h_end(static_cast<std::size_t>(n), 0);
        for (int k = 0; k < n; ++k) {
            h_end[static_cast<std::size_t>(k)] =
                h_of(k, cur_[k].cell[kOpLen], cur_[k].ori_final);
        }
        const std::vector<int> h0_slice(h0_.begin(), h0_.begin() + n);
        return OpObjective::round_throughput_score(h0_slice, h_end, kOpLen);
    }

    // The op-SA acceptance objective: compounding when OP3 is on, else the
    // shipped weighted_progress. One dispatch point so both the accept test and
    // the best-so-far retention use the same score.
    long long round_score_accept(int n) const {
        return opsa_tput_ ? round_score_tput(n) : round_score(n);
    }

    // One greedy EPIBT round: plan a length-3 op per agent from the current
    // (sloc_, sori_) against reservation layers base_ .. base_+3.
    void run_round_once(int n, bool capture_power) {
        // Each SA candidate is a fresh reservation problem. Advancing the
        // epoch prevents stale reservations from a rejected candidate from
        // constraining the next proposal.
        ++epoch_;
        // Phase C/E (no inheritance): all agents start on WWW and reserve
        // start + stay cells. Distinct start cells -> trivially mutually
        // collision-free, so the arena's demote cascade is unnecessary.
        for (int k = 0; k < n; ++k) {
            make_www(k);
            chosen_[k] = kNone;
            visited_[k] = 0;
            onstack_[k] = 0;
            for (int t = 0; t <= kOpLen; ++t) {
                res_set(base_ + t, sloc_[k], k);
            }
        }
        /*EXT-HOOK*/ // LORR_EPIBT_DR: a delayed agent will not move, so
        // its PHYSICAL cell (which can differ from its staged start under
        // the fork's multi-step staging) is claimed across this round's
        // whole layer window; every round re-claims, so the full horizon
        // is covered. Free slots only — a start-cell claim is never
        // stolen, preserving the no-inheritance collision-free invariant.
        if (ext_.dr_active) {
            for (int k = 0; k < n; ++k) {
                if (ext_.hold[k] == 0) continue;
                const int c =
                    ext_.hold_cell[k] >= 0 ? ext_.hold_cell[k] : sloc_[k];
                if (c < 0 || c >= ncells_) continue;
                for (int t = 0; t <= kOpLen; ++t) {
                    if (owner_at(base_ + t, c) == kNone) {
                        res_set(base_ + t, c, k);
                    }
                }
            }
        }
        // Phase D: priorities = current distance-to-goal (paper Alg. 1
        // line 5), agent index breaks ties into a strict total order.
        // Unreachable agents freeze on WWW and become unpushable.
        for (int k = 0; k < n; ++k) {
            const int h0 = h_of(k, sloc_[k], sori_[k]);
            h0_[k] = h0;
            std::int64_t p = h0;
            if (h0 >= detail::kUnreachH) {
                visited_[k] =
                    static_cast<std::uint8_t>(detail::kRevisitLimit);
                p = detail::kUnreachH;
            }
            /*EXT-HOOK*/ // LORR_EPIBT_DR: delayed agents will not move —
            // freeze on WWW and make unpushable (the exact mechanism used
            // for unreachable agents above; phase F skips visited != 0 and
            // select() refuses inheritance at the revisit limit).
            if (ext_.dr_active && ext_.hold[k] != 0) {
                visited_[k] =
                    static_cast<std::uint8_t>(detail::kRevisitLimit);
            }
            if (age_enabled() && p < detail::kUnreachH && esc_[k] != 0) {
                // Escalated tier: negative keys sort first; longer
                // starvation = more negative = higher priority.
                upri_[k] = -(static_cast<std::int64_t>(stall_[k]) *
                             static_cast<std::int64_t>(n + 1)) + k;
            } else {
                const int rank = (k < static_cast<int>(jitter_rank_.size()))
                                     ? jitter_rank_[k]
                                     : k;
                upri_[k] = p * static_cast<std::int64_t>(n + 1) + rank;
            }
        }
        // Phase F: main loop in priority order, budget-honest.
        for (int k = 0; k < n; ++k) order_[k] = k;
        std::sort(order_.begin(), order_.end(),
                  [this](int a, int b) { return upri_[a] < upri_[b]; });
        if (capture_power) {
            for (int r = 0; r < n; ++r) {
                power_[order_[r]] = static_cast<long long>(n - r);
            }
        }
        for (const int k : order_) {
            if (Clock::now() >= deadline_) break;  // rest keep WWW
            if (visited_[k] != 0) continue;
            res_remove(k);
            if (!select(k, upri_[k], 0)) res_add(k);
        }
        // Phase G (emission prep): heading alignment in free slots.
        for (int k = 0; k < n; ++k) concretize(k);
    }

    void run_round_sa(int n) {
        reset_identity_jitter(n);
        run_round_once(n, /*capture_power=*/true);
        long long current_score = round_score(n);
        long long best_score = current_score;
        best_cur_ = cur_;
        best_chosen_ = chosen_;

        std::vector<int> current_perm = jitter_rank_;
        std::mt19937 rng(Restarts::seed_for(base_ / kOpLen, 97));
        const double t0 = Restarts::sa_initial_temperature(current_score);
        for (int iter = 1; iter < Restarts::kMaxRestarts; ++iter) {
            if (Clock::now() >= deadline_) break;
            const std::vector<int> proposal =
                Restarts::perturbed_perm(
                    current_perm,
                    Restarts::sa_swap_count(static_cast<std::size_t>(n)),
                    rng);
            jitter_rank_ = proposal;
            run_round_once(n, /*capture_power=*/false);
            const long long score = round_score(n);
            if (score > best_score) {
                best_score = score;
                best_cur_ = cur_;
                best_chosen_ = chosen_;
            }
            if (Restarts::sa_accept(score, current_score,
                                    Restarts::sa_temperature(t0, iter),
                                    Restarts::u01(rng))) {
                current_score = score;
                current_perm = proposal;
            }
        }
        cur_ = best_cur_;
        chosen_ = best_chosen_;
    }

    // Rebuild the reservation table to reserve EXACTLY each agent's cur_ op
    // cells (bump epoch to invalidate, then re-stamp). Greedy's WWW pre-claim
    // leaks stale stay-cell reservations once an agent adopts a move; this
    // restores an exact, deterministic reservation == cur_ so collide() is
    // accurate for the next op-assignment flip. Assumes cur_ is collision-free
    // (true after a greedy seed and after every accepted/rolled-back flip).
    void rebuild_res_from_cur(int n) {
        ++epoch_;
        for (int k = 0; k < n; ++k) {
            for (int t = 0; t <= kOpLen; ++t) {
                res_set(base_ + t, cur_[k].cell[t], k);
            }
        }
    }

    // Op-assignment anneal (LORR_EPIBT_OPSA). Seed with the greedy pass, then to
    // the deadline: pick one random robot, free its op, re-select it via the
    // inheritance cascade (select(), which shoves displaced lower-priority
    // agents), and Metropolis-accept the resulting priority-weighted progress
    // delta — keeping locally-losing flips to escape the joint WWW freeze.
    // Snapshot/rollback is full-state (O(n)/flip); the incremental touched-set
    // version is the perf follow-up. The score (weighted_progress_score) and the
    // congestion/flow hooks inside select() are unchanged, so this avoids the
    // refuted cost-objective and flow-blind failure modes by construction, and
    // is single-thread (no dependence on the refuted parallel path).
    void run_round_opsa(int n) {
        reset_identity_jitter(n);
        run_round_once(n, /*capture_power=*/true);  // greedy seed + power + h0_
        long long current_score = round_score_accept(n);
        long long best_score = current_score;
        best_cur_ = cur_;
        best_chosen_ = chosen_;

        std::mt19937 rng(Restarts::seed_for(base_ / kOpLen, 131));
        const double t0 = Restarts::sa_initial_temperature(current_score);
        std::vector<AOp> snap_cur(cur_.begin(), cur_.begin() + n);
        std::vector<int> snap_chosen(chosen_.begin(), chosen_.begin() + n);

        const long long opsa_seed = current_score;  // telemetry: greedy seed
        long long l_flips = 0, l_feas = 0, l_accepts = 0;
        constexpr int kMaxFlips = 1 << 20;  // deadline-bounded; cap guards loops
        const int fixed_flips = opsa_max_flips();  // >0 = reproducible fixed count
        const int cap = fixed_flips > 0 ? fixed_flips + 1 : kMaxFlips;
        for (int iter = 1; iter < cap; ++iter) {
            if (fixed_flips == 0 && Clock::now() >= deadline_) break;
            rebuild_res_from_cur(n);  // exact reservation == current cur_
            const int r = static_cast<int>(rng() % static_cast<unsigned>(n));
            if (h0_[r] >= detail::kUnreachH) continue;  // frozen: no useful op
            ++l_flips;

            std::copy(cur_.begin(), cur_.begin() + n, snap_cur.begin());
            std::copy(chosen_.begin(), chosen_.begin() + n, snap_chosen.begin());

            // Free r, re-present it as WWW, then re-select its op via the
            // inheritance cascade. res_add (NOT an unconditional res_set) so r
            // never STEALS a stay cell another agent has rerouted into across
            // earlier flips — overwriting it would hide a collision that
            // round_score (progress-only) cannot see.
            res_remove(r);
            make_www(r);
            chosen_[r] = kNone;
            res_add(r);
            std::fill(visited_.begin(), visited_.begin() + n, 0);
            std::fill(onstack_.begin(), onstack_.begin() + n, 0);
            select(r, upri_[r], 0);

            // Feasibility gate: keep the flip ONLY if the whole plan is still
            // collision-free. A failed reselect can leave r (or a cascade-
            // displaced agent) on a WWW that collides with a rerouted neighbour;
            // round_score would not penalise it, so an unchecked accept could
            // bank an invalid plan. rebuild_res_from_cur reserves exact cur_
            // cells; collide() excludes self, so a shared cell is caught on at
            // least one of the two agents.
            rebuild_res_from_cur(n);
            bool collision_free = true;
            for (int k = 0; k < n; ++k) {
                if (collide(k, cur_[k].cell) != kNone) {
                    collision_free = false;
                    break;
                }
            }
            const long long score =
                collision_free ? round_score_accept(n) : current_score;
            if (collision_free) ++l_feas;
            if (collision_free && score > best_score) {
                best_score = score;
                best_cur_ = cur_;
                best_chosen_ = chosen_;
            }
            const bool accepted =
                collision_free &&
                Restarts::sa_accept(score, current_score,
                                    Restarts::sa_temperature(t0, iter),
                                    Restarts::u01(rng));
            if (accepted) {
                ++l_accepts;
                current_score = score;  // keep (reservation re-cleaned next iter)
            } else {
                std::copy(snap_cur.begin(), snap_cur.end(), cur_.begin());
                std::copy(snap_chosen.begin(), snap_chosen.end(),
                          chosen_.begin());
            }
        }
        if (opsa_log_enabled()) {
            ++opsa_rounds_;
            opsa_flips_ += l_flips;
            opsa_feas_ += l_feas;
            opsa_accepts_ += l_accepts;
            if (best_score > opsa_seed) {
                ++opsa_improved_;
                opsa_gain_sum_ += best_score - opsa_seed;
            }
        }
        cur_ = best_cur_;
        chosen_ = best_chosen_;
        rebuild_res_from_cur(n);
    }

    // One EPIBT round: greedy by default; opt-in SA explores local priority
    // tie-break perturbations and keeps the best priority-weighted endpoint
    // progress. The score prices only op endpoints, so spinning or detours that
    // return to the same cell do not game the objective.
    void run_round(int n) {
        if (opsa_enabled()) {
            run_round_opsa(n);
        } else if (sa_enabled()) {
            run_round_sa(n);
        } else {
            reset_race_jitter(n);
            run_round_once(n, /*capture_power=*/true);
        }
    }

    SharedEnvironment* env_ = nullptr;
    int ncells_ = 0;
    int layers_ = 0;
    int base_ = 0;  // current round's absolute time offset
    // reservation table (allocated once, grown only, epoch-stamped)
    std::vector<std::int32_t> owner_;
    std::vector<std::uint32_t> stamp_;
    std::uint32_t epoch_ = 0;
    // per-agent state
    std::vector<AOp> cur_;
    std::vector<std::uint8_t> visited_, onstack_;
    std::vector<int> chosen_;
    std::vector<std::int64_t> upri_;
    // E2 (LORR_EPIBT_AGE): starvation breaker. Forensics on E1: with
    // static per-round dist priorities, 841/612/541 task-holding agents
    // froze >=300 ticks (max 1858-1899; incumbent OFF: 0/1/1, capped
    // ~480 by its aged priorities) — the ENTIRE -14.5% loss. Agents
    // stalled >= kStallEscalate episodes promote above the normal tier,
    // longest starvation first (tiered keys, no unit mixing).
    std::vector<int> stall_;
    std::vector<int> last_loc_;
    std::vector<int> last_goal_;
    std::vector<int> cooldown_;   // hysteresis: episodes barred from re-escalation
    std::vector<char> esc_;       // this episode's budgeted escalated set

    // Deterministic per-agent threshold jitter (8..12) breaks fleet-wide
    // escalation synchrony (the s3 avalanche was a phase transition).
    static int stall_threshold(int k) { return 8 + (k % 5); }
    std::vector<int> sloc_, sori_, goal_;
    std::vector<const std::uint16_t*> ap_;
    std::vector<const std::vector<std::uint16_t>*> tab_;
    std::vector<std::uint8_t> gp_;  // 1 = rank with get_gp_h (guide path)
    std::vector<int> h0_;
    std::vector<long long> power_;
    std::vector<int> jitter_rank_;
    std::vector<AOp> best_cur_;
    std::vector<int> best_chosen_;
    TrajLNS* lns_ = nullptr;        // episode TrajLNS; valid while gp set
    bool flow_op_active_ = false;
    bool straight_op_active_ = false;
    bool tierot_active_ = false;  // OP2: LORR_EPIBT_TIEROT
    bool opsa_tput_ = false;      // OP3: LORR_EPIBT_OPSA_TPUT
    PlanOptions plan_options_;
    // OPSA investigation telemetry (LORR_OPSA_LOG), accumulated over a plan().
    long long opsa_rounds_ = 0;
    long long opsa_flips_ = 0;
    long long opsa_feas_ = 0;
    long long opsa_accepts_ = 0;
    long long opsa_improved_ = 0;  // rounds whose best objective beat the seed
    long long opsa_gain_sum_ = 0;  // sum of (best - seed) over rounds
    std::vector<int> order_;
    Clock::time_point deadline_{};
    /*EXT-HOOK*/ Ext::State ext_;  // per-episode DR/JAM snapshot (R3: both
                                   // gates default OFF -> always inactive)
};

inline Core& core() {
    static Core c;
    return c;
}

}  // namespace EPIBT
}  // namespace DPFork
