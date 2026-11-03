// Standalone unit test for src/dp_fork/epibt_core.h — the arena-validated
// EPIBT(3) action sampler ported behind LORR_EPIBT (opt-in, default OFF).
//
// Covers, per the port's test plan:
//   (a) op-table sanity: 17 ops, cell-sequence dedup + brute-force coverage
//       of {F,R,C,W}^3 (terminal-rotation merge: every length-3 action
//       string's cell sequence is represented by exactly one table op),
//       structural free_slots/cls invariants, and the emission half of the
//       merge (trailing free W slots become rotations toward the h-min
//       neighbor without changing the reserved cell sequence).
//   (b) reservation conflicts: one contested empty cell is granted to
//       exactly one agent (EPIBT serializes internally); head-on swap
//       requests are both denied; train following (entering a cell vacated
//       in the same step) is granted via the time-expanded layers.
//   (c) a 5-agent two-lane corridor where 1-step greedy h-descent wedges
//       head-on (passing in the goal lane alone is impossible) but
//       length-3 ops route around via the free lane; the emitted plan must
//       be vertex- and swap-conflict-free at every timestep — the
//       projection of "no two agents ever reserve the same cell-time".
//   (d) budget honesty: sub-ms budgets return promptly (soft assertion,
//       warn-only: wall-clock noise must not flake CI) and whatever is
//       emitted is uniform-length across agents and legal (possibly all-W).
//   (+) determinism (R5): bit-identical re-plans on fresh and reused cores.
//
// Compiled by `make test-standalone` with -I inc -I default_planner and
// boost includes (SharedEnvironment / heuristics.h dependency).
#include <algorithm>
#include <array>
#include <cassert>
#include <chrono>
#include <cstdio>
#include <queue>
#include <set>
#include <string>
#include <vector>

#include "SharedEnv.h"
#include "../src/dp_fork/epibt_core.h"

namespace EPIBT = DPFork::EPIBT;
namespace detail = DPFork::EPIBT::detail;

// ---------------------------------------------------------------------------
// DefaultPlanner::get_h stand-in. heuristics.cpp is not linked into this
// standalone binary, so define the symbol here with the exact-BFS cell-unit
// distance the production tables serve (same declaration as
// default_planner/heuristics.h). Unreachable returns MAX_TIMESTEP, which
// trips h_of()'s >= kUnreachH test exactly like the production tables.
namespace DefaultPlanner {
int get_h(SharedEnvironment* env, int source, int target) {
    if (source == target) return 0;
    const int cells = static_cast<int>(env->map.size());
    if (source < 0 || source >= cells || target < 0 || target >= cells ||
        env->map[source] != 0 || env->map[target] != 0) {
        return MAX_TIMESTEP;
    }
    std::vector<int> dist(cells, -1);
    std::queue<int> q;
    dist[source] = 0;
    q.push(source);
    while (!q.empty()) {
        const int c = q.front();
        q.pop();
        if (c == target) return dist[c];
        const int col = c % env->cols;
        const int nbr[4] = {col == env->cols - 1 ? -1 : c + 1, c + env->cols,
                            col == 0 ? -1 : c - 1, c - env->cols};
        for (int o = 0; o < 4; ++o) {
            const int nx = nbr[o];
            if (nx < 0 || nx >= cells || env->map[nx] != 0 || dist[nx] >= 0) {
                continue;
            }
            dist[nx] = dist[c] + 1;
            q.push(nx);
        }
    }
    return MAX_TIMESTEP;
}
}  // namespace DefaultPlanner

// ---------------------------------------------------------------------------
// DPFork::get_gp_h stand-in. pibt.cpp is not linked into this standalone
// binary; the production function returns the guide-path distance (grid
// steps to the agent's flow-optimised guide path + remaining path length).
// The stand-in serves a synthetic potential toward g_gp_target instead —
// deliberately DIFFERENT from every direct-h source — so the (e) test can
// observe that h_of() routes through the gp branch exactly for agents whose
// traj_dists entry is nonempty (the same per-agent test pibt.cpp applies)
// and through the direct chain for everyone else.
// ---------------------------------------------------------------------------
namespace {
int g_gp_target = -1;  // armed by test_guide_path_h_mode only
}  // namespace
namespace DPFork {
int get_gp_h(TrajLNS& lns, int ai, int target) {
    assert(g_gp_target >= 0);             // never called unless armed
    assert(!lns.traj_dists[ai].empty());  // h_of gating contract
    const int cols = lns.env->cols;
    const int dr = target / cols - g_gp_target / cols;
    const int dc = target % cols - g_gp_target % cols;
    return (dr < 0 ? -dr : dr) + (dc < 0 ? -dc : dc);
}
}  // namespace DPFork

namespace {

// ---------------------------------------------------------------------------
// Test fixtures: ASCII map ('.' open, '#' wall) + agent placement.
// ---------------------------------------------------------------------------
SharedEnvironment make_env(const std::vector<std::string>& art) {
    SharedEnvironment env;
    env.rows = static_cast<int>(art.size());
    env.cols = static_cast<int>(art[0].size());
    env.map.assign(static_cast<std::size_t>(env.rows) * env.cols, 1);
    for (int r = 0; r < env.rows; ++r) {
        assert(static_cast<int>(art[r].size()) == env.cols);
        for (int c = 0; c < env.cols; ++c) {
            env.map[r * env.cols + c] = art[r][c] == '.' ? 0 : 1;
        }
    }
    env.num_of_agents = 0;
    return env;
}

void add_agent(SharedEnvironment& env, int r, int c, int ori, int gr, int gc) {
    State s;
    s.location = r * env.cols + c;
    s.orientation = ori;
    s.timestep = 0;
    env.start_states.push_back(s);
    env.goal_locations.push_back({{gr * env.cols + gc, 0}});
    env.num_of_agents = static_cast<int>(env.start_states.size());
}

std::vector<int> dummy_goals_of(const SharedEnvironment& env) {
    std::vector<int> dg;
    dg.reserve(env.start_states.size());
    for (const State& s : env.start_states) dg.push_back(s.location);
    return dg;
}

// Independent action semantics (deliberately NOT detail::neighbor_cell so a
// bug there cannot self-validate): returns -1 on wall / off-grid.
int sim_forward(const SharedEnvironment& env, int loc, int ori) {
    const int cells = static_cast<int>(env.map.size());
    const int col = loc % env.cols;
    int nx = -1;
    switch (ori) {
        case 0: nx = col == env.cols - 1 ? -1 : loc + 1; break;
        case 1: nx = loc + env.cols; break;
        case 2: nx = col == 0 ? -1 : loc - 1; break;
        default: nx = loc - env.cols; break;
    }
    if (nx < 0 || nx >= cells || env.map[nx] != 0) return -1;
    return nx;
}

// Simulate an emitted plan and assert the executor-facing invariants:
//   * uniform action count across agents (R4 staging contract);
//   * every FW is legal (in-grid, not a wall);
//   * vertex-disjoint at EVERY timestep and no edge swaps — the projection
//     of "no two agents ever reserve the same cell-time".
// Returns final cells; optionally collects every cell each agent visited.
std::vector<int> simulate_and_check(
    const SharedEnvironment& env,
    const std::vector<std::vector<Action>>& actions,
    std::set<int>* visited = nullptr) {
    const int n = env.num_of_agents;
    assert(static_cast<int>(actions.size()) == n);
    const std::size_t steps = actions.empty() ? 0 : actions[0].size();
    for (int k = 0; k < n; ++k) {
        assert(actions[k].size() == steps);  // uniform emission
    }
    std::vector<int> loc(n), ori(n);
    for (int k = 0; k < n; ++k) {
        loc[k] = env.start_states[k].location;
        ori[k] = env.start_states[k].orientation;
        if (visited != nullptr) visited->insert(loc[k]);
    }
    for (std::size_t t = 0; t < steps; ++t) {
        const std::vector<int> prev = loc;
        for (int k = 0; k < n; ++k) {
            switch (actions[k][t]) {
                case Action::FW: {
                    const int nx = sim_forward(env, loc[k], ori[k]);
                    assert(nx >= 0);  // legal forward only
                    loc[k] = nx;
                    break;
                }
                case Action::CR: ori[k] = (ori[k] + 1) & 3; break;
                case Action::CCR: ori[k] = (ori[k] + 3) & 3; break;
                case Action::W: break;
                default: assert(false);  // NA must never be emitted
            }
            if (visited != nullptr) visited->insert(loc[k]);
        }
        for (int i = 0; i < n; ++i) {
            for (int j = i + 1; j < n; ++j) {
                assert(loc[i] != loc[j]);  // vertex conflict (cell-time)
                assert(!(loc[i] == prev[j] && loc[j] == prev[i]));  // swap
            }
        }
    }
    return loc;
}

std::vector<std::vector<Action>> run_plan(EPIBT::Core& core,
                                          SharedEnvironment& env,
                                          int time_limit_ms, int num_steps,
                                          DPFork::TrajLNS* lns = nullptr) {
    std::vector<std::vector<Action>> actions(env.num_of_agents);
    core.plan(time_limit_ms, actions, &env, num_steps, dummy_goals_of(env),
              lns);
    return actions;
}

std::vector<std::vector<Action>> run_plan_mode(
    EPIBT::Core& core, SharedEnvironment& env, int time_limit_ms,
    int num_steps, EPIBT::CommitMode mode) {
    std::vector<std::vector<Action>> actions(env.num_of_agents);
    core.plan(time_limit_ms, actions, &env, num_steps, dummy_goals_of(env),
              nullptr, mode);
    return actions;
}

std::vector<std::vector<Action>> run_plan_flow_op_mode(
    EPIBT::Core& core, SharedEnvironment& env, int time_limit_ms,
    int num_steps, DPFork::TrajLNS* lns, EPIBT::FlowOpMode mode) {
    std::vector<std::vector<Action>> actions(env.num_of_agents);
    core.plan(time_limit_ms, actions, &env, num_steps, dummy_goals_of(env),
              lns, EPIBT::CommitMode::kFullOp, mode);
    return actions;
}

std::vector<std::vector<Action>> run_plan_flow_straight_op_mode(
    EPIBT::Core& core, SharedEnvironment& env, int time_limit_ms,
    int num_steps, DPFork::TrajLNS* lns, EPIBT::FlowOpMode flow_mode,
    EPIBT::StraightOpMode straight_mode) {
    std::vector<std::vector<Action>> actions(env.num_of_agents);
    core.plan(time_limit_ms, actions, &env, num_steps, dummy_goals_of(env),
              lns, EPIBT::CommitMode::kFullOp, flow_mode, straight_mode);
    return actions;
}

// ---------------------------------------------------------------------------
// (a) op-table sanity: 17 ops, dedup, terminal-rotation merge.
// ---------------------------------------------------------------------------
void test_op_table_sanity() {
    static_assert(detail::kNumOps == 17, "paper Table 1: 17 ops");
    static_assert(detail::kOpTable.size() == 17, "table size");
    static_assert(detail::kOpLen == 3, "ported config is EPIBT(3)");
    static_assert(detail::kRevisitLimit == 10, "paper appendix: L = 10");

    // Structural invariants, mirroring the arena's table documentation:
    // terminal-rotation merge means NO stored rotation after the last FW
    // (those strings merge into W free slots), free_slots == number of
    // trailing W slots, and cls is the first-action class (0=F,1=R/C,2=W).
    for (const detail::OpDef& od : detail::kOpTable) {
        int last_fw = -1;
        for (int t = 0; t < detail::kOpLen; ++t) {
            assert(od.acts[t] == Action::FW || od.acts[t] == Action::CR ||
                   od.acts[t] == Action::CCR || od.acts[t] == Action::W);
            if (od.acts[t] == Action::FW) last_fw = t;
        }
        int trailing_w = 0;
        for (int t = detail::kOpLen - 1; t > last_fw; --t) {
            assert(od.acts[t] == Action::W);  // merged: never CR/CCR here
            ++trailing_w;
        }
        assert(static_cast<int>(od.free_slots) == trailing_w);
        const int expect_cls = od.acts[0] == Action::FW
                                   ? 0
                                   : (od.acts[0] == Action::W ? 2 : 1);
        assert(static_cast<int>(od.cls) == expect_cls);
    }

    // Dedup + brute-force coverage from an open-grid pose, all 4 headings:
    // the 17 table ops must yield 17 DISTINCT cell sequences, and every one
    // of the 4^3 = 64 action strings must map onto exactly that set (the
    // merge is a partition: 64 strings -> 17 cell-sequence classes).
    std::vector<std::string> art(9, ".........");
    SharedEnvironment env = make_env(art);
    const int center = 4 * env.cols + 4;
    const Action alphabet[4] = {Action::FW, Action::CR, Action::CCR,
                                Action::W};
    for (int ori = 0; ori < 4; ++ori) {
        std::set<std::array<int, 3>> table_seqs;
        for (const detail::OpDef& od : detail::kOpTable) {
            const detail::OpPath p =
                detail::apply_op(&env, center, ori, od.acts);
            assert(p.ok);  // open grid: every op applies
            const bool fresh =
                table_seqs.insert({p.cell[1], p.cell[2], p.cell[3]}).second;
            assert(fresh);  // dedup: no two ops share a cell sequence
        }
        assert(table_seqs.size() == 17);
        std::set<std::array<int, 3>> all_seqs;
        for (int code = 0; code < 64; ++code) {
            const Action acts[3] = {alphabet[code & 3], alphabet[(code >> 2) & 3],
                                    alphabet[(code >> 4) & 3]};
            const detail::OpPath p = detail::apply_op(&env, center, ori, acts);
            assert(p.ok);
            all_seqs.insert({p.cell[1], p.cell[2], p.cell[3]});
        }
        assert(all_seqs == table_seqs);  // coverage: merge loses nothing
    }
    std::printf("(a) op table: 17 ops, dedup, merge coverage: OK\n");
}

void test_weighted_endpoint_progress_score() {
    const std::vector<int> h0 = {10, 10, 3};
    const std::vector<long long> power = {5, 1, 7};

    const std::vector<int> high_priority_step = {9, 10, 3};
    const std::vector<int> low_priority_step = {10, 9, 3};
    const std::vector<int> meander_same_endpoint = {10, 10, 3};
    const std::vector<int> reaches_goal = {10, 10, 0};

    assert(detail::weighted_progress_score(h0, high_priority_step, power) == 5);
    assert(detail::weighted_progress_score(h0, low_priority_step, power) == 1);
    assert(detail::weighted_progress_score(h0, meander_same_endpoint, power) == 0);
    assert(detail::weighted_progress_score(h0, reaches_goal, power) == 21);
    assert(detail::weighted_progress_score(h0, high_priority_step, power) >
           detail::weighted_progress_score(h0, low_priority_step, power));
    std::printf("(a) weighted endpoint progress score: OK\n");
}

// Emission half of the terminal-rotation merge: a lone agent whose best op
// has a trailing free W slot must rotate that slot toward the h-min
// neighbor of the end cell, leaving the cell sequence untouched.
//   . . .      agent at (0,0) facing E, goal (1,2): FFW concretizes to
//   # # .      FW,FW,CR (heading S for the next round's descent).
void test_concretize_emission() {
    SharedEnvironment env = make_env({"...", "##."});
    add_agent(env, 0, 0, 0, 1, 2);
    EPIBT::Core core;
    const auto actions = run_plan(core, env, 200, 6);
    assert(actions[0].size() == 6);
    // Round 1: FFW with the free W slot rewritten into CR (E -> S).
    assert(actions[0][0] == Action::FW);
    assert(actions[0][1] == Action::FW);
    assert(actions[0][2] == Action::CR);
    // Round 2 starts already aligned: FW reaches the goal immediately.
    assert(actions[0][3] == Action::FW);
    const std::vector<int> fin = simulate_and_check(env, actions);
    assert(fin[0] == 1 * env.cols + 2);  // at goal
    std::printf("(a) concretize emission (terminal-rotation merge): OK\n");
}

void test_commit1_mode_replans_every_emitted_step() {
    SharedEnvironment env = make_env({"...", "##."});
    add_agent(env, 0, 0, 0, 1, 2);
    EPIBT::Core core;
    const auto actions =
        run_plan_mode(core, env, 200, 4, EPIBT::CommitMode::kFirstAction);
    assert(actions[0].size() == 4);
    assert(actions[0][0] == Action::FW);
    assert(actions[0][1] == Action::FW);
    assert(actions[0][2] == Action::CR);
    assert(actions[0][3] == Action::FW);
    const std::vector<int> fin = simulate_and_check(env, actions);
    assert(fin[0] == 1 * env.cols + 2);
    std::printf("(a) commit1 replans every emitted step: OK\n");
}

// ---------------------------------------------------------------------------
// (b) reservation conflict tests.
// ---------------------------------------------------------------------------
// Two agents, one empty cell between them, both goaled on it: EPIBT must
// serialize — exactly one is granted the cell, the loser holds (the wedge
// each agent stepping in simultaneously would be an invalid-action pair).
void test_contested_cell() {
    SharedEnvironment env = make_env({"..."});
    add_agent(env, 0, 0, 0, 0, 1);  // a0 east of-facing, one step away
    add_agent(env, 0, 2, 2, 0, 1);  // a1 west-facing, one step away
    EPIBT::Core core;
    const auto actions = run_plan(core, env, 200, 3);
    const std::vector<int> fin = simulate_and_check(env, actions);
    // Exactly one winner on the contested cell (vertex disjointness at
    // every step is already asserted inside simulate_and_check).
    assert((fin[0] == 1) != (fin[1] == 1));
    // Deterministic tie-break (equal h, lower index first): a0 wins, a1
    // holds its start cell because every alternative collides.
    assert(fin[0] == 1);
    assert(fin[1] == 2);
    assert(actions[0][0] == Action::FW);
    for (const Action a : actions[1]) assert(a == Action::W);
    std::printf("(b) contested cell serialized: OK\n");
}

// Head-on swap on a 1x2 corridor: both requests must be denied — there is
// no legal interleaving, so both agents emit pure waits and never move.
void test_swap_denied() {
    SharedEnvironment env = make_env({".."});
    add_agent(env, 0, 0, 0, 0, 1);  // a0 at 0 facing E, goal 1
    add_agent(env, 0, 1, 2, 0, 0);  // a1 at 1 facing W, goal 0
    EPIBT::Core core;
    const auto actions = run_plan(core, env, 200, 3);
    const std::vector<int> fin = simulate_and_check(env, actions);
    assert(fin[0] == 0 && fin[1] == 1);  // nobody moved (swap denied)
    for (int k = 0; k < 2; ++k) {
        for (const Action a : actions[k]) assert(a == Action::W);
    }
    std::printf("(b) swap requests both denied: OK\n");
}

// Train following on a 1x5 corridor: three agents in single file all step
// forward in the SAME timestep — each follower enters the cell its leader
// vacates that step. Cell-locked (non-time-expanded) reservations would
// deny this; the time-expanded layers must grant it. (The tail's 2-step
// FFW is legitimately skipped in round 1 — it would cross TWO foreign
// stay-claims, the multi-collider rule — so the goal check runs over two
// rounds; the following property itself is the simultaneous t=1 step.)
void test_train_following() {
    SharedEnvironment env = make_env({"....."});
    add_agent(env, 0, 0, 0, 0, 2);
    add_agent(env, 0, 1, 0, 0, 3);
    add_agent(env, 0, 2, 0, 0, 4);
    EPIBT::Core core;
    const auto actions = run_plan(core, env, 200, 6);
    for (int k = 0; k < 3; ++k) {
        assert(actions[k][0] == Action::FW);  // simultaneous first step
    }
    const std::vector<int> fin = simulate_and_check(env, actions);
    assert(fin[0] == 2 && fin[1] == 3 && fin[2] == 4);  // all at goals
    std::printf("(b) train following granted: OK\n");
}

// ---------------------------------------------------------------------------
// (c) 5-agent corridor: head-on traffic in a two-lane corridor. In the goal
// lane (row 1) alone, the westbound agent would have to pass 4 eastbound
// agents single-file — impossible, and 1-step greedy h-descent wedges
// face-to-face there. Length-3 ops (F+rotate+F dodges) must route around
// through row 0, so reaching ALL goals proves the detour happened. The
// emitted plan must never put two agents on the same cell-time.
// ---------------------------------------------------------------------------
void test_corridor_routes_around() {
    SharedEnvironment env = make_env({"......",
                                      "......"});
    add_agent(env, 1, 5, 2, 1, 0);  // a0 westbound, must cross the train
    add_agent(env, 1, 3, 0, 1, 5);  // a1..a4 eastbound train
    add_agent(env, 1, 2, 0, 1, 4);
    add_agent(env, 1, 1, 0, 1, 3);
    add_agent(env, 1, 0, 0, 1, 2);
    EPIBT::Core core;
    const int num_steps = 24;  // 8 EPIBT rounds, ample for the maneuver
    const auto actions = run_plan(core, env, 500, num_steps);
    assert(actions[0].size() == static_cast<std::size_t>(num_steps));
    std::set<int> visited;
    const std::vector<int> fin = simulate_and_check(env, actions, &visited);
    for (int k = 0; k < env.num_of_agents; ++k) {
        assert(fin[k] == env.goal_locations[k][0].first);  // all goals met
    }
    // Routing around: someone must have used the free lane (row 0) — in
    // row 1 alone the crossing is a hard wedge.
    bool used_row0 = false;
    for (const int cell : visited) used_row0 |= cell < env.cols;
    assert(used_row0);

    // Determinism (R5): bit-identical replay on a fresh core AND on the
    // same (epoch-stamped, reused) core.
    EPIBT::Core fresh;
    assert(run_plan(fresh, env, 500, num_steps) == actions);
    assert(run_plan(core, env, 500, num_steps) == actions);
    std::printf("(c) corridor routed around, conflict-free + replayable: OK\n");
}

// ---------------------------------------------------------------------------
// (e) guide-path h-mode: with an episode TrajLNS passed in, an agent whose
// traj_dists entry is nonempty must rank with get_gp_h (here: a synthetic
// potential toward g_gp_target, the OPPOSITE direction from its real goal),
// while an agent with an empty entry keeps the direct-h chain. This pins
// the planner.cpp rewiring contract: EPIBT sits on top of the guidance
// machinery and ranks with the SAME signal the incumbent PIBT ranks with.
// ---------------------------------------------------------------------------
void test_guide_path_h_mode() {
    SharedEnvironment env = make_env({".......",
                                      ".......",
                                      "......."});
    add_agent(env, 0, 3, 0, 0, 6);  // a0: real goal E; gp potential pulls W
    add_agent(env, 2, 3, 0, 2, 6);  // a1: no guide path -> direct h, goes E
    std::unordered_map<int, DefaultPlanner::HeuristicTable> heur;
    DefaultPlanner::Neighbors neigh;
    DefaultPlanner::TrajLNS lns(&env, heur, neigh);
    lns.traj_dists[0].dist2path.emplace(
        0, DefaultPlanner::d2p(0, 0, 0, 0));  // nonempty = "has guide path"
    g_gp_target = 0;                          // arm the stand-in: pull to (0,0)
    EPIBT::Core core;
    const auto actions = run_plan(core, env, 200, 6, &lns);
    g_gp_target = -1;                         // disarm for later tests
    const std::vector<int> fin = simulate_and_check(env, actions);
    assert(fin[0] == 0 * env.cols + 0);  // a0 obeyed the guide-path signal
    assert(fin[1] == 2 * env.cols + 6);  // a1 fell back to direct h
    std::printf("(e) guide-path h-mode + per-agent fallback: OK\n");
}

// ---------------------------------------------------------------------------
// (f) flow-op selection: endpoint h alone picks the shortest straight op, even
// through a saturated guide-flow corridor. The opt-in FLOW_OP scorer must price
// the same op_flow/all_vertex_flow signal as the FW guide-path A* and detour to
// the low-flow lane when that penalty dominates the endpoint distance delta.
// ---------------------------------------------------------------------------
void test_flow_op_avoids_saturated_shortest_op() {
    SharedEnvironment env = make_env({"....",
                                      "...."});
    add_agent(env, 1, 0, 0, 1, 3);  // straight FFF reaches the goal
    std::unordered_map<int, DefaultPlanner::HeuristicTable> heur;
    DefaultPlanner::Neighbors neigh;
    DefaultPlanner::TrajLNS lns(&env, heur, neigh);
    // Penalise the direct row-1 corridor heavily. A single EPIBT op can either
    // take FFF to the goal through these cells or turn into row 0 and wait.
    for (int c = 0; c < 3; ++c) {
        const int from = 1 * env.cols + c;
        const int to = from + 1;
        lns.flow[from].d[0] = 25;
        lns.flow[to].d[2] = 25;
    }

    EPIBT::Core base;
    const auto base_actions = run_plan(base, env, 200, 3, &lns);
    assert(base_actions[0][0] == Action::FW);
    assert(base_actions[0][1] == Action::FW);
    assert(base_actions[0][2] == Action::FW);

    EPIBT::Core flow_op;
    const auto flow_actions =
        run_plan_flow_op_mode(flow_op, env, 200, 3, &lns,
                              EPIBT::FlowOpMode::kOn);
    assert(flow_actions[0][0] == Action::CCR);
    assert(flow_actions[0][1] == Action::FW);
    // Terminal-rotation merge rewrites the trailing W into CR to align east.
    assert(flow_actions[0][2] == Action::CR);
    simulate_and_check(env, flow_actions);
    std::printf("(f) flow-op avoids saturated shortest op: OK\n");
}

void test_straight_op_prices_near_tie_turn_detours() {
    SharedEnvironment env = make_env({"....",
                                      "...."});
    add_agent(env, 1, 0, 0, 1, 3);
    std::unordered_map<int, DefaultPlanner::HeuristicTable> heur;
    DefaultPlanner::Neighbors neigh;
    DefaultPlanner::TrajLNS lns(&env, heur, neigh);
    // Moderate counter-flow is enough for FLOW_OP to prefer the row-0 detour,
    // but it is not enough to justify two real rotation ticks on iron-like
    // long-haul traffic when a straight same-row op remains available.
    for (int c = 0; c < 3; ++c) {
        const int from = 1 * env.cols + c;
        const int to = from + 1;
        lns.flow[to].d[2] = 2;
    }

    EPIBT::Core flow_op;
    const auto flow_actions =
        run_plan_flow_op_mode(flow_op, env, 200, 3, &lns,
                              EPIBT::FlowOpMode::kOn);
    assert(flow_actions[0][0] == Action::CCR);
    assert(flow_actions[0][1] == Action::FW);
    assert(flow_actions[0][2] == Action::CR);

    EPIBT::Core straight_op;
    const auto straight_actions =
        run_plan_flow_straight_op_mode(straight_op, env, 200, 3, &lns,
                                       EPIBT::FlowOpMode::kOn,
                                       EPIBT::StraightOpMode::kOn);
    int forward_count = 0;
    for (const Action a : straight_actions[0]) {
        assert(a != Action::CR && a != Action::CCR);
        if (a == Action::FW) ++forward_count;
    }
    assert(forward_count >= 2);
    simulate_and_check(env, straight_actions);
    std::printf("(f) straight-op prices near-tie turn detours: OK\n");
}

void test_straight_op_preserves_endpoint_progress() {
    // No TrajLNS/flow is passed here: this isolates STRAIGHT_OP. The base
    // h-only rank takes FRF and ends one cell from the goal. Straightness is
    // allowed to break endpoint ties, but it must not override endpoint
    // progress and select FFF, which ends four cells from the goal.
    SharedEnvironment env = make_env({"......",
                                      "......",
                                      "......",
                                      "......",
                                      "......",
                                      "......"});
    add_agent(env, 2, 2, 0, 4, 3);

    EPIBT::Core base;
    const auto base_actions =
        run_plan_flow_straight_op_mode(base, env, 200, 3, nullptr,
                                       EPIBT::FlowOpMode::kOff,
                                       EPIBT::StraightOpMode::kOff);
    assert(base_actions[0][0] == Action::FW);
    assert(base_actions[0][1] == Action::CR);
    assert(base_actions[0][2] == Action::FW);

    EPIBT::Core straight_op;
    const auto straight_actions =
        run_plan_flow_straight_op_mode(straight_op, env, 200, 3, nullptr,
                                       EPIBT::FlowOpMode::kOff,
                                       EPIBT::StraightOpMode::kOn);
    assert(straight_actions[0][0] == Action::FW);
    assert(straight_actions[0][1] == Action::CR);
    assert(straight_actions[0][2] == Action::FW);

    const int goal = env.goal_locations[0][0].first;
    const std::vector<int> base_fin = simulate_and_check(env, base_actions);
    const std::vector<int> straight_fin =
        simulate_and_check(env, straight_actions);
    const int base_h = DefaultPlanner::get_h(&env, base_fin[0], goal);
    const int straight_h = DefaultPlanner::get_h(&env, straight_fin[0], goal);
    assert(base_h == 1);
    assert(straight_h == 1);
    assert(base_h == straight_h);
    std::printf("(f) straight-op preserves endpoint progress: OK\n");
}

// ---------------------------------------------------------------------------
// (d) budget honesty. The plan() API takes whole milliseconds, so the
// 50us-class budget is exercised with time_limit_ms = 0 (usable budget 0:
// the strictest sub-ms point) and the smallest expressible budget 1ms.
// Wall-clock bounds are SOFT (warn-only) — CI noise must not flake — but
// emission legality is hard-asserted: uniform per-agent lengths, only
// whole rounds, every emitted op legal (possibly all-W).
// ---------------------------------------------------------------------------
SharedEnvironment make_budget_env() {
    SharedEnvironment env = make_env(std::vector<std::string>(12,
                                                "............"));
    const int cells = 12 * 12;
    for (int i = 0; i < 20; ++i) {
        const int start = (i * 7) % cells;          // distinct (gcd(7,144)=1)
        const int goal = cells - 1 - start;         // distinct mirror
        add_agent(env, start / 12, start % 12, i & 3, goal / 12, goal % 12);
    }
    return env;
}

void soft_check_elapsed(const char* label, std::int64_t elapsed_us,
                        std::int64_t bound_us) {
    if (elapsed_us > bound_us) {
        std::fprintf(stderr,
                     "WARN(soft) %s: plan() took %lldus > %lldus bound\n",
                     label, static_cast<long long>(elapsed_us),
                     static_cast<long long>(bound_us));
    }
}

void test_budget_honesty() {
    using Clock = std::chrono::steady_clock;
    SharedEnvironment env = make_budget_env();
    EPIBT::Core core;

    // Zero budget (sub-ms class): must return ~immediately and emit only
    // complete rounds — i.e. nothing.
    {
        const auto t0 = Clock::now();
        const auto actions = run_plan(core, env, 0, 6);
        const auto us = std::chrono::duration_cast<std::chrono::microseconds>(
                            Clock::now() - t0)
                            .count();
        soft_check_elapsed("0ms budget", us, 250);  // 5x a 50us budget
        assert(us < 100000);  // hard sanity: anything slower is broken
        for (const auto& a : actions) assert(a.empty());
        simulate_and_check(env, actions);
    }
    // Smallest expressible budget (1ms): returns within 5x, and every
    // agent gets the same whole-round number of legal actions.
    {
        const auto t0 = Clock::now();
        const auto actions = run_plan(core, env, 1, 6);
        const auto us = std::chrono::duration_cast<std::chrono::microseconds>(
                            Clock::now() - t0)
                            .count();
        soft_check_elapsed("1ms budget", us, 5000);
        assert(us < 1000000);  // hard sanity
        const std::size_t len = actions[0].size();
        assert(len % detail::kOpLen == 0 && len <= 6);  // whole rounds only
        simulate_and_check(env, actions);  // uniform + legal (maybe all-W)
    }
    // Generous budget: the full horizon must be emitted and legal — this
    // pins the "every agent gets a legal (possibly all-W) op" half even on
    // machines where the 1ms arm legitimately emits zero rounds.
    {
        const auto actions = run_plan(core, env, 200, 6);
        for (const auto& a : actions) assert(a.size() == 6);
        simulate_and_check(env, actions);
    }
    std::printf("(d) budget honesty: OK\n");
}

}  // namespace

int main() {
    // R3 gate: this binary is run with no LORR_* env set, so the production
    // default of the real gate must be OFF (the eval box sets no env vars).
    assert(!EPIBT::enabled());
    assert(!EPIBT::sa_enabled());
    assert(!EPIBT::commit1_enabled());
    assert(!EPIBT::flow_op_enabled());
    assert(!EPIBT::straight_op_enabled());

    test_op_table_sanity();
    test_weighted_endpoint_progress_score();
    test_concretize_emission();
    test_commit1_mode_replans_every_emitted_step();
    test_contested_cell();
    test_swap_denied();
    test_train_following();
    test_corridor_routes_around();
    test_guide_path_h_mode();
    test_flow_op_avoids_saturated_shortest_op();
    test_straight_op_prices_near_tie_turn_detours();
    test_straight_op_preserves_endpoint_progress();
    test_budget_honesty();

    std::printf("epibt_core test passed\n");
    return 0;
}
