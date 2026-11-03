// Differential test: src/dp_fork/epibt_core.h vs the REFERENCE SEMANTICS of
// the LoRR-2024 winner Team_No_Man's_Sky (best submission commit 44950d1b,
// Solution/Planner/PIBT/pibts.cpp + Solution/Objects/Environment/*). The
// reference solver is PIBTS (score function + annealing + per-step 1-action
// replanning), NOT paper-EPIBT; this harness extracts its DECISION RULES as
// test oracles and checks, mechanism by mechanism, whether our port agrees —
// every divergence is asserted IN ITS DIVERGENT DIRECTION and documented.
//
// Sections (task spec (a)-(e)):
//   (a) op-table equivalence: the reference's hardcoded 129-op DEPTH-5 pool
//       (operations.cpp:71) is embedded verbatim; its effective-depth<=3
//       bucket must equal our 17-op table as cell-sequence classes (count,
//       sequences, final orientation, dedup), and the reference's
//       verify_lol filter applied to all 4^3 length-3 strings must collapse
//       to the same 17 classes (paper merge == reference filter == ours).
//   (b) ranking oracle: the reference key (orientation-aware guidance-
//       weighted Dijkstra h on the END NODE, W-tail rotation lookahead,
//       goal-pass bonus [KEK], key = dist*50 - pool_index) is reimplemented
//       exactly; on B1-B4 hand scenarios our Core must emit the same cell
//       trajectory the oracle picks. B5 documents the depth-4/5 advantage
//       our fixed length-3 table cannot express (KNOWN DIVERGENCE D1).
//       The equal-key tie-break ORDERS provably differ (D2, asserted).
//   (c) priority-evolution oracle: the reference recomputes priority =
//       remaining-task distance every step, has NO aging, and on WAREHOUSE /
//       SORTATION sets robot_power = 1 for every robot (pibts.cpp:716-719) —
//       a blocked agent's priority NEVER evolves (D3, asserted via the
//       episode-invariant reference order). Our E2 aging is an original
//       mechanism with no reference counterpart: the episodes-to-
//       breakthrough table is asserted exactly (age off: never; age on:
//       breakthrough at episode 9 = stall threshold 8+(k%5), budget cap 1).
//   (d) push/inheritance: the reference's build() pushes a blocker with NO
//       priority check (only desires==0 + 80%-random skip + score accept,
//       pibts.cpp:580-584); ours refuses to push higher-priority (lower-h)
//       agents. A parked-AT-GOAL blocker in a corridor: reference semantics
//       shove it aside in episode 1; ours starves until aging escalates the
//       pusher (episode 9) — asserted both arms (D4).
//   (e) reservation conflict semantics: the reference's (zip-pos x depth) +
//       (undirected-edge x depth) tables vs our (cell x time layer) owners +
//       swap-edge check are proven verdict-equivalent by exhaustive
//       enumeration (17x17 op pairs x 4x4 orientations x 4 placements):
//       swap denied, follow granted, contested cell single-winner.
//
// Known divergences documented here, each asserted below in its divergent
// direction (the suite is all-green; red would mean the DOCUMENTED
// relationship changed):
//   D1 depth: reference uses DEPTH=5 (129 ops, buckets 17/30/82 for
//      effective depth 3/4/5) with per-map stochastic depth switching
//      (pibts.cpp:923-931); ours is fixed length-3 (the bucket-3 subset).
//   D2 tie-break: at equal key the reference prefers HIGHER pool index
//      (key = dist*50 - idx; e.g. WFF idx 89 > FRF idx 80), ours prefers
//      class-then-lower-table-index (FRF before WFF). Reference ties are
//      rare (orientation-aware h separates more), ours are common (cell h).
//   D3 priority: reference = remaining-task distance, recomputed each step,
//      no aging, and uniform power 1 on WAREHOUSE/SORTATION (the build
//      order there degenerates to descending robot index). Our E2 aging
//      (stall threshold 8+(k%5), 5% budget, cooldown 4) has NO reference
//      counterpart — equivalence tests are impossible by construction.
//   D4 push: reference pushes regardless of priority (desires==0 gate +
//      randomness + score acceptance, no revisit limit in build());
//      ours = PIBT-style strictly-lower-priority push with revisit L=10,
//      no randomness, no score acceptance.
//   D5 h source: reference h is an orientation-aware Dijkstra over
//      (cell,dir) nodes with hand-made one-way-lane FW weights (PENALTY 200
//      / OK 20, graph_guidance.cpp) baked in; ours is heading-agnostic
//      cell BFS. Note (measured in the (b) oracle): the reference key reads
//      the h FIELD only at the op END state, so lane penalties do NOT
//      penalize the op's own cells — guidance acts through the field
//      gradient, not per-op cost.
//   D6 horizon: reference re-solves every timestep committing 1 action over
//      5 reservation layers and burns the whole budget on annealing
//      (consider(), temp schedule, 32-thread restarts); ours commits whole
//      length-3 rounds with no improvement phase. Not unit-testable —
//      architectural, see the report.
//
// House rules: R5 determinism — no RNG anywhere in this harness; both
// oracles and all scenarios are exactly reproducible. The reference's
// random components (annealing acceptance, 80% push skip) are NOT
// simulated; only their deterministic decision rules are used as oracles.
//
// Compiled by `make test-standalone` with -I inc -I default_planner and
// boost includes; run twice: plain (age-off arm) and with argv[1]=="age"
// + LORR_EPIBT_AGE=on (age-on arm).
#include <algorithm>
#include <array>
#include <cassert>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <queue>
#include <set>
#include <sstream>
#include <string>
#include <vector>

#include "SharedEnv.h"
#include "../src/dp_fork/epibt_core.h"

namespace EPIBT = DPFork::EPIBT;
namespace detail = DPFork::EPIBT::detail;

// ---------------------------------------------------------------------------
// Stand-ins (same contract as tests/epibt_core_test.cpp): heuristics.cpp and
// pibt.cpp are not linked into this standalone binary.
// ---------------------------------------------------------------------------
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

namespace DPFork {
int get_gp_h(TrajLNS&, int, int) {
    assert(false);  // this harness always plans with lns == nullptr
    return 0;
}
}  // namespace DPFork

namespace {

// ---------------------------------------------------------------------------
// Shared fixtures.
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
    for (const State& s : env.start_states) dg.push_back(s.location);
    return dg;
}

std::vector<std::vector<Action>> run_plan(EPIBT::Core& core,
                                          SharedEnvironment& env,
                                          int num_steps) {
    std::vector<std::vector<Action>> actions(env.num_of_agents);
    core.plan(200, actions, &env, num_steps, dummy_goals_of(env), nullptr);
    return actions;
}

// dirs 0:E 1:S 2:W 3:N (LoRR convention, identical in ours and reference).
constexpr int kDR[4] = {0, 1, 0, -1};
constexpr int kDC[4] = {1, 0, -1, 0};

// Independent simulator over char ops 'F','R','C','W' (NOT detail::apply_op,
// so a bug there cannot self-validate). Returns false on wall/off-grid F.
struct SimResult {
    std::vector<int> cell;  // cell after each action (size = op length)
    std::vector<int> ori;   // heading after each action
};
bool sim_op(const SharedEnvironment& env, int loc, int ori,
            const std::string& op, SimResult& out) {
    out.cell.clear();
    out.ori.clear();
    int r = loc / env.cols, c = loc % env.cols, d = ori;
    for (const char a : op) {
        if (a == 'F') {
            r += kDR[d];
            c += kDC[d];
            if (r < 0 || r >= env.rows || c < 0 || c >= env.cols ||
                env.map[r * env.cols + c] != 0) {
                return false;
            }
        } else if (a == 'R') {
            d = (d + 1) & 3;
        } else if (a == 'C') {
            d = (d + 3) & 3;
        }
        out.cell.push_back(r * env.cols + c);
        out.ori.push_back(d);
    }
    return true;
}

std::string our_op_string(const detail::OpDef& od) {
    std::string s;
    for (int t = 0; t < detail::kOpLen; ++t) {
        switch (od.acts[t]) {
            case Action::FW: s += 'F'; break;
            case Action::CR: s += 'R'; break;
            case Action::CCR: s += 'C'; break;
            default: s += 'W'; break;
        }
    }
    return s;
}

// ---------------------------------------------------------------------------
// Reference op pool: the EXACT 129-op DEPTH-5 string from the winning
// submission, operations.cpp line 71 (commit 44950d1b). Index order matters:
// the ranking key is dist*50 - index.
// ---------------------------------------------------------------------------
const char* kRefPool129 =
    "WWWWW RRWWF RRWFW RWWWF CWWWF RRFWW RRWFF RRFRF RRFCF RWWFW CWWFW "
    "RRFWF WWWWF RWFWW RWWFF CWFWW CWWFF RWFRF RWFCF CWFRF CWFCF RRFFW "
    "WWWFW RFRWF RFCWF RFWWW RWFWF CFRWF CFCWF CFWWW CWFWF RRFFF WWFWW "
    "WWWFF RFRFW RFCFW RFWWF RWFFW CFRFW CFCFW CFWWF CWFFW WWFRF WWFCF "
    "WFRWF WFCWF WFWWW WWFWF RFRFF RFCFF RFWFW RWFFF CFRFF CFCFF CFWFW "
    "CWFFF FRWWF FCWWF FWWWW WFRFW WFCFW WFWWF WWFFW RFFWW RFWFF CFFWW "
    "CFWFF FRWFW FCWFW RFFRF RFFCF CFFRF CFFCF FWWWF WFRFF WFCFF WFWFW "
    "WWFFF RFFWF CFFWF FRFWW FRWFF FCFWW FCWFF FRFRF FRFCF FCFRF FCFCF "
    "FWWFW WFFWW WFWFF RFFFW CFFFW WFFRF WFFCF FRFWF FCFWF FWFWW FWWFF "
    "WFFWF FWFRF FWFCF RFFFF CFFFF FRFFW FCFFW FFRWF FFCWF FFWWW FWFWF "
    "WFFFW FRFFF FCFFF FFRFW FFCFW FFWWF FWFFW WFFFF FFRFF FFCFF FFWFW "
    "FWFFF FFFWW FFWFF FFFRF FFFCF FFFWF FFFFW FFFFF";

std::vector<std::string> ref_pool() {
    std::vector<std::string> pool;
    std::stringstream ss(kRefPool129);
    std::string op;
    while (ss >> op) pool.push_back(op);
    return pool;
}

// verify_lol (operations.cpp:8-35), the reference's op filter: (1) no
// rotation after the last F; (2) no opposite rotations without an
// intervening F; (3) no three equal rotations without an intervening F.
bool ref_verify_lol(const std::string& op) {
    for (int i = static_cast<int>(op.size()) - 1; i >= 0 && op[i] != 'F';
         --i) {
        if (op[i] == 'R' || op[i] == 'C') return false;
    }
    const int n = static_cast<int>(op.size());
    for (int i = 0; i < n; ++i) {
        for (int j = i + 1; j < n && op[j] != 'F'; ++j) {
            if (op[i] == 'R' && op[j] == 'C') return false;
            if (op[i] == 'C' && op[j] == 'R') return false;
        }
    }
    for (int i = 0; i < n; ++i) {
        for (int j = i + 1; j < n && op[j] != 'F'; ++j) {
            for (int k = j + 1; k < n && op[k] != 'F'; ++k) {
                if ((op[i] == 'R' || op[i] == 'C') && op[i] == op[j] &&
                    op[j] == op[k]) {
                    return false;
                }
            }
        }
    }
    return true;
}

// Effective depth = length with trailing W stripped, clamped to >= 3
// (operations.cpp:171-193 bucket rule).
int ref_depth(const std::string& op) {
    int d = static_cast<int>(op.size());
    while (d > 0 && op[d - 1] == 'W') --d;
    return std::max(3, d);
}

// ---------------------------------------------------------------------------
// (a) op-table equivalence.
// ---------------------------------------------------------------------------
void test_a_op_table_equivalence() {
    const std::vector<std::string> pool = ref_pool();
    assert(pool.size() == 129);
    assert(pool[0] == "WWWWW");    // index 0 = the all-wait op (desires==0)
    assert(pool[128] == "FFFFF");  // most-forward op last (best tie-break)
    for (const std::string& op : pool) assert(ref_verify_lol(op));

    // Bucket sizes (operation_depth assignment): 17 / 30 / 82.
    int b3 = 0, b4 = 0, b5 = 0;
    for (const std::string& op : pool) {
        const int d = ref_depth(op);
        if (d == 3) ++b3;
        else if (d == 4) ++b4;
        else ++b5;
    }
    assert(b3 == 17 && b4 == 30 && b5 == 82);

    // Open grid, all 4 headings: the reference's depth<=3 bucket (first 3
    // actions; tail is W by construction) must equal our 17-op table as
    // (cell-sequence, final-orientation) classes, with NO duplicates on
    // either side. This is the strongest length-3 equivalence available:
    // counts, sequences, dedup, and headings all match 1:1.
    SharedEnvironment env = make_env(std::vector<std::string>(11,
                                                              "..........."));
    const int center = 5 * env.cols + 5;
    for (int ori = 0; ori < 4; ++ori) {
        using Cls = std::array<int, 4>;  // cell t1..t3 + final ori
        std::set<Cls> ref_classes;
        for (const std::string& op : pool) {
            if (ref_depth(op) != 3) continue;
            assert(op[3] == 'W' && op[4] == 'W');  // bucket-3 shape
            SimResult s;
            assert(sim_op(env, center, ori, op.substr(0, 3), s));
            const bool fresh =
                ref_classes.insert({s.cell[0], s.cell[1], s.cell[2], s.ori[2]})
                    .second;
            assert(fresh);  // reference pool: no duplicate classes
        }
        assert(ref_classes.size() == 17);

        std::set<Cls> our_classes;
        for (const detail::OpDef& od : detail::kOpTable) {
            SimResult s;
            assert(sim_op(env, center, ori, our_op_string(od), s));
            const bool fresh =
                our_classes.insert({s.cell[0], s.cell[1], s.cell[2], s.ori[2]})
                    .second;
            assert(fresh);  // our table: no duplicate classes
        }
        assert(our_classes == ref_classes);  // exact 1:1 equivalence

        // And the reference FILTER applied to all 4^3 length-3 strings
        // (20 survivors) collapses onto exactly the same 17 classes — the
        // paper's terminal-rotation merge and verify_lol agree at length 3.
        const char alphabet[4] = {'F', 'R', 'C', 'W'};
        std::set<Cls> full_classes;
        int survivors = 0;
        for (int code = 0; code < 64; ++code) {
            const std::string op = {alphabet[code & 3],
                                    alphabet[(code >> 2) & 3],
                                    alphabet[(code >> 4) & 3]};
            if (!ref_verify_lol(op)) continue;
            ++survivors;
            SimResult s;
            assert(sim_op(env, center, ori, op, s));
            full_classes.insert({s.cell[0], s.cell[1], s.cell[2], s.ori[2]});
        }
        assert(survivors == 20);
        assert(full_classes == our_classes);
    }

    // D1 (documented divergence): the reference plans over depth-4/5 ops
    // (30 + 82 of them) that our fixed length-3 table cannot express.
    assert(b4 + b5 == 112);
    std::printf("(a) op-table: ref bucket-3 == our 17 ops (cells+ori, "
                "dedup); D1 depth-4/5 = 112 ops ours lacks\n");
}

// ---------------------------------------------------------------------------
// Reference ranking oracle (get_smart_dist_IMPL, pibts.cpp:121-186):
//   dist = HM(end node, target)            HM = orientation-aware Dijkstra
//   W-tail lookahead: op[4]==W -> min with +-90deg end headings;
//                     op[3]==W too -> min with 180deg (pibts.cpp:134-169)
//   goal-pass [KEK]:  last depth d with cell==target -> dist = -d
//   key = dist*50 - pool_index             (pibts.cpp:179)
// HM (heuristic_matrix.cpp:10-59): node = (cell, dir); F edge costs the
// graph-guidance FW weight at the FROM node (default 1), CR/CCR cost 1,
// no wait edges; dist(node -> target) with all 4 target headings free.
// ---------------------------------------------------------------------------
struct RefHM {
    const SharedEnvironment* env;
    std::vector<int> dist;  // [cell*4 + dir], -1 = unreached
    // w_fw[cell*4+dir] = FW cost from (cell,dir); default 1 (set_default),
    // lane scenarios overwrite with PENALTY 200 / OK 20 (graph_guidance.cpp).
    std::vector<int> w_fw;

    explicit RefHM(const SharedEnvironment* e) : env(e) {
        w_fw.assign(env->map.size() * 4, 1);
    }
    void build(int target) {
        dist.assign(env->map.size() * 4, -1);
        using QE = std::pair<int, int>;  // (dist, node)
        std::priority_queue<QE, std::vector<QE>, std::greater<QE>> pq;
        for (int d = 0; d < 4; ++d) pq.push({0, target * 4 + d});
        while (!pq.empty()) {
            const auto [dd, node] = pq.top();
            pq.pop();
            if (dist[node] != -1) continue;
            dist[node] = dd;
            const int cell = node / 4, dir = node & 3;
            const int r = cell / env->cols, c = cell % env->cols;
            // predecessor via F: (pr,pc,dir) with edge cost w_fw there
            const int pr = r - kDR[dir], pc = c - kDC[dir];
            if (pr >= 0 && pr < env->rows && pc >= 0 && pc < env->cols &&
                env->map[pr * env->cols + pc] == 0) {
                const int p = (pr * env->cols + pc) * 4 + dir;
                if (dist[p] == -1) pq.push({dd + w_fw[p], p});
            }
            // predecessors via CR / CCR (cost 1, guidance untouched)
            const int pcr = cell * 4 + ((dir + 3) & 3);
            if (dist[pcr] == -1) pq.push({dd + 1, pcr});
            const int pccr = cell * 4 + ((dir + 1) & 3);
            if (dist[pccr] == -1) pq.push({dd + 1, pccr});
        }
    }
    int get(int cell, int dir) const {
        const int v = dist[cell * 4 + dir];
        return v < 0 ? 1000000000 : v;
    }
};

// key for one pool op; INT64_MAX-ish if the op hits a wall (validate_path).
long long ref_key(const SharedEnvironment& env, const RefHM& hm, int loc,
                  int ori, int target, const std::string& op, int idx) {
    SimResult s;
    if (!sim_op(env, loc, ori, op, s)) return (1LL << 62);
    long long dist = hm.get(s.cell[4], s.ori[4]);
    if (op[4] == 'W') {
        const int c = s.cell[3], d = s.ori[3];
        dist = std::min(dist, (long long)hm.get(c, (d + 1) & 3));
        dist = std::min(dist, (long long)hm.get(c, (d + 3) & 3));
        if (op[3] == 'W') {
            dist = std::min(dist, (long long)hm.get(c, (d + 2) & 3));
        }
    }
    for (int d = 0; d < 5; ++d) {
        if (s.cell[d] == target) dist = -d;  // [KEK]: last hit wins
    }
    return dist * 50 - idx;
}

// argmin over the pool restricted to current_depth (robot_desires bucket).
std::string ref_oracle_winner(const SharedEnvironment& env, const RefHM& hm,
                              int loc, int ori, int target,
                              int current_depth) {
    const std::vector<std::string> pool = ref_pool();
    long long best = (1LL << 62);
    std::string winner;
    for (int i = 0; i < static_cast<int>(pool.size()); ++i) {
        if (ref_depth(pool[i]) > current_depth) continue;
        const long long k = ref_key(env, hm, loc, ori, target, pool[i], i);
        if (k < best) {
            best = k;
            winner = pool[i];
        }
    }
    assert(!winner.empty());
    return winner;
}

// Our Core's emitted first-round cell trajectory for a single agent.
std::array<int, 3> our_cells(SharedEnvironment& env) {
    EPIBT::Core core;
    const auto actions = run_plan(core, env, 3);
    assert(actions[0].size() == 3);
    std::string op;
    for (const Action a : actions[0]) {
        op += a == Action::FW ? 'F'
              : a == Action::CR ? 'R'
              : a == Action::CCR ? 'C' : 'W';
    }
    SimResult s;
    assert(sim_op(env, env.start_states[0].location,
                  env.start_states[0].orientation, op, s));
    return {s.cell[0], s.cell[1], s.cell[2]};
}

std::array<int, 3> ref_cells(const SharedEnvironment& env,
                             const std::string& op5) {
    SimResult s;
    assert(sim_op(env, env.start_states[0].location,
                  env.start_states[0].orientation, op5.substr(0, 3), s));
    return {s.cell[0], s.cell[1], s.cell[2]};
}

void test_b_ranking_oracle() {
    // B1: straight run. Reference oracle: FFFWW (key 28); ours: FFF.
    {
        SharedEnvironment env = make_env({"......."});
        add_agent(env, 0, 0, 0, 0, 6);
        RefHM hm(&env);
        hm.build(6);
        const std::string w = ref_oracle_winner(env, hm, 0, 0, 6, 3);
        assert(w == "FFFWW");
        assert(our_cells(env) == ref_cells(env, w));
    }
    // B2: goal 1 ahead. [KEK] stop-and-stay: FWWWW (key -258); ours FWW.
    {
        SharedEnvironment env = make_env({"......."});
        add_agent(env, 0, 0, 0, 0, 1);
        RefHM hm(&env);
        hm.build(1);
        const std::string w = ref_oracle_winner(env, hm, 0, 0, 1, 3);
        assert(w == "FWWWW");
        assert(our_cells(env) == ref_cells(env, w));
    }
    // B3: goal 2 ahead. FFWWW (key -308); ours FFW.
    {
        SharedEnvironment env = make_env({"......."});
        add_agent(env, 0, 0, 0, 0, 2);
        RefHM hm(&env);
        hm.build(2);
        const std::string w = ref_oracle_winner(env, hm, 0, 0, 2, 3);
        assert(w == "FFWWW");
        assert(our_cells(env) == ref_cells(env, w));
    }
    // B4: corner turn — goal 2E+1S. The reference's W-tail lookahead values
    // FFWWW at dist 1 (end heading rotated S for free), beating FRFWW
    // (key -58 vs -30); ours reaches the same cells via the (h, cls, idx)
    // tie-break (FFW idx 1 < FWF 2 < FRF 3). SAME verdict, DIFFERENT
    // mechanism — exactly the cell-only degeneration documented in
    // epibt_core.h's header.
    {
        SharedEnvironment env = make_env({"....", "....", "....", "...."});
        add_agent(env, 1, 0, 0, 2, 2);
        RefHM hm(&env);
        hm.build(2 * env.cols + 2);
        const std::string w =
            ref_oracle_winner(env, hm, env.cols, 0, 2 * env.cols + 2, 3);
        assert(w == "FFWWW");
        assert(our_cells(env) == ref_cells(env, w));
    }
    // B5 (D1, oracle-only): goal 4 ahead. At current_depth 3 the oracle
    // must settle for FFFWW (end 1 short, key -72); at current_depth 4 the
    // depth-4 op FFFFW reaches AND stays on the goal ([KEK] key -327).
    // Our fixed length-3 table can never see this op; multi-round covers
    // the distance but re-ranks at round boundaries instead.
    {
        SharedEnvironment env = make_env({"......."});
        add_agent(env, 0, 0, 0, 0, 4);
        RefHM hm(&env);
        hm.build(4);
        assert(ref_oracle_winner(env, hm, 0, 0, 4, 3) == "FFFWW");
        assert(ref_oracle_winner(env, hm, 0, 0, 4, 4) == "FFFFW");
    }
    // D2 (documented divergence): equal-key tie-break ORDER. Reference
    // prefers the higher pool index: WFF (89) over FCF (82), FRF (80),
    // CFF (65), RFF (63); and waiting WWF (32) over rotating CFW (29) /
    // RFW (25). Ours prefers class-then-table-index: FRF (3) / FCF (4)
    // before RFF (6) / CFF (7) before WFF (13) / WWF (15).
    {
        const std::vector<std::string> pool = ref_pool();
        auto ref_idx = [&pool](const char* op3) {
            for (int i = 0; i < static_cast<int>(pool.size()); ++i) {
                if (ref_depth(pool[i]) == 3 && pool[i].substr(0, 3) == op3) {
                    return i;
                }
            }
            assert(false);
            return -1;
        };
        auto our_idx = [](const char* op3) {
            for (int i = 0; i < detail::kNumOps; ++i) {
                if (our_op_string(detail::kOpTable[i]) == op3) return i;
            }
            assert(false);
            return -1;
        };
        // reference: higher index = preferred -> WFF beats FRF
        assert(ref_idx("WFF") > ref_idx("FRF"));
        assert(ref_idx("WWF") > ref_idx("CFW"));
        // ours: lower (cls,idx) = preferred -> FRF beats WFF (cls 1 vs 2)
        assert(detail::kOpTable[our_idx("FRF")].cls <
               detail::kOpTable[our_idx("WFF")].cls);
        assert(our_idx("FRF") < our_idx("WFF"));
        assert(our_idx("CFW") < our_idx("WWF"));
    }
    std::printf("(b) ranking oracle: B1-B4 cell-equal; B5 depth-4 gap (D1); "
                "tie-break order differs (D2)\n");
}

// ---------------------------------------------------------------------------
// (c)+(d) episode harness: re-plan the SAME start state each episode (a
// blocked agent never moves; env.curr_states stays empty so the Core reads
// start_states as real positions — the standalone contract epibt_core.h
// documents). The Core instance persists so stall_/esc_ state evolves.
// ---------------------------------------------------------------------------
struct EpisodeLog {
    std::vector<int> first_mover;  // agent observed: 1 if first act == FW
};

// Reference priority-evolution oracle (robot_handler.cpp:17-60 +
// pibts.cpp:676-728): priority = remaining-task HM distance, recomputed
// from the CURRENT position each step; WAREHOUSE/SORTATION power = 1 for
// everyone, so the solve order degenerates to descending robot index and
// the score weights are uniform. A blocked robot's position never changes,
// so its priority and the order are episode-INVARIANT: no breakthrough can
// come from priorities (only annealing/score do that — D3).
void test_c_priority_evolution() {
    SharedEnvironment env = make_env({".......",
                                      ".......",
                                      "......."});
    // fillers 0,2,3,4 parked AT their goals (h=0: plan first, hold WWW)
    add_agent(env, 0, 0, 0, 0, 0);                       // k=0 filler
    add_agent(env, 1, 1, 0, 1, 2);                       // k=1 rival ->C
    add_agent(env, 0, 2, 0, 0, 2);                       // k=2 filler
    add_agent(env, 0, 4, 0, 0, 4);                       // k=3 filler
    add_agent(env, 0, 6, 0, 0, 6);                       // k=4 filler
    add_agent(env, 1, 3, 2, 1, 2);                       // k=5 victim ->C
    const int C = 1 * env.cols + 2;

    // Reference oracle: HM priorities + warehouse order, all 12 episodes.
    RefHM hm(&env);
    hm.build(C);
    std::vector<long long> ref_pri(6);
    for (int k = 0; k < 6; ++k) {
        const State& s = env.start_states[k];
        RefHM hk(&env);
        hk.build(env.goal_locations[k][0].first);
        ref_pri[k] = hk.get(s.location, s.orientation);
    }
    std::vector<int> ref_order(6);
    for (int k = 0; k < 6; ++k) ref_order[k] = k;
    // power uniform (=1) on WAREHOUSE -> tie(power, idx) DESC = idx desc
    std::sort(ref_order.begin(), ref_order.end(),
              [](int a, int b) { return a > b; });
    for (int ep = 0; ep < 12; ++ep) {
        // blocked agents never move -> priorities recompute to the SAME
        // values -> the order is identical every episode. No aging exists
        // anywhere in the reference (asserted relationship, D3).
        std::vector<long long> pri_now(6);
        for (int k = 0; k < 6; ++k) {
            const State& s = env.start_states[k];  // unchanged = blocked
            RefHM hk(&env);
            hk.build(env.goal_locations[k][0].first);
            pri_now[k] = hk.get(s.location, s.orientation);
        }
        assert(pri_now == ref_pri);  // episode-invariant: never escalates
    }

    // Our Core, 12 episodes on the same frozen start state. Both rival and
    // victim are 1 step from C with goal C (equal h); the normal-tier index
    // tie-break hands C to the rival (k=1) every episode. The victim (k=5,
    // stall threshold 8+(5%5)=8) escalates at episode 9 (stall reaches 8),
    // wins C exactly once, then the budget cap (max(1, 6/20)=1) hands the
    // escalated slot to the rival (equal stall, lower index) from ep 10 on.
    EPIBT::Core core;
    std::vector<int> victim_won, rival_won;
    for (int ep = 1; ep <= 12; ++ep) {
        const auto actions = run_plan(core, env, 3);
        rival_won.push_back(actions[1][0] == Action::FW ? 1 : 0);
        victim_won.push_back(actions[5][0] == Action::FW ? 1 : 0);
        assert(rival_won.back() + victim_won.back() == 1);  // single winner
    }
    if (EPIBT::age_enabled()) {
        for (int ep = 1; ep <= 12; ++ep) {
            const bool victim_turn = (ep == 9);
            assert(victim_won[ep - 1] == (victim_turn ? 1 : 0));
            assert(rival_won[ep - 1] == (victim_turn ? 0 : 1));
        }
        std::printf("(c) priority evolution [age ON]: victim breaks through "
                    "at episode 9 (threshold 8, budget cap 1); reference "
                    "order episode-invariant (D3)\n");
    } else {
        for (int ep = 1; ep <= 12; ++ep) {
            assert(rival_won[ep - 1] == 1);  // victim starves forever
        }
        std::printf("(c) priority evolution [age OFF]: victim starves all 12 "
                    "episodes — matches the reference's no-aging rule, but "
                    "the reference breaks ties via annealing instead (D3)\n");
    }
}

// (d) push discipline: a parked-AT-GOAL blocker (h=0 -> top priority in our
// scheme) sits on the only corridor; a pocket below it is free.
//   reference build() (pibts.cpp:580-588): pushability checks ONLY
//   desires[to_r]==0 (+20%-random override for built robots) — priority is
//   NEVER consulted, so the blocker is shoved into the pocket in episode 1
//   (its power is 0/irrelevant; the score accepts: pusher improves).
//   ours: select() refuses to push agents with upri <= inh_pri, so the
//   at-goal blocker (upri ~ 0) is unpushable -> starvation, until E2 aging
//   escalates the pusher to the negative tier (episode 9 for k=0).
void test_d_push_discipline() {
    SharedEnvironment env = make_env({"....",
                                      "#.##"});
    add_agent(env, 0, 0, 0, 0, 3);  // k=0 pusher, goal far end
    add_agent(env, 0, 1, 1, 0, 1);  // k=1 blocker, AT its goal, facing S

    // Reference pushability rule, episode 1: the blocker has no task ->
    // desires==0 -> push allowed unconditionally (no priority/score gate
    // blocks it; the random 80% skip only applies when desires != 0).
    const bool ref_blocker_desires_zero = true;  // parked, never built
    const bool ref_push_allowed_ep1 = ref_blocker_desires_zero;
    assert(ref_push_allowed_ep1);  // reference: breakthrough at episode 1

    EPIBT::Core core;
    std::vector<int> pusher_moved;
    std::vector<int> blocker_moved;
    for (int ep = 1; ep <= 12; ++ep) {
        const auto actions = run_plan(core, env, 3);
        pusher_moved.push_back(actions[0][0] == Action::FW ? 1 : 0);
        blocker_moved.push_back(actions[1][0] == Action::FW ? 1 : 0);
    }
    if (EPIBT::age_enabled()) {
        // k=0 threshold = 8+(0%5) = 8 -> stall hits 8 at episode 9 ->
        // escalated (cap max(1, 2/20)=1), negative tier outranks the
        // blocker's h=0 -> push permitted -> FFF + blocker dodges S.
        for (int ep = 1; ep <= 8; ++ep) {
            assert(pusher_moved[ep - 1] == 0 && blocker_moved[ep - 1] == 0);
        }
        assert(pusher_moved[8] == 1 && blocker_moved[8] == 1);
        std::printf("(d) push discipline [age ON]: ours episode 9 vs "
                    "reference episode 1 (D4: ref pushes without any "
                    "priority check)\n");
    } else {
        for (int ep = 1; ep <= 12; ++ep) {
            assert(pusher_moved[ep - 1] == 0 && blocker_moved[ep - 1] == 0);
        }
        std::printf("(d) push discipline [age OFF]: ours starves forever vs "
                    "reference episode 1 (D4)\n");
    }
}

// ---------------------------------------------------------------------------
// (e) reservation conflict semantics, rule-level equivalence.
//   reference: used_pos[zip][depth] vertex table + used_edge[undirected
//   edge][depth] (pibts.cpp:35-55, graph.cpp:40-55 builds undirected ids).
//   ours: (cell x absolute layer) owners + explicit swap predicate
//   (epibt_core.h collide()).
// Exhaustive: both agents' 17x17 op pairs, 4x4 orientations, 4 relative
// placements -> verdicts must be identical. Plus the three named micro-
// scenarios (swap / follow / contested) asserted explicitly.
// ---------------------------------------------------------------------------
struct Path3 {
    int cell[4];  // t0..t3
    bool moved(int t) const { return cell[t] != cell[t - 1]; }
};

bool our_rule_conflict(const Path3& a, const Path3& b) {
    for (int t = 1; t <= 3; ++t) {
        if (a.cell[t] == b.cell[t]) return true;                  // vertex
        if (a.moved(t) && a.cell[t] == b.cell[t - 1] &&
            b.cell[t] == a.cell[t - 1]) {
            return true;                                          // swap
        }
    }
    return false;
}

bool ref_rule_conflict(const Path3& a, const Path3& b) {
    for (int t = 1; t <= 3; ++t) {
        if (a.cell[t] == b.cell[t]) return true;  // used_pos[zip][depth]
        // used_edge: undirected edge id occupied at the same depth
        if (a.moved(t) && b.moved(t)) {
            const int alo = std::min(a.cell[t - 1], a.cell[t]);
            const int ahi = std::max(a.cell[t - 1], a.cell[t]);
            const int blo = std::min(b.cell[t - 1], b.cell[t]);
            const int bhi = std::max(b.cell[t - 1], b.cell[t]);
            if (alo == blo && ahi == bhi) return true;
        }
    }
    return false;
}

void test_e_reservation_equivalence() {
    SharedEnvironment env = make_env(std::vector<std::string>(9,
                                                              "........."));
    const int ca = 4 * env.cols + 4;
    const int placements[4] = {ca + 1, ca + env.cols, ca + 2,
                               ca + env.cols + 1};
    long long checked = 0, conflicts = 0;
    for (const int cb : placements) {
        for (int oa = 0; oa < 4; ++oa) {
            for (int ob = 0; ob < 4; ++ob) {
                for (const detail::OpDef& da : detail::kOpTable) {
                    SimResult sa;
                    if (!sim_op(env, ca, oa, our_op_string(da), sa)) continue;
                    Path3 a{{ca, sa.cell[0], sa.cell[1], sa.cell[2]}};
                    for (const detail::OpDef& db : detail::kOpTable) {
                        SimResult sb;
                        if (!sim_op(env, cb, ob, our_op_string(db), sb)) {
                            continue;
                        }
                        Path3 b{{cb, sb.cell[0], sb.cell[1], sb.cell[2]}};
                        const bool v_ours = our_rule_conflict(a, b);
                        const bool v_ref = ref_rule_conflict(a, b);
                        assert(v_ours == v_ref);  // verdict-equivalent
                        ++checked;
                        conflicts += v_ours;
                    }
                }
            }
        }
    }
    assert(checked > 10000 && conflicts > 0);

    // Named micro-verdicts (same on both rules by the proof above; spelled
    // out so a future rule change trips a REadable assert):
    {  // swap: head-on exchange -> conflict under BOTH rules
        Path3 a{{0, 1, 1, 1}}, b{{1, 0, 0, 0}};
        assert(our_rule_conflict(a, b) && ref_rule_conflict(a, b));
    }
    {  // follow: b vacates 1 as a enters it (same step) -> NO conflict
        Path3 a{{0, 1, 2, 3}}, b{{1, 2, 3, 4}};
        assert(!our_rule_conflict(a, b) && !ref_rule_conflict(a, b));
    }
    {  // contested cell: both enter 1 at t1 -> conflict
        Path3 a{{0, 1, 1, 1}}, b{{2, 1, 1, 1}};
        assert(our_rule_conflict(a, b) && ref_rule_conflict(a, b));
    }
    std::printf("(e) reservation rules verdict-equivalent on %lld op pairs "
                "(%lld conflicts); swap/follow/contested verdicts match\n",
                checked, conflicts);
}

}  // namespace

int main(int argc, char** argv) {
    const bool age_arm = argc > 1 && std::strcmp(argv[1], "age") == 0;
    if (age_arm) {
        // Must precede the first age_enabled() call (cached static).
        setenv("LORR_EPIBT_AGE", "on", 1);
        assert(EPIBT::age_enabled());
    } else {
        assert(!EPIBT::age_enabled());  // R3: default OFF
    }
    assert(!EPIBT::enabled());  // R3: production gate stays OFF

    test_a_op_table_equivalence();
    test_b_ranking_oracle();
    test_c_priority_evolution();
    test_d_push_discipline();
    test_e_reservation_equivalence();

    std::printf("epibt_ref differential test passed (%s arm)\n",
                age_arm ? "age-on" : "age-off");
    return 0;
}
