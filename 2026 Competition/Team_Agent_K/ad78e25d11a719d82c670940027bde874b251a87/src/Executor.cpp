#include "Executor.h"
#include "default_executor.h"
#include "heuristics.h"
#include <cmath>
#include <climits>
#include <algorithm>
#include <vector>
#include <cstdlib>
#include <cstdio>

// Move offsets: orientation 0=East(+1col), 1=South(+row), 2=West(-1col), 3=North(-row)
static int g_mv[4];

// Per-map execution strategy:
//   g_use_default: delegate entirely to DefaultPlanner's executor
//   g_use_greedy:  enable idle-agent greedy movement in Custom TPG
static bool g_use_default;
static bool g_use_greedy;

// 16_execution: MCP-style wait stripping and staging horizon.
//   g_strip_w:      do not stage planner W actions; rely on TPG GO/STOP ordering
//                   instead (the follower advances as soon as the visiting order
//                   allows, rather than executing planned waits literally).
//                   Allowed by the staged-action validation, which compares
//                   prefixes "excluding any wait actions".
//   g_horizon_mult: staging horizon = window_size * g_horizon_mult, so agents
//                   do not run dry (forced STOP) when planning updates are late.
// Local A/B testing can override via env vars EXEC_STRIP_W / EXEC_HORIZON_MULT
// (unset in production, where the defaults below apply).
static bool  g_strip_w      = false;
static int   g_horizon_mult = 1;
static FILE* g_trace        = nullptr;   // EXEC_TRACE=<path>: staging stats log

// 16_execution: delay-aware order switching (switchable-TPG light).
// When the front of tpg[v] is an agent j that is currently delayed, has not
// yet (even partially) entered v, and the blocked agent i is immediately
// second in the queue, swap i ahead of j — but only if a bounded exhaustive
// search proves i does not transitively wait on j elsewhere (otherwise the
// swap could create a waits-for cycle = deadlock). Search truncation is
// treated as "cycle possible" and the swap is refused (conservative).
static bool g_swap = false;              // EXEC_SWAP env override
static long g_swap_done = 0, g_swap_refused = 0;   // trace stats

// 18_execution instrumentation: GO/STOP breakdown per 100 ticks (trace only)
static long g_go_cnt = 0, g_stop_cnt = 0;
static long g_train_stall = 0, g_other_stall = 0, g_dry_stall = 0;

// 18_execution: train release.
//   The strict MCP rule ("enter v only while at the front of tpg[v]") evaluates
//   every agent against the pre-move state, so a single-file queue advances one
//   agent per tick instead of moving in lockstep. Measured cost: train stalls
//   are 48-83% of all STOPs (7-10% of all GO/STOP decisions).
//   The action model explicitly supports this ("linear 'j is leaving, i follows'
//   chains", ActionModel.cpp), resolving the blocker first and testing the
//   follower against the blocker's *decided* motion. So a follower may be
//   released in the same tick its blocker vacates the cell.
//   Released transitively along the queue, O(n) total (each agent once).
static bool g_train = false;              // EXEC_TRAIN env override
// 18_execution: do not truncate staged actions at the first MCP-infeasible
// action (see process_new_plan). EXEC_NOTRUNC env override.
static bool g_notrunc = false;
// 18_execution: enable greedy on fulfill aisles. EXEC_FGREEDY env override.
//   Left OFF. The case for turning it on was that fulfill agents hold no staged
//   action 24.5% of all agent-ticks and fulfill carries 56% of our tasks, so the
//   idle pool is both the largest stall class and on the highest-stakes maps.
//   Measured with the flag working and load-matched ABBA pairs, that mechanism
//   does not appear: dry went 24.9% -> 25.1% (the very metric the change targets
//   moves the wrong way) and tasks -2.1% (-4.2/+2.2/-4.2 over three seeds).
//   The effect size is inside our noise band, so this is not a hard refutation —
//   but there is no evidence FOR it, and fulfill is the surface where 16e cost
//   us -15%. Asymmetric risk with no supporting signal: keep it off.
static bool g_fulfill_greedy = false;
static long g_train_released = 0;

// 18_execution: wall-aware greedy direction.
//   The Manhattan rule used up to 17_execution ignores obstacles, so an idle
//   agent can be turned to face a wall; every later FW is then rejected by the
//   map check, no action is ever staged, and the agent freezes in place —
//   blocking the corridor behind it. That is a structural defect, not bad luck.
//   Descending on the true distance-to-goal over PASSABLE neighbours only makes
//   the failure impossible by construction: the chosen cell is always passable
//   and strictly closer.
//   Thread-safety: called only from process_new_plan(), which runs before the
//   planner thread starts (CompetitionSystem.cpp), so the shared
//   global_heuristictable is not accessed concurrently.
static int greedy_dir(SharedEnvironment* env, int loc, int goal)
{
    int rows = env->rows, cols = env->cols;
    int r = loc / cols, c = loc % cols;

    int cur_h = DefaultPlanner::get_h(env, loc, goal);
    int best_d = -1, best_h = cur_h;

    for (int d = 0; d < 4; d++) {
        int nr = r + (d == 1) - (d == 3);   // 1=South(+row), 3=North(-row)
        int nc = c + (d == 0) - (d == 2);   // 0=East(+col), 2=West(-col)
        if (nr < 0 || nr >= rows || nc < 0 || nc >= cols) continue;
        int nloc = nr * cols + nc;
        if (env->map[nloc] != 0) continue;          // wall: never a candidate
        int h = DefaultPlanner::get_h(env, nloc, goal);
        if (h < best_h) { best_h = h; best_d = d; }
    }
    return best_d;                                   // -1: no strictly better move
}

// Detect room-type map: a regular grid of equal-size square rooms separated by
// wall bands. Looks for rows AND columns where ≥70% of cells are obstacles,
// at equal spacing in both directions (indicating square room dimensions).
static bool detect_room(SharedEnvironment* env)
{
    int rows = env->rows, cols = env->cols;

    // Find positions of "wall band" rows (≥70% obstacles)
    std::vector<int> row_bands, col_bands;
    for (int r = 0; r < rows; r++) {
        int w = 0;
        for (int c = 0; c < cols; c++) w += (env->map[r*cols+c] != 0);
        if (w * 10 >= cols * 7) row_bands.push_back(r);
    }
    // Find positions of "wall band" columns (≥70% obstacles)
    for (int c = 0; c < cols; c++) {
        int w = 0;
        for (int r = 0; r < rows; r++) w += (env->map[r*cols+c] != 0);
        if (w * 10 >= rows * 7) col_bands.push_back(c);
    }

    if ((int)row_bands.size() < 2 || (int)col_bands.size() < 2) return false;

    // Check evenly-spaced bands and return gap; -1 if not evenly spaced
    auto even_gap = [](const std::vector<int>& b) -> int {
        int g = b[1] - b[0];
        if (g < 3) return -1;
        for (int i = 2; i < (int)b.size(); i++)
            if (std::abs(b[i] - b[i-1] - g) > 2) return -1;
        return g;
    };

    int rg = even_gap(row_bands);
    int cg = even_gap(col_bands);

    // Both directions evenly spaced AND similar spacing → equal-size square rooms
    return rg > 0 && cg > 0 && std::abs(rg - cg) <= 3;
}

// Detect fulfill-type (warehouse) map: multiple parallel corridors of equal length.
// For each column (and row), computes the longest continuous passable run.
// If ≥5 columns share the same max-run length (≥50% of map height),
// multiple equal-aspect aisles exist → warehouse map.
static bool detect_fulfill(SharedEnvironment* env)
{
    int rows = env->rows, cols = env->cols;

    // Real fulfillment maps have at least one dimension ≥ 100 (e.g. 140×500).
    // Small maps like random-64-64-10 (64×64) must not be misclassified.
    if (std::min(rows, cols) < 100) return false;

    // Returns the frequency of the most common run-length among values in `runs`
    auto mode_freq = [](std::vector<int>& runs) -> int {
        if (runs.empty()) return 0;
        std::sort(runs.begin(), runs.end());
        int best = 1, cur = 1;
        for (int i = 1; i < (int)runs.size(); i++) {
            cur = (runs[i] == runs[i-1]) ? cur + 1 : 1;
            best = std::max(best, cur);
        }
        return best;
    };

    // Scan columns: max passable run per column (threshold: ≥50% of height)
    {
        int thr = rows / 2;
        std::vector<int> runs;
        for (int c = 0; c < cols; c++) {
            int mx = 0, cur = 0;
            for (int r = 0; r < rows; r++) {
                if (env->map[r*cols+c] == 0) mx = std::max(mx, ++cur);
                else cur = 0;
            }
            if (mx >= thr) runs.push_back(mx);
        }
        if (mode_freq(runs) >= 5) return true;
    }

    // Scan rows: max passable run per row (threshold: ≥50% of width)
    {
        int thr = cols / 2;
        std::vector<int> runs;
        for (int r = 0; r < rows; r++) {
            int mx = 0, cur = 0;
            for (int c = 0; c < cols; c++) {
                if (env->map[r*cols+c] == 0) mx = std::max(mx, ++cur);
                else cur = 0;
            }
            if (mx >= thr) runs.push_back(mx);
        }
        if (mode_freq(runs) >= 5) return true;
    }

    return false;
}

void Executor::initialize(int preprocess_time_limit)
{
    DefaultPlanner::execute_initialize(preprocess_time_limit, env);

    int rows      = env->rows;
    int cols      = env->cols;
    int msz_total = rows * cols;

    // Map-policy overrides must be read BEFORE the map-type branch consumes them.
    if (const char* s = std::getenv("EXEC_FGREEDY"))
        g_fulfill_greedy = (std::atoi(s) != 0);

    g_use_default = false;
    g_use_greedy  = true;

    if (msz_total == 1800 * 1912) {
        // iron (1800x1912=3,441,600): DefaultExecutor wins (2e:15243 > 10e:15219)
        g_use_default = true;

    } else if (msz_total == 256 * 256 || msz_total == 1491 * 656) {
        // bos (256x256=65,536) and orz (1491x656=978,096):
        // Custom TPG + greedy — same as 12_execution
        g_use_greedy = true;

    } else if (detect_room(env)) {
        // room: regular grid of equal-size square rooms (detected structurally)
        // Best Executor-only result: 12e room-A=315, room-B=452
        g_use_greedy = true;

    } else if (detect_fulfill(env)) {
        // fulfill: multiple parallel equal-length corridors (warehouse aisles).
        //
        // 18_execution re-enables greedy here. It was disabled in 13_execution on
        // single production samples (10e fill-B=23681 > 11e=23130 > 12e=21572) —
        // differences of 2-7% on an instance we have since measured to swing 14%
        // run-to-run on byte-identical code, so that evidence does not meet the
        // standard we now apply.
        // The positive case is mechanical and large: instrumentation shows fulfill
        // agents hold no staged action 24.5% of all agent-ticks (the single
        // biggest stall class), and fulfill carries 56% of our total tasks. Greedy
        // exists precisely to give those idle agents a step toward their goal,
        // which both advances the task and clears the aisle they are standing in.
        // Combined with wall-aware greedy_dir() above, the old failure mode
        // (agent turned into a wall, freezes, blocks the aisle) cannot occur.
        g_use_greedy = g_fulfill_greedy;

    }
    // maze (32x32), random (64x64), unknown maps: Custom TPG + greedy (default)

    // Per-map gate for MCP wait-stripping + delay-aware swap (17_execution).
    // These two mechanisms help on OPEN maps (room to maneuver / overtake) but
    // hurt on tight corridors (maze) and dense warehouse aisles (fulfill),
    // where pushing agents forward only adds contention — the same openness
    // principle that already governs greedy. We enable them only when the map
    // is open, measured by mean traversable-neighbour degree.
    //   Local N=5 CRN tuning (paired vs 14e baseline):
    //     random(deg 3.54) both +1.2% (5/5, p~0.03) | bos(3.80) +0.8% (4/5)
    //     room(3.73) +0.4% (3/5, neutral)           | orz(3.83) tested separately
    //     maze(deg 2.93) both -3.1% (harmful)        | fulfill(2.47) prod. regress
    // Threshold 3.2 cleanly separates the ON set (random/room/bos/orz) from the
    // OFF set (maze/fulfill). iron uses DefaultExecutor and is unaffected.
    if (!g_use_default) {
        long deg_sum = 0, free_cnt = 0;
        for (int r = 0; r < rows; r++) {
            for (int c = 0; c < cols; c++) {
                if (env->map[r*cols+c] != 0) continue;
                free_cnt++;
                if (c+1 < cols && env->map[r*cols+c+1] == 0) deg_sum++;
                if (c   > 0   && env->map[r*cols+c-1] == 0) deg_sum++;
                if (r+1 < rows && env->map[(r+1)*cols+c] == 0) deg_sum++;
                if (r   > 0   && env->map[(r-1)*cols+c] == 0) deg_sum++;
            }
        }
        double avg_deg = free_cnt ? (double)deg_sum / free_cnt : 0.0;
        bool open_map = avg_deg >= 3.2;
        // fulfill is dense-aisle: force OFF even if a variant reads as open
        if (open_map && !detect_fulfill(env)) {
            g_strip_w = true;
            g_swap    = true;
        }
    }

    // Local A/B overrides (env vars are unset in production)
    if (const char* s = std::getenv("EXEC_STRIP_W"))
        g_strip_w = (std::atoi(s) != 0);
    if (const char* s = std::getenv("EXEC_SWAP"))
        g_swap = (std::atoi(s) != 0);
    if (const char* s = std::getenv("EXEC_TRAIN"))
        g_train = (std::atoi(s) != 0);
    if (const char* s = std::getenv("EXEC_NOTRUNC"))
        g_notrunc = (std::atoi(s) != 0);
    if (const char* s = std::getenv("EXEC_HORIZON_MULT")) {
        int m = std::atoi(s);
        if (m >= 1 && m <= 16) g_horizon_mult = m;
    }
    if (const char* s = std::getenv("EXEC_TRACE")) {
        g_trace = std::fopen(s, "a");
        if (g_trace)
            std::fprintf(g_trace,
                "init map=%dx%d agents=%d default=%d greedy=%d strip_w=%d hmult=%d swap=%d\n",
                rows, cols, env->num_of_agents,
                (int)g_use_default, (int)g_use_greedy,
                (int)g_strip_w, g_horizon_mult, (int)g_swap);
    }

    if (g_use_default) return;

    g_mv[0] =  1;
    g_mv[1] =  cols;
    g_mv[2] = -1;
    g_mv[3] = -cols;

    window_size = (int)env->min_planner_communication_time
                / (env->action_time * env->max_counter) + 1;

    int n   = env->num_of_agents;
    int msz = msz_total;

    previous_locations.assign(n, -1);
    predicted_states.clear();
    tpg.assign(msz, {});
}

vector<State> Executor::process_new_plan(int sync_time_limit,
                                          Plan& plan_struct,
                                          vector<vector<Action>>& staged_actions)
{
    if (g_use_default)
        return DefaultPlanner::execute_process_new_plan(
            sync_time_limit, plan_struct, staged_actions, env);

    int n   = env->num_of_agents;
    int msz = (int)tpg.size();

    if ((int)predicted_states.size() != n) {
        predicted_states = env->system_states;
        for (int i = 0; i < n; i++) {
            int loc = env->system_states[i].location;
            if (loc >= 0 && loc < msz)
                tpg[loc].push_back(i);
            previous_locations[i] = loc;
        }
    }

    for (int i = 0; i < n; i++)
        previous_locations[i] = env->system_states[i].location;

    const auto& plan = plan_struct.actions;
    int pn       = (int)plan.size();
    int plan_len = (pn > 0) ? (int)plan[0].size() : 0;

    auto cst = predicted_states;

    int horizon = window_size * g_horizon_mult;
    long n_w = 0, n_staged = 0;   // staging stats (trace only)

    // Stage actions and register FW tpg reservations.
    // W actions are not staged when g_strip_w: the TPG visiting order (which is
    // registered here in plan-time order regardless) already delays followers
    // via GO/STOP, so literal waits only slow agents down when the blocker
    // clears earlier than planned.
    for (int t = 0; t < plan_len && t < horizon; t++) {
        for (int i = 0; i < n && i < pn; i++) {
            if (t >= (int)plan[i].size()) continue;
            Action a   = plan[i][t];
            int    loc = cst[i].location;
            int    ori = cst[i].orientation;
            int    nloc = loc, nori = ori;

            if (a == Action::FW) {
                nloc = loc + g_mv[ori];
                if (nloc >= 0 && nloc < msz)
                    tpg[nloc].push_back(i);
                staged_actions[i].push_back(a);
                n_staged++;
            } else if (a == Action::CR) {
                nori = (ori + 1) % 4;
                staged_actions[i].push_back(a);
                n_staged++;
            } else if (a == Action::CCR) {
                nori = (ori + 3) % 4;
                staged_actions[i].push_back(a);
                n_staged++;
            } else if (a == Action::W) {
                n_w++;
                if (!g_strip_w) {
                    staged_actions[i].push_back(a);
                    n_staged++;
                }
            }

            cst[i].location    = nloc;
            cst[i].orientation = nori;
            cst[i].timestep++;
        }
    }

    // Greedy: idle agents (no staged actions, has a goal) attempt one step toward
    // goal using actual positions. MCP simulation verifies feasibility.
    // Disabled for fulfill maps where extra TPG reservations block planned agents.
    if (g_use_greedy) {
        int ng = (int)env->goal_locations.size();   // may lag behind n early on
        for (int i = 0; i < n && i < ng; i++) {
            if (!staged_actions[i].empty()) continue;
            if (env->goal_locations[i].empty()) continue;
            int goal = env->goal_locations[i][0].first;
            int loc  = env->system_states[i].location;
            if (loc < 0 || loc == goal) continue;
            int ori  = env->system_states[i].orientation;
            int want = greedy_dir(env, loc, goal);
            if (want < 0) continue;      // no strictly-improving passable move
            if (ori == want) {
                // greedy_dir guarantees the target cell is in-bounds and passable
                int nloc = loc + g_mv[want];
                tpg[nloc].push_back(i);
                staged_actions[i].push_back(Action::FW);
            } else {
                int diff = (want - ori + 4) % 4;
                staged_actions[i].push_back(diff == 1 ? Action::CR : Action::CCR);
            }
        }
    }

    // MCP simulation to find the feasible prefix
    vector<list<int>> tmp(msz);
    vector<int> idx(n, 0);
    cst = env->system_states;

    for (int t = 0; t < horizon; t++) {
        auto pre = cst;

        for (int i = 0; i < n; i++) {
            if (idx[i] >= (int)staged_actions[i].size()) {
                cst[i].timestep++;
                continue;
            }
            Action a   = staged_actions[i][idx[i]];
            int    loc = cst[i].location;
            int    ori = cst[i].orientation;
            int    nloc = loc, nori = ori;

            if (a == Action::FW) {
                nloc = loc + g_mv[ori];
                if (nloc >= 0 && nloc < msz &&
                    (tpg[nloc].empty() || tpg[nloc].front() == i)) {
                    idx[i]++;
                } else {
                    nloc = loc;
                }
            } else {
                if (a == Action::CR)       nori = (ori + 1) % 4;
                else if (a == Action::CCR) nori = (ori + 3) % 4;
                idx[i]++;
            }
            cst[i].location    = nloc;
            cst[i].orientation = nori;
        }

        for (int i = 0; i < n; i++) {
            if (t == 0)
                tmp[pre[i].location].push_back(i);
            if (pre[i].location != cst[i].location) {
                int pl = pre[i].location;
                if (pl >= 0 && !tpg[pl].empty() && tpg[pl].front() == i)
                    tpg[pl].pop_front();
                tmp[cst[i].location].push_back(i);
            }
        }
    }

    // 18_execution: keep the whole staged plan instead of cutting it at the
    // first action the MCP feasibility pass could not clear.
    //   Truncating leaves a blocked agent with an EMPTY queue until the next
    //   planning call, and an empty queue is an unconditional STOP. Measured:
    //   such "dry" stalls are 21-28% of all GO/STOP decisions — by far the
    //   largest single stall cause (train stalls are only ~5%).
    //   Keeping the actions is legal: staged only has to stay a prefix of
    //   (previous staged + new plan) modulo waits, and a longer prefix still
    //   satisfies that. Per-tick GO/STOP already enforces feasibility, so the
    //   MCP pass is only needed to derive predicted states.
    //   With no truncation the predicted state must be the state after the
    //   FULL staged queue (as the default executor does), so it is rolled
    //   forward kinematically below.
    long n_kept = 0;
    for (int i = 0; i < n; i++) {
        if (!g_notrunc && idx[i] < (int)staged_actions[i].size())
            staged_actions[i].resize(idx[i]);
        n_kept += (long)staged_actions[i].size();
    }

    if (g_notrunc) {
        // Roll each agent forward over the actions the MCP pass did not consume,
        // so predicted_states matches the end of the (untruncated) staged queue.
        for (int i = 0; i < n; i++) {
            int loc = cst[i].location, ori = cst[i].orientation;
            for (size_t k = (size_t)idx[i]; k < staged_actions[i].size(); k++) {
                Action a = staged_actions[i][k];
                if (a == Action::FW) {
                    int nl = loc + g_mv[ori];
                    if (nl < 0 || nl >= msz) break;
                    loc = nl;
                } else if (a == Action::CR)  ori = (ori + 1) % 4;
                else if (a == Action::CCR)   ori = (ori + 3) % 4;
                cst[i].timestep++;
            }
            cst[i].location = loc;
            cst[i].orientation = ori;
        }
    }

    if (g_trace) {
        std::fprintf(g_trace,
            "plan tick=%d plan_len=%d horizon=%d staged=%ld kept=%ld w_in_plan=%ld swaps=%ld refused=%ld\n",
            env->system_timestep, plan_len, horizon, n_staged, n_kept, n_w,
            g_swap_done, g_swap_refused);
        std::fflush(g_trace);
    }

    predicted_states = cst;
    tpg = std::move(tmp);
    return predicted_states;
}

// Bounded exhaustive check: does agent `start` transitively wait on `target`
// through the current waits-for structure (queue predecessors at each pending
// FW cell of the frontier agents)?  Returns true when a path is found OR when
// any search cap is hit (incomplete search => conservatively assume a cycle).
static bool waits_on(SharedEnvironment* env,
                     const vector<list<int>>& tpg, int msz,
                     int start, int target, int swap_cell, long& op_budget)
{
    static std::vector<int> stack;
    static std::vector<char> seen;           // per-agent visited flags
    static std::vector<int> touched;
    if ((int)seen.size() < env->num_of_agents)
        seen.assign(env->num_of_agents, 0);
    stack.clear(); touched.clear();
    stack.push_back(start); seen[start] = 1; touched.push_back(start);

    bool found = false, complete = true;
    int nodes = 0;
    while (!stack.empty() && !found) {
        if (++nodes > 64 || op_budget <= 0) { complete = false; break; }
        int a = stack.back(); stack.pop_back();
        int loc = env->system_states[a].location;
        int ori = env->system_states[a].orientation;
        int steps = 0;
        bool skipped_swap_cell = false;
        for (Action act : env->staged_actions[a]) {
            if (++steps > 8) { complete = false; break; }
            if (act == Action::CR)  { ori = (ori + 1) % 4; continue; }
            if (act == Action::CCR) { ori = (ori + 3) % 4; continue; }
            if (act != Action::FW) continue;
            int t = loc + g_mv[ori];
            if (t < 0 || t >= msz) break;
            if (a == start && t == swap_cell) {
                // The edge being swapped away (start waits on target at
                // swap_cell) must not count; post-swap, start is at the
                // front there. A revisit of swap_cell cannot be modelled
                // cheaply => refuse conservatively.
                if (skipped_swap_cell) { complete = false; break; }
                skipped_swap_cell = true;
                loc = t;
                continue;
            }
            // every queue entry ahead of `a` at cell t blocks a
            int scan = 0;
            for (int b : tpg[t]) {
                op_budget--;
                if (b == a) break;
                if (++scan > 16 || op_budget <= 0) { complete = false; break; }
                if (b == target) { found = true; break; }
                if (!seen[b]) { seen[b] = 1; touched.push_back(b); stack.push_back(b); }
            }
            if (found || !complete) break;
            loc = t;
        }
        if (!complete) break;
    }
    for (int a : touched) seen[a] = 0;
    return found || !complete;
}

void Executor::next_command(int exec_time_limit,
                             std::vector<ExecutionCommand>& agent_command)
{
    if (g_use_default) {
        DefaultPlanner::execute_next_command(exec_time_limit, agent_command, env);
        return;
    }

    int n   = env->num_of_agents;
    int msz = (int)tpg.size();

    // Sync tpg with actual agent movements since last tick
    for (int i = 0; i < n; i++) {
        int prev = previous_locations[i];
        int curr = env->system_states[i].location;
        if (prev != curr && prev >= 0 &&
            !tpg[prev].empty() && tpg[prev].front() == i) {
            tpg[prev].pop_front();
            previous_locations[i] = curr;
        }
    }

    // Partial-occupancy guard for swaps: cells that some agent currently
    // occupies partially (mid-FW, counter>0) — source and destination both.
    // Swapping an agent into such a cell can cause a swept-overlap conflict
    // ("Agent waits instead of F"), because the queue order may disagree with
    // physical arrival order when real delays diverge from the staging sim.
    static std::vector<int> partial_stamp;
    static int tick_serial = 0;
    if (g_swap) {
        if ((int)partial_stamp.size() < msz) partial_stamp.assign(msz, -1);
        tick_serial++;
        for (int a = 0; a < n; a++) {
            const State& sa = env->system_states[a];
            if (sa.current_action == Action::FW && sa.counter.count > 0) {
                int src = sa.location;
                if (src >= 0 && src < msz) partial_stamp[src] = tick_serial;
                if (sa.orientation >= 0) {
                    int dst = src + g_mv[sa.orientation];
                    if (dst >= 0 && dst < msz) partial_stamp[dst] = tick_serial;
                }
            }
        }
    }

    // MCP: GO/STOP based on tpg ordering
    long op_budget = 20000;   // per-tick cap for all swap cycle-checks combined
    for (int i = 0; i < n; i++) {
        if (env->staged_actions[i].empty()) {
            agent_command[i] = ExecutionCommand::STOP;
            if (g_trace) { g_stop_cnt++; g_dry_stall++; }
            continue;
        }
        Action a = env->staged_actions[i].front();
        if (a != Action::FW) {
            agent_command[i] = ExecutionCommand::GO;
            continue;
        }
        int loc  = env->system_states[i].location;
        int ori  = env->system_states[i].orientation;
        int nloc = loc + g_mv[ori];
        bool go = (nloc >= 0 && nloc < msz &&
                   (tpg[nloc].empty() || tpg[nloc].front() == i));

        // Delay-aware order switch: overtake a delayed front agent when
        // provably cycle-free (see waits_on above).
        if (!go && g_swap && op_budget > 0 && nloc >= 0 && nloc < msz &&
            env->system_states[i].counter.count == 0 &&
            partial_stamp[nloc] != tick_serial) {
            auto& q = tpg[nloc];
            if (q.size() >= 2) {
                auto it = q.begin();
                int j = *it;
                ++it;
                if (*it == i && j != i) {
                    const State& sj = env->system_states[j];
                    bool j_partially_in =
                        sj.current_action == Action::FW && sj.counter.count > 0 &&
                        sj.location + g_mv[sj.orientation] == nloc;
                    // The delay flag can be stale: j (processed earlier this
                    // tick, j < i) may already have been issued GO and will
                    // move this very tick — swapping then sends two agents
                    // into the same cell in one tick (observed deadlock).
                    bool j_already_go =
                        (j < i && agent_command[j] == ExecutionCommand::GO);
                    if (sj.delay.inDelay && sj.location != nloc &&
                        !j_partially_in && !j_already_go) {
                        if (!waits_on(env, tpg, msz, i, j, nloc, op_budget)) {
                            q.pop_front();                 // [i, rest...]
                            auto pos = q.begin(); ++pos;
                            q.insert(pos, j);              // [i, j, rest...]
                            go = true;
                            g_swap_done++;
                            if (g_trace) {
                                std::fprintf(g_trace,
                                    "swap tick=%d i=%d j=%d cell=%d\n",
                                    env->system_timestep, i, j, nloc);
                                std::fflush(g_trace);
                            }
                        } else {
                            g_swap_refused++;
                        }
                    }
                }
            }
        }

        // Instrumentation (EXEC_TRACE only): how many agents are stopped purely
        // because the cell ahead is held by an agent that is itself vacating it
        // this very tick?  Those are "train" stalls — a queue moving in single
        // file advances one agent per tick instead of all of them, which would
        // depress throughput uniformly across every map.
        if (g_trace && !go && nloc >= 0 && nloc < msz && !tpg[nloc].empty()) {
            int j = tpg[nloc].front();
            if (j != i) {
                const State& sj = env->system_states[j];
                bool j_leaving_fw =
                    !env->staged_actions[j].empty() &&
                    env->staged_actions[j].front() == Action::FW &&
                    sj.location == nloc && !sj.delay.inDelay;
                if (j_leaving_fw) g_train_stall++;
                else             g_other_stall++;
            }
        }

        agent_command[i] = go ? ExecutionCommand::GO : ExecutionCommand::STOP;
        if (g_trace) { if (go) g_go_cnt++; else g_stop_cnt++; }
    }

    // Train release: walk each moving agent's followers down the tpg queue and
    // let them advance in lockstep. Only a follower that is (a) immediately
    // behind the mover in that cell's queue, (b) itself requesting FW into that
    // exact cell, and (c) not delayed, is released — so the released motion is
    // always the "j leaves / i follows" shape the action model resolves.
    if (g_train) {
        static std::vector<int> queue_;
        queue_.clear();
        for (int i = 0; i < n; i++)
            if (agent_command[i] == ExecutionCommand::GO) queue_.push_back(i);

        for (size_t qi = 0; qi < queue_.size(); qi++) {
            int j = queue_[qi];
            // j must actually be vacating its current cell by a FW this tick
            const State& sj = env->system_states[j];
            if (env->staged_actions[j].empty() ||
                env->staged_actions[j].front() != Action::FW ||
                sj.delay.inDelay) continue;
            int v = sj.location;
            if (v < 0 || v >= msz || tpg[v].empty() || tpg[v].front() != j) continue;

            auto it = tpg[v].begin(); ++it;          // successor in visiting order
            if (it == tpg[v].end()) continue;
            int i = *it;
            if (i == j || agent_command[i] == ExecutionCommand::GO) continue;

            const State& si = env->system_states[i];
            if (si.delay.inDelay) continue;
            if (env->staged_actions[i].empty() ||
                env->staged_actions[i].front() != Action::FW) continue;
            if (si.orientation < 0) continue;
            if (si.location + g_mv[si.orientation] != v) continue;   // must target v

            agent_command[i] = ExecutionCommand::GO;
            g_train_released++;
            queue_.push_back(i);                      // i may release its own follower
        }
    }

    if (g_trace && (env->system_timestep % 100) == 0) {
        std::fprintf(g_trace,
            "cmd tick=%d go=%ld stop=%ld train_stall=%ld other_stall=%ld dry=%ld released=%ld\n",
            env->system_timestep, g_go_cnt, g_stop_cnt,
            g_train_stall, g_other_stall, g_dry_stall, g_train_released);
        std::fflush(g_trace);
        g_go_cnt = g_stop_cnt = g_train_stall = g_other_stall = g_dry_stall = g_train_released = 0;
    }
}
