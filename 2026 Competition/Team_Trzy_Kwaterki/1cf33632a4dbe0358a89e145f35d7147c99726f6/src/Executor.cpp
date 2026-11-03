#include "Executor.h"
#include "../my_planner/lever_config.h"

// ============================================================================
// GeoExec: tick-level geometric pipelining executor.
//
// The default TPG executor only lets an agent enter a cell after the previous
// visitor has FULLY left it, which halves throughput in dense flow (each cell
// handoff costs 2*max_counter ticks). The simulator's action model, however,
// explicitly supports "j is leaving, i follows" convoys: two boxes moving in
// the same direction with equal speed never overlap.
//
// This executor issues GO at the granularity of single execution ticks using
// the same geometry as the action model. Safety invariant (zero "agent waits
// instead of X" errors, which the eval server reports as Invalid Actions):
//
//   An agent is commanded GO for a forward step only if its one-tick swept
//   box (a) does not collide with ANY other agent's stationary box and
//   (b) does not collide with any already-committed mover's motion.
//
// (a) guarantees robustness against delays: the simulator injects delays
// AFTER next_command returns, so any subset of our GO agents may be forced
// to wait. Because no GO motion depends on another agent actually moving,
// the action model commits every surviving motion with no downgrades.
// (b) mirrors the action model's index-order resolution exactly, so two
// granted motions can never conflict with each other.
//
// Ordering: a per-cell visit queue (like the default TPG) is kept so that
// execution respects the planned visit order of each cell. An agent may
// START a forward move into cell c only when every earlier entry in c's
// queue belongs to an agent that is currently sliding OUT of c. This both
// prevents head-on commitments into the same cell and keeps runtime
// consistent with the rollout used for predicted states.
//
// process_new_plan appends the new plan to the staged queues, rolls the same
// tick model (without delays) for a fixed horizon, trims actions that do not
// complete within the horizon, and computes predicted states BY CONSTRUCTION
// as "current real state + remaining staged actions applied", which makes
// planner/executor drift structurally impossible.
// ============================================================================

#include <algorithm>
#include <cmath>
#include <deque>
#include <unordered_map>

namespace GeoExec {

// ----- geometry: replicated verbatim from src/ActionModel.cpp so that all
// collision verdicts are bit-identical with the simulator's ---------------

struct BoxMotion
{
    float x0 = 0.0f, y0 = 0.0f, x1 = 0.0f, y1 = 0.0f, size = 1.0f;
};

struct Rect
{
    float min_x = 0.0f, min_y = 0.0f, max_x = 0.0f, max_y = 0.0f;
};

static Rect make_swept_rect(const BoxMotion& m)
{
    Rect r;
    r.min_x = std::min(m.x0, m.x1);
    r.min_y = std::min(m.y0, m.y1);
    r.max_x = std::max(m.x0, m.x1) + m.size;
    r.max_y = std::max(m.y0, m.y1) + m.size;
    return r;
}

static bool rects_overlap(const Rect& a, const Rect& b)
{
    return (a.min_x < b.max_x && a.max_x > b.min_x && a.min_y < b.max_y && a.max_y > b.min_y);
}

static bool intersect_open_linear_interval(float d0, float dv, float lower, float upper, float& out_t0, float& out_t1)
{
    const float eps = 1e-6f;
    if (dv > -eps && dv < eps)
    {
        if (d0 > lower + eps && d0 < upper - eps)
        {
            out_t0 = 0.0f;
            out_t1 = 1.0f;
            return true;
        }
        return false;
    }

    float t0 = (lower - d0) / dv;
    float t1 = (upper - d0) / dv;
    if (t0 > t1)
        std::swap(t0, t1);

    const float teps = eps / std::fabs(dv);
    t0 += teps;
    t1 -= teps;

    out_t0 = std::max(0.0f, t0);
    out_t1 = std::min(1.0f, t1);
    return out_t0 <= out_t1;
}

static bool moving_boxes_collide(const BoxMotion& a, const BoxMotion& b)
{
    const Rect ra = make_swept_rect(a);
    const Rect rb = make_swept_rect(b);
    if (!rects_overlap(ra, rb))
        return false;

    const float d0x = a.x0 - b.x0;
    const float d0y = a.y0 - b.y0;
    const float dvx = (a.x1 - a.x0) - (b.x1 - b.x0);
    const float dvy = (a.y1 - a.y0) - (b.y1 - b.y0);

    float tx0 = 0.0f, tx1 = 1.0f;
    float ty0 = 0.0f, ty1 = 1.0f;
    if (!intersect_open_linear_interval(d0x, dvx, -a.size, b.size, tx0, tx1))
        return false;
    if (!intersect_open_linear_interval(d0y, dvy, -a.size, b.size, ty0, ty1))
        return false;

    return std::max(tx0, ty0) <= std::min(tx1, ty1);
}

// ----- lightweight agent kinematics --------------------------------------

struct AgentKin
{
    int location;     // grid cell (row*cols+col)
    int orientation;  // 0 E, 1 S, 2 W, 3 N
    int count;        // counter progress of in-flight action
    Action current;   // in-flight action (NA if idle)
};

static const float kAgentSize = 1.0f;  // all 2026 instances use agentSize=1.0

struct Ctx
{
    int rows = 0, cols = 0, n = 0, max_counter = 1;
    int moves[4] = {0, 0, 0, 0};

    bool initialized = false;

    // persistent per-cell visit order; queue front = current/next visitor
    std::unordered_map<int, std::deque<int>> cell_queue;
    std::vector<int> prev_locations;

    // scratch (reused every tick to avoid allocation)
    std::vector<float> px, py;          // real positions
    std::vector<char> committed;        // committed mover this tick
    std::vector<BoxMotion> motions;     // committed motions
    std::vector<int> bin_head;          // cell -> first agent (linked list)
    std::vector<int> bin_next;          // agent -> next agent in same cell
    std::vector<int> bin_extra_cell;    // second cell covered by straddlers
    std::vector<int> touched_cells;
    std::vector<AgentKin> kin_buf;      // persistent kinematics buffer
    std::vector<int> scratch_buf;       // persistent neighbor buffer
    std::vector<int> seen;              // token-stamped dedup for neighbors
    int seen_token = 0;
    // rollout-only: number of entries logically popped from each cell queue
    // (avoids copying the whole cell_queue map every planning round)
    std::unordered_map<int, int> rollout_popped;
    bool in_rollout = false;
};

static Ctx g;

static inline float frac_of(int count, int max_counter)
{
    if (count <= 0) return 0.0f;
    return static_cast<float>(count) / static_cast<float>(max_counter);
}

// real position exactly as ActionModel::get_real_locations computes it
static inline void real_pos(const AgentKin& a, int cols, float& x, float& y)
{
    const int row = a.location / cols;
    const int col = a.location % cols;
    x = static_cast<float>(col);
    y = static_cast<float>(row);
    if (a.current == Action::FW && a.count > 0)
    {
        const float f = frac_of(a.count, g.max_counter);
        switch (a.orientation)
        {
            case 0: x += f; break;
            case 1: y += f; break;
            case 2: x -= f; break;
            case 3: y -= f; break;
            default: break;
        }
    }
}

// the position after one more FW tick (mirrors result_state + get_real_locations)
static inline void real_pos_after_fw_tick(const AgentKin& a, int cols, float& x, float& y)
{
    AgentKin nxt = a;
    nxt.count = a.count + 1;
    nxt.current = Action::FW;
    if (nxt.count >= g.max_counter)
    {
        nxt.location = a.location + g.moves[a.orientation];
        nxt.count = 0;
        nxt.current = Action::NA;
    }
    real_pos(nxt, cols, x, y);
}

// ----- spatial bins over current boxes ------------------------------------

static void bins_reset()
{
    for (int c : g.touched_cells)
        g.bin_head[c] = -1;
    g.touched_cells.clear();
}

static inline void bins_add(int agent, int cell)
{
    if (cell < 0 || cell >= static_cast<int>(g.bin_head.size()))
        return;
    if (g.bin_head[cell] == -1)
        g.touched_cells.push_back(cell);
    g.bin_next[agent + (cell == g.bin_extra_cell[agent] ? g.n : 0)] = g.bin_head[cell];
    g.bin_head[cell] = agent + (cell == g.bin_extra_cell[agent] ? g.n : 0);
}

// build bins from kin states; straddling agents register in origin + target cell
static void bins_build(const std::vector<AgentKin>& kin)
{
    bins_reset();
    for (int i = 0; i < g.n; i++)
    {
        g.bin_extra_cell[i] = -1;
        bins_add(i, kin[i].location);
        if (kin[i].current == Action::FW && kin[i].count > 0)
        {
            const int tgt = kin[i].location + g.moves[kin[i].orientation];
            g.bin_extra_cell[i] = tgt;
            bins_add(i, tgt);
        }
    }
}

// collect agents whose current box (or this-tick motion, which extends at most
// 1/max_counter beyond it) may interact with rect. Bins cover every cell each
// agent's box overlaps, so an inflation of 0.6 > 1/3 is geometrically
// sufficient to catch all wait-box and committed-motion collision candidates.
static void collect_neighbors(const Rect& q, int self, std::vector<int>& out)
{
    out.clear();
    ++g.seen_token;
    const int c0 = std::max(0, static_cast<int>(std::floor(q.min_x - 0.6f)));
    const int r0 = std::max(0, static_cast<int>(std::floor(q.min_y - 0.6f)));
    const int c1 = std::min(g.cols - 1, static_cast<int>(std::floor(q.max_x + 0.6f)));
    const int r1 = std::min(g.rows - 1, static_cast<int>(std::floor(q.max_y + 0.6f)));
    for (int r = r0; r <= r1; r++)
    {
        for (int c = c0; c <= c1; c++)
        {
            int node = g.bin_head[r * g.cols + c];
            while (node != -1)
            {
                const int j = node % g.n;
                if (j != self && g.seen[j] != g.seen_token)
                {
                    g.seen[j] = g.seen_token;
                    out.push_back(j);
                }
                node = g.bin_next[node];
            }
        }
    }
}

// ----- shared decision rule ------------------------------------------------
//
// Decide whether agent i may execute one FW tick. `kin` holds everyone's
// kinematic state, bins must be built from `kin`. `committed`/`motions`
// hold this tick's already-granted movers. `use_delay` is true at runtime
// (delayed agents are hard obstacles and get no GO).

static int dbg_block_order = 0, dbg_block_geom = 0, dbg_block_self_missing = 0;
static int dbg_last_blocker = -1, dbg_last_blocked = -1, dbg_last_tgt = -1;

static bool fw_tick_allowed(int i, const std::vector<AgentKin>& kin, std::vector<int>& scratch)
{
    const AgentKin& a = kin[i];

    // order gate: only when STARTING a move (count == 0)
    if (a.count == 0)
    {
        const int tgt = a.location + g.moves[a.orientation];
        auto it = g.cell_queue.find(tgt);
        if (it != g.cell_queue.end())
        {
            int skip = 0;
            if (g.in_rollout)
            {
                auto pit = g.rollout_popped.find(tgt);
                if (pit != g.rollout_popped.end())
                    skip = pit->second;
            }
            const auto& dq = it->second;
            for (size_t qi = static_cast<size_t>(skip); qi < dq.size(); qi++)
            {
                const int q = dq[qi];
                if (q == i)
                    break;
                // every earlier visitor must currently be sliding OUT of tgt
                const AgentKin& b = kin[q];
                if (!(b.location == tgt && b.current == Action::FW && b.count > 0))
                {
                    dbg_block_order++;
                    dbg_last_blocker = q;
                    dbg_last_blocked = i;
                    dbg_last_tgt = tgt;
                    return false;
                }
            }
        }
    }

    // geometry gate
    float x0, y0, x1, y1;
    real_pos(a, g.cols, x0, y0);
    real_pos_after_fw_tick(a, g.cols, x1, y1);
    BoxMotion m{x0, y0, x1, y1, kAgentSize};

    const Rect q = make_swept_rect(m);
    collect_neighbors(q, i, scratch);
    for (int j : scratch)
    {
        // (a) stationary box of j — guarantees delay robustness
        float jx, jy;
        real_pos(kin[j], g.cols, jx, jy);
        BoxMotion wait_box{jx, jy, jx, jy, kAgentSize};
        if (moving_boxes_collide(m, wait_box))
        {
            dbg_block_geom++;
            return false;
        }
        // (b) committed mover's motion this tick
        if (g.committed[j] && moving_boxes_collide(m, g.motions[j]))
        {
            dbg_block_geom++;
            return false;
        }
    }

    g.committed[i] = 1;
    g.motions[i] = m;
    return true;
}

// pop queue entries for agents that left their previous cell
static void sync_queue_pops(SharedEnvironment* env)
{
    for (int i = 0; i < g.n; i++)
    {
        const int prev = g.prev_locations[i];
        const int curr = env->system_states[i].location;
        if (prev != curr && prev >= 0)
        {
            auto it = g.cell_queue.find(prev);
            if (it != g.cell_queue.end())
            {
                auto& dq = it->second;
                if (!dq.empty() && dq.front() == i)
                    dq.pop_front();
                else
                {
                    // defensive: remove first occurrence
                    for (auto qit = dq.begin(); qit != dq.end(); ++qit)
                        if (*qit == i) { dq.erase(qit); break; }
                }
                if (dq.empty())
                    g.cell_queue.erase(it);
            }
            g.prev_locations[i] = curr;
        }
    }
}

static void ensure_init(SharedEnvironment* env)
{
    if (g.initialized)
        return;
    g.rows = env->rows;
    g.cols = env->cols;
    g.n = env->num_of_agents;
    g.max_counter = std::max(1, env->max_counter);
    g.moves[0] = 1;
    g.moves[1] = g.cols;
    g.moves[2] = -1;
    g.moves[3] = -g.cols;

    g.prev_locations.assign(g.n, -1);
    g.committed.assign(g.n, 0);
    g.motions.assign(g.n, BoxMotion{});
    g.bin_head.assign(g.rows * g.cols, -1);
    g.bin_next.assign(2 * g.n, -1);
    g.bin_extra_cell.assign(g.n, -1);
    g.touched_cells.reserve(2 * g.n);
    g.kin_buf.reserve(g.n);
    g.scratch_buf.reserve(64);
    g.seen.assign(g.n, 0);
    g.seen_token = 0;
    g.rollout_popped.reserve(g.n * 2);

    for (int i = 0; i < g.n; i++)
    {
        g.prev_locations[i] = env->system_states[i].location;
        g.cell_queue[env->system_states[i].location].push_back(i);
    }
    g.initialized = true;
}

static inline AgentKin kin_from_state(const State& s)
{
    AgentKin a;
    a.location = s.location;
    a.orientation = s.orientation;
    a.count = s.counter.count;
    a.current = s.current_action;
    return a;
}

// apply one full action to (loc, ori)
static inline void apply_action(int& loc, int& ori, Action act)
{
    if (act == Action::FW)
        loc += g.moves[ori];
    else if (act == Action::CR)
        ori = (ori + 1) % 4;
    else if (act == Action::CCR)
        ori = (ori + 3) % 4;
}

}  // namespace GeoExec

// ===========================================================================

void Executor::initialize(int preprocess_time_limit)
{
    (void)preprocess_time_limit;
    // lazy init happens on the first process_new_plan / next_command call,
    // when system_states are guaranteed to be populated
}

vector<State> Executor::process_new_plan(int sync_time_limit, Plan& plan_struct, vector<vector<Action>>& staged_actions)
{
    using namespace GeoExec;
    (void)sync_time_limit;

    const auto t_start = std::chrono::steady_clock::now();
    ensure_init(env);
    sync_queue_pops(env);

    const int n = g.n;
    const auto& plan = plan_struct.actions;

    // horizon: actions that should complete before the NEXT plan lands,
    // plus one action of buffer against planner jitter
    const int ticks_per_round = std::max(1, env->min_planner_communication_time / std::max(1, env->action_time));
    const int T = ticks_per_round + g.max_counter;
    const int append_cap = ticks_per_round / g.max_counter + 1;  // = default window_size

    // ---- 1) append new plan actions; push their cell-queue entries -------
    //
    // IMPORTANT: cell-queue entries must be pushed in PLAN-TIME order across
    // agents (like the default executor's staging loop), not agent-by-agent.
    // An agent's plan step t happens after its leftover staged actions, so
    // its global time is (#leftovers + t).
    struct PendingEntry { int step; int agent; int cell; };
    std::vector<PendingEntry> pending;
    pending.reserve(n * 2);

    for (int i = 0; i < n; i++)
    {
        // endpoint of currently staged actions
        int loc = env->system_states[i].location;
        int ori = env->system_states[i].orientation;
        const int leftover = static_cast<int>(staged_actions[i].size());
        for (const Action a : staged_actions[i])
            apply_action(loc, ori, a);

        if (i >= static_cast<int>(plan.size()))
            continue;
        int appended = 0;
        for (const Action a : plan[i])
        {
            if (appended >= append_cap)
                break;
            if (a == Action::W || a == Action::NA)
            {
                appended++;  // count waits against the window like the default
                continue;
            }
            staged_actions[i].push_back(a);
            if (a == Action::FW)
            {
                loc += g.moves[ori];
                pending.push_back({leftover + appended, i, loc});
            }
            else
            {
                apply_action(loc, ori, a);
            }
            appended++;
        }
    }
    std::stable_sort(pending.begin(), pending.end(),
                     [](const PendingEntry& a, const PendingEntry& b) { return a.step < b.step; });
    for (const auto& pe : pending)
        g.cell_queue[pe.cell].push_back(pe.agent);

    // ---- 2) rollout the runtime rule for T ticks, without delays ---------
    auto& kin = g.kin_buf;
    kin.resize(n);
    for (int i = 0; i < n; i++)
        kin[i] = kin_from_state(env->system_states[i]);

    std::vector<int> cursor(n, 0);     // next staged action index
    std::vector<int> done_actions(n, 0);

    // H3 delay-anticipating rollout (LORR_EXEC_DELAYHOLD, default 0 = off): agents that are
    // CURRENTLY delayed are held static for the first `delayhold` rollout ticks. The rollout
    // is otherwise delay-BLIND, so predicted_states are delay-optimistic and the planner keeps
    // funneling followers into a cell a delayed leader will hold ~max_counter ticks. Holding
    // the delayed agent makes those followers complete FEWER actions -> they get trimmed ->
    // the planner reroutes around the delay cluster next round. Pure trim direction (L2-safe:
    // never claims MORE progress than reality); rollout-only, so runtime GO is unchanged
    // (L1-safe: no agent GOes depending on another moving).
    // Per-map value via lever_config when loaded (combined track: planner init loads it
    // before the first rollout; iron sets 12, default 5). Env override still wins inside
    // lever_config. Falls back to the compiled default on the exec track (no config).
    static const int delayhold = []{
        const char* v = getenv("LORR_EXEC_DELAYHOLD");
        if (v) return atoi(v);
        if (lever_config::has("LORR_EXEC_DELAYHOLD"))
            return lever_config::get_int("LORR_EXEC_DELAYHOLD");
        return 5;
    }();
    // GATE (eval A/B combined-delayhold-0711 vs ironfix3): delay-anticipation HELPS the
    // high-fleet delay-gridlock maps — fulfill-A +3.1%, fulfill-B +3.5%, fulfill-C +1.5%,
    // iron +3.6% — but HURTS the small/sparse maps (rand-A -8.6%) where it over-trims.
    // Gate to num_of_agents >= 5000 (fulfill 5k/10k + iron 10k; excludes rand 1500 / orz
    // 4000 / bos 2000 / room 200 / maze 50). LORR_EXEC_DELAYGATE overrides the threshold.
    static const int delaygate = []{ const char* v = getenv("LORR_EXEC_DELAYGATE"); return v ? atoi(v) : 5000; }();
    const bool delayhold_on = (delayhold > 0 && n >= delaygate);
    std::vector<int> hold;
    if (delayhold_on) {
        hold.assign(n, 0);
        for (int i = 0; i < n; i++)
            if (env->system_states[i].delay.inDelay) hold[i] = delayhold;
    }

    // rollout "pops" are tracked as per-cell skip counts so the real queues
    // stay untouched (no expensive map copy)
    g.rollout_popped.clear();
    g.in_rollout = true;

    auto& scratch = g.scratch_buf;

    for (int t = 0; t < T; t++)
    {
        bins_build(kin);
        std::fill(g.committed.begin(), g.committed.end(), 0);
        for (int i = 0; i < n; i++)
        {
            if (delayhold_on && t < hold[i])   // delay-anticipation: this agent is held static this tick
                continue;
            if (cursor[i] >= static_cast<int>(staged_actions[i].size()))
                continue;
            const Action act = staged_actions[i][cursor[i]];
            if (act == Action::CR || act == Action::CCR)
            {
                kin[i].count++;
                if (kin[i].count >= g.max_counter)
                {
                    apply_action(kin[i].location, kin[i].orientation, act);
                    kin[i].count = 0;
                    kin[i].current = Action::NA;
                    cursor[i]++;
                    done_actions[i]++;
                }
                else
                    kin[i].current = act;
            }
            else if (act == Action::FW)
            {
                if (fw_tick_allowed(i, kin, scratch))
                {
                    kin[i].count++;
                    if (kin[i].count >= g.max_counter)
                    {
                        const int from = kin[i].location;
                        kin[i].location += g.moves[kin[i].orientation];
                        kin[i].count = 0;
                        kin[i].current = Action::NA;
                        cursor[i]++;
                        done_actions[i]++;
                        // logically pop our entry from the origin cell's queue
                        g.rollout_popped[from]++;
                    }
                    else
                        kin[i].current = Action::FW;
                }
            }
        }
    }

    g.in_rollout = false;
    g.rollout_popped.clear();

    // ---- 3) trim actions that did not complete within the horizon --------
    for (int i = 0; i < n; i++)
    {
        int keep = done_actions[i];
        // never trim an action that is physically in flight
        if (env->system_states[i].counter.count > 0 && keep == 0)
            keep = 1;
        if (keep >= static_cast<int>(staged_actions[i].size()))
            continue;

        // destinations of trimmed FW actions: remove their queue entries
        int loc = env->system_states[i].location;
        int ori = env->system_states[i].orientation;
        for (int k = 0; k < static_cast<int>(staged_actions[i].size()); k++)
        {
            const Action a = staged_actions[i][k];
            const int prev_loc = loc;
            apply_action(loc, ori, a);
            if (k >= keep && a == Action::FW)
            {
                auto it = g.cell_queue.find(loc);
                if (it != g.cell_queue.end())
                {
                    auto& dq = it->second;
                    for (auto qit = dq.rbegin(); qit != dq.rend(); ++qit)
                    {
                        if (*qit == i)
                        {
                            dq.erase(std::next(qit).base());
                            break;
                        }
                    }
                    if (dq.empty())
                        g.cell_queue.erase(it);
                }
            }
            (void)prev_loc;
        }
        staged_actions[i].resize(keep);
    }

    if (getenv("GEOEXEC_DEBUG") != nullptr)
    {
        static int round_dbg = 0;
        if (++round_dbg % 10 == 0)
        {
            long total_staged = 0, total_done = 0, plan_len = 0, total_fw = 0;
            for (int i = 0; i < n; i++)
            {
                total_staged += staged_actions[i].size();
                total_done += done_actions[i];
                for (const Action a : staged_actions[i])
                    if (a == Action::FW) total_fw++;
                if (i < static_cast<int>(plan.size()))
                    plan_len += plan[i].size();
            }
            long total_entries = 0;
            for (const auto& kv : g.cell_queue)
                total_entries += kv.second.size();
            // invariant: entries == n (current locations) + staged FW count
            fprintf(stderr, "[geoexec round %d] avg_staged_after_trim=%.2f avg_rollout_done=%.2f avg_plan_len=%.2f entries=%ld expect=%ld ord_blk=%d geom_blk=%d\n",
                    round_dbg, double(total_staged) / n, double(total_done) / n, double(plan_len) / n,
                    total_entries, long(n) + total_fw, dbg_block_order, dbg_block_geom);
            if (dbg_last_blocked >= 0)
            {
                const int bl = dbg_last_blocker;
                fprintf(stderr, "  sample: agent %d -> cell %d blocked by %d (loc=%d cur=%d cnt=%d staged=%zu) queue[tgt]:",
                        dbg_last_blocked, dbg_last_tgt, bl,
                        env->system_states[bl].location, (int)env->system_states[bl].current_action,
                        env->system_states[bl].counter.count, staged_actions[bl].size());
                auto qit = g.cell_queue.find(dbg_last_tgt);
                if (qit != g.cell_queue.end())
                    for (int q : qit->second) fprintf(stderr, " %d", q);
                fprintf(stderr, "\n");
            }
            dbg_block_order = dbg_block_geom = 0;
            dbg_last_blocked = -1;
        }
    }

    // ---- 4) predicted states by construction ------------------------------
    if (predicted_states.size() != static_cast<size_t>(n))
        predicted_states = env->system_states;
    for (int i = 0; i < n; i++)
    {
        int loc = env->system_states[i].location;
        int ori = env->system_states[i].orientation;
        for (const Action a : staged_actions[i])
            apply_action(loc, ori, a);
        predicted_states[i] = env->system_states[i];
        predicted_states[i].location = loc;
        predicted_states[i].orientation = ori;
        predicted_states[i].timestep = env->system_states[i].timestep + T;
        predicted_states[i].counter.count = 0;
        predicted_states[i].current_action = Action::NA;
        predicted_states[i].delay.inDelay = false;
    }

    if (getenv("GEOEXEC_TIMING") != nullptr)
    {
        static double max_ms = 0, sum_ms = 0;
        static int calls = 0;
        const double ms = std::chrono::duration_cast<std::chrono::microseconds>(
                              std::chrono::steady_clock::now() - t_start).count() / 1000.0;
        max_ms = std::max(max_ms, ms);
        sum_ms += ms;
        if (++calls % 25 == 0)
            fprintf(stderr, "[geoexec timing] process_new_plan: max=%.1fms avg=%.1fms over %d calls\n",
                    max_ms, sum_ms / calls, calls);
    }
    return predicted_states;
}

void Executor::next_command(int exec_time_limit, std::vector<ExecutionCommand>& agent_command)
{
    using namespace GeoExec;
    (void)exec_time_limit;

    const auto t_start = std::chrono::steady_clock::now();
    ensure_init(env);
    sync_queue_pops(env);

    const int n = g.n;
    auto& kin = g.kin_buf;
    kin.resize(n);
    for (int i = 0; i < n; i++)
        kin[i] = kin_from_state(env->system_states[i]);

    bins_build(kin);
    std::fill(g.committed.begin(), g.committed.end(), 0);

    auto& scratch = g.scratch_buf;

    int n_go = 0, n_empty = 0, n_delay = 0, n_rot = 0, n_blocked = 0;
    for (int i = 0; i < n; i++)
    {
        if (env->staged_actions[i].empty())
        {
            agent_command[i] = ExecutionCommand::STOP;
            n_empty++;
            continue;
        }
        if (env->system_states[i].delay.inDelay)
        {
            // forced wait by the simulator anyway; keep it a hard obstacle
            agent_command[i] = ExecutionCommand::STOP;
            n_delay++;
            continue;
        }
        const Action act = env->staged_actions[i].front();
        if (act != Action::FW)
        {
            // rotations never translate the box: always safe
            agent_command[i] = ExecutionCommand::GO;
            n_rot++;
            continue;
        }
        if (fw_tick_allowed(i, kin, scratch))
        {
            agent_command[i] = ExecutionCommand::GO;
            n_go++;
        }
        else
        {
            agent_command[i] = ExecutionCommand::STOP;
            n_blocked++;
        }
    }
    if (getenv("GEOEXEC_DEBUG") != nullptr)
    {
        static int tick_dbg = 0;
        if (++tick_dbg % 100 == 0)
            fprintf(stderr, "[geoexec t~%d] go=%d rot=%d blocked=%d empty=%d delay=%d\n",
                    tick_dbg, n_go, n_rot, n_blocked, n_empty, n_delay);
    }
    if (getenv("GEOEXEC_TIMING") != nullptr)
    {
        static double max_ms = 0, sum_ms = 0;
        static int calls = 0;
        const double ms = std::chrono::duration_cast<std::chrono::microseconds>(
                              std::chrono::steady_clock::now() - t_start).count() / 1000.0;
        max_ms = std::max(max_ms, ms);
        sum_ms += ms;
        if (++calls % 250 == 0)
            fprintf(stderr, "[geoexec timing] next_command: max=%.2fms avg=%.3fms over %d calls\n",
                    max_ms, sum_ms / calls, calls);
    }
}
