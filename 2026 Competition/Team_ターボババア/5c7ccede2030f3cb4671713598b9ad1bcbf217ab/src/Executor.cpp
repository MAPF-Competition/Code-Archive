// Participant executor — M1: delay-aware staging, truncation and predicted states.
//
// Baseline mechanism (M0) follows the default executor: stage a window of
// planned actions, choose a truncation point via a windowed MCP simulation,
// rebuild the location-visit TPG from the simulated arrival order, and emit
// GO/STOP per tick from the TPG (Ma et al., AAAI 2017).
//
// M1 replaces the default's no-delay, action-step simulation with a
// tick-granular simulation that freezes currently-delayed agents for their
// estimated residual delay duration (empirical estimate from observed delay
// intervals; uniform prior on the revealed [minDelay, maxDelay] bounds before
// enough samples exist). A heavily delayed agent therefore keeps (almost) no
// staged actions, its predicted state stays at its stuck position, and the
// planner reroutes every other agent around it at the next planning episode.
//
// Invariants kept by construction:
//  - staged_actions is only appended-to from the incoming plan and truncated
//    via resize(), so the fatal staged-action prefix rule always holds.
//  - an action the robot has physically started (counter.count > 0) is never
//    truncated: the freeze duration is capped at H - max_counter so a
//    committed action always completes inside the simulation horizon.
//  - predicted states are recomputed by kinematically applying the returned
//    staged actions to the live system states, so predicted == end-of-staged
//    holds unconditionally, even if the simulation logic has a bug.

#include "Executor.h"
#include <algorithm>

void Executor::initialize(int preprocess_time_limit)
{
    window_size = (int)env->min_planner_communication_time / (env->action_time * env->max_counter) + 1;
    previous_locations.resize(env->num_of_agents, -1);
    delay_onset.assign(env->num_of_agents, -1);
    delay_samples.reserve(4096);
    build_rmap();
    // default = warehouse-geometry gate (server-validated): freeze everywhere
    // except the 140x500 warehouse family. Server evidence: always-freeze won
    // maze/random/room/bos but regressed fulfill (exec-v2, 3.589); the
    // per-cell R-gate variant selectively skipped exactly the most valuable
    // truncations (delay events cluster at task endpoints in low-R pockets)
    // and collapsed maze-A/room-A (exec-v4, 3.398). Reroutability gating
    // needs destination-awareness, not just topology — research continues
    // behind EXEC_FREEZE=2 (R-gated) / 0 (never) / 1 (always).
    // warehouse: R-gated freeze (selective truncation in the 24% locally-
    // reroutable pockets beat both always- and never-freeze by ~12% on all
    // 5 seeds); everywhere else: always-freeze, the exact server-validated
    // exec-v2 behavior (maze-A +9%, maze-B +19%).
    // comb-v11: warehouse (70000 cells) uses NEVER-freeze (0), not R-gated (2).
    // Measured: M1 R-gate hurts fulfill-A (0.431 vs 0.481 default) -- the
    // selective truncation misfires on warehouse aisles. Never-freeze recovers
    // it. Elsewhere keep always-freeze (1, server-validated exec-v2). Env EXEC_FREEZE overrides.
    freeze_mode = (long)env->rows * env->cols == 70000 ? 0 : 1;
    if (const char* f = getenv("EXEC_FREEZE"))
        freeze_mode = atoi(f);
}

// ---------------------------------------------------------------------------
// Reroutability map (bounded detour).
// ---------------------------------------------------------------------------
void Executor::build_rmap()
{
    // Local (bounded-detour) reroutability: rmap[c]=1 iff, with c removed,
    // c's free neighbors reconnect within a Chebyshev-radius-K ball — i.e. a
    // robot stalled at c can be bypassed at a detour cost other robots can
    // afford while it is delayed. The earlier global-cycle criterion was
    // vacuous on grid maps (95-100% of cells lie on SOME cycle everywhere,
    // warehouse included); bounded detour is what separates them: maze 93%,
    // random 99%, room 99% reroutable vs warehouse aisles 24%.
    int K = 6;
    if (const char* k = getenv("EXEC_RGATE_RADIUS"))
        K = std::max(2, atoi(k));
    const int n_cells = env->rows * env->cols;
    const int cols = env->cols;
    rmap.assign(n_cells, 0);

    const int side = 2 * K + 1;
    std::vector<int> ball_seen(side * side, -1);
    std::vector<int> queue(side * side);

    for (int c = 0; c < n_cells; c++)
    {
        if (env->map[c] != 0)
            continue;
        const int r0 = c / cols, c0 = c % cols;
        int nb[4], deg = 0;
        if (c0 + 1 < cols && env->map[c + 1] == 0) nb[deg++] = c + 1;
        if (c0 > 0 && env->map[c - 1] == 0) nb[deg++] = c - 1;
        if (r0 + 1 < env->rows && env->map[c + cols] == 0) nb[deg++] = c + cols;
        if (r0 > 0 && env->map[c - cols] == 0) nb[deg++] = c - cols;
        if (deg < 2)
            continue; // dead end: nothing to reconnect around

        // BFS from nb[0] inside the ball, avoiding c
        int head = 0, tail = 0;
        auto offset = [&](int cell) {
            const int dr = cell / cols - r0, dc = cell % cols - c0;
            return (dr + K) * side + (dc + K);
        };
        ball_seen[offset(nb[0])] = c;
        queue[tail++] = nb[0];
        while (head < tail)
        {
            const int cur = queue[head++];
            const int rr = cur / cols, cc = cur % cols;
            const int cand[4] = {cur + 1, cur - 1, cur + cols, cur - cols};
            const bool ok[4] = {cc + 1 < cols, cc > 0, rr + 1 < env->rows, rr > 0};
            for (int j = 0; j < 4; j++)
            {
                if (!ok[j]) continue;
                const int to = cand[j];
                if (to == c || env->map[to] != 0) continue;
                const int tr = to / cols, tc = to % cols;
                if (std::abs(tr - r0) > K || std::abs(tc - c0) > K) continue;
                const int off = offset(to);
                if (ball_seen[off] != c)
                {
                    ball_seen[off] = c;
                    queue[tail++] = to;
                }
            }
        }
        bool all_connected = true;
        for (int j = 1; j < deg; j++)
        {
            if (ball_seen[offset(nb[j])] != c) { all_connected = false; break; }
        }
        if (all_connected)
            rmap[c] = 1;
    }
}

// majority of the agent's current cell plus its next committed FW targets
// must be reroutable for plan truncation to pay off
bool Executor::reroutable_ahead(int agent) const
{
    const int moves[4] = {1, env->cols, -1, -env->cols};
    int loc = env->system_states[agent].location;
    int ori = env->system_states[agent].orientation;
    int total = 1, good = rmap[loc] ? 1 : 0;
    int counted = 0;
    for (const Action a : env->staged_actions[agent])
    {
        if (a == Action::FW)
        {
            loc += moves[ori];
            good += rmap[loc] ? 1 : 0;
            total++;
            if (++counted >= 4)
                break;
        }
        else if (a == Action::CR)
            ori = (ori + 1) % 4;
        else if (a == Action::CCR)
            ori = (ori + 3) % 4;
    }
    return 2 * good >= total; // majority reroutable
}

// ---------------------------------------------------------------------------
// Delay observation: called once per tick (before TPG advancement) so that
// rising/falling edges of the (1-tick-stale) inDelay flag are recorded.
// ---------------------------------------------------------------------------
void Executor::observe_delays()
{
    const int now = env->system_timestep;
    for (int i = 0; i < env->num_of_agents; i++)
    {
        const bool in_delay = env->system_states[i].delay.inDelay;
        if (in_delay && delay_onset[i] < 0)
        {
            delay_onset[i] = now;
        }
        else if (!in_delay && delay_onset[i] >= 0)
        {
            if (delay_samples.size() < 200000)
                delay_samples.push_back(now - delay_onset[i]);
            delay_onset[i] = -1;
        }
    }
}

// Expected remaining delay duration given `elapsed` ticks already spent.
int Executor::rhat(int elapsed) const
{
    // empirical conditional mean once we have enough completed samples
    if (delay_samples.size() >= 30)
    {
        long long sum = 0;
        int n = 0;
        for (int d : delay_samples)
        {
            if (d > elapsed) { sum += d; n++; }
        }
        if (n >= 5)
            return std::max(2, (int)(sum / n) - elapsed);
    }
    // prior from the revealed per-instance bounds: uniform residual
    const int max_delay = env->num_of_agents > 0 ? env->system_states[0].delay.maxDelay : -1;
    if (max_delay > elapsed)
        return std::max(2, (max_delay - elapsed) / 2);
    return 2;
}

vector<State> Executor::process_new_plan(int sync_time_limit, Plan& plan_struct, vector<vector<Action>>& staged_actions)
{
    const int n = env->num_of_agents;
    if ((int)predicted_states.size() != n)
    {
        predicted_states = env->system_states;
    }

    if (first_execution)
    {
        for (int i = 0; i < n; i++)
        {
            if (tpg.find(env->curr_states[i].location) == tpg.end())
            {
                tpg[env->curr_states[i].location].push_back(i);
            }
        }
        first_execution = false;
    }

    for (int i = 0; i < n; i++)
    {
        previous_locations[i] = env->system_states[i].location;
    }

    auto roll_states = predicted_states;

    const int moves[4] = {1, env->cols, -1, -env->cols};
    std::vector<std::vector<Action>>& plan = plan_struct.actions;

    // ---- append planned actions (and their TPG visit entries) up to the window
    for (int timestep = 0; !plan.empty() && timestep < (int)plan[0].size() && timestep < window_size; timestep++)
    {
        for (int i = 0; i < (int)plan.size(); i++)
        {
            int new_location = roll_states[i].location;
            int new_orientation = roll_states[i].orientation;

            if (plan[i][timestep] == Action::FW)
            {
                new_location = new_location + moves[roll_states[i].orientation];
                tpg[new_location].push_back(i);
            }
            else if (plan[i][timestep] == Action::CR)
            {
                new_orientation = (roll_states[i].orientation + 1) % 4;
            }
            else if (plan[i][timestep] == Action::CCR)
            {
                new_orientation = (roll_states[i].orientation - 1) % 4;
                if (new_orientation == -1)
                    new_orientation = 3;
            }
            roll_states[i].location = new_location;
            roll_states[i].orientation = new_orientation;
            roll_states[i].timestep += 1;

            if (plan[i][timestep] != Action::NA && plan[i][timestep] != Action::W)
            {
                staged_actions[i].push_back(plan[i][timestep]);
            }
        }
    }

    // ---- tick-granular, delay-aware MCP simulation over horizon H:
    // decides the truncation point per agent and the realized arrival order
    // (temp_tpg). Frozen (delayed) agents make no progress for their
    // estimated residual duration.
    const int max_counter = std::max(1, env->max_counter);

    // adaptive horizon: track the realized gap between plan arrivals; a late
    // planner (large maps) stretches the gap, so simulate/stage deeper to
    // bridge it instead of stalling on drained queues
    if (last_plan_tick >= 0)
    {
        const int gap = env->system_timestep - last_plan_tick;
        ewma_gap_ticks = ewma_gap_ticks <= 0.0 ? gap : 0.7 * ewma_gap_ticks + 0.3 * gap;
    }
    last_plan_tick = env->system_timestep;

    const int H_min = window_size * max_counter;
    const int H = std::min(3 * H_min, std::max(H_min, (int)(ewma_gap_ticks * 1.25)));
    const int freeze_cap = std::max(0, H - max_counter); // committed actions always finish in-sim

    std::vector<int> idx(n, 0);      // completed staged actions per agent
    std::vector<int> prog(n, 0);     // tick progress on the current action
    std::vector<int> frozen(n, 0);   // remaining frozen ticks
    std::vector<int> loc(n), ori(n);

    for (int i = 0; i < n; i++)
    {
        const State& s = env->system_states[i];
        loc[i] = s.location;
        ori[i] = s.orientation;
        // physically started (mid-action) work carries its progress into the
        // sim; it can no longer be blocked or truncated.
        if (s.counter.count > 0 && !staged_actions[i].empty())
            prog[i] = s.counter.count;
        const bool allow_freeze = freeze_mode == 1
            || (freeze_mode == 2 && reroutable_ahead(i));
        if (s.delay.inDelay && allow_freeze)
        {
            const int elapsed = delay_onset[i] >= 0 ? env->system_timestep - delay_onset[i] : 0;
            const int est = rhat(elapsed);
            // freezing only pays when the delay outlasts one action; for
            // short delays keep the default (optimistic) staging behavior
            if (est >= max_counter)
                frozen[i] = std::min(est, freeze_cap);
        }
    }

    temp_tpg.clear();
    for (int i = 0; i < n; i++)
    {
        temp_tpg[loc[i]].push_back(i);
    }

    for (int t = 0; t < H; t++)
    {
        for (int i = 0; i < n; i++)
        {
            if (idx[i] >= (int)staged_actions[i].size())
                continue;
            if (frozen[i] > 0)
            {
                frozen[i]--;
                continue;
            }

            const Action a = staged_actions[i][idx[i]];
            if (a == Action::FW)
            {
                const int target = loc[i] + moves[ori[i]];
                if (prog[i] == 0)
                {
                    // MCP gate applies when starting the move
                    auto it = tpg.find(target);
                    if (it == tpg.end() || it->second.empty() || it->second.front() != i)
                        continue; // blocked this tick
                }
                prog[i]++;
                if (prog[i] >= max_counter)
                {
                    // complete the move: advance TPG bookkeeping like the default
                    auto old_it = tpg.find(loc[i]);
                    if (old_it != tpg.end() && !old_it->second.empty() && old_it->second.front() == i)
                        old_it->second.pop_front();
                    loc[i] = target;
                    temp_tpg[loc[i]].push_back(i);
                    idx[i]++;
                    prog[i] = 0;
                }
            }
            else if (a == Action::CR || a == Action::CCR)
            {
                prog[i]++;
                if (prog[i] >= max_counter)
                {
                    ori[i] = a == Action::CR ? (ori[i] + 1) % 4 : (ori[i] + 3) % 4;
                    idx[i]++;
                    prog[i] = 0;
                }
            }
            else
            {
                // W/NA should not appear in staged actions; skip defensively
                idx[i]++;
                prog[i] = 0;
            }
        }
    }

    // ---- truncate to what the simulation realized (never below a physically
    // started action; the freeze cap guarantees idx >= 1 in that case)
    for (int i = 0; i < n; i++)
    {
        int keep = idx[i];
        if (env->system_states[i].counter.count > 0 && !staged_actions[i].empty())
            keep = std::max(keep, 1);
        if (keep < (int)staged_actions[i].size())
            staged_actions[i].resize(keep);
    }

    // ---- predicted states: kinematic application of the RETURNED staged
    // actions to the live states — consistency holds by construction.
    predicted_states = env->system_states;
    for (int i = 0; i < n; i++)
    {
        State& s = predicted_states[i];
        for (const Action a : staged_actions[i])
        {
            if (a == Action::FW)
                s.location += moves[s.orientation];
            else if (a == Action::CR)
                s.orientation = (s.orientation + 1) % 4;
            else if (a == Action::CCR)
                s.orientation = (s.orientation + 3) % 4;
        }
        s.timestep = env->system_states[i].timestep + window_size;
        s.counter.count = 0;
        s.current_action = Action::NA;
    }

    tpg = temp_tpg;
    return predicted_states;
}

// collect the cells agent will occupy for its remaining staged actions
// (kinematic walk from the live state), skipping the first `skip_front`
// actions; the walk also includes intermediate FW targets.
void Executor::remaining_targets(int agent, int skip_front, std::vector<int>& out) const
{
    out.clear();
    const int moves[4] = {1, env->cols, -1, -env->cols};
    int loc = env->system_states[agent].location;
    int ori = env->system_states[agent].orientation;
    int k = 0;
    for (const Action a : env->staged_actions[agent])
    {
        if (a == Action::FW)
        {
            loc += moves[ori];
            if (k >= skip_front)
                out.push_back(loc);
        }
        else if (a == Action::CR)
            ori = (ori + 1) % 4;
        else if (a == Action::CCR)
            ori = (ori + 3) % 4;
        k++;
    }
}

// M3: hoist a follower ahead of a long-delayed head in one cell's visit
// order. Safe because the swap is committed only when the follower's
// remaining path (beyond the contested cell) is disjoint from the delayed
// agent's remaining cells — so no wait-for cycle can involve the new edge —
// and every planning episode rebuilds the TPG from a feasible simulation.
void Executor::try_overtakes(std::vector<ExecutionCommand>& agent_command)
{
    const int moves[4] = {1, env->cols, -1, -env->cols};
    const int n = (int)env->system_states.size();
    const int max_counter = std::max(1, env->max_counter);
    int budget = 128; // bounded work per tick

    std::vector<int> mine, theirs;
    for (int i = 0; i < n && budget > 0; i++)
    {
        const auto& staged = env->staged_actions[i];
        if (staged.empty() || staged.front() != Action::FW)
            continue;
        const State& si = env->system_states[i];
        if (si.counter.count > 0)
            continue; // mid-action, nothing to gain
        const int v = si.location + moves[si.orientation];
        auto it = tpg.find(v);
        if (it == tpg.end() || it->second.size() < 2)
            continue;
        auto& q = it->second;
        const int j = q.front();
        if (j == i || *std::next(q.begin()) != i)
            continue; // only hoist a direct follower
        const State& sj = env->system_states[j];
        if (!sj.delay.inDelay || si.delay.inDelay)
            continue; // only a healthy follower overtakes a delayed head
        const int elapsed = delay_onset[j] >= 0 ? env->system_timestep - delay_onset[j] : 0;
        if (rhat(elapsed) < 3 * max_counter)
            continue; // not delayed long enough to pay for the swap
        if (sj.location == v || sj.counter.count > 0)
            continue; // j is at or physically entering the contested cell
        budget--;

        // disjointness: my cells beyond v must avoid all of j's cells
        remaining_targets(i, 1, mine);
        remaining_targets(j, 0, theirs);
        theirs.push_back(sj.location);
        bool clash = false;
        for (int a : mine)
        {
            for (int b : theirs)
            {
                if (a == b) { clash = true; break; }
            }
            if (clash) break;
        }
        if (clash)
            continue;

        // commit: move i ahead of j in v's visit order
        q.erase(std::next(q.begin()));
        q.push_front(i);
    }
}

void Executor::next_command(int exec_time_limit, std::vector<ExecutionCommand>& agent_command)
{
    observe_delays();

    // advance the TPG using observed location changes since last tick
    for (int i = 0; i < (int)env->system_states.size(); i++)
    {
        int prev_location = previous_locations[i];
        int curr_location = env->system_states[i].location;
        assert(tpg[prev_location].front() == i);
        if (prev_location != curr_location && tpg[prev_location].front() == i)
        {
            tpg[prev_location].pop_front();
            previous_locations[i] = curr_location;
        }
    }

    try_overtakes(agent_command);

    for (int i = 0; i < (int)env->system_states.size(); i++)
    {
        mcp(i, agent_command);
    }
}

bool Executor::mcp(int agent_id, std::vector<ExecutionCommand>& agent_command)
{
    if (env->staged_actions[agent_id].empty())
    {
        agent_command[agent_id] = ExecutionCommand::STOP;
        return false;
    }
    else if (env->staged_actions[agent_id].front() != Action::FW)
    {
        agent_command[agent_id] = ExecutionCommand::GO;
        return false;
    }
    else
    {
        int moves[4] = {1, env->cols, -1, -env->cols};
        int curr_location = env->system_states[agent_id].location;
        int curr_orientation = env->system_states[agent_id].orientation;
        int next_location = curr_location + moves[curr_orientation];

        if (tpg[next_location].empty() || tpg[next_location].front() == agent_id)
        {
            agent_command[agent_id] = ExecutionCommand::GO;
            return true;
        }
        else
        {
            agent_command[agent_id] = ExecutionCommand::STOP;
            return false;
        }
    }
}
