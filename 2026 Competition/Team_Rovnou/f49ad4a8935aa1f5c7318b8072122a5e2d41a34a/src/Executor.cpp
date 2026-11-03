#include "Executor.h"
#include "CorridorRegistry.h"
#include "const.h"
#include <unordered_map>
#include <unordered_set>
#include <iostream>
#include <algorithm>

void Executor::initialize(int preprocess_time_limit)
{
    tpg.resize(env->map.size());
    tpg_front_tracker.resize(env->map.size(), {-1, 0});
    previous_locations.resize(env->num_of_agents, -1);
    if (process_plan_type == APPEND_WINDOW)
    {
        window_size = env->min_planner_communication_time / (env->action_time*env->max_counter);
        if (window_size < 1)
            window_size = 1;
    }
    else if (process_plan_type == APPEND_ONE)
    {
        window_size = 1;
    }
    else
    {
        window_size = INT_MAX;
    }
}

vector<State> Executor::process_new_plan(int sync_time_limit, Plan& plan_struct, vector<vector<Action>> & staged_actions)
{
    if (predicted_states.size() != env->num_of_agents)
    {
        predicted_states = env->system_states;
    }
    auto curr_states = predicted_states;
    tpg_epoch++;  // E4: new plan epoch

    if (env->system_timestep == 0)
    {
        for (int i = 0; i < env->num_of_agents; i++)
        {
            tpg[env->curr_states[i].location].push_back(
                {i, tpg_epoch, true});  // anchor: initial position
            previous_locations[i] = env->system_states[i].location;
        }
    }
    int moves[4] = {1, env->cols, -1, -env->cols};
    std::vector<std::vector<Action>> plan = plan_struct.actions;

    // === HEAD-ON METRICS (read-only, no state changes) ===
    if (g_corridor_registry.is_active() && !plan.empty() && !plan[0].empty()) {
        static int metric_cycles = 0;
        static int metric_opposite_t0 = 0;
        static int metric_opposite_t0_staged_empty = 0;
        static int metric_same_dir_t0 = 0;
        static int metric_body_occupied = 0;

        int n_ag = static_cast<int>(plan.size());
        // Corridor entries at t=0 only: (corridor_id → [(agent, dir)])
        std::unordered_map<int, std::vector<std::pair<int,int>>> entries;

        for (int i = 0; i < n_ag; i++) {
            if (plan[i][0] != Action::FW) continue;
            int loc = curr_states[i].location;
            int ori = curr_states[i].orientation;
            int next = loc + moves[ori];
            int cor = g_corridor_registry.check_entering(loc, next);
            if (cor >= 0) {
                int dir = g_corridor_registry.entry_direction(loc, next);
                entries[cor].push_back({i, dir});
            }
            // Also check agents already inside a corridor body
            int body_cor = g_corridor_registry.cell_to_corridor[loc];
            if (body_cor >= 0) metric_body_occupied++;
        }

        for (auto& [cor_id, ents] : entries) {
            bool has_0 = false, has_1 = false;
            for (auto& [a, d] : ents) { if (d == 0) has_0 = true; if (d == 1) has_1 = true; }

            if (has_0 && has_1) {
                metric_opposite_t0++;
                // Count how many of these have empty staged (rewrite-safe)
                for (auto& [a, d] : ents) {
                    if (staged_actions[a].empty())
                        metric_opposite_t0_staged_empty++;
                }
            } else {
                metric_same_dir_t0 += static_cast<int>(ents.size());
            }
        }

        metric_cycles++;
        if (metric_cycles % 50 == 0) {
            std::cerr << "[HeadOnMetrics] cycles=" << metric_cycles
                      << " opposite_t0=" << metric_opposite_t0
                      << " opp_staged_empty=" << metric_opposite_t0_staged_empty
                      << " same_dir=" << metric_same_dir_t0
                      << " body_occupied=" << metric_body_occupied
                      << std::endl;
        }
    }
    // === END METRICS ===

    // E3: Full rebuild REVERTED — crash on both random and warehouse.
    // TPG rebuild requires exact per-cell agent ordering to satisfy
    // assert(tpg[previous_locations[i]].front() == i). When multiple
    // agents share a cell, push order must match the original execution
    // ordering, which is not reconstructable from system_states alone.
    //
    // E1 window cap remains as the safe improvement (606/1624 tasks).

    // E6a: REVERTED — adaptive window (drift≤2 → window=2) caused 266 tasks.
    // Most agents have low drift at plan receipt time, so nearly all got window=2
    // → same TPG pollution as global window=2 (E1a: 456 tasks).
    // window=1 for ALL agents is the correct metering.

    // E7a: REVERTED — opposite-mouth filter caused 501 tasks (-13%).
    // Filtering one side's FW→W stops corridor throughput for that side
    // → congestion propagates backward → stop_tpg +8pp.
    // Pre-TPG FW→W is safe mechanically but harmful for throughput.
    // The planner already handles opposite-direction via guide paths.

    // E1: Only process window_size timesteps from the plan.
    int plan_horizon = std::min(static_cast<int>(plan[0].size()), window_size);

    for (int timestep = 0; timestep < plan_horizon; timestep++)
    {
        for (int i = 0; i < static_cast<int>(plan.size()); i++)
        {
            int new_location = curr_states[i].location;
            int new_orientation = curr_states[i].orientation;
            if (plan[i][timestep] == Action::FW)
            {
                new_location = new_location + moves[curr_states[i].orientation];
                tpg[new_location].push_back(
                    {i, tpg_epoch, false});  // E4: future suffix, not anchor
            }
            else if (plan[i][timestep] == Action::CR)
            {
                new_orientation = (curr_states[i].orientation + 1) % 4;
            }
            else if (plan[i][timestep] == Action::CCR)
            {
                new_orientation = (curr_states[i].orientation - 1) % 4;
                if (new_orientation == -1) new_orientation = 3;
            }
            predicted_states[i].location = new_location;
            predicted_states[i].orientation = new_orientation;
            predicted_states[i].timestep += 1;
            curr_states[i] = predicted_states[i];
            if (plan[i][timestep] != Action::NA && plan[i][timestep] != Action::W)
                staged_actions[i].push_back(plan[i][timestep]);
        }
    }
    return predicted_states;
}

void Executor::next_command(int exec_time_limit, std::vector<ExecutionCommand> & agent_command)
{
    for (int i = 0; i < static_cast<int>(env->system_states.size()); i++)
    {
        int prev_location = previous_locations[i];
        int curr_location = env->system_states[i].location;
        // E4: prune stale entries before checking front invariant
        prune_stale_front(tpg[prev_location]);
        assert(tpg[prev_location].empty() || tpg[prev_location].front().agent_id == i);
        if (prev_location != curr_location && !tpg[prev_location].empty()
            && tpg[prev_location].front().agent_id == i)
        {
            tpg[prev_location].pop_front();
            previous_locations[i] = curr_location;
            // E4: mark new position as anchor in TPG
            // Check if agent already has an anchor at curr_location
            bool has_anchor = false;
            for (auto& e : tpg[curr_location]) {
                if (e.agent_id == i && e.is_anchor) { has_anchor = true; break; }
            }
            if (!has_anchor) {
                // Convert agent's first entry at curr_location to anchor
                for (auto& e : tpg[curr_location]) {
                    if (e.agent_id == i) { e.is_anchor = true; break; }
                }
            }
        }
    }
    // === Update tpg_front_tracker (every tick, before MCP) ===
    static long long ft_ticks = 0;
    for (int loc = 0; loc < static_cast<int>(tpg.size()); loc++) {
        prune_stale_front(tpg[loc]);  // E4: prune before checking front
        int cur_front = tpg[loc].empty() ? -1 : tpg[loc].front().agent_id;
        if (cur_front != tpg_front_tracker[loc].first) {
            tpg_front_tracker[loc] = {cur_front, static_cast<int>(ft_ticks)};
        }
    }
    ft_ticks++;

#if ENABLE_TPG_ROTATION_EXPERIMENT
    rotate_suspect_fronts(ft_ticks - 1); // ft_ticks was already incremented, pass current tick
#endif

    vector<bool> decided(env->num_of_agents, false);
    for (int i = 0; i < static_cast<int>(env->system_states.size()); i++)
    {
        if (!decided[i]) mcp(i, decided, agent_command);
    }

    // === AGENT UTILIZATION METRICS (read-only) ===
    static long long m_ticks = 0;
    static long long m_go_fw = 0;
    static long long m_go_rot = 0;
    static long long m_stop_idle = 0;
    static long long m_stop_tpg = 0;
    // TPG wait duration tracking
    static std::vector<int> wait_streak;
    if (static_cast<int>(wait_streak.size()) != env->num_of_agents)
        wait_streak.assign(env->num_of_agents, 0);
    static long long m_wait_short = 0;  // 1-10 ticks
    static long long m_wait_mid = 0;    // 11-30 ticks
    static long long m_wait_long = 0;   // 31+ ticks
    // S3: STOP→GO transition delay (buckets: 1t, 2t, 3-5t, 6+t)
    static long long m_go_after_1t = 0;
    static long long m_go_after_2t = 0;
    static long long m_go_after_3_5t = 0;
    static long long m_go_after_6plus = 0;

    // Task progress tracking
    static long long m_productive_fw = 0;
    static long long m_unproductive_fw = 0;
    // Dist-to-goal buckets: GO_FW and STOP_TPG by distance to current goal
    static long long m_go_fw_d0 = 0;    // at goal
    static long long m_go_fw_d12 = 0;   // dist 1-2 (final approach)
    static long long m_go_fw_d35 = 0;   // dist 3-5
    static long long m_go_fw_d6p = 0;   // dist 6+
    static long long m_stop_d0 = 0;
    static long long m_stop_d12 = 0;
    static long long m_stop_d35 = 0;
    static long long m_stop_d6p = 0;
    // Goal arrivals (agent reaches goal cell)
    static long long m_goal_hits = 0;
    static std::vector<int> prev_dist_to_goal;

    if (static_cast<int>(prev_dist_to_goal.size()) != env->num_of_agents)
        prev_dist_to_goal.assign(env->num_of_agents, 999);

    for (int i = 0; i < env->num_of_agents; i++) {
        // Compute dist to goal for bucketed stats
        int dist_to_goal = 999;
        if (!env->goal_locations[i].empty()) {
            int gl = env->goal_locations[i][0].first;
            int cl = env->system_states[i].location;
            int cols = env->cols;
            dist_to_goal = std::abs(cl/cols - gl/cols) + std::abs(cl%cols - gl%cols);
        }
        // Detect goal arrival (dist went to 0 from >0)
        if (dist_to_goal == 0 && prev_dist_to_goal[i] > 0) {
            m_goal_hits++;
        }
        prev_dist_to_goal[i] = dist_to_goal;

        if (agent_command[i] == ExecutionCommand::GO) {
            if (!env->staged_actions[i].empty() &&
                env->staged_actions[i].front() == Action::FW) {
                m_go_fw++;
                // Bucket by dist
                if (dist_to_goal == 0) m_go_fw_d0++;
                else if (dist_to_goal <= 2) m_go_fw_d12++;
                else if (dist_to_goal <= 5) m_go_fw_d35++;
                else m_go_fw_d6p++;
                // Check if this FW is productive (moves closer to goal)
                if (!env->goal_locations[i].empty()) {
                    int goal_loc = env->goal_locations[i][0].first;
                    int cur_loc = env->system_states[i].location;
                    int orient = env->system_states[i].orientation;
                    int moves_check[4] = {1, env->cols, -1, -env->cols};
                    int next_loc = cur_loc + moves_check[orient];
                    int cols = env->cols;
                    int cur_dist = std::abs(cur_loc/cols - goal_loc/cols)
                                 + std::abs(cur_loc%cols - goal_loc%cols);
                    int next_dist = std::abs(next_loc/cols - goal_loc/cols)
                                  + std::abs(next_loc%cols - goal_loc%cols);
                    if (next_dist < cur_dist) m_productive_fw++;
                    else m_unproductive_fw++;
                }
            } else
                m_go_rot++;
            // End of wait streak — classify duration
            if (wait_streak[i] > 0) {
                if (wait_streak[i] <= 10) m_wait_short++;
                else if (wait_streak[i] <= 30) m_wait_mid++;
                else m_wait_long++;
                // S3: track STOP→GO transition delay
                if (wait_streak[i] == 1) m_go_after_1t++;
                else if (wait_streak[i] == 2) m_go_after_2t++;
                else if (wait_streak[i] <= 5) m_go_after_3_5t++;
                else m_go_after_6plus++;
                wait_streak[i] = 0;
            }
        } else {
            if (env->staged_actions[i].empty()) {
                m_stop_idle++;
            } else {
                m_stop_tpg++;
                // Bucket STOP_TPG by dist to goal
                if (dist_to_goal == 0) m_stop_d0++;
                else if (dist_to_goal <= 2) m_stop_d12++;
                else if (dist_to_goal <= 5) m_stop_d35++;
                else m_stop_d6p++;
            }
            wait_streak[i]++;
        }
    }
    m_ticks++;

    // === CONGESTION HEATMAP (cell-level + corridor-level) ===
    static std::vector<long long> cell_stop_count;
    static std::vector<long long> cell_stop_tpg_count;
    if (static_cast<int>(cell_stop_count.size()) != static_cast<int>(env->map.size())) {
        cell_stop_count.assign(env->map.size(), 0);
        cell_stop_tpg_count.assign(env->map.size(), 0);
    }
    for (int i = 0; i < env->num_of_agents; i++) {
        int loc = env->system_states[i].location;
        if (agent_command[i] != ExecutionCommand::GO) {
            cell_stop_count[loc]++;
            if (!env->staged_actions[i].empty())
                cell_stop_tpg_count[loc]++;
        }
    }

    // === TPG GHOST ANALYSIS (every 500 ticks, heavy — skip in competition) ===
    if (ENABLE_DETAILED_TELEMETRY && m_ticks % 500 == 0) {
        // For each TPG queue, check each entry:
        // - Is the agent actually at or near this cell?
        // - How long has this entry been the front without the agent arriving?
        int total_tpg_entries = 0;
        int ghost_entries = 0;           // agent real loc ≠ cell
        int ghost_front_entries = 0;     // ghost AND is front of queue
        int total_queued_cells = 0;      // cells with non-empty TPG
        int max_queue_depth = 0;
        int agents_blocked_by_ghost = 0; // agents whose STOP is caused by ghost front

        // Per-agent: is this agent a ghost somewhere?
        std::unordered_set<int> ghost_agents;

        for (int loc = 0; loc < static_cast<int>(tpg.size()); loc++) {
            if (tpg[loc].empty()) continue;
            total_queued_cells++;
            int depth = static_cast<int>(tpg[loc].size());
            if (depth > max_queue_depth) max_queue_depth = depth;

            bool front_is_ghost = false;
            int pos = 0;
            for (const auto& entry : tpg[loc]) {
                int agent = entry.agent_id;
                total_tpg_entries++;
                int real_loc = env->system_states[agent].location;
                bool is_ghost = (real_loc != loc);

                // Also check if agent is mid-transit TOWARD this cell
                if (is_ghost && env->system_states[agent].counter.count > 0) {
                    int moves_arr[4] = {1, env->cols, -1, -env->cols};
                    int target = real_loc + moves_arr[env->system_states[agent].orientation];
                    if (target == loc) is_ghost = false; // actually heading here
                }

                if (is_ghost) {
                    ghost_entries++;
                    ghost_agents.insert(agent);
                    if (pos == 0) {
                        ghost_front_entries++;
                        front_is_ghost = true;
                    }
                }
                pos++;
            }

            // Count agents blocked by this ghost front
            if (front_is_ghost && depth > 1) {
                agents_blocked_by_ghost += (depth - 1);
            }
        }

        // How far are ghosts from their TPG cell?
        int ghost_dist_sum = 0;
        for (int agent : ghost_agents) {
            int real = env->system_states[agent].location;
            int prev = previous_locations[agent];
            int cols = env->cols;
            ghost_dist_sum += std::abs(real / cols - prev / cols)
                            + std::abs(real % cols - prev % cols);
        }

        std::cerr << "[TPGGhostAnalysis] ticks=" << m_ticks
                  << " total_entries=" << total_tpg_entries
                  << " ghost_entries=" << ghost_entries
                  << " (" << (total_tpg_entries > 0 ? 100.0*ghost_entries/total_tpg_entries : 0) << "%)"
                  << " ghost_fronts=" << ghost_front_entries
                  << " queued_cells=" << total_queued_cells
                  << " max_depth=" << max_queue_depth
                  << " blocked_by_ghost=" << agents_blocked_by_ghost
                  << " ghost_agents=" << ghost_agents.size()
                  << " avg_ghost_dist=" << (ghost_agents.size() > 0 ? ghost_dist_sum / static_cast<int>(ghost_agents.size()) : 0)
                  << std::endl;
    }

    // === STAGED ACTIONS HEALTH (heavy) ===
    if (ENABLE_DETAILED_TELEMETRY && m_ticks % 500 == 0) {
        int staged_empty = 0, staged_1 = 0, staged_2plus = 0;
        int total_staged = 0;
        for (int i = 0; i < env->num_of_agents; i++) {
            int sz = static_cast<int>(env->staged_actions[i].size());
            total_staged += sz;
            if (sz == 0) staged_empty++;
            else if (sz == 1) staged_1++;
            else staged_2plus++;
        }

        // predict vs system location divergence summary
        int drift_count = 0;
        int max_drift = 0;
        for (int i = 0; i < env->num_of_agents; i++) {
            int pred_loc = predicted_states[i].location;
            int sys_loc = env->system_states[i].location;
            if (pred_loc != sys_loc) {
                drift_count++;
                int cols = env->cols;
                int d = std::abs(pred_loc/cols - sys_loc/cols)
                      + std::abs(pred_loc%cols - sys_loc%cols);
                if (d > max_drift) max_drift = d;
            }
        }

        std::cerr << "[StagedHealth] ticks=" << m_ticks
                  << " empty=" << staged_empty
                  << " depth1=" << staged_1
                  << " depth2+=" << staged_2plus
                  << " total_actions=" << total_staged
                  << " drift_agents=" << drift_count
                  << " max_drift=" << max_drift
                  << std::endl;
    }

    if (m_ticks % 500 == 0) {
        long long total_cmds = static_cast<long long>(env->num_of_agents) * m_ticks;
        std::cerr << "[UtilMetrics] ticks=" << m_ticks
                  << " go_fw=" << (100.0*m_go_fw/total_cmds) << "%"
                  << " go_rot=" << (100.0*m_go_rot/total_cmds) << "%"
                  << " stop_idle=" << (100.0*m_stop_idle/total_cmds) << "%"
                  << " stop_tpg=" << (100.0*m_stop_tpg/total_cmds) << "%"
                  << " waits_short=" << m_wait_short
                  << " waits_mid=" << m_wait_mid
                  << " waits_long=" << m_wait_long
                  << " productive_fw=" << m_productive_fw
                  << " unproductive_fw=" << m_unproductive_fw
                  << " goal_hits=" << m_goal_hits
                  << " go_d0=" << m_go_fw_d0 << " go_d12=" << m_go_fw_d12
                  << " go_d35=" << m_go_fw_d35 << " go_d6p=" << m_go_fw_d6p
                  << " stop_d0=" << m_stop_d0 << " stop_d12=" << m_stop_d12
                  << " stop_d35=" << m_stop_d35 << " stop_d6p=" << m_stop_d6p
                  << " go_after_1t=" << m_go_after_1t
                  << " go_after_2t=" << m_go_after_2t
                  << " go_after_3_5t=" << m_go_after_3_5t
                  << " go_after_6plus=" << m_go_after_6plus
                  << std::endl;

        // Top 10 congested cells (by STOP_TPG count)
        std::vector<std::pair<long long, int>> cell_congestion;
        for (int c = 0; c < static_cast<int>(env->map.size()); c++) {
            if (cell_stop_tpg_count[c] > 0)
                cell_congestion.push_back({cell_stop_tpg_count[c], c});
        }
        std::sort(cell_congestion.rbegin(), cell_congestion.rend());

        std::cerr << "[CongestionMap] top10_cells:";
        for (int i = 0; i < std::min(10, static_cast<int>(cell_congestion.size())); i++) {
            int loc = cell_congestion[i].second;
            int r = loc / env->cols, c = loc % env->cols;
            int deg = 0;
            int dr[] = {0, 1, 0, -1}; int dc[] = {1, 0, -1, 0};
            for (int d = 0; d < 4; d++) {
                int nr = r + dr[d], nc = c + dc[d];
                if (nr >= 0 && nr < env->rows && nc >= 0 && nc < env->cols &&
                    env->map[nr * env->cols + nc] == 0) deg++;
            }
            bool is_corridor = (g_corridor_registry.is_active() &&
                                loc < static_cast<int>(g_corridor_registry.cell_to_corridor.size()) &&
                                g_corridor_registry.cell_to_corridor[loc] >= 0);
            std::cerr << " (" << r << "," << c << ")="
                      << cell_congestion[i].first
                      << "[deg" << deg
                      << (is_corridor ? ",COR" : "") << "]";
        }
        std::cerr << std::endl;

        // Corridor vs non-corridor STOP_TPG distribution
        if (g_corridor_registry.is_active()) {
            long long cor_stops = 0, noncor_stops = 0;
            long long cor_cells_with_stops = 0, noncor_cells_with_stops = 0;
            for (int c = 0; c < static_cast<int>(env->map.size()); c++) {
                if (cell_stop_tpg_count[c] == 0) continue;
                bool is_cor = (c < static_cast<int>(g_corridor_registry.cell_to_corridor.size()) &&
                               g_corridor_registry.cell_to_corridor[c] >= 0);
                if (is_cor) { cor_stops += cell_stop_tpg_count[c]; cor_cells_with_stops++; }
                else { noncor_stops += cell_stop_tpg_count[c]; noncor_cells_with_stops++; }
            }
            long long total_stops = cor_stops + noncor_stops;
            std::cerr << "[CongestionMap] corridor_stops=" << cor_stops
                      << " (" << (total_stops > 0 ? 100.0*cor_stops/total_stops : 0) << "%)"
                      << " noncorridor_stops=" << noncor_stops
                      << " (" << (total_stops > 0 ? 100.0*noncor_stops/total_stops : 0) << "%)"
                      << " cor_cells=" << cor_cells_with_stops
                      << " noncor_cells=" << noncor_cells_with_stops
                      << std::endl;
        }

        // Per-agent STOP_TPG distribution: how many agents are "stuck"?
        int agents_mostly_stopped = 0;  // >50% of time stopped
        int agents_severely_stopped = 0; // >70% of time stopped
        for (int i = 0; i < env->num_of_agents; i++) {
            float stop_rate = static_cast<float>(wait_streak[i]) / std::max(1LL, static_cast<long long>(m_ticks));
            // Approximate: use current wait streak as proxy for "stuckness"
            if (wait_streak[i] > static_cast<int>(m_ticks) * 0.5) agents_mostly_stopped++;
            if (wait_streak[i] > static_cast<int>(m_ticks) * 0.7) agents_severely_stopped++;
        }
        // Per-agent wait streak distribution
        int max_streak = 0;
        int streak_gt10 = 0, streak_gt30 = 0, streak_gt100 = 0;
        for (int i = 0; i < env->num_of_agents; i++) {
            if (wait_streak[i] > max_streak) max_streak = wait_streak[i];
            if (wait_streak[i] > 10) streak_gt10++;
            if (wait_streak[i] > 30) streak_gt30++;
            if (wait_streak[i] > 100) streak_gt100++;
        }
        std::cerr << "[CongestionMap] agents_long_wait(>30ticks)=" << m_wait_long
                  << " current_streak: max=" << max_streak
                  << " >10=" << streak_gt10
                  << " >30=" << streak_gt30
                  << " >100=" << streak_gt100
                  << std::endl;

        // Stuck cause classification for >30 tick agents
        {
            int cause_goal_sit = 0;      // at goal, no new task
            int cause_corridor = 0;      // in deg-2 cell, has staged
            int cause_intersection = 0;  // in deg3+ cell, has staged
            int cause_idle = 0;          // no staged actions

            std::vector<std::pair<int,int>> agent_streaks;
            for (int i = 0; i < env->num_of_agents; i++) {
                if (wait_streak[i] <= 30) continue;
                agent_streaks.push_back({wait_streak[i], i});

                int loc = env->system_states[i].location;
                bool has_staged = !env->staged_actions[i].empty();
                bool has_goal = (i < static_cast<int>(env->goal_locations.size()) &&
                                 !env->goal_locations[i].empty());
                bool at_goal = has_goal && (loc == env->goal_locations[i][0].first);
                int deg = 0;
                int dr[] = {0, 1, 0, -1}; int dc[] = {1, 0, -1, 0};
                int r = loc / env->cols, c = loc % env->cols;
                for (int dd = 0; dd < 4; dd++) {
                    int nr = r + dr[dd], nc = c + dc[dd];
                    if (nr >= 0 && nr < env->rows && nc >= 0 && nc < env->cols &&
                        env->map[nr * env->cols + nc] == 0) deg++;
                }

                if (!has_staged) cause_idle++;
                else if (at_goal) cause_goal_sit++;
                else if (deg == 2) cause_corridor++;
                else cause_intersection++;
            }
            int total_stuck30 = cause_goal_sit + cause_corridor + cause_intersection + cause_idle;
            if (total_stuck30 > 0) {
                std::cerr << "[StuckCause] >30t: total=" << total_stuck30
                          << " goal_sit=" << cause_goal_sit
                          << "(" << (100*cause_goal_sit/total_stuck30) << "%)"
                          << " corridor=" << cause_corridor
                          << "(" << (100*cause_corridor/total_stuck30) << "%)"
                          << " intersection=" << cause_intersection
                          << "(" << (100*cause_intersection/total_stuck30) << "%)"
                          << " idle=" << cause_idle
                          << "(" << (100*cause_idle/total_stuck30) << "%)"
                          << std::endl;
            }

            std::sort(agent_streaks.rbegin(), agent_streaks.rend());

            std::cerr << "[StuckAgents] top10:";
            for (int k = 0; k < std::min(10, static_cast<int>(agent_streaks.size())); k++) {
                int aid = agent_streaks[k].second;
                int streak_val = agent_streaks[k].first;
                int loc = env->system_states[aid].location;
                int r = loc / env->cols, c = loc % env->cols;
                int ori = env->system_states[aid].orientation;
                bool has_staged = !env->staged_actions[aid].empty();
                int deg = 0;
                int dr[] = {0, 1, 0, -1}; int dc[] = {1, 0, -1, 0};
                for (int d = 0; d < 4; d++) {
                    int nr = r + dr[d], nc = c + dc[d];
                    if (nr >= 0 && nr < env->rows && nc >= 0 && nc < env->cols &&
                        env->map[nr * env->cols + nc] == 0) deg++;
                }
                bool is_cor = (g_corridor_registry.is_active() &&
                               loc < static_cast<int>(g_corridor_registry.cell_to_corridor.size()) &&
                               g_corridor_registry.cell_to_corridor[loc] >= 0);

                // Find who's blocking this agent
                int blocker_id = -1;
                if (has_staged && env->staged_actions[aid].front() == Action::FW) {
                    int moves[4] = {1, env->cols, -1, -env->cols};
                    int target = loc + moves[ori];
                    if (target >= 0 && target < static_cast<int>(tpg.size()) &&
                        !tpg[target].empty()) {
                        blocker_id = tpg[target].front().agent_id;
                        if (blocker_id == aid) blocker_id = -2; // self
                    }
                }

                // Has goal?
                bool has_goal = (aid < static_cast<int>(env->goal_locations.size()) &&
                                 !env->goal_locations[aid].empty());
                int goal_loc = has_goal ? env->goal_locations[aid][0].first : -1;

                std::cerr << " a" << aid << ":" << streak_val << "t@("
                          << r << "," << c << ")d" << deg
                          << (is_cor ? "C" : "")
                          << (has_staged ? "S" : "I")  // S=staged(TPG block), I=idle
                          << "→b" << blocker_id;
                if (has_goal) {
                    int gr = goal_loc / env->cols, gc = goal_loc % env->cols;
                    std::cerr << " g(" << gr << "," << gc << ")";
                }
            }
            std::cerr << std::endl;
        }

        // TPG blocking chain analysis:
        // For each STOP agent, find who's at the front of their target cell's TPG queue.
        // That's the "blocker". Count how many agents each blocker blocks.
        std::unordered_map<int, int> blocker_count;  // agent_id → how many they block
        int tpg_stop_count = 0;
        int tpg_self_block = 0;  // agent blocked by itself (shouldn't happen)
        int tpg_chain_depth_sum = 0;

        for (int i = 0; i < env->num_of_agents; i++) {
            if (agent_command[i] == ExecutionCommand::GO) continue;
            if (env->staged_actions[i].empty()) continue;  // STOP_IDLE, not TPG

            tpg_stop_count++;
            // Find where this agent wants to go
            int target_loc = -1;
            if (!env->staged_actions[i].empty() &&
                env->staged_actions[i].front() == Action::FW) {
                int ori = env->system_states[i].orientation;
                int moves[4] = {1, env->cols, -1, -env->cols};
                target_loc = env->system_states[i].location + moves[ori];
            }

            if (target_loc >= 0 && target_loc < static_cast<int>(tpg.size()) &&
                !tpg[target_loc].empty()) {
                int blocker = tpg[target_loc].front().agent_id;
                if (blocker == i) {
                    tpg_self_block++;
                } else {
                    blocker_count[blocker]++;
                }

                // Measure chain depth: follow the blocking chain
                int chain = 0;
                int cur = blocker;
                std::unordered_set<int> visited_chain;
                while (cur >= 0 && cur < env->num_of_agents && chain < 20) {
                    if (visited_chain.count(cur)) break;
                    visited_chain.insert(cur);
                    if (agent_command[cur] == ExecutionCommand::GO) break;
                    // Find who blocks cur
                    int cur_target = -1;
                    if (!env->staged_actions[cur].empty() &&
                        env->staged_actions[cur].front() == Action::FW) {
                        int cori = env->system_states[cur].orientation;
                        int cmoves[4] = {1, env->cols, -1, -env->cols};
                        cur_target = env->system_states[cur].location + cmoves[cori];
                    }
                    if (cur_target >= 0 && cur_target < static_cast<int>(tpg.size()) &&
                        !tpg[cur_target].empty()) {
                        cur = tpg[cur_target].front().agent_id;
                        chain++;
                    } else {
                        break;
                    }
                }
                tpg_chain_depth_sum += chain;
            }
        }

        // Top blockers
        std::vector<std::pair<int,int>> top_blockers(blocker_count.begin(), blocker_count.end());
        std::sort(top_blockers.begin(), top_blockers.end(),
                  [](auto& a, auto& b) { return a.second > b.second; });

        std::cerr << "[TPG_Chain] stopped=" << tpg_stop_count
                  << " self_block=" << tpg_self_block
                  << " avg_chain=" << (tpg_stop_count > 0 ?
                     static_cast<float>(tpg_chain_depth_sum) / tpg_stop_count : 0.0f)
                  << " top_blockers:";
        for (int i = 0; i < std::min(5, static_cast<int>(top_blockers.size())); i++) {
            int bid = top_blockers[i].first;
            int bloc = env->system_states[bid].location;
            int br = bloc / env->cols, bc = bloc % env->cols;
            std::cerr << " a" << bid << "@(" << br << "," << bc << ")="
                      << top_blockers[i].second << "blocked";
        }
        std::cerr << std::endl;

        // Degree distribution of blocking locations
        int block_at_deg1 = 0, block_at_deg2 = 0, block_at_deg3 = 0, block_at_deg4 = 0;
        for (auto& [bid, cnt] : blocker_count) {
            int bloc = env->system_states[bid].location;
            int br = bloc / env->cols, bc = bloc % env->cols;
            int deg = 0;
            int dr[] = {0, 1, 0, -1}; int dc[] = {1, 0, -1, 0};
            for (int d = 0; d < 4; d++) {
                int nr = br + dr[d], nc = bc + dc[d];
                if (nr >= 0 && nr < env->rows && nc >= 0 && nc < env->cols &&
                    env->map[nr * env->cols + nc] == 0) deg++;
            }
            if (deg <= 1) block_at_deg1 += cnt;
            else if (deg == 2) block_at_deg2 += cnt;
            else if (deg == 3) block_at_deg3 += cnt;
            else block_at_deg4 += cnt;
        }
        int total_blocked = block_at_deg1 + block_at_deg2 + block_at_deg3 + block_at_deg4;
        if (total_blocked > 0) {
            std::cerr << "[TPG_Chain] blocked_at: deg1="
                      << (100.0*block_at_deg1/total_blocked) << "% deg2="
                      << (100.0*block_at_deg2/total_blocked) << "% deg3="
                      << (100.0*block_at_deg3/total_blocked) << "% deg4="
                      << (100.0*block_at_deg4/total_blocked) << "%"
                      << std::endl;
        }
        // === STAGE 1: DRIFT & SUSPECT-FRONT METRICS (read-only) ===
        int moves_s1[4] = {1, env->cols, -1, -env->cols};

        // --- [PredSysDrift] ---
        int drift_total = 0, drift_loc_only = 0, drift_ori_only = 0, drift_both = 0;
        int drift_mid_action = 0, drift_counter_frozen = 0;
        int drift_dist_sum = 0, drift_max_dist = 0;
        for (int i = 0; i < env->num_of_agents; i++) {
            if (static_cast<int>(predicted_states.size()) <= i) break;
            int ploc = predicted_states[i].location;
            int sloc = env->system_states[i].location;
            int pori = predicted_states[i].orientation;
            int sori = env->system_states[i].orientation;
            int pr = ploc / env->cols, pc = ploc % env->cols;
            int sr = sloc / env->cols, sc = sloc % env->cols;
            int loc_dist = abs(pr - sr) + abs(pc - sc);
            bool ori_match = (pori == sori);
            bool is_mid = (env->system_states[i].counter.count > 0);

            if (is_mid) {
                drift_mid_action++;
                if (env->system_states[i].moveType == State::None &&
                    env->system_states[i].counter.count > 0)
                    drift_counter_frozen++;
                continue; // mid-action: not counted as drifted
            }
            if (loc_dist == 0 && ori_match) continue; // full match
            drift_total++;
            if (loc_dist > 0 && ori_match) drift_loc_only++;
            else if (loc_dist == 0 && !ori_match) drift_ori_only++;
            else drift_both++;
            drift_dist_sum += loc_dist;
            if (loc_dist > drift_max_dist) drift_max_dist = loc_dist;
        }
        std::cerr << "[PredSysDrift] drifted=" << drift_total
                  << "/" << env->num_of_agents
                  << " loc_only=" << drift_loc_only
                  << " ori_only=" << drift_ori_only
                  << " both=" << drift_both
                  << " mid_action=" << drift_mid_action
                  << " counter_frozen=" << drift_counter_frozen
                  << " avg_loc_dist=" << (drift_total > 0 ?
                     static_cast<float>(drift_dist_sum) / drift_total : 0.0f)
                  << " max=" << drift_max_dist
                  << std::endl;

        // --- [QueueAge] ---
        int stale_30 = 0, stale_100 = 0, stale_300 = 0;
        int max_front_age = 0;
        for (int loc = 0; loc < static_cast<int>(tpg.size()); loc++) {
            if (tpg[loc].empty()) continue;
            int age = static_cast<int>(m_ticks) - tpg_front_tracker[loc].second;
            if (age > 30) stale_30++;
            if (age > 100) stale_100++;
            if (age > 300) stale_300++;
            if (age > max_front_age) max_front_age = age;
        }
        std::cerr << "[QueueAge] stale>30=" << stale_30
                  << " >100=" << stale_100
                  << " >300=" << stale_300
                  << " max=" << max_front_age
                  << std::endl;

        // --- [TPGDepth] ---
        static long long prev_total_entries = 0;
        long long total_tpg_entries = 0;
        int max_queue_len = 0;
        int nonempty_queues = 0;
        int queues_gt5 = 0, queues_gt10 = 0, queues_gt20 = 0;
        int entries_deg2 = 0, entries_deg3 = 0, entries_deg4 = 0;
        for (int loc = 0; loc < static_cast<int>(tpg.size()); loc++) {
            int sz = static_cast<int>(tpg[loc].size());
            total_tpg_entries += sz;
            if (sz > max_queue_len) max_queue_len = sz;
            if (sz > 0) nonempty_queues++;
            if (sz > 5) queues_gt5++;
            if (sz > 10) queues_gt10++;
            if (sz > 20) queues_gt20++;
            if (sz > 0) {
                int r = loc / env->cols, c_loc = loc % env->cols;
                int deg = 0;
                int dr[] = {0, 1, 0, -1}; int dc[] = {1, 0, -1, 0};
                for (int d = 0; d < 4; d++) {
                    int nr = r + dr[d], nc = c_loc + dc[d];
                    if (nr >= 0 && nr < env->rows && nc >= 0 && nc < env->cols &&
                        env->map[nr * env->cols + nc] == 0) deg++;
                }
                if (deg <= 2) entries_deg2 += sz;
                else if (deg == 3) entries_deg3 += sz;
                else entries_deg4 += sz;
            }
        }
        long long tpg_delta = total_tpg_entries - prev_total_entries;
        prev_total_entries = total_tpg_entries;
        std::cerr << "[TPGDepth] total=" << total_tpg_entries
                  << " delta=" << (tpg_delta >= 0 ? "+" : "") << tpg_delta
                  << " per_agent=" << static_cast<float>(total_tpg_entries) / env->num_of_agents
                  << " max_q=" << max_queue_len
                  << " q>5=" << queues_gt5 << " q>10=" << queues_gt10
                  << " q>20=" << queues_gt20
                  << " deg2=" << entries_deg2 << " deg3=" << entries_deg3
                  << " deg4=" << entries_deg4
                  << std::endl;

        // --- [SuspectFront] + [CausalCheck] ---
        // For each STOP_TPG agent, classify the blocker at tpg[target].front()
        int suspect_count = 0, live_count = 0;
        int suspect_max_age = 0, suspect_max_overshoot = 0;
        int fp_window_limit = 0; // criterion 1 passed but staged prefix too short to be conclusive
        std::unordered_set<int> suspect_cells;

        for (int i = 0; i < env->num_of_agents; i++) {
            if (agent_command[i] == ExecutionCommand::GO) continue;
            if (env->staged_actions[i].empty()) continue;
            if (env->staged_actions[i].front() != Action::FW) continue;

            int ori = env->system_states[i].orientation;
            int target = env->system_states[i].location + moves_s1[ori];
            if (target < 0 || target >= static_cast<int>(tpg.size())) continue;
            if (tpg[target].empty()) continue;

            int blocker = tpg[target].front().agent_id;
            if (blocker == i) continue;

            // --- Criterion 0: mid-action exclusion ---
            if (env->system_states[blocker].counter.count > 0) {
                live_count++;
                continue;
            }

            // --- Criterion 1: head_age > expected travel + slack ---
            int head_age = static_cast<int>(m_ticks) - tpg_front_tracker[target].second;
            int bloc_loc = env->system_states[blocker].location;
            int bloc_r = bloc_loc / env->cols, bloc_c = bloc_loc % env->cols;
            int tgt_r = target / env->cols, tgt_c = target % env->cols;
            int mdist = abs(bloc_r - tgt_r) + abs(bloc_c - tgt_c);
            int action_ticks = std::max(1, env->max_counter);
            int expected = mdist * action_ticks + 2 * action_ticks;

            if (head_age <= expected) {
                live_count++;
                continue;
            }

            // --- Criterion 2: staged prefix does not approach target ---
            bool approaching = false;
            {
                int sim_loc = bloc_loc;
                int sim_ori = env->system_states[blocker].orientation;
                int sim_dist = mdist;
                const auto& bstaged = env->staged_actions[blocker];
                int steps = std::min(5, static_cast<int>(bstaged.size()));
                if (steps < 5) fp_window_limit++; // short prefix, less conclusive
                for (int s = 0; s < steps; s++) {
                    if (bstaged[s] == Action::FW) sim_loc += moves_s1[sim_ori];
                    else if (bstaged[s] == Action::CR) sim_ori = (sim_ori + 1) % 4;
                    else if (bstaged[s] == Action::CCR) sim_ori = (sim_ori + 3) % 4;
                }
                int end_r = sim_loc / env->cols, end_c = sim_loc % env->cols;
                int end_dist = abs(end_r - tgt_r) + abs(end_c - tgt_c);
                if (end_dist < sim_dist) approaching = true;
            }
            if (approaching) {
                live_count++;
                continue;
            }

            // Both criteria met: suspect
            suspect_count++;
            suspect_cells.insert(target);
            int overshoot = head_age - expected;
            if (head_age > suspect_max_age) suspect_max_age = head_age;
            if (overshoot > suspect_max_overshoot) suspect_max_overshoot = overshoot;
        }

        int total_fronts = suspect_count + live_count;
        if (total_fronts > 0) {
            std::cerr << "[SuspectFront] suspect=" << suspect_count
                      << " (" << (100.0 * suspect_count / total_fronts) << "%)"
                      << " live=" << live_count
                      << " max_head_age=" << suspect_max_age
                      << " max_overshoot=" << suspect_max_overshoot
                      << " fp_window_limit=" << fp_window_limit
                      << std::endl;
        } else {
            std::cerr << "[SuspectFront] no STOP_TPG+FW agents this tick" << std::endl;
        }

        // --- [CausalCheck] ---
        int stop_at_suspect = 0, stop_at_live = 0;
        for (int i = 0; i < env->num_of_agents; i++) {
            if (agent_command[i] == ExecutionCommand::GO) continue;
            if (env->staged_actions[i].empty()) continue;
            if (env->staged_actions[i].front() != Action::FW) continue;

            int ori = env->system_states[i].orientation;
            int target = env->system_states[i].location + moves_s1[ori];
            if (suspect_cells.count(target)) stop_at_suspect++;
            else stop_at_live++;
        }
        int stop_total = stop_at_suspect + stop_at_live;
        std::cerr << "[CausalCheck] stop_at_suspect=" << stop_at_suspect
                  << " stop_at_live=" << stop_at_live
                  << " suspect_pct=" << (stop_total > 0 ?
                     100.0 * stop_at_suspect / stop_total : 0.0)
                  << "%" << std::endl;
        // === END STAGE 1 METRICS ===
    }
    // === END UTILIZATION METRICS ===
}

bool Executor::mcp(int agent_id, vector<bool> & curr_decision, std::vector<ExecutionCommand> & agent_command)
{
    if (env->staged_actions[agent_id].empty())
    {
        agent_command[agent_id] = ExecutionCommand::STOP;
        curr_decision[agent_id] = true;
        return false;
    }
    else if (env->staged_actions[agent_id].front() != Action::FW)
    {
        agent_command[agent_id] = ExecutionCommand::GO;
        curr_decision[agent_id] = true;
        return false;
    }
    else
    {
        int moves[4] = {1, env->cols, -1, -env->cols};
        int curr_location = env->system_states[agent_id].location;
        int curr_orientation = env->system_states[agent_id].orientation;
        int next_location = curr_location + moves[curr_orientation];
        // E4: prune stale before checking front
        prune_stale_front(tpg[next_location]);
        if (tpg[next_location].empty() || tpg[next_location].front().agent_id == agent_id)
        {
            agent_command[agent_id] = ExecutionCommand::GO;
            curr_decision[agent_id] = true;
            return true;
        }
        else
        {
            // Ghost MCP REVERTED: issuing GO past ghost fronts caused -241 tasks.
            // TPG ordering is a coupled system; skipping the front breaks
            // downstream queue invariants even though ActionModel prevents
            // physical collisions. The cascading effect is worse than waiting.
            agent_command[agent_id] = ExecutionCommand::STOP;
            curr_decision[agent_id] = true;
            return false;
        }
    }
}

// ============================================================
// Stage 2: Rotate suspect ghost fronts to back of TPG queue
// Feature-flagged by ENABLE_TPG_ROTATION_EXPERIMENT in const.h
// ============================================================
void Executor::rotate_suspect_fronts(long long current_tick)
{
#if ENABLE_TPG_ROTATION_EXPERIMENT
    static int rot_total = 0;
    static int rot_fp_avoided = 0;
    int rotations = 0;
    int fp_avoided = 0;
    int moves_rt[4] = {1, env->cols, -1, -env->cols};

    for (int loc = 0; loc < static_cast<int>(tpg.size()); loc++)
    {
        if (tpg[loc].size() < 2) continue;

        int front_agent = tpg[loc].front().agent_id;

        // Guard: do NOT rotate at agent's physical cell
        if (loc == previous_locations[front_agent]) continue;

        // Criterion 0: mid-action exclusion (counter > 0)
        if (env->system_states[front_agent].counter.count > 0) continue;

        // Criterion 1: head_age > expected travel + slack
        int age = static_cast<int>(current_tick) - tpg_front_tracker[loc].second;

        int bloc_loc = env->system_states[front_agent].location;
        int br = bloc_loc / env->cols, bc = bloc_loc % env->cols;
        int lr = loc / env->cols, lc = loc % env->cols;
        int mdist = std::abs(br - lr) + std::abs(bc - lc);
        int action_ticks = std::max(1, env->max_counter);
        int expected = mdist * action_ticks + 2 * action_ticks;

        if (age <= expected) continue;

        // Criterion 2: staged prefix does not approach
        bool approaching = false;
        {
            int sim_loc = bloc_loc;
            int sim_ori = env->system_states[front_agent].orientation;
            int start_dist = mdist;
            const auto& bstaged = env->staged_actions[front_agent];
            int steps = std::min(5, static_cast<int>(bstaged.size()));
            for (int s = 0; s < steps; s++) {
                if (bstaged[s] == Action::FW) sim_loc += moves_rt[sim_ori];
                else if (bstaged[s] == Action::CR) sim_ori = (sim_ori + 1) % 4;
                else if (bstaged[s] == Action::CCR) sim_ori = (sim_ori + 3) % 4;
            }
            int end_r = sim_loc / env->cols, end_c = sim_loc % env->cols;
            int end_dist = std::abs(end_r - lr) + std::abs(end_c - lc);
            if (end_dist < start_dist) approaching = true;
        }
        if (approaching) {
            fp_avoided++;
            continue;
        }

        // Rotate: move front to back
        int suspect_id = tpg[loc].front().agent_id;
        tpg[loc].pop_front();
        tpg[loc].push_back(suspect_id);
        tpg_front_tracker[loc] = {tpg[loc].front().agent_id, static_cast<int>(current_tick)};

        rotations++;
    }

    rot_total += rotations;
    rot_fp_avoided += fp_avoided;

    if (rotations > 0) {
        std::cerr << "[TPGRotation] rotated=" << rotations
                  << " fp_avoided=" << fp_avoided
                  << " cumulative=" << rot_total
                  << std::endl;
    }
#else
    (void)current_tick;
#endif
}
