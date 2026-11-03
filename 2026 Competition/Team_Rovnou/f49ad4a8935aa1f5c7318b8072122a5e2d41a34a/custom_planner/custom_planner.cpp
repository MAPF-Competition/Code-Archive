// Custom planner: replicated from default_planner/planner.cpp.
// Only change: calls custom_frank_wolfe/custom_update_traj instead of DefaultPlanner versions.
// All PIBT, heuristic, state management logic is identical to the original.

#include "custom_planner.h"
#include "custom_flow.h"
#include "intervention_evaluator.h"
#include "heuristics.h"
#include "SharedEnv.h"
#include "pibt.h"
#include "flow.h"
#include "const.h"
#include "CorridorRegistry.h"
#include "gb_v0_model.h"
#include "serving_window_controller.h"
#include "corridor_admission.h"
#include "forked_pibt.h"
#include "hotspot_repair.h"
#include "corridor_metrics.h"
#include <iostream>
#include <algorithm>
#include <cassert>

// Phase 1-4: Global controller instances for corridor traffic control.
// All nullptr/uninitialized when flags are OFF.
ServingWindowController* g_serving_controller = nullptr;
static ServingWindowController g_serving_controller_instance;
static AdmissionController g_admission_instance;
static bool g_corridor_control_initialized = false;

// v3 Phase 0: Corridor metrics tracker
static CorridorMetricsTracker g_corridor_metrics;
static bool g_metrics_initialized = false;

// v3 Phase 1: Adaptive guide cost
#include "adaptive_guide_cost.h"
static AdaptiveGuideCost g_adaptive_guide_instance;
AdaptiveGuideCost* g_adaptive_guide = nullptr;

// v3 Phase 2: Hotspot corridor solver
#include "hotspot_solver.h"
static HotspotSolver g_hotspot_solver;

// v3 Phase 2b: Neighborhood solver + seed planner (unified B+C) — DEPRECATED
#include "neighborhood_solver.h"
#include "seed_planner.h"
static std::unordered_set<int> g_seeded_agents;

// v4 Phase 2c: PIBT preference features
#include "pibt_features.h"
#include "execution_aware.h"
#include "joint_solver.h"
static PIBTPreferenceContext g_pibt_pref_ctx;
static ExecutionAwareContext g_exec_ctx;

// v5 Phase 3: Joint solver preferences (global, set before PIBT loop)
extern std::unordered_map<int, int> g_joint_preferred;

namespace CustomPlanner {

using namespace DefaultPlanner;

// ============================================================
// Planner state (mirrors default_planner/planner.cpp statics)
// ============================================================
static std::vector<int> decision;
static std::vector<int> prev_decision;
static std::vector<double> p;
static std::vector<State> prev_states;
static std::vector<State> next_states;
static std::vector<int> ids;
static std::vector<double> p_copy;
static std::vector<bool> occupied;
static std::vector<DCR> decided;
static std::vector<bool> checked;
static std::vector<bool> require_guide_path;
static std::vector<int> dummy_goals;

// v3 Phase 2: Evacuation override channel (persistent across multi-step)
static std::vector<bool> evacuation_override;
static std::vector<int> evacuation_target;
static TrajLNS* trajLNS_ptr = nullptr;
static std::mt19937 mt1;

// === Selective retreat state ===
// Agents stuck for RETREAT_THRESHOLD+ planning cycles get their task
// changed to the nearest intersection, with guide path recomputed.
// This causes PIBT to move them backward out of congested corridors.
// Unit test: selective_retreat_test.cpp showed +12% stuck reduction.
static constexpr int RETREAT_THRESHOLD = 5;
static std::vector<int> retreat_last_location;
static std::vector<int> retreat_stuck_cycles;
static std::vector<bool> retreat_active;
static std::vector<int> retreat_original_goal;

// === Intervention evaluator state ===
// Stalled detection uses system_states (real) for counter/moveType/delay.
static std::vector<int> eval_prev_locations;
static std::vector<bool> eval_stalled;
static std::vector<int> eval_stall_streak;

// Activation: warehouse/sortation only.
static bool g_eval_active = false;

// Refuge override: persists within 1 planning episode (num_steps=2).
// Cleared at plan() end.
static std::vector<bool> eval_refuge_override;
static std::vector<int> eval_refuge_target;

// Cooldown: per-agent, decremented each planning cycle.
// Agent cannot be intervened while cooldown > 0.
static constexpr int EVAL_COOLDOWN_CYCLES = 5;
static std::vector<int> eval_cooldown;

// Max interventions per episode (base, overridden by adaptive cap).
static constexpr int EVAL_MAX_INTERVENTIONS_BASE = 3;

// Priority boost for applied GOAL_BLOCKER (overrides PRI_ONLY -5).
// Miss analysis: 90% adjacent+free but didn't move → priority issue.
// 0 = neutralize reduction only. >0 = active boost.
static constexpr double EVAL_BLOCKER_BOOST = -5.0;

// Phase 5: Adaptive cap — scale with blocker count.
// Unit test: adaptive_cap_test.cpp (14/14 pass).
static int adaptive_cap(int blocker_count) {
    if (blocker_count == 0) return 0;
    return std::max(1, std::min(5, blocker_count / 4));
}

// Level 2 mode: use best-degree refuge instead of scorer.
static constexpr bool EVAL_LEVEL2_MODE = false;

// V2 mode: template instantiation + global ranking + abstain.
// When true, replaces V1 assign_interventions with v2 pipeline.
static constexpr bool EVAL_V2_MODE = false;  // V2 OFF: V1 mean=454 > V2 mean=442. V2 kept as dataset collector.

// Shadow GB inference: log model p_success alongside heuristic score.
static constexpr bool SHADOW_GB_INFERENCE = true;

// High-confidence override: when gb_score >= threshold AND model disagrees
// with V1, use model's choice instead. Limited to GOAL_BLOCKER only.
static constexpr bool GB_OVERRIDE_ENABLED = true;
static constexpr float GB_OVERRIDE_THRESHOLD = 0.7f;

// Phase 6: Refuge quality memory keyed by (cell, scenario).
// Unit test: refuge_quality_memory_test.cpp (12/12 pass).
struct RefugeKey {
    int cell;
    int scenario;  // 0=GOAL_BLOCKER, 1=MUTUAL
    bool operator==(const RefugeKey& o) const {
        return cell == o.cell && scenario == o.scenario;
    }
};
struct RefugeKeyHash {
    size_t operator()(const RefugeKey& k) const {
        return std::hash<int>()(k.cell) ^ (std::hash<int>()(k.scenario) << 16);
    }
};
struct RefugeHistory {
    int successes = 0;
    int failures = 0;
    static constexpr int MIN_SAMPLES = 3;
    float penalty() const {
        if (successes + failures < MIN_SAMPLES) return 0.0f;
        return static_cast<float>(failures) /
               static_cast<float>(successes + failures);
    }
};
static std::unordered_map<RefugeKey, RefugeHistory, RefugeKeyHash> g_refuge_memory;
static constexpr float REFUGE_MEMORY_WEIGHT = 3.0f;  // penalty multiplier in scorer

// Phase L2: 2-arm contextual bandit (shadow mode: log only, no decision override).
// Unit test: contextual_bandit_test.cpp (25/25 pass).
struct BanditBucket {
    float alpha_apply = 1.0f, beta_apply = 1.0f;
    float alpha_skip = 1.0f, beta_skip = 1.0f;
};
static constexpr int BANDIT_N_SCENARIO = 3;
static constexpr int BANDIT_N_STALL = 4;
static constexpr int BANDIT_N_OCC = 3;
static constexpr int BANDIT_N_MAP = 5;
static constexpr int BANDIT_N_BUCKETS = BANDIT_N_SCENARIO * BANDIT_N_STALL * BANDIT_N_OCC * BANDIT_N_MAP;
static std::vector<BanditBucket> g_bandit_buckets;
static std::mt19937 g_bandit_rng(42);
static bool g_bandit_initialized = false;
// Shadow mode: bandit logs decisions but does not override hand-crafted gating.
static constexpr bool BANDIT_SHADOW_MODE = true;

static int bandit_bucket_index(int scenario, int stall_bucket, int occ_bucket, int map_type) {
    return scenario * (BANDIT_N_STALL * BANDIT_N_OCC * BANDIT_N_MAP)
         + stall_bucket * (BANDIT_N_OCC * BANDIT_N_MAP)
         + occ_bucket * BANDIT_N_MAP
         + map_type;
}
static int bandit_stall_bucket(int streak) {
    if (streak <= 0) return 0;
    if (streak <= 2) return 1;
    if (streak <= 5) return 2;
    return 3;
}
static int bandit_occ_bucket(float occ) {
    if (occ < 0.33f) return 0;
    if (occ < 0.66f) return 1;
    return 2;
}
static int bandit_map_type(const std::string& name) {
    if (name.find("random") != std::string::npos) return 0;
    if (name.find("paris") != std::string::npos || name.find("Paris") != std::string::npos) return 1;
    if (name.find("brc") != std::string::npos) return 2;
    if (name.find("warehouse") != std::string::npos) return 3;
    if (name.find("sortation") != std::string::npos) return 4;
    return 0;
}
static float bandit_sample_beta(float alpha, float beta) {
    std::gamma_distribution<float> ga(alpha, 1.0f);
    std::gamma_distribution<float> gb(beta, 1.0f);
    float x = ga(g_bandit_rng);
    float y = gb(g_bandit_rng);
    return x / (x + y + 1e-10f);
}
static int g_bandit_map_type_cached = 0;

// === Outcome tracking ===
// Records each intervention and checks outcome after N cycles.
enum class BlockerScenario { GOAL_BLOCKER, MUTUAL_AT_GOAL, MOVING_NEIGHBOR, UNKNOWN };

struct InterventionRecord {
    int cycle;
    int blocker;
    int refuge;
    float score;
    BlockerScenario scenario;
    bool applied;
    int blocker_loc;
    int stall_at_intervention;
    // Bucket info
    int corridor_id;       // -1 if not in corridor
    int cascade_1hop;      // stalled/blocked neighbors (1-hop)
    int cascade_2hop;      // stalled/blocked in 2-hop neighborhood
    bool at_intersection;  // blocker at deg>=3
    // Outcome
    int outcome_cycle;
    bool blocker_moved;
    int local_stuck_delta;
    // Miss analysis (filled at record creation + outcome check)
    bool refuge_occupied_at_check;
    bool guide_path_was_recomputed;
    int blocker_degree;
    int refuge_degree;
    // 1-step reachability (filled at record creation)
    bool refuge_is_adjacent;         // refuge is direct neighbor of blocker
    bool adjacent_cell_free;         // the cell between blocker and refuge is free
    int n_free_neighbors;            // how many of blocker's neighbors are free
};

static std::vector<InterventionRecord> eval_outcome_log;
static constexpr int OUTCOME_CHECK_DELAY = 5; // check outcome after 5 cycles
static constexpr int OUTCOME_LOG_MAX = 500;   // max records to keep

// === EVOUT: multi-horizon outcome queue ===
// record_id = context_id:blocker_id:target_cell (unique per intervention)
// Check at 5 and 20 cycles. Output EVOUT line when 20-cycle check is done.
struct EVOUTRecord {
    long long record_id;    // join key with EVLOG
    long long context_id;
    int blocker;
    int target_cell;
    int blocker_loc;
    long long apply_cycle;
    // 5-cycle outcome
    bool checked_5 = false;
    bool moved_5 = false;
    bool improved_5 = false;
    bool refuge_occ_5 = false;
    // 20-cycle outcome
    bool checked_20 = false;
    bool moved_20 = false;
    bool improved_20 = false;
    int release_gain_20 = 0;
    int local_stalled_at_apply = 0;  // baseline for gain calculation
};
static std::deque<EVOUTRecord> evout_queue;
static constexpr int EVOUT_MAX = 2000;

static void update_eval_stalled(SharedEnvironment* env, int num_agents) {
    if (static_cast<int>(eval_prev_locations.size()) != num_agents) {
        eval_prev_locations.assign(num_agents, -1);
        eval_stalled.assign(num_agents, false);
        eval_stall_streak.assign(num_agents, 0);
    }
    for (int i = 0; i < num_agents; i++) {
        const State& real = env->system_states[i];
        int loc = real.location;
        bool loc_same = (loc == eval_prev_locations[i]);
        bool had_staged = !env->staged_actions[i].empty();
        bool in_progress = (real.counter.count > 0) ||
                           (real.moveType != State::None);
        bool in_delay = real.delay.inDelay;

        eval_stalled[i] = loc_same && had_staged && !in_progress && !in_delay;
        eval_stall_streak[i] = eval_stalled[i] ? eval_stall_streak[i] + 1 : 0;
        eval_prev_locations[i] = loc;
    }
}

// BFS to nearest cell with degree >= 3 (intersection/aisle junction).
static int find_nearest_intersection(SharedEnvironment* env, Neighbors& neighbors, int start) {
    if (neighbors[start].size() >= 3) return start;
    std::vector<bool> visited(env->map.size(), false);
    std::deque<int> q; q.push_back(start); visited[start] = true;
    while (!q.empty()) {
        int cur = q.front(); q.pop_front();
        if (neighbors[cur].size() >= 3) return cur;
        for (size_t i = 0; i < neighbors[cur].size(); i++) {
            int nb = neighbors[cur][i];
            if (!visited[nb]) { visited[nb] = true; q.push_back(nb); }
        }
    }
    return start;  // no intersection found (shouldn't happen on warehouse)
}

// ============================================================
// Helper: rollout_next_state (identical to original)
// ============================================================
static State rollout_next_state(const State& state, Action action,
                                const SharedEnvironment* env) {
    State next = state;
    next.timestep = state.timestep + 1;

    if (action == Action::CR) {
        next.orientation = (state.orientation + 1) % 4;
        return next;
    }
    if (action == Action::CCR) {
        next.orientation = (state.orientation + 3) % 4;
        return next;
    }
    if (action != Action::FW) {
        return next;
    }

    int delta = 0;
    if (state.orientation == 0) delta = 1;
    if (state.orientation == 1) delta = env->cols;
    if (state.orientation == 2) delta = -1;
    if (state.orientation == 3) delta = -env->cols;

    int next_loc = state.location + delta;
    if (next_loc >= 0 && next_loc < static_cast<int>(env->map.size()) &&
        validateMove(state.location, next_loc, env)) {
        next.location = next_loc;
    }
    return next;
}

// ============================================================
// Helper: initialize_dummy_goals_if_needed (identical)
// ============================================================
static void initialize_dummy_goals_if_needed(SharedEnvironment* env) {
    if (env->curr_timestep != 0)
        return;
    dummy_goals.resize(env->num_of_agents);
    for (int i = 0; i < env->num_of_agents; i++) {
        dummy_goals.at(i) = env->curr_states.at(i).location;
    }
    // Initialize retreat state
    retreat_last_location.assign(env->num_of_agents, -1);
    retreat_stuck_cycles.assign(env->num_of_agents, 0);
    retreat_active.assign(env->num_of_agents, false);
    retreat_original_goal.assign(env->num_of_agents, -1);
}

// ============================================================
// Helper: setup_multistep_episode_state (identical)
// ============================================================
static void setup_multistep_episode_state(SharedEnvironment* env,
                                          TimePoint flow_end_time,
                                          std::vector<double>& local_priority) {
    TrajLNS& lns = *trajLNS_ptr;
    prev_decision.clear();
    prev_decision.resize(env->map.size(), -1);
    for (int i = 0; i < env->num_of_agents; i++) {
        // initialise heuristic tables for goals
        if (std::chrono::steady_clock::now() < flow_end_time) {
            for (size_t j = 0; j < env->goal_locations[i].size(); j++) {
                int goal_loc = env->goal_locations[i][j].first;
                if (lns.heuristics.at(goal_loc).empty()) {
                    init_heuristic(lns.heuristics[goal_loc], env, goal_loc);
                }
            }
        }

        // set goals/tasks
        if (env->goal_locations[i].empty()) {
            lns.tasks[i] = dummy_goals.at(i);
            local_priority[i] = p_copy[i];
        } else {
            lns.tasks[i] = env->goal_locations[i].front().first;
        }

        // detect guide-path mismatch
        require_guide_path[i] = false;
        if (lns.trajs[i].empty() || lns.trajs[i].back() != lns.tasks[i])
            require_guide_path[i] = true;

        // update per-agent transient planning state
        assert(env->curr_states[i].location >= 0);
        prev_states[i] = env->curr_states[i];
        next_states[i] = State();
        prev_decision[env->curr_states[i].location] = i;
        if (decided[i].loc == -1) {
            decided[i].loc = env->curr_states[i].location;
            assert(decided[i].state == DONE::DONE);
        }
        if (prev_states[i].location == decided[i].loc) {
            decided[i].state = DONE::DONE;
        }
        if (decided[i].state == DONE::NOT_DONE) {
            decision.at(decided[i].loc) = i;
            next_states[i] = State(decided[i].loc, -1, -1);
        }

        // cross-episode priority update
        if (require_guide_path[i])
            local_priority[i] = p_copy[i];
        else if (!env->goal_locations[i].empty())
            local_priority[i] = local_priority[i] + 1;

        // Dead-end boost (original)
        if (!env->goal_locations[i].empty() &&
            lns.neighbors[env->curr_states[i].location].size() == 1) {
            local_priority[i] = local_priority[i] + 10;
        }

        // === Goal-arrived priority reduction ===
        if (!env->goal_locations[i].empty() &&
            env->curr_states[i].location == lns.tasks[i]) {
            // Applied GOAL_BLOCKER override: neutralize reduction + small boost.
            // Miss analysis: 90% of misses are adjacent+free refuge but blocker
            // didn't move due to low priority. Override makes blocker move to refuge.
            if (i < static_cast<int>(eval_refuge_override.size()) &&
                eval_refuge_override[i]) {
                local_priority[i] = local_priority[i] + EVAL_BLOCKER_BOOST;
            } else {
                local_priority[i] = local_priority[i] - 5.0;
            }
        }

        // === Selective retreat for stuck agents ===
        // Agent stuck N+ planning cycles → retreat to nearest intersection.
        // Guide path is recomputed ONLY for this agent (not all agents).
        // Unit test: selective_retreat_test showed +12% stuck reduction.
        {
            int loc = env->curr_states[i].location;
            if (static_cast<int>(retreat_last_location.size()) > i) {
                if (loc == retreat_last_location[i]) {
                    retreat_stuck_cycles[i]++;
                } else {
                    retreat_stuck_cycles[i] = 0;
                    // If retreating and reached retreat target, restore goal
                    if (retreat_active[i]) {
                        retreat_active[i] = false;
                        // Original goal will be restored by normal task assignment
                    }
                }
                retreat_last_location[i] = loc;

                // Activate retreat for stuck agents.
                // Two-hub corridor body retreat: agents in two-hub corridor
                // interior (deg<=2, cell_to_corridor>=0, both hubs exist)
                // retreat immediately (1 cycle). All others use standard (5).
                // warehouse_small: 146 corridors, ALL two-hub, 0 leaf.
                // This targets the corridor=65% stuck cause.
                bool is_corridor_body = false;
                if (lns.neighbors[loc].size() <= 2 &&
                    g_corridor_registry.is_active()) {
                    int cor = (loc < static_cast<int>(g_corridor_registry.cell_to_corridor.size()))
                              ? g_corridor_registry.cell_to_corridor[loc] : -1;
                    if (cor >= 0 && cor < static_cast<int>(g_corridor_registry.corridors.size())) {
                        auto& ci = g_corridor_registry.corridors[cor];
                        // Two-hub corridor body: both hubs exist
                        if (ci.hub_a >= 0 && ci.hub_b >= 0) is_corridor_body = true;
                    }
                }
                int retreat_thresh = is_corridor_body ? 1 : RETREAT_THRESHOLD;
                if (!retreat_active[i] &&
                    retreat_stuck_cycles[i] >= retreat_thresh &&
                    !env->goal_locations[i].empty()) {
                    int retreat_target = find_nearest_intersection(
                        env, lns.neighbors, loc);
                    if (retreat_target != loc) {
                        retreat_active[i] = true;
                        retreat_original_goal[i] = lns.tasks[i];
                        lns.tasks[i] = retreat_target;
                        require_guide_path[i] = true;
                    }
                }
                // If already retreating, keep retreat target
                else if (retreat_active[i]) {
                    if (loc != retreat_original_goal[i]) {
                        // Still retreating, keep retreat target
                        // (don't let normal task assignment overwrite)
                        int retreat_target = find_nearest_intersection(
                            env, lns.neighbors, loc);
                        lns.tasks[i] = retreat_target;
                        if (lns.trajs[i].empty() || lns.trajs[i].back() != retreat_target)
                            require_guide_path[i] = true;
                    }
                }
            }
        }
    }
}

// ============================================================
// Helper: update_guide_paths — calls CUSTOM frank_wolfe
// ============================================================
static void update_guide_paths_once_for_multistep(SharedEnvironment* env,
                                                  TimePoint flow_end_time) {
    TrajLNS& lns = *trajLNS_ptr;
    // one-time guide-path update for goal-changed agents
    for (int i = 0; i < env->num_of_agents; i++) {
        if (std::chrono::steady_clock::now() > flow_end_time)
            break;
        if (require_guide_path[i]) {
            if (!lns.trajs[i].empty()) {
                record_traj_entries(lns.trajs[i], false);  // remove old entries
                remove_traj(lns, i);
            }
            custom_update_traj(lns, i);
            record_traj_entries(lns.trajs[i], true);  // add new entries
        }
    }

    // one-time FW optimization using CUSTOM frank_wolfe
    std::unordered_set<int> updated;
    custom_frank_wolfe(lns, updated, flow_end_time);
}

// ============================================================
// Helper: refresh_multistep_step_state (identical)
// ============================================================
static void refresh_multistep_step_state(SharedEnvironment* env,
                                         std::vector<double>& local_priority) {
    TrajLNS& lns = *trajLNS_ptr;
    prev_decision.clear();
    prev_decision.resize(env->map.size(), -1);
    for (int i = 0; i < env->num_of_agents; i++) {
        // v3 Phase 2: evacuation override (highest priority override channel)
        if (static_cast<int>(evacuation_override.size()) > i &&
            evacuation_override[i]) {
            if (env->curr_states[i].location == evacuation_target[i]) {
                // Reached evacuation target → clear override
                evacuation_override[i] = false;
                evacuation_target[i] = -1;
                require_guide_path[i] = true;
                if (!env->goal_locations[i].empty())
                    lns.tasks[i] = env->goal_locations[i].front().first;
                else
                    lns.tasks[i] = dummy_goals.at(i);
            } else {
                lns.tasks[i] = evacuation_target[i];
            }
            local_priority[i] = -1000.0;
            // Fall through to prev_state setup below
        } else if (env->goal_locations[i].empty()) {
            lns.tasks[i] = dummy_goals.at(i);
            local_priority[i] = p_copy[i];
        } else if (static_cast<int>(eval_refuge_override.size()) > i &&
                   eval_refuge_override[i]) {
            // Refuge override: keep refuge task during this episode.
            // CRITICAL: if agent already reached refuge, clear override
            // to prevent "task = current location" → PIBT waits forever.
            if (env->curr_states[i].location == eval_refuge_target[i]) {
                eval_refuge_override[i] = false;
                eval_refuge_target[i] = -1;
                lns.tasks[i] = env->goal_locations[i].front().first;
            } else {
                lns.tasks[i] = eval_refuge_target[i];
            }
            local_priority[i] = local_priority[i] + 1;
        } else {
            lns.tasks[i] = env->goal_locations[i].front().first;
            local_priority[i] = local_priority[i] + 1;
        }

        assert(env->curr_states[i].location >= 0);
        prev_states[i] = env->curr_states[i];
        next_states[i] = State();
        prev_decision[env->curr_states[i].location] = i;

        if (prev_states[i].location == decided[i].loc) {
            decided[i].state = DONE::DONE;
        }
        if (decided[i].state == DONE::NOT_DONE) {
            decision.at(decided[i].loc) = i;
            next_states[i] = State(decided[i].loc, -1, -1);
        }

        if (!env->goal_locations[i].empty() &&
            lns.neighbors[env->curr_states[i].location].size() == 1) {
            local_priority[i] = local_priority[i] + 10;
        }
    }
}

// ============================================================
// Helper: run_multistep_pibt_once — uses DefaultPlanner::causalPIBT
// ============================================================
static void run_multistep_pibt_once(SharedEnvironment* env,
                                    std::vector<double>& local_priority,
                                    std::vector<Action>& one_step_actions) {
    TrajLNS& lns = *trajLNS_ptr;
    std::sort(ids.begin(), ids.end(), [&](int a, int b) {
        return local_priority.at(a) > local_priority.at(b);
    });
    std::fill(occupied.begin(), occupied.end(), false);
    g_seeded_agents.clear();

    // === Pre-PIBT Seed Injection ===
    if (DefaultPlanner::USE_NEIGHBORHOOD_SOLVER &&
        g_metrics_initialized && g_corridor_registry.is_active()) {
        // Find top-1 hotspot corridor
        int nc = g_corridor_metrics.num_corridors;
        int best_cor = -1;
        float best_score = 50.0f;  // minimum threshold
        for (int c = 0; c < nc; c++) {
            float s = g_corridor_metrics.accum[c].hotspot_score;
            if (s > best_score) { best_score = s; best_cor = c; }
        }

        if (best_cor >= 0) {
            const auto& cor = g_corridor_registry.corridors[best_cor];

            // Collect agents in 1-hop neighborhood
            std::unordered_set<int> nb_cells;
            for (int cell : cor.body) nb_cells.insert(cell);
            if (cor.hub_a >= 0) nb_cells.insert(cor.hub_a);
            if (cor.hub_b >= 0) nb_cells.insert(cor.hub_b);
            // Add hub neighbors
            for (int hub : {cor.hub_a, cor.hub_b}) {
                if (hub < 0) continue;
                int nbs[4] = {hub+1, hub+env->cols, hub-1, hub-env->cols};
                for (int n : nbs) {
                    if (n >= 0 && n < static_cast<int>(env->map.size()) && env->map[n] == 0)
                        nb_cells.insert(n);
                }
            }

            std::vector<NSExecState> ns_agents;
            std::vector<NSAct> ns_pibt;
            std::vector<double> ns_prios;

            for (int a = 0; a < env->num_of_agents; a++) {
                int loc = prev_states[a].location;
                if (!nb_cells.count(loc)) continue;
                if (decided[a].state == DONE::NOT_DONE) continue;

                ns_agents.push_back({a, loc, prev_states[a].orientation,
                                     env->curr_states[a].counter.count, lns.tasks[a]});
                ns_pibt.push_back(NSAct::W);  // default: PIBT would figure this out
                ns_prios.push_back(local_priority[a]);
            }

            if (ns_agents.size() >= 2) {
                auto is_valid = [&](int cell) -> bool {
                    return cell >= 0 && cell < static_cast<int>(env->map.size()) && env->map[cell] == 0;
                };

                std::vector<NSAct> solver_out;
                auto sr = ns_solve(ns_agents, ns_pibt, ns_prios, env->cols, is_valid, solver_out);

                std::vector<SeedDecision> seeds;
                auto gr = generate_seeds(ns_agents, solver_out, ns_pibt, env->cols, is_valid, seeds);

                // Apply seeds: set next_states and decision for seeded agents
                for (const auto& s : seeds) {
                    int aid = s.agent_id;
                    next_states[aid] = State(s.next_location, -1, -1);
                    decision[s.next_location] = aid;
                    g_seeded_agents.insert(aid);
                }

                // Log periodically
                static int seed_log = 0;
                if (++seed_log % 25 == 0) {
                    std::cerr << "[SeedPlanner] cor=" << best_cor
                              << " agents=" << ns_agents.size()
                              << " seeded=" << gr.agents_seeded
                              << " progress=" << gr.crossing_progress
                              << " unresolved=" << sr.unresolved_conflicts
                              << std::endl;
                }
            }
        }
    }

    // === v5 Phase 3: Joint solver for top-1 hotspot ===
    g_joint_preferred.clear();
    if (DefaultPlanner::USE_JOINT_SOLVER &&
        g_metrics_initialized && g_corridor_registry.is_active()) {
        int nc = g_corridor_metrics.num_corridors;
        int best_cor = -1;
        float best_score = DefaultPlanner::MACRO_HOTSPOT_THRESHOLD;
        for (int c = 0; c < nc; c++) {
            float s = g_corridor_metrics.accum[c].hotspot_score;
            if (s > best_score) { best_score = s; best_cor = c; }
        }
        if (best_cor >= 0) {
            const auto& cor = g_corridor_registry.corridors[best_cor];
            // Determine majority direction
            int d0 = g_corridor_metrics.snapshot[best_cor].entry_intent[0];
            int d1 = g_corridor_metrics.snapshot[best_cor].entry_intent[1];
            int maj_dir = (d0 >= d1) ? 0 : 1;

            // Collect neighborhood cells
            std::unordered_set<int> nb_cells;
            std::unordered_set<int> body_cells;
            for (int cell : cor.body) { nb_cells.insert(cell); body_cells.insert(cell); }
            if (cor.hub_a >= 0) nb_cells.insert(cor.hub_a);
            if (cor.hub_b >= 0) nb_cells.insert(cor.hub_b);
            for (int hub : {cor.hub_a, cor.hub_b}) {
                if (hub < 0) continue;
                int nbs[4] = {hub+1, hub+env->cols, hub-1, hub-env->cols};
                for (int n : nbs) {
                    if (n >= 0 && n < static_cast<int>(env->map.size()) && env->map[n] == 0)
                        nb_cells.insert(n);
                }
            }

            // Collect agents (max 8)
            TrajLNS& lns_ref = *trajLNS_ptr;
            std::vector<std::tuple<int,int,int,int>> joint_agents;
            for (int a = 0; a < env->num_of_agents && joint_agents.size() < 8; a++) {
                int loc = prev_states[a].location;
                if (nb_cells.count(loc)) {
                    joint_agents.push_back({a, loc, prev_states[a].orientation,
                                            lns_ref.tasks[a]});
                }
            }

            if (joint_agents.size() >= 2) {
                auto result = solve_joint(joint_agents, body_cells, maj_dir,
                    cor.hub_a, cor.hub_b, env->cols, env->map,
                    static_cast<int>(env->map.size()));
                g_joint_preferred = result.preferred;
            }
        }
    }

    for (int i : ids) {
        if (decided[i].state == DONE::NOT_DONE) {
            continue;
        }
        // Skip seeded agents (already decided by seed planner)
        if (g_seeded_agents.count(i)) {
            continue;
        }
        if (next_states[i].location == -1) {
            assert(prev_states[i].location >= 0 &&
                   prev_states[i].location < static_cast<int>(env->map.size()));
            // Call PIBT: v4 preference, v3 hotspot, v1 serving, or original
            if (DefaultPlanner::USE_PIBT_PREFERENCE) {
                WindowPlanner::forkedPIBT(i, -1, prev_states, next_states,
                    prev_decision, decision, occupied, lns,
                    nullptr, nullptr, &g_pibt_pref_ctx);
            } else if (DefaultPlanner::USE_HOTSPOT_SOLVER &&
                g_hotspot_solver.active_count() > 0) {
                WindowPlanner::forkedPIBT(i, -1, prev_states, next_states,
                    prev_decision, decision, occupied, lns,
                    g_hotspot_solver.get_local_serving(), nullptr);
            } else if (DefaultPlanner::USE_SERVING_WINDOW && g_serving_controller) {
                WindowPlanner::forkedPIBT(i, -1, prev_states, next_states,
                    prev_decision, decision, occupied, lns,
                    g_serving_controller,
                    DefaultPlanner::USE_ADMISSION_CONTROL ? &g_admission_instance : nullptr);
            } else {
                causalPIBT(i, -1, prev_states, next_states,
                           prev_decision, decision, occupied, lns);
            }

            // === gp_h analysis for intervened GOAL_BLOCKER agents ===
            static long long pibt_diag_cycle = 0;
            if (i < static_cast<int>(eval_refuge_override.size()) &&
                eval_refuge_override[i]) {
                int curr = prev_states[i].location;
                int chosen = next_states[i].location;
                int refuge = eval_refuge_target[i];
                int h_wait = get_gp_h(lns, i, curr);
                int h_refuge = (refuge >= 0) ? get_gp_h(lns, i, refuge) : 999;
                bool moved = (chosen != curr);

                // h for all neighbors
                std::string nb_str;
                for (size_t ni = 0; ni < lns.neighbors[curr].size(); ni++) {
                    int nb = lns.neighbors[curr][ni];
                    int h_nb = get_gp_h(lns, i, nb);
                    bool is_refuge = (nb == refuge);
                    bool nb_occ = (prev_decision[nb] >= 0 && prev_decision[nb] != i);
                    nb_str += " " + std::to_string(nb) + "(h=" + std::to_string(h_nb)
                            + (is_refuge ? ",REF" : "")
                            + (nb_occ ? ",OCC" : ",free") + ")";
                }

                std::cerr << "[PIBTdiag] a" << i
                          << " @" << curr
                          << " refuge=" << refuge
                          << " h_wait=" << h_wait
                          << " h_refuge=" << h_refuge
                          << " chose=" << chosen
                          << " moved=" << (moved?"Y":"N")
                          << " nbs:" << nb_str
                          << std::endl;
            }
            if (i == 0) pibt_diag_cycle++;
        }
    }

    one_step_actions.resize(env->num_of_agents);
    for (int id : ids) {
        if (next_states.at(id).location != -1)
            decision.at(next_states.at(id).location) = -1;
        if (next_states.at(id).location >= 0) {
            decided.at(id) = DCR({next_states.at(id).location, DONE::NOT_DONE});
        }
        one_step_actions.at(id) = getAction(prev_states.at(id), decided.at(id).loc, env);
        checked.at(id) = false;
    }

    for (int id = 0; id < env->num_of_agents; id++) {
        if (!checked.at(id) && one_step_actions.at(id) == Action::FW) {
            moveCheck(id, checked, decided, one_step_actions, prev_decision);
        }
    }

    // v3 Neighborhood Solver: post-PIBT local re-plan for hotspot corridors
    if (DefaultPlanner::USE_NEIGHBORHOOD_SOLVER &&
        g_metrics_initialized && g_corridor_registry.is_active()) {

        // Find top-2 hotspot corridors from current metrics
        int nc = g_corridor_metrics.num_corridors;
        std::vector<std::pair<float, int>> scored;
        for (int c = 0; c < nc; c++) {
            float s = g_corridor_metrics.accum[c].hotspot_score;
            if (s > 50.0f) scored.push_back({s, c});
        }
        std::sort(scored.rbegin(), scored.rend());
        int max_interventions = std::min(2, static_cast<int>(scored.size()));

        for (int hi = 0; hi < max_interventions; hi++) {
            int cor_id = scored[hi].second;
            const auto& cor = g_corridor_registry.corridors[cor_id];

            // Collect agents in 1-hop: body + hubs + neighbors of hubs
            std::unordered_set<int> neighborhood_cells;
            for (int cell : cor.body) neighborhood_cells.insert(cell);
            if (cor.hub_a >= 0) {
                neighborhood_cells.insert(cor.hub_a);
                // Add hub neighbors
                int nb[4] = {cor.hub_a+1, cor.hub_a+env->cols, cor.hub_a-1, cor.hub_a-env->cols};
                for (int n : nb) {
                    if (n >= 0 && n < static_cast<int>(env->map.size()) && env->map[n] == 0)
                        neighborhood_cells.insert(n);
                }
            }
            if (cor.hub_b >= 0) {
                neighborhood_cells.insert(cor.hub_b);
                int nb[4] = {cor.hub_b+1, cor.hub_b+env->cols, cor.hub_b-1, cor.hub_b-env->cols};
                for (int n : nb) {
                    if (n >= 0 && n < static_cast<int>(env->map.size()) && env->map[n] == 0)
                        neighborhood_cells.insert(n);
                }
            }

            // Collect agents in neighborhood
            std::vector<NSExecState> ns_agents;
            std::vector<NSAct> ns_pibt_acts;
            std::vector<double> ns_prios;
            std::vector<int> ns_agent_ids;  // map back to global agent id

            TrajLNS& lns = *trajLNS_ptr;
            for (int a = 0; a < env->num_of_agents; a++) {
                int loc = prev_states[a].location;
                if (!neighborhood_cells.count(loc)) continue;

                NSExecState es;
                es.agent_id = a;
                es.location = loc;
                es.orientation = prev_states[a].orientation;
                es.counter = env->curr_states[a].counter.count;
                es.goal = lns.tasks[a];
                ns_agents.push_back(es);

                // Map PIBT action to NSAct
                Action pibt_act = one_step_actions[a];
                NSAct ns_act = NSAct::W;
                if (pibt_act == Action::FW) ns_act = NSAct::FW;
                else if (pibt_act == Action::CR) ns_act = NSAct::CR;
                else if (pibt_act == Action::CCR) ns_act = NSAct::CCR;
                ns_pibt_acts.push_back(ns_act);

                ns_prios.push_back(local_priority[a]);
                ns_agent_ids.push_back(a);
            }

            if (ns_agents.size() < 2) continue;  // not enough agents to solve

            auto is_valid = [&](int cell) -> bool {
                return cell >= 0 && cell < static_cast<int>(env->map.size()) && env->map[cell] == 0;
            };

            std::vector<NSAct> ns_output;
            auto result = ns_solve(ns_agents, ns_pibt_acts, ns_prios,
                                   env->cols, is_valid, ns_output);

            // Apply overrides back to one_step_actions
            for (int i = 0; i < static_cast<int>(ns_agent_ids.size()); i++) {
                if (ns_output[i] != ns_pibt_acts[i]) {
                    int aid = ns_agent_ids[i];
                    // Convert NSAct back to Action
                    Action new_act = Action::W;
                    if (ns_output[i] == NSAct::FW) new_act = Action::FW;
                    else if (ns_output[i] == NSAct::CR) new_act = Action::CR;
                    else if (ns_output[i] == NSAct::CCR) new_act = Action::CCR;

                    one_step_actions[aid] = new_act;
                    // Update decided location for FW overrides
                    if (new_act == Action::FW) {
                        int moves[4] = {1, env->cols, -1, -env->cols};
                        int new_loc = prev_states[aid].location + moves[prev_states[aid].orientation];
                        decided[aid] = DCR({new_loc, DONE::NOT_DONE});
                    } else {
                        decided[aid] = DCR({prev_states[aid].location, DONE::NOT_DONE});
                    }
                }
            }

            // Log periodically
            static int ns_log_counter = 0;
            ns_log_counter++;
            if (ns_log_counter % 25 == 0) {
                std::cerr << "[NSSolver] cor=" << cor_id
                          << " agents=" << result.agents_considered
                          << " overrides=" << result.actions_overridden
                          << " progress=" << result.crossing_progress
                          << " unresolved=" << result.unresolved_conflicts
                          << " ms=" << result.ms_used << std::endl;
            }
        }
    }

    prev_states = next_states;

    // v3 Phase 2: tick down hotspot claims after PIBT step
    if (DefaultPlanner::USE_HOTSPOT_SOLVER && g_hotspot_solver.active_count() > 0) {
        g_hotspot_solver.tick_and_release(10, evacuation_override, evacuation_target,
                                           require_guide_path);
    }
}

// ============================================================
// Helper: append_actions_and_rollout_states (identical)
// ============================================================
static void append_actions_and_rollout_states(
    SharedEnvironment* env,
    std::vector<std::vector<Action>>& actions,
    const std::vector<Action>& one_step_actions) {
    for (int aid = 0; aid < env->num_of_agents; aid++) {
        actions[aid].push_back(one_step_actions[aid]);
    }

    std::vector<State> rolled_states(env->num_of_agents);
    for (int aid = 0; aid < env->num_of_agents; aid++) {
        rolled_states[aid] = rollout_next_state(
            env->curr_states[aid], one_step_actions[aid], env);
    }
    env->curr_states = rolled_states;
    env->curr_timestep += 1;
}

// ============================================================
// Initialize
// ============================================================
void initialize(int preprocess_time_limit, SharedEnvironment* env) {
    assert(env->num_of_agents != 0);
    p.resize(env->num_of_agents);
    decision.resize(env->map.size(), -1);
    prev_states.resize(env->num_of_agents);
    next_states.resize(env->num_of_agents);
    decided.resize(env->num_of_agents, DCR({-1, DONE::DONE}));
    occupied.resize(env->map.size(), false);
    checked.resize(env->num_of_agents, false);
    ids.resize(env->num_of_agents);
    require_guide_path.resize(env->num_of_agents, false);
    for (size_t i = 0; i < ids.size(); i++) {
        ids[i] = static_cast<int>(i);
    }

    // Reuse DefaultPlanner's heuristic initialization
    init_heuristics(env);
    mt1.seed(0);
    srand(0);

    // Create TrajLNS using shared global heuristic tables
    trajLNS_ptr = new TrajLNS(env, global_heuristictable, global_neighbors);
    trajLNS_ptr->init_mem();

    // Assign initial priority (identical to DefaultPlanner)
    std::shuffle(ids.begin(), ids.end(), mt1);
    for (size_t i = 0; i < ids.size(); i++) {
        p[ids[i]] = (static_cast<double>(ids.size() - i)) /
                    (static_cast<double>(ids.size() + 1));
    }
    p_copy = p;

    // Map-type gating: only apply same-direction penalty on warehouse/sortation.
    // Other maps (random, paris, brc202d): use original formula (ws=0).
    // Evidence: per-edge ws=0.2 on random → regression. Warehouse-specific hypothesis.
    {
        std::string name = env->map_name;
        auto slash = name.find_last_of("/\\");
        if (slash != std::string::npos) name = name.substr(slash + 1);

        bool is_corridor_map = (name.find("warehouse") != std::string::npos ||
                                name.find("sortation") != std::string::npos);
        g_eval_active = is_corridor_map;
        if (!is_corridor_map) {
            g_flow_weights.ws = 0.0f;       // original behavior for non-corridor maps
            g_flow_weights.ws_edge = 0.0f;   // disable edge penalty too
            g_flow_weights.ws_balance = 0.0f; // disable balance penalty
            g_flow_weights.entry_bias = 0.0f; // disable entry bias
            set_corridor_map(nullptr);
        } else {
            // Use CorridorRegistry's cell_to_corridor for per-corridor penalty
            if (!g_corridor_registry.cell_to_corridor.empty()) {
                set_corridor_map(&g_corridor_registry.cell_to_corridor);
            } else {
                set_corridor_map(nullptr);
            }
        }
    }

    // Initialize corridor entry balance tracker
    if (!g_corridor_registry.corridors.empty()) {
        g_entry_tracker.init(static_cast<int>(g_corridor_registry.corridors.size()));
    }

    // Phase L2: Initialize bandit
    if (!g_bandit_initialized) {
        g_bandit_buckets.resize(BANDIT_N_BUCKETS);
        g_bandit_initialized = true;
    }
    {
        std::string name = env->map_name;
        auto slash2 = name.find_last_of("/\\");
        if (slash2 != std::string::npos) name = name.substr(slash2 + 1);
        g_bandit_map_type_cached = bandit_map_type(name);
    }

    std::cerr << "[CustomPlanner] initialized"
              << " map=" << env->map_name
              << " ws=" << g_flow_weights.ws
              << " ws_edge=" << g_flow_weights.ws_edge
              << " entry_bias=" << g_flow_weights.entry_bias
              << " corridor_map=" << (g_corridor_registry.cell_to_corridor.empty() ? "NO" : "YES")
              << " entry_tracker=" << g_entry_tracker.num_corridors
              << " bandit_buckets=" << BANDIT_N_BUCKETS
              << " bandit_shadow=" << (BANDIT_SHADOW_MODE ? "YES" : "NO")
              << std::endl;
}

// ============================================================
// Plan — main entry point
// ============================================================
void plan(int time_limit, std::vector<std::vector<Action>>& actions,
          SharedEnvironment* env, int num_steps) {
    actions.clear();
    if (env == nullptr || env->num_of_agents <= 0) {
        return;
    }

    actions.resize(env->num_of_agents);
    if (num_steps <= 0) {
        return;
    }

    TrajLNS& lns = *trajLNS_ptr;

    const auto episode_start = std::chrono::steady_clock::now();
    int pibt_time = PIBT_RUNTIME_PER_100_AGENTS * env->num_of_agents / 100;
    if (pibt_time <= 0) {
        pibt_time = 1;
    }
    const int flow_budget_ms = std::max(0,
        time_limit - pibt_time * num_steps -
        TRAFFIC_FLOW_ASSIGNMENT_END_TIME_TOLERANCE);
    TimePoint flow_end_time = episode_start +
        std::chrono::milliseconds(flow_budget_ms);

    std::vector<double> local_priority = p;

    const std::vector<State> original_states = env->curr_states;
    const int original_timestep = env->curr_timestep;
    const std::vector<DCR> original_decided = decided;

    // Fresh execution tracking for each multi-step planning episode
    decided.assign(env->num_of_agents, DCR({-1, DONE::DONE}));

    // Stuck cell penalty: DISABLED in A* (real-map test showed -3% regression).
    // Tracking kept for diagnostic purposes only.

    // --- Stalled detection (system_states basis, before setup) ---
    update_eval_stalled(env, env->num_of_agents);

    // --- One-time setup for this planning episode ---
    initialize_dummy_goals_if_needed(env);
    setup_multistep_episode_state(env, flow_end_time, local_priority);

    // --- v3 Phase 0: Corridor metrics ---
    if (DefaultPlanner::USE_CORRIDOR_METRICS && g_corridor_registry.is_active()) {
        if (!g_metrics_initialized) {
            int nc = static_cast<int>(g_corridor_registry.corridors.size());
            std::vector<MetricCorridorInfo> metric_corridors(nc);
            for (int c = 0; c < nc; c++) {
                const auto& cr = g_corridor_registry.corridors[c];
                metric_corridors[c].id = c;
                metric_corridors[c].hub_a = cr.hub_a;
                metric_corridors[c].hub_b = cr.hub_b;
                metric_corridors[c].body = cr.body;
                // zone info: look up from WarehouseOpt if available
                metric_corridors[c].zone_a = -1;
                metric_corridors[c].zone_b = -1;
            }
            g_corridor_metrics.init(metric_corridors, static_cast<int>(env->map.size()));
            // Copy entry edges from CorridorRegistry
            for (const auto& [key, info] : g_corridor_registry.entry_edges) {
                int from = static_cast<int>(key >> 32);
                int to = static_cast<int>(key & 0xFFFFFFFF);
                g_corridor_metrics.add_entry_edge(from, to, info.corridor_id, info.direction);
            }
            g_corridor_metrics.init_agents(env->num_of_agents);
            g_metrics_initialized = true;
            std::cerr << "[CorridorMetrics] initialized: " << nc << " corridors" << std::endl;

            // v3 Phase 1: connect adaptive guide cost to metrics
            if (DefaultPlanner::USE_ADAPTIVE_GUIDE) {
                g_adaptive_guide_instance.set_metrics(&g_corridor_metrics);
                g_adaptive_guide = &g_adaptive_guide_instance;
                std::cerr << "[AdaptiveGuide] enabled: ws_stall="
                          << g_adaptive_guide_instance.weights.ws_stall
                          << " ws_queue=" << g_adaptive_guide_instance.weights.ws_queue
                          << " max_penalty=" << g_adaptive_guide_instance.weights.max_penalty
                          << std::endl;
            }
        }

        // Build per-agent data for update
        int na = env->num_of_agents;
        std::vector<int> agent_locs(na), agent_prev_locs(na), agent_goal_nbs(na);
        for (int i = 0; i < na; i++) {
            agent_locs[i] = env->curr_states[i].location;
            agent_prev_locs[i] = prev_states[i].location >= 0
                                 ? prev_states[i].location : agent_locs[i];
            // Goal neighbor: nearest neighbor toward goal (manhattan)
            agent_goal_nbs[i] = -1;
            if (!env->goal_locations[i].empty()) {
                int goal = env->goal_locations[i][0].first;
                int loc = agent_locs[i];
                int cols = env->cols;
                int best_nb = -1;
                int best_dist = std::abs(loc/cols - goal/cols) + std::abs(loc%cols - goal%cols);
                int nb_arr[4] = {loc+1, loc+cols, loc-1, loc-cols};
                for (int d = 0; d < 4; d++) {
                    int nb = nb_arr[d];
                    if (nb < 0 || nb >= static_cast<int>(env->map.size())) continue;
                    if (env->map[nb] == 1) continue;
                    int nd = std::abs(nb/cols - goal/cols) + std::abs(nb%cols - goal%cols);
                    if (nd < best_dist) { best_dist = nd; best_nb = nb; }
                }
                agent_goal_nbs[i] = best_nb;
            }
        }

        int elapsed = num_steps * 10;
        g_corridor_metrics.update(agent_locs, agent_prev_locs, agent_goal_nbs, elapsed);
        g_corridor_metrics.compute_hotspot_scores();

        // Log every ~200 ticks (5 planning cycles × ~40 ticks/cycle)
        static int metrics_cycle_count = 0;
        metrics_cycle_count++;
        if (metrics_cycle_count % 5 == 0) {
            g_corridor_metrics.log_and_reset(env->curr_timestep);
        }
    }

    // --- v4 Phase 2c: PIBT preference context setup ---
    if (DefaultPlanner::USE_PIBT_PREFERENCE && g_metrics_initialized) {
        g_pibt_pref_ctx.active = true;
        g_pibt_pref_ctx.priorities = &local_priority;

        // Build execution-aware context from system_states (real runtime state)
        {
            int na = env->num_of_agents;
            int ms = static_cast<int>(env->map.size());
            std::vector<int> sys_locs(na), sys_counters(na), sys_staged(na);
            std::vector<bool> sys_delay(na);
            for (int a = 0; a < na; a++) {
                sys_locs[a] = env->system_states[a].location;
                sys_counters[a] = env->system_states[a].counter.count;
                sys_delay[a] = env->system_states[a].delay.inDelay;
                sys_staged[a] = static_cast<int>(env->staged_actions[a].size());
            }
            g_exec_ctx.build(ms, na, sys_locs, sys_counters, 10, sys_delay, sys_staged);
            g_pibt_pref_ctx.exec_ctx = &g_exec_ctx;
        }

        // Identify top hotspot corridors
        g_pibt_pref_ctx.hotspot_majority.clear();
        int nc = g_corridor_metrics.num_corridors;
        std::vector<std::pair<float, int>> scored;
        for (int c = 0; c < nc; c++) {
            float s = g_corridor_metrics.accum[c].hotspot_score;
            if (s > DefaultPlanner::MACRO_HOTSPOT_THRESHOLD) scored.push_back({s, c});
        }
        std::sort(scored.rbegin(), scored.rend());
        for (int i = 0; i < std::min(2, static_cast<int>(scored.size())); i++) {
            int cid = scored[i].second;
            int d0 = g_corridor_metrics.snapshot[cid].entry_intent[0];
            int d1 = g_corridor_metrics.snapshot[cid].entry_intent[1];
            g_pibt_pref_ctx.hotspot_majority[cid] = (d0 >= d1) ? 0 : 1;
        }

        // Precompute best_candidate_cell for hindrance
        TrajLNS& lns = *trajLNS_ptr;
        g_pibt_pref_ctx.best_candidate_cell.assign(env->num_of_agents, -1);
        for (int a = 0; a < env->num_of_agents; a++) {
            int loc = prev_states[a].location;
            if (loc < 0) continue;
            int best_h = 999999;
            int best_cell = loc;
            std::vector<int> nbs;
            DefaultPlanner::getNeighborLocs(&lns.neighbors, nbs, loc);
            for (int nb : nbs) {
                int h = DefaultPlanner::get_gp_h(lns, a, nb);
                if (h < best_h) { best_h = h; best_cell = nb; }
            }
            g_pibt_pref_ctx.best_candidate_cell[a] = best_cell;
        }
    } else {
        g_pibt_pref_ctx.active = false;
    }

    // --- v3 Phase 2: Hotspot corridor solver ---
    if (DefaultPlanner::USE_HOTSPOT_SOLVER && g_metrics_initialized) {
        int nc = static_cast<int>(g_corridor_registry.corridors.size());

        // Init evacuation vectors if needed
        if (static_cast<int>(evacuation_override.size()) != env->num_of_agents) {
            evacuation_override.assign(env->num_of_agents, false);
            evacuation_target.assign(env->num_of_agents, -1);
        }

        // Build corridor lengths
        std::vector<int> cor_lengths(nc);
        for (int c = 0; c < nc; c++) {
            cor_lengths[c] = std::max(1, g_corridor_registry.corridors[c].length);
        }

        // Select hotspots and activate claims
        g_hotspot_solver.select_and_activate(g_corridor_metrics, cor_lengths);

        // For each active claim, find contra-body agents and inject evacuations
        for (int ci = 0; ci < static_cast<int>(g_hotspot_solver.claims.size()); ci++) {
            auto& claim = g_hotspot_solver.claims[ci];
            if (!claim.active || !claim.evacuating_agents.empty()) continue;

            int cor_id = claim.corridor_id;
            const auto& cor = g_corridor_registry.corridors[cor_id];
            int hub_a = cor.hub_a;
            int hub_b = cor.hub_b;

            // Find agents on body going against majority direction
            std::vector<int> contra_agents;
            std::vector<int> hubs_for_agents;
            for (int a = 0; a < env->num_of_agents; a++) {
                int loc = env->curr_states[a].location;
                int body_cor = g_corridor_registry.cell_to_corridor[loc];
                if (body_cor != cor_id) continue;

                // Determine agent's direction from goal
                int agent_dir = 0;  // default
                if (!env->goal_locations[a].empty()) {
                    int goal = env->goal_locations[a][0].first;
                    int cols = env->cols;
                    // Simple heuristic: if goal is closer to hub_b, agent goes a→b (dir 0)
                    int d_to_a = (hub_a >= 0) ? std::abs(goal/cols - hub_a/cols) + std::abs(goal%cols - hub_a%cols) : 9999;
                    int d_to_b = (hub_b >= 0) ? std::abs(goal/cols - hub_b/cols) + std::abs(goal%cols - hub_b%cols) : 9999;
                    agent_dir = (d_to_b < d_to_a) ? 0 : 1;
                }

                if (agent_dir != claim.majority_dir) {
                    // This agent goes against majority → evacuate
                    // Nearest hub: if agent going dir 1 (b→a), nearest hub is hub_a
                    int target_hub = (claim.majority_dir == 0) ? hub_a : hub_b;
                    if (target_hub < 0) target_hub = (hub_a >= 0) ? hub_a : hub_b;
                    contra_agents.push_back(a);
                    hubs_for_agents.push_back(target_hub);
                }
            }

            g_hotspot_solver.inject_evacuations(ci, contra_agents, hubs_for_agents,
                                                  evacuation_override, evacuation_target,
                                                  require_guide_path);
        }

        // Log stats every 5 cycles
        static int solver_cycle = 0;
        solver_cycle++;
        if (solver_cycle % 5 == 0) {
            g_hotspot_solver.log_stats(env->curr_timestep);
        }
    }

    // --- v1/v2 Corridor traffic control (deprecated, OFF) ---
    if (DefaultPlanner::USE_SERVING_WINDOW && g_corridor_registry.is_active()) {
        int nc = static_cast<int>(g_corridor_registry.corridors.size());
        if (!g_corridor_control_initialized) {
            // Build per-corridor lengths and enabled mask
            std::vector<int> lengths(nc);
            std::vector<int> capacities(nc);
            std::vector<bool> enabled_mask(nc, false);

            // Enable only corridors with length >= 3 (short corridors cause idle)
            static constexpr int MIN_CONTROLLED_LENGTH = 3;
            int enabled_count = 0;
            for (int c = 0; c < nc; c++) {
                lengths[c] = std::max(1, g_corridor_registry.corridors[c].length);
                capacities[c] = lengths[c];
                if (lengths[c] >= MIN_CONTROLLED_LENGTH) {
                    enabled_mask[c] = true;
                    enabled_count++;
                }
            }

            g_serving_controller_instance.init(nc, lengths, enabled_mask);
            g_admission_instance.init(nc, capacities);
            g_serving_controller = &g_serving_controller_instance;
            g_corridor_control_initialized = true;
            std::cerr << "[CorridorControl] initialized: " << nc << " corridors, "
                      << enabled_count << " enabled (length>=" << MIN_CONTROLLED_LENGTH << ")"
                      << std::endl;
        }

        // Scan agent positions for body counts and entry intent
        std::vector<int> cor_in_body(nc, 0);
        std::vector<std::array<int,2>> cor_mouth_q(nc, {0, 0});
        for (int i = 0; i < env->num_of_agents; i++) {
            int loc = env->curr_states[i].location;
            int cor = g_corridor_registry.cell_to_corridor[loc];
            if (cor >= 0 && cor < nc) {
                cor_in_body[cor]++;
            } else if (!env->goal_locations[i].empty()) {
                int goal_loc = env->goal_locations[i][0].first;
                int cols = env->cols;
                int best_nb = -1;
                int best_dist = std::abs(loc / cols - goal_loc / cols)
                              + std::abs(loc % cols - goal_loc % cols);
                int nb_arr[4] = {loc + 1, loc + cols, loc - 1, loc - cols};
                for (int d = 0; d < 4; d++) {
                    int nb = nb_arr[d];
                    if (nb < 0 || nb >= static_cast<int>(env->map.size())) continue;
                    if (env->map[nb] == 1) continue;
                    int nd = std::abs(nb / cols - goal_loc / cols)
                           + std::abs(nb % cols - goal_loc % cols);
                    if (nd < best_dist) { best_dist = nd; best_nb = nb; }
                }
                if (best_nb >= 0) {
                    int ecor = g_corridor_registry.check_entering(loc, best_nb);
                    if (ecor >= 0 && ecor < nc) {
                        int edir = g_corridor_registry.entry_direction(loc, best_nb);
                        if (edir >= 0 && edir <= 1) cor_mouth_q[ecor][edir]++;
                    }
                }
            }
        }

        // Elapsed ticks since last update (~10 per cycle for num_steps=4)
        int elapsed = num_steps * 10;
        g_serving_controller_instance.update(elapsed, cor_in_body, cor_mouth_q);

        // Log stats every 100 ticks
        if (env->curr_timestep % 100 == 0) {
            g_serving_controller_instance.log_stats(env->curr_timestep);
        }

        // Refresh admission slots
        if (DefaultPlanner::USE_ADMISSION_CONTROL) {
            g_admission_instance.refresh(cor_in_body);
        }
    }

    // --- Intervention evaluator ---
    // Shadow mode on non-corridor maps. Active (limited) on warehouse/sortation.
    {
        TrajLNS& lns = *trajLNS_ptr;
        int n = env->num_of_agents;

        // Init per-agent state on first call
        if (static_cast<int>(eval_refuge_override.size()) != n) {
            eval_refuge_override.assign(n, false);
            eval_refuge_target.assign(n, -1);
            eval_cooldown.assign(n, 0);
        }

        // Decrement cooldowns each planning cycle
        for (int i = 0; i < n; i++) {
            if (eval_cooldown[i] > 0) eval_cooldown[i]--;
        }

        // Build agent_locations and agent_goals from curr_states (predict basis)
        std::vector<int> agent_locs(n);
        std::vector<int> agent_goals_v(n);
        std::vector<bool> at_goal_v(n);
        for (int i = 0; i < n; i++) {
            agent_locs[i] = env->curr_states[i].location;
            agent_goals_v[i] = lns.tasks[i];
            at_goal_v[i] = (agent_locs[i] == lns.tasks[i]);
        }

        // Build goal_set
        std::unordered_set<int> goal_set;
        for (int i = 0; i < n; i++) {
            if (agent_goals_v[i] >= 0) goal_set.insert(agent_goals_v[i]);
        }

        // Build flow as intervention_evaluator::Int4 from DefaultPlanner::Int4
        const auto& dp_flow = lns.flow;
        std::vector<CustomPlanner::Int4> eval_flow(dp_flow.size());
        for (size_t fi = 0; fi < dp_flow.size(); fi++) {
            for (int d = 0; d < 4; d++) eval_flow[fi].d[d] = dp_flow[fi].d[d];
        }

        // Build heuristics as intervention_evaluator::HeuristicTable
        std::vector<CustomPlanner::HeuristicTable> eval_ht(lns.heuristics.size());
        for (size_t hi = 0; hi < lns.heuristics.size(); hi++) {
            eval_ht[hi].htable = lns.heuristics[hi].htable;
        }

        // Corridor map
        const auto& c2c = g_corridor_registry.cell_to_corridor;
        static std::vector<int> empty_corridors;
        const std::vector<int>& corr_ref = c2c.empty() ? empty_corridors : c2c;
        if (empty_corridors.empty() && c2c.empty()) {
            empty_corridors.assign(env->map.size(), -1);
        }

        EvalContext ctx{n, static_cast<int>(env->map.size()), env->cols,
                        prev_decision, lns.neighbors,
                        agent_locs, agent_goals_v, at_goal_v,
                        corr_ref,
                        eval_stalled, eval_stall_streak,
                        eval_flow, eval_ht, goal_set};

        // Detect blockers (prefilter: delay, retreat, cooldown)
        std::vector<int> blocker_set;
        for (int i = 0; i < n; i++) {
            if (env->system_states[i].delay.inDelay) continue;
            if (retreat_active[i]) continue;
            if (eval_cooldown[i] > 0) continue;
            if (!at_goal_v[i]) continue;
            if (env->goal_locations[i].empty()) continue;

            bool blocking = is_blocking_neighbor(i, ctx);
            bool mutual = is_mutual_blocking(i, ctx);
            if (blocking || mutual) {
                blocker_set.push_back(i);
            }
        }

        // Classify blocker scenarios
        auto classify_scenario = [&](int agent) -> BlockerScenario {
            if (is_mutual_blocking(agent, ctx)) return BlockerScenario::MUTUAL_AT_GOAL;
            // Check if blocking a moving (non-stalled) neighbor
            int loc = ctx.agent_locations[agent];
            for (int nb : ctx.neighbors[loc]) {
                int occ = ctx.prev_decision[nb];
                if (occ < 0 || occ == agent) continue;
                if (!ctx.stalled[occ] && ctx.stall_streak[occ] == 0 &&
                    ctx.agent_goals[occ] != nb) {
                    return BlockerScenario::MOVING_NEIGHBOR;
                }
            }
            return BlockerScenario::GOAL_BLOCKER;
        };

        // Score and assign
        InterventionWeights weights;
        std::vector<InterventionResult> results;
        // V2: template candidates for global ranking
        std::vector<V2Candidate> v2_all_candidates;
        std::vector<V2RankResult> v2_results;

        if (!blocker_set.empty()) {
            if (EVAL_V2_MODE) {
                // V2: template instantiation + global ranking + abstain
                for (int blocker : blocker_set) {
                    auto cands = v2_instantiate(blocker, ctx);
                    v2_score(cands, blocker, ctx, weights);
                    for (auto& c : cands) v2_all_candidates.push_back(c);
                }
                std::unordered_set<int> initial_reserved;
                v2_results = v2_global_rank(v2_all_candidates,
                    EVAL_MAX_INTERVENTIONS_BASE, ctx, initial_reserved);
                // Convert to V1 InterventionResult for existing apply/log code
                for (auto& vr : v2_results) {
                    if (vr.applied) {
                        results.push_back({vr.blocker, vr.target_cell, vr.score});
                    }
                }
            } else if (EVAL_LEVEL2_MODE) {
                std::unordered_set<int> reserved;
                for (int blocker : blocker_set) {
                    int bloc_loc = ctx.agent_locations[blocker];
                    int best_refuge = -1;
                    size_t best_deg = 0;
                    for (int nb : ctx.neighbors[bloc_loc]) {
                        if (!is_safe_refuge(nb, blocker, ctx, reserved)) continue;
                        size_t deg = ctx.neighbors[nb].size();
                        if (deg > best_deg) { best_deg = deg; best_refuge = nb; }
                    }
                    if (best_refuge >= 0) reserved.insert(best_refuge);
                    results.push_back({blocker, best_refuge, 0.0f});
                }
            } else {
                assign_interventions(blocker_set, ctx, weights, results);

                // V2 collector: generate all candidates for EVLOG (shadow only).
                // V1 applies, V2 logs all candidates with gb_score.
                // This enables disagreement analysis between V1 choice and model top-1.
                if (SHADOW_GB_INFERENCE && !blocker_set.empty()) {
                    for (int blocker : blocker_set) {
                        auto cands = v2_instantiate(blocker, ctx);
                        v2_score(cands, blocker, ctx, weights);
                        for (auto& c : cands) v2_all_candidates.push_back(c);
                    }
                }
            }
        }

        // Apply results: ACTIVE on corridor maps, SHADOW on others
        static long long eval_cycles = 0;
        eval_cycles++;
        int applied = 0;

        // Phase 5: Adaptive cap — REVERTED (443 vs 470, -5.7% regression).
        // Cause: more interventions at lower quality hurts throughput.
        // Keep fixed cap=3 until scorer quality improves.
        int max_interventions = EVAL_MAX_INTERVENTIONS_BASE;

        // === V2 EVLOG: candidate-level TSV logging ===
        // record_id: monotonic, unique per candidate across all cycles.
        // Used as join key between EVLOG and EVOUT.
        static long long next_record_id = 0;
        std::vector<std::string> evlog_buffer;

        // In V2 mode, iterate over v2_results (all candidates) for logging,
        // but only apply the ones marked applied (already in results).
        // In V1 mode, iterate over results as before.

        // Build a unified loop source
        struct LoopItem {
            int blocker; int refuge; float score;
            bool will_apply; const char* v2_skip;
        };
        std::vector<LoopItem> loop_items;

        if (EVAL_V2_MODE) {
            for (auto& vr : v2_results) {
                loop_items.push_back({vr.blocker, vr.target_cell, vr.score,
                                      vr.applied, vr.skip_reason});
            }
        } else {
            // V1: use results with original gating logic
            for (auto& r : results) {
                loop_items.push_back({r.blocker, r.refuge, r.score, false, ""});
            }
        }

        for (auto& item : loop_items) {
            // Provide r-like interface for backward compat with existing loop body
            struct { int blocker; int refuge; float score; } r{item.blocker, item.refuge, item.score};

            long long rid = next_record_id++;
            BlockerScenario scenario = classify_scenario(r.blocker);
            int scenario_int = static_cast<int>(scenario);

            // Phase 6: Apply refuge memory penalty to score
            if (r.refuge >= 0) {
                auto mem_it = g_refuge_memory.find({r.refuge, scenario_int});
                if (mem_it != g_refuge_memory.end()) {
                    r.score -= REFUGE_MEMORY_WEIGHT * mem_it->second.penalty();
                }
            }

            // Phase L2: Bandit shadow logging
            int bandit_idx = -1;
            bool bandit_would_apply = false;
            if (g_bandit_initialized && scenario_int < BANDIT_N_SCENARIO) {
                int bloc_loc = ctx.agent_locations[r.blocker];
                int occ_count = 0, total_nb = static_cast<int>(ctx.neighbors[bloc_loc].size());
                for (int nb_cell : ctx.neighbors[bloc_loc]) {
                    if (ctx.prev_decision[nb_cell] >= 0 && ctx.prev_decision[nb_cell] != r.blocker)
                        occ_count++;
                }
                float occ_frac = (total_nb > 0) ? static_cast<float>(occ_count) / total_nb : 0.0f;
                bandit_idx = bandit_bucket_index(
                    scenario_int,
                    bandit_stall_bucket(eval_stall_streak[r.blocker]),
                    bandit_occ_bucket(occ_frac),
                    g_bandit_map_type_cached);
                if (bandit_idx >= 0 && bandit_idx < BANDIT_N_BUCKETS) {
                    auto& bb = g_bandit_buckets[bandit_idx];
                    float p_apply = bandit_sample_beta(bb.alpha_apply, bb.beta_apply);
                    float p_skip  = bandit_sample_beta(bb.alpha_skip, bb.beta_skip);
                    bandit_would_apply = (p_apply >= p_skip);
                }
            }

            // Gating logic: V2 uses pre-computed will_apply, V1 uses inline gating
            bool scenario_ok = (scenario == BlockerScenario::GOAL_BLOCKER);
            bool will_apply;
            std::string reason_skip;

            if (EVAL_V2_MODE) {
                // V2: decision already made by v2_global_rank
                will_apply = item.will_apply;
                reason_skip = item.v2_skip ? item.v2_skip : "";
            } else {
                // V1: inline gating
                will_apply = g_eval_active && applied < max_interventions
                              && r.refuge >= 0 && scenario_ok;
                if (!g_eval_active) reason_skip = "inactive";
                else if (applied >= max_interventions) reason_skip = "budget";
                else if (r.refuge < 0) reason_skip = "no_refuge";
                else if (!scenario_ok) reason_skip = "scenario";
                else reason_skip = "";
            }

            if (will_apply) {
                lns.tasks[r.blocker] = r.refuge;
                require_guide_path[r.blocker] = true;
                eval_refuge_override[r.blocker] = true;
                eval_refuge_target[r.blocker] = r.refuge;
                eval_cooldown[r.blocker] = EVAL_COOLDOWN_CYCLES;
                applied++;

                // EVOUT: enqueue for multi-horizon outcome tracking
                if (static_cast<int>(evout_queue.size()) < EVOUT_MAX) {
                    int bloc_loc = ctx.agent_locations[r.blocker];
                    // Count baseline stalled in 2-hop
                    int baseline_stalled = 0;
                    for (int nb : ctx.neighbors[bloc_loc]) {
                        int occ = ctx.prev_decision[nb];
                        if (occ >= 0 && occ != r.blocker && ctx.stalled[occ])
                            baseline_stalled++;
                        for (int nb2 : ctx.neighbors[nb]) {
                            int occ2 = ctx.prev_decision[nb2];
                            if (occ2 >= 0 && occ2 != r.blocker && occ2 != occ &&
                                ctx.stalled[occ2])
                                baseline_stalled++;
                        }
                    }
                    evout_queue.push_back({
                        rid, eval_cycles, r.blocker, r.refuge, bloc_loc,
                        eval_cycles,
                        false, false, false, false,
                        false, false, false, 0,
                        baseline_stalled
                    });
                }
            }

            // === EVLOG: 1 line TSV per candidate ===
            {
                int bloc_loc = ctx.agent_locations[r.blocker];
                int bloc_goal = ctx.agent_goals[r.blocker];
                int bloc_deg = static_cast<int>(lns.neighbors[bloc_loc].size());
                int bloc_stall = eval_stall_streak[r.blocker];
                bool bloc_inter = (bloc_deg >= 3);
                int bloc_cor = (bloc_loc < static_cast<int>(corr_ref.size())) ? corr_ref[bloc_loc] : -1;
                // is_mouth: blocker at intersection adjacent to a corridor
                bool bloc_mouth = false;
                if (bloc_inter) {
                    for (int mnb : lns.neighbors[bloc_loc]) {
                        if (mnb < static_cast<int>(corr_ref.size()) && corr_ref[mnb] >= 0) {
                            bloc_mouth = true; break;
                        }
                    }
                }

                // Local state
                int n_free = 0, n_s1 = 0, n_s2 = 0, n_m1 = 0;
                float flow_sum = 0;
                for (int nb : lns.neighbors[bloc_loc]) {
                    if (ctx.prev_decision[nb] < 0) n_free++;
                    int occ = ctx.prev_decision[nb];
                    if (occ >= 0 && occ != r.blocker) {
                        if (ctx.stalled[occ]) n_s1++;
                        else if (ctx.agent_goals[occ] != nb) n_m1++;
                    }
                    for (int nb2 : lns.neighbors[nb]) {
                        int occ2 = ctx.prev_decision[nb2];
                        if (occ2 >= 0 && occ2 != r.blocker && ctx.stalled[occ2]) n_s2++;
                    }
                }
                for (int d = 0; d < 4; d++) flow_sum += eval_flow[bloc_loc].d[d];

                // Candidate features
                const char* tmpl_name = "SIDESTEP";  // default for V1 (all are sidestep)
                int tgt_deg = (r.refuge >= 0 && r.refuge < static_cast<int>(lns.neighbors.size()))
                    ? static_cast<int>(lns.neighbors[r.refuge].size()) : 0;
                int tgt_cor = (r.refuge >= 0 && r.refuge < static_cast<int>(corr_ref.size()))
                    ? corr_ref[r.refuge] : -1;
                bool tgt_safe = (r.refuge >= 0);  // passed safety filter if in results
                int static_h = (r.refuge >= 0)
                    ? std::abs(bloc_loc / env->cols - r.refuge / env->cols)
                      + std::abs(bloc_loc % env->cols - r.refuge % env->cols)
                    : 0;
                int race = (r.refuge >= 0) ? refuge_race_risk(r.blocker, r.refuge, ctx) : 0;

                // EVLOG line (record_id is first field, same rid used in EVOUT)
                // rid was assigned at top of this candidate's processing
                // Shadow GB inference
                float gb_score = 0.0f;
                if (SHADOW_GB_INFERENCE) {
                    float feats[15] = {
                        static_cast<float>(bloc_deg),
                        static_cast<float>(bloc_stall),
                        static_cast<float>(bloc_inter),
                        static_cast<float>(bloc_cor >= 0 ? 1 : 0),
                        static_cast<float>(bloc_mouth),
                        static_cast<float>(n_free),
                        static_cast<float>(n_s1),
                        static_cast<float>(n_s2),
                        static_cast<float>(n_m1),
                        flow_sum,
                        r.score,
                        static_cast<float>(static_h),
                        static_cast<float>(race),
                        static_cast<float>(tgt_deg),
                        static_cast<float>(tgt_cor >= 0 ? 1 : 0),
                    };
                    gb_score = gb_predict(feats);
                }

                evlog_buffer.push_back(
                    "EVLOG\t" + std::to_string(rid) + "\t"
                    + std::to_string(eval_cycles) + "\t"
                    + std::to_string(env->curr_timestep) + "\t"
                    + std::to_string(r.blocker) + "\t"
                    + std::to_string(bloc_loc) + "\t"
                    + std::to_string(bloc_goal) + "\t"
                    + std::to_string(bloc_deg) + "\t"
                    + std::to_string(bloc_stall) + "\t"
                    + std::to_string(bloc_inter) + "\t"
                    + std::to_string(bloc_cor) + "\t"
                    + std::to_string(bloc_mouth) + "\t"
                    + std::to_string(n_free) + "\t"
                    + std::to_string(n_s1) + "\t"
                    + std::to_string(n_s2) + "\t"
                    + std::to_string(n_m1) + "\t"
                    + std::to_string(static_cast<int>(flow_sum)) + "\t"
                    + tmpl_name + "\t"
                    + std::to_string(r.refuge) + "\t"
                    + std::to_string(tgt_deg) + "\t"
                    + std::to_string(tgt_cor) + "\t"
                    + std::to_string(tgt_safe) + "\t"
                    + std::to_string(r.score) + "\t"
                    + std::to_string(static_h) + "\t"
                    + std::to_string(race) + "\t"
                    + std::to_string(will_apply) + "\t"
                    + reason_skip + "\t"
                    + std::to_string(gb_score)
                );
            }

            // Record for outcome tracking
            if (static_cast<int>(eval_outcome_log.size()) < OUTCOME_LOG_MAX) {
                // Count local stalled in 2-hop neighborhood at intervention time
                int local_stalled = 0;
                int loc = ctx.agent_locations[r.blocker];
                for (int nb : ctx.neighbors[loc]) {
                    int occ = ctx.prev_decision[nb];
                    if (occ >= 0 && occ != r.blocker && ctx.stalled[occ])
                        local_stalled++;
                    for (int nb2 : ctx.neighbors[nb]) {
                        int occ2 = ctx.prev_decision[nb2];
                        if (occ2 >= 0 && occ2 != r.blocker && occ2 != occ &&
                            ctx.stalled[occ2])
                            local_stalled++;
                    }
                }

                // Cascade 1-hop and 2-hop counts
                int cascade_1 = cascade_potential(r.blocker, ctx);
                int cascade_2 = local_stalled;  // 2-hop stalled (already computed)

                // Corridor and intersection info
                int cor_id = -1;
                if (loc < static_cast<int>(corr_ref.size()))
                    cor_id = corr_ref[loc];
                bool at_inter = (lns.neighbors[loc].size() >= 3);

                int blocker_deg = static_cast<int>(lns.neighbors[loc].size());
                int refuge_deg = (r.refuge >= 0 && r.refuge < static_cast<int>(lns.neighbors.size()))
                    ? static_cast<int>(lns.neighbors[r.refuge].size()) : 0;

                // 1-step reachability analysis
                bool refuge_adj = false;
                bool adj_free = false;
                int n_free = 0;
                for (size_t ni = 0; ni < lns.neighbors[loc].size(); ni++) {
                    int nb = lns.neighbors[loc][ni];
                    bool free = (prev_decision[nb] == -1 || prev_decision[nb] == r.blocker);
                    if (free) n_free++;
                    if (nb == r.refuge) {
                        refuge_adj = true;
                        adj_free = free;
                    }
                }

                eval_outcome_log.push_back({
                    static_cast<int>(eval_cycles),
                    r.blocker, r.refuge, r.score,
                    scenario, will_apply,
                    loc, eval_stall_streak[r.blocker],
                    cor_id, cascade_1, cascade_2, at_inter,
                    -1, false, local_stalled,
                    false, will_apply,
                    blocker_deg, refuge_deg,
                    refuge_adj, adj_free, n_free
                });
            }
        }

        // === Check outcomes of past interventions ===
        for (auto& rec : eval_outcome_log) {
            if (rec.outcome_cycle >= 0) continue;  // already checked
            if (static_cast<int>(eval_cycles) - rec.cycle < OUTCOME_CHECK_DELAY) continue;

            rec.outcome_cycle = static_cast<int>(eval_cycles);

            // Did blocker move from original location?
            int curr_loc = (rec.blocker < n) ? agent_locs[rec.blocker] : -1;
            rec.blocker_moved = (curr_loc != rec.blocker_loc);

            // Count current local stalled in 2-hop of original blocker location
            int local_stalled_now = 0;
            for (int nb : ctx.neighbors[rec.blocker_loc]) {
                int occ = ctx.prev_decision[nb];
                if (occ >= 0 && ctx.stalled[occ]) local_stalled_now++;
                for (int nb2 : ctx.neighbors[nb]) {
                    int occ2 = ctx.prev_decision[nb2];
                    if (occ2 >= 0 && occ2 != occ && ctx.stalled[occ2])
                        local_stalled_now++;
                }
            }
            rec.local_stuck_delta = local_stalled_now - rec.local_stuck_delta;
            // negative delta = improvement (fewer stalled)

            // Miss analysis: check if refuge is occupied now
            if (rec.refuge >= 0 && rec.refuge < static_cast<int>(env->map.size())) {
                rec.refuge_occupied_at_check = (ctx.prev_decision[rec.refuge] >= 0 &&
                                                ctx.prev_decision[rec.refuge] != rec.blocker);
            }

            // Phase 6: Update refuge quality memory
            if (rec.refuge >= 0 && rec.applied) {
                int sc = static_cast<int>(rec.scenario);
                bool success = rec.blocker_moved && (rec.local_stuck_delta < 0);
                auto& rh = g_refuge_memory[{rec.refuge, sc}];
                if (success) rh.successes++;
                else rh.failures++;
            }

            // Phase L2: Update bandit arms
            if (g_bandit_initialized && rec.applied) {
                int sc = static_cast<int>(rec.scenario);
                if (sc < BANDIT_N_SCENARIO) {
                    // Reconstruct bucket index from record data
                    int bloc_loc = rec.blocker_loc;
                    int occ_c = 0, total_c = static_cast<int>(ctx.neighbors[bloc_loc].size());
                    for (int nb : ctx.neighbors[bloc_loc]) {
                        if (ctx.prev_decision[nb] >= 0) occ_c++;
                    }
                    float occ_f = (total_c > 0) ? static_cast<float>(occ_c) / total_c : 0.0f;
                    int bi = bandit_bucket_index(sc,
                        bandit_stall_bucket(rec.stall_at_intervention),
                        bandit_occ_bucket(occ_f),
                        g_bandit_map_type_cached);
                    if (bi >= 0 && bi < BANDIT_N_BUCKETS) {
                        bool improved = rec.blocker_moved && (rec.local_stuck_delta < 0);
                        // Applied: update apply arm
                        if (improved) g_bandit_buckets[bi].alpha_apply += 1.0f;
                        else g_bandit_buckets[bi].beta_apply += 1.0f;
                    }
                }
            }
            // Skip arm: update when NOT applied but outcome observed
            if (g_bandit_initialized && !rec.applied) {
                int sc = static_cast<int>(rec.scenario);
                if (sc < BANDIT_N_SCENARIO) {
                    int bloc_loc = rec.blocker_loc;
                    int occ_c = 0, total_c = static_cast<int>(ctx.neighbors[bloc_loc].size());
                    for (int nb : ctx.neighbors[bloc_loc]) {
                        if (ctx.prev_decision[nb] >= 0) occ_c++;
                    }
                    float occ_f = (total_c > 0) ? static_cast<float>(occ_c) / total_c : 0.0f;
                    int bi = bandit_bucket_index(sc,
                        bandit_stall_bucket(rec.stall_at_intervention),
                        bandit_occ_bucket(occ_f),
                        g_bandit_map_type_cached);
                    if (bi >= 0 && bi < BANDIT_N_BUCKETS) {
                        // Natural resolution (blocker moved without intervention)
                        bool natural_resolve = rec.blocker_moved && (rec.local_stuck_delta < 0);
                        if (natural_resolve) g_bandit_buckets[bi].alpha_skip += 1.0f;
                        else g_bandit_buckets[bi].beta_skip += 1.0f;
                    }
                }
            }
        }

        // === Periodic outcome summary ===
        if (eval_cycles % 100 == 0) {
            // Aggregate outcomes by scenario and applied/shadow
            int counts[2][4] = {};  // [applied][scenario] = count
            int moved[2][4] = {};
            int improved[2][4] = {};  // local_stuck_delta < 0
            int total_checked = 0;

            for (auto& rec : eval_outcome_log) {
                if (rec.outcome_cycle < 0) continue;
                total_checked++;
                int a = rec.applied ? 1 : 0;
                int s = static_cast<int>(rec.scenario);
                if (s < 0 || s > 3) s = 3;
                counts[a][s]++;
                if (rec.blocker_moved) moved[a][s]++;
                if (rec.local_stuck_delta < 0) improved[a][s]++;
            }

            const char* snames[] = {"GOAL_BLK", "MUTUAL", "MOVING", "UNK"};
            int stalled_count = 0;
            for (int i = 0; i < n; i++) {
                if (eval_stalled[i]) stalled_count++;
            }

            std::cerr << "[Eval] cycle=" << eval_cycles
                      << " active=" << (g_eval_active ? "YES" : "NO")
                      << " level=" << (EVAL_LEVEL2_MODE ? "L2" : "L3")
                      << " stalled=" << stalled_count
                      << " blockers=" << blocker_set.size()
                      << " applied=" << applied
                      << " checked=" << total_checked
                      << std::endl;

            for (int a = 0; a <= 1; a++) {
                for (int s = 0; s < 4; s++) {
                    if (counts[a][s] == 0) continue;
                    std::cerr << "[EvalOutcome] "
                              << (a ? "APPLIED" : "SHADOW") << " "
                              << snames[s]
                              << " n=" << counts[a][s]
                              << " moved=" << moved[a][s]
                              << " improved=" << improved[a][s]
                              << " move%=" << (100*moved[a][s]/std::max(1,counts[a][s]))
                              << " improve%=" << (100*improved[a][s]/std::max(1,counts[a][s]))
                              << std::endl;
                }
            }

            // Bucket analysis: APPLIED GOAL_BLK success vs miss
            {
                int success_corridor=0, success_intersection=0, success_cascade_sum=0;
                int miss_corridor=0, miss_intersection=0, miss_cascade_sum=0;
                int success_count=0, miss_count=0;
                int miss_high_cascade=0;  // miss with cascade_2hop >= 3

                for (auto& rec : eval_outcome_log) {
                    if (rec.outcome_cycle < 0) continue;
                    if (!rec.applied) continue;
                    if (rec.scenario != BlockerScenario::GOAL_BLOCKER) continue;

                    bool success = (rec.local_stuck_delta < 0);
                    if (success) {
                        success_count++;
                        if (rec.corridor_id >= 0) success_corridor++;
                        if (rec.at_intersection) success_intersection++;
                        success_cascade_sum += rec.cascade_2hop;
                    } else {
                        miss_count++;
                        if (rec.corridor_id >= 0) miss_corridor++;
                        if (rec.at_intersection) miss_intersection++;
                        miss_cascade_sum += rec.cascade_2hop;
                        if (rec.cascade_2hop >= 3) miss_high_cascade++;
                    }
                }

                // Miss reason analysis
                int miss_refuge_occupied = 0;
                int miss_refuge_deg1 = 0, miss_refuge_deg2 = 0;
                int miss_blocker_deg2 = 0, miss_blocker_deg3plus = 0;

                for (auto& rec : eval_outcome_log) {
                    if (rec.outcome_cycle < 0 || !rec.applied) continue;
                    if (rec.scenario != BlockerScenario::GOAL_BLOCKER) continue;
                    if (rec.blocker_moved) continue;  // not a miss
                    if (rec.refuge_occupied_at_check) miss_refuge_occupied++;
                    if (rec.refuge_degree <= 1) miss_refuge_deg1++;
                    else if (rec.refuge_degree == 2) miss_refuge_deg2++;
                    if (rec.blocker_degree <= 2) miss_blocker_deg2++;
                    else miss_blocker_deg3plus++;
                }

                if (success_count + miss_count > 0) {
                    std::cerr << "[EvalBucket] GOAL_BLK:"
                              << " success=" << success_count
                              << "(cor=" << success_corridor
                              << " inter=" << success_intersection
                              << " avg_c2=" << (success_count>0?success_cascade_sum/success_count:0) << ")"
                              << " miss=" << miss_count
                              << "(cor=" << miss_corridor
                              << " inter=" << miss_intersection
                              << " avg_c2=" << (miss_count>0?miss_cascade_sum/miss_count:0)
                              << " high_cascade=" << miss_high_cascade << ")"
                              << std::endl;
                    // 1-step reachability breakdown
                int miss_adj=0, miss_adj_free=0, miss_nonadj=0;
                int miss_no_free_nb=0;
                for (auto& rec : eval_outcome_log) {
                    if (rec.outcome_cycle < 0 || !rec.applied) continue;
                    if (rec.scenario != BlockerScenario::GOAL_BLOCKER) continue;
                    if (rec.blocker_moved) continue;
                    if (rec.refuge_is_adjacent) {
                        miss_adj++;
                        if (rec.adjacent_cell_free) miss_adj_free++;
                    } else {
                        miss_nonadj++;
                    }
                    if (rec.n_free_neighbors == 0) miss_no_free_nb++;
                }

                // Race risk on miss cases
                int miss_race_0=0, miss_race_1=0, miss_race_2plus=0;
                for (auto& rec : eval_outcome_log) {
                    if (rec.outcome_cycle < 0 || !rec.applied) continue;
                    if (rec.scenario != BlockerScenario::GOAL_BLOCKER) continue;
                    if (rec.blocker_moved) continue;
                    if (rec.refuge >= 0) {
                        int risk = refuge_race_risk(rec.blocker, rec.refuge, ctx);
                        if (risk == 0) miss_race_0++;
                        else if (risk == 1) miss_race_1++;
                        else miss_race_2plus++;
                    }
                }

                if (miss_count > 0) {
                    std::cerr << "[EvalMiss] refuge_occupied=" << miss_refuge_occupied
                              << " refuge_deg1=" << miss_refuge_deg1
                              << " refuge_deg2=" << miss_refuge_deg2
                              << " blocker_deg2=" << miss_blocker_deg2
                              << " blocker_deg3+=" << miss_blocker_deg3plus
                              << std::endl;
                    std::cerr << "[EvalMiss1Step] adjacent=" << miss_adj
                              << "(free=" << miss_adj_free << ")"
                              << " non_adjacent=" << miss_nonadj
                              << " no_free_neighbor=" << miss_no_free_nb
                              << " race0=" << miss_race_0
                              << " race1=" << miss_race_1
                              << " race2+=" << miss_race_2plus
                              << std::endl;
                    // The key question: adj+free but didn't move = PIBT/priority problem
                    // adj+occupied = 1-step blocked
                    // non-adjacent = refuge too far
                }
                }
            }

            // Phase 6: Refuge memory summary
            {
                int mem_entries = static_cast<int>(g_refuge_memory.size());
                int penalty_active = 0;
                for (auto& [k, v] : g_refuge_memory) {
                    if (v.penalty() > 0.0f) penalty_active++;
                }
                std::cerr << "[RefugeMemory] entries=" << mem_entries
                          << " penalty_active=" << penalty_active
                          << std::endl;
            }

            // Phase L2: Bandit summary (shadow mode)
            if (g_bandit_initialized) {
                int buckets_with_data = 0;
                float avg_apply_mean = 0, avg_skip_mean = 0;
                for (int bi = 0; bi < BANDIT_N_BUCKETS; bi++) {
                    auto& bb = g_bandit_buckets[bi];
                    int total = static_cast<int>(bb.alpha_apply + bb.beta_apply +
                                                 bb.alpha_skip + bb.beta_skip - 4.0f);
                    if (total > 0) {
                        buckets_with_data++;
                        avg_apply_mean += bb.alpha_apply / (bb.alpha_apply + bb.beta_apply);
                        avg_skip_mean += bb.alpha_skip / (bb.alpha_skip + bb.beta_skip);
                    }
                }
                if (buckets_with_data > 0) {
                    avg_apply_mean /= buckets_with_data;
                    avg_skip_mean /= buckets_with_data;
                }
                std::cerr << "[Bandit] shadow=" << (BANDIT_SHADOW_MODE ? "YES" : "NO")
                          << " buckets_with_data=" << buckets_with_data
                          << " avg_apply_mean=" << avg_apply_mean
                          << " avg_skip_mean=" << avg_skip_mean
                          << std::endl;
            }

            // Trim old records
            if (static_cast<int>(eval_outcome_log.size()) > OUTCOME_LOG_MAX / 2) {
                eval_outcome_log.erase(
                    std::remove_if(eval_outcome_log.begin(), eval_outcome_log.end(),
                        [](const InterventionRecord& r) { return r.outcome_cycle >= 0; }),
                    eval_outcome_log.end());
            }
        }

        // === EVOUT: multi-horizon outcome checks ===
        {
            auto it = evout_queue.begin();
            while (it != evout_queue.end()) {
                long long age = eval_cycles - it->apply_cycle;

                // 5-cycle check
                if (!it->checked_5 && age >= 5) {
                    it->checked_5 = true;
                    int curr = (it->blocker < n) ? agent_locs[it->blocker] : -1;
                    it->moved_5 = (curr != it->blocker_loc);
                    // Count stalled in 2-hop now
                    int stalled_now = 0;
                    if (it->blocker_loc >= 0 && it->blocker_loc < static_cast<int>(env->map.size())) {
                        for (int nb : lns.neighbors[it->blocker_loc]) {
                            int occ = ctx.prev_decision[nb];
                            if (occ >= 0 && ctx.stalled[occ]) stalled_now++;
                            for (int nb2 : lns.neighbors[nb]) {
                                int occ2 = ctx.prev_decision[nb2];
                                if (occ2 >= 0 && occ2 != occ && ctx.stalled[occ2]) stalled_now++;
                            }
                        }
                    }
                    it->improved_5 = (stalled_now < it->local_stalled_at_apply);
                    // Check if refuge is occupied
                    it->refuge_occ_5 = (it->target_cell >= 0 &&
                        ctx.prev_decision[it->target_cell] >= 0 &&
                        ctx.prev_decision[it->target_cell] != it->blocker);
                }

                // 20-cycle check
                if (!it->checked_20 && age >= 20) {
                    it->checked_20 = true;
                    int curr = (it->blocker < n) ? agent_locs[it->blocker] : -1;
                    it->moved_20 = (curr != it->blocker_loc);
                    int stalled_now = 0;
                    if (it->blocker_loc >= 0 && it->blocker_loc < static_cast<int>(env->map.size())) {
                        for (int nb : lns.neighbors[it->blocker_loc]) {
                            int occ = ctx.prev_decision[nb];
                            if (occ >= 0 && ctx.stalled[occ]) stalled_now++;
                            for (int nb2 : lns.neighbors[nb]) {
                                int occ2 = ctx.prev_decision[nb2];
                                if (occ2 >= 0 && occ2 != occ && ctx.stalled[occ2]) stalled_now++;
                            }
                        }
                    }
                    it->improved_20 = (stalled_now < it->local_stalled_at_apply);
                    it->release_gain_20 = it->local_stalled_at_apply - stalled_now;

                    // Output EVOUT line (single write to avoid stderr interleave)
                    std::string evout_line = "EVOUT\t"
                        + std::to_string(it->record_id) + "\t"
                        + std::to_string(it->context_id) + "\t"
                        + std::to_string(it->blocker) + "\t"
                        + std::to_string(it->target_cell) + "\t"
                        + std::to_string(it->moved_5) + "\t"
                        + std::to_string(it->moved_20) + "\t"
                        + std::to_string(it->improved_5) + "\t"
                        + std::to_string(it->improved_20) + "\t"
                        + std::to_string(it->release_gain_20) + "\t"
                        + std::to_string(it->refuge_occ_5) + "\n";
                    std::cerr << evout_line;
                }

                // Remove completed records
                if (it->checked_20) {
                    it = evout_queue.erase(it);
                } else {
                    ++it;
                }
            }
        }

        // === High-confidence override ===
        // For each V1-applied blocker, check if V2 has a better candidate
        // with gb_score >= threshold. If so, override V1's choice.
        static int override_count = 0;
        static int override_improved = 0;
        static int override_total = 0;

        if (GB_OVERRIDE_ENABLED && SHADOW_GB_INFERENCE && !EVAL_V2_MODE) {
            // Build map: blocker -> V1 applied target
            std::unordered_map<int, int> v1_targets;
            for (auto& item : loop_items) {
                if (item.will_apply) v1_targets[item.blocker] = item.refuge;
            }

            // For each V1-applied blocker, find model top-1 from V2 candidates
            std::unordered_map<int, V2Candidate> model_best;
            for (auto& c : v2_all_candidates) {
                if (c.tmpl == Template::ABSTAIN) continue;
                if (!c.is_safe) continue;
                if (v1_targets.find(c.blocker) == v1_targets.end()) continue;

                // Compute gb_score
                int bloc_loc = ctx.agent_locations[c.blocker];
                int bloc_stall = eval_stall_streak[c.blocker];
                int bloc_deg = static_cast<int>(lns.neighbors[bloc_loc].size());
                bool bloc_inter = (bloc_deg >= 3);
                int bloc_cor = (bloc_loc < static_cast<int>(corr_ref.size())) ? corr_ref[bloc_loc] : -1;
                bool bloc_mouth = false;
                if (bloc_inter) for (int mnb : lns.neighbors[bloc_loc])
                    if (mnb < static_cast<int>(corr_ref.size()) && corr_ref[mnb] >= 0) { bloc_mouth=true; break; }
                int n_free=0, n_s1=0, n_s2=0, n_m1=0;
                float flow_sum=0;
                for (int nb : lns.neighbors[bloc_loc]) {
                    if (ctx.prev_decision[nb]<0) n_free++;
                    int occ=ctx.prev_decision[nb];
                    if (occ>=0&&occ!=c.blocker) {
                        if (ctx.stalled[occ]) n_s1++;
                        else if (ctx.agent_goals[occ]!=nb) n_m1++;
                    }
                    for (int nb2 : lns.neighbors[nb]) {
                        int occ2=ctx.prev_decision[nb2];
                        if (occ2>=0&&occ2!=c.blocker&&ctx.stalled[occ2]) n_s2++;
                    }
                }
                for (int d=0;d<4;d++) flow_sum+=eval_flow[bloc_loc].d[d];
                int race = (c.target_cell>=0) ? refuge_race_risk(c.blocker, c.target_cell, ctx) : 0;
                int static_h = (c.target_cell>=0)
                    ? std::abs(bloc_loc/env->cols-c.target_cell/env->cols)
                      + std::abs(bloc_loc%env->cols-c.target_cell%env->cols) : 0;

                float feats[15] = {
                    (float)bloc_deg,(float)bloc_stall,(float)bloc_inter,
                    (float)(bloc_cor>=0?1:0),(float)bloc_mouth,
                    (float)n_free,(float)n_s1,(float)n_s2,(float)n_m1,
                    flow_sum,c.score,(float)static_h,(float)race,
                    (float)c.target_degree,(float)(c.target_corridor>=0?1:0),
                };
                float gb = gb_predict(feats);

                if (gb >= GB_OVERRIDE_THRESHOLD) {
                    auto it = model_best.find(c.blocker);
                    if (it == model_best.end() || gb > gb_predict(feats)) {
                        // Store candidate with highest gb_score
                        model_best[c.blocker] = c;
                        model_best[c.blocker].score = gb;  // store gb_score in score field
                    }
                }
            }

            // Override V1 targets with model choices
            for (auto& [blocker, mc] : model_best) {
                int v1_target = v1_targets[blocker];
                if (mc.target_cell != v1_target && mc.target_cell >= 0) {
                    // Override!
                    lns.tasks[blocker] = mc.target_cell;
                    eval_refuge_target[blocker] = mc.target_cell;
                    // guide path already set to require_guide_path by V1 apply
                    override_count++;
                    override_total++;
                }
            }

            if (eval_cycles % 100 == 0 && override_total > 0) {
                std::cerr << "[GBOverride] total=" << override_total
                          << " threshold=" << GB_OVERRIDE_THRESHOLD
                          << std::endl;
            }
        }

        // V2 shadow candidates: log all non-applied V2 candidates
        // These have applied=0 and include gb_score for disagreement analysis.
        if (SHADOW_GB_INFERENCE && !EVAL_V2_MODE) {
            for (auto& c : v2_all_candidates) {
                if (c.tmpl == Template::ABSTAIN) continue;
                // Check if this candidate was already logged as V1 applied
                // (V1 applied candidates are already in evlog_buffer)
                // V2 shadow candidates are always not-applied
                long long rid = next_record_id++;
                int bloc_loc = ctx.agent_locations[c.blocker];
                int bloc_goal = ctx.agent_goals[c.blocker];
                int bloc_deg = static_cast<int>(lns.neighbors[bloc_loc].size());
                int bloc_stall = eval_stall_streak[c.blocker];
                bool bloc_inter = (bloc_deg >= 3);
                int bloc_cor = (bloc_loc < static_cast<int>(corr_ref.size())) ? corr_ref[bloc_loc] : -1;
                bool bloc_mouth = false;
                if (bloc_inter) {
                    for (int mnb : lns.neighbors[bloc_loc])
                        if (mnb < static_cast<int>(corr_ref.size()) && corr_ref[mnb] >= 0) { bloc_mouth=true; break; }
                }
                int n_free=0, n_s1=0, n_s2=0, n_m1=0;
                float flow_sum=0;
                for (int nb : lns.neighbors[bloc_loc]) {
                    if (ctx.prev_decision[nb]<0) n_free++;
                    int occ=ctx.prev_decision[nb];
                    if (occ>=0&&occ!=c.blocker) {
                        if (ctx.stalled[occ]) n_s1++;
                        else if (ctx.agent_goals[occ]!=nb) n_m1++;
                    }
                    for (int nb2 : lns.neighbors[nb]) {
                        int occ2=ctx.prev_decision[nb2];
                        if (occ2>=0&&occ2!=c.blocker&&ctx.stalled[occ2]) n_s2++;
                    }
                }
                for (int d=0;d<4;d++) flow_sum+=eval_flow[bloc_loc].d[d];

                int race = (c.target_cell >= 0) ? refuge_race_risk(c.blocker, c.target_cell, ctx) : 0;
                int static_h = (c.target_cell >= 0)
                    ? std::abs(bloc_loc/env->cols - c.target_cell/env->cols)
                      + std::abs(bloc_loc%env->cols - c.target_cell%env->cols) : 0;

                float gb_score = 0.0f;
                float feats[15] = {
                    (float)bloc_deg, (float)bloc_stall, (float)bloc_inter,
                    (float)(bloc_cor>=0?1:0), (float)bloc_mouth,
                    (float)n_free, (float)n_s1, (float)n_s2, (float)n_m1,
                    flow_sum, c.score, (float)static_h, (float)race,
                    (float)c.target_degree, (float)(c.target_corridor>=0?1:0),
                };
                gb_score = gb_predict(feats);

                evlog_buffer.push_back(
                    "EVLOG\t" + std::to_string(rid) + "\t"
                    + std::to_string(eval_cycles) + "\t"
                    + std::to_string(env->curr_timestep) + "\t"
                    + std::to_string(c.blocker) + "\t"
                    + std::to_string(bloc_loc) + "\t"
                    + std::to_string(bloc_goal) + "\t"
                    + std::to_string(bloc_deg) + "\t"
                    + std::to_string(bloc_stall) + "\t"
                    + std::to_string(bloc_inter) + "\t"
                    + std::to_string(bloc_cor) + "\t"
                    + std::to_string(bloc_mouth) + "\t"
                    + std::to_string(n_free) + "\t"
                    + std::to_string(n_s1) + "\t"
                    + std::to_string(n_s2) + "\t"
                    + std::to_string(n_m1) + "\t"
                    + std::to_string(static_cast<int>(flow_sum)) + "\t"
                    + template_name(c.tmpl) + "\t"
                    + std::to_string(c.target_cell) + "\t"
                    + std::to_string(c.target_degree) + "\t"
                    + std::to_string(c.target_corridor) + "\t"
                    + std::to_string(c.is_safe) + "\t"
                    + std::to_string(c.score) + "\t"
                    + std::to_string(static_h) + "\t"
                    + std::to_string(race) + "\t"
                    + "0\t"  // applied=0 (shadow candidate)
                    + "v2_shadow\t"
                    + std::to_string(gb_score)
                );
            }
        }

        // Flush EVLOG buffer to stderr
        for (const auto& line : evlog_buffer) {
            std::cerr << line << std::endl;
        }
    }

    auto guide_start = std::chrono::steady_clock::now();
    update_guide_paths_once_for_multistep(env, flow_end_time);
    auto guide_end = std::chrono::steady_clock::now();

    // commit cross-episode priority update
    p = local_priority;

    // Planning cycle timing diagnostic
    static long long diag_calls = 0;
    diag_calls++;
    if (diag_calls % 100 == 0) {
        auto guide_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
            guide_end - guide_start).count();
        auto remaining_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
            flow_end_time - guide_end).count();
        std::cerr << "[PlanDiag] call=" << diag_calls
                  << " flow_budget=" << flow_budget_ms << "ms"
                  << " guide_actual=" << guide_ms << "ms"
                  << " remaining_after_guide=" << remaining_ms << "ms"
                  << " num_steps=" << num_steps
                  << " pibt_alloc=" << (pibt_time * num_steps) << "ms"
                  << std::endl;
    }

    for (int step = 0; step < num_steps; step++) {
        std::vector<Action> one_step_actions;

        if (step > 0) {
            refresh_multistep_step_state(env, local_priority);
        }

        run_multistep_pibt_once(env, local_priority, one_step_actions);

        append_actions_and_rollout_states(env, actions, one_step_actions);
    }

    // Clear refuge overrides at episode end (recovery in next cycle)
    std::fill(eval_refuge_override.begin(), eval_refuge_override.end(), false);

    // restore env state after internal rollout simulation
    env->curr_states = original_states;
    env->curr_timestep = original_timestep;
    decided = original_decided;
}

} // namespace CustomPlanner
