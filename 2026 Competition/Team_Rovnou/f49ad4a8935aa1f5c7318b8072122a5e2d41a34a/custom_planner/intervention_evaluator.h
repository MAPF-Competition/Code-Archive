#pragma once
// Intervention Evaluator: scored refuge selection for goal-arrived blockers.
// Pure functions — no static state, no side effects.
// All state (refuge_override, stall_streak, etc.) lives in custom_planner.cpp.

#include <vector>
#include <unordered_set>
#include <unordered_map>
#include <algorithm>
#include <cmath>

namespace CustomPlanner {

// Forward declarations for DefaultPlanner types used in EvalContext.
// These avoid pulling in heavy headers for unit tests.
struct Int4 {
    int d[4];
};

struct HeuristicTable {
    std::vector<int> htable;
    bool empty() const { return htable.empty(); }
};

// Neighbors type: adjacency list per cell.
using Neighbors = std::vector<std::vector<int>>;

// Intervention result for one blocker.
struct InterventionResult {
    int blocker;
    int refuge;     // -1 = no viable refuge (PRI_ONLY)
    float score;
};

// Weights for scoring.
struct InterventionWeights {
    float w_freed      = 10.0f;
    float w_cascade    = 5.0f;
    float w_roundtrip  = 1.0f;
    float w_congestion = 2.0f;
    float w_race       = 0.0f;  // OFF: race=0 in 86% of misses → race is NOT the cause
};

// Read-only context for evaluator.
// agent_locations, prev_decision, at_goal: from curr_states (predict).
// stalled, stall_streak: from system_states (real).
struct EvalContext {
    int num_agents;
    int map_size;
    int cols;

    const std::vector<int>& prev_decision;      // cell -> agent (-1 if empty)
    const Neighbors& neighbors;                  // adjacency per cell

    std::vector<int> agent_locations;            // agent -> cell
    std::vector<int> agent_goals;                // agent -> goal cell (-1 if none)
    std::vector<bool> at_goal;                   // agent_locations[i] == agent_goals[i]

    const std::vector<int>& cell_to_corridor;

    std::vector<bool> stalled;                   // this cycle (system_states derived)
    std::vector<int> stall_streak;               // consecutive cycles stalled

    const std::vector<Int4>& flow;               // per-cell directional flow
    std::vector<HeuristicTable>& heuristics;     // indexed by goal cell
    std::unordered_set<int> goal_set;            // all agents' current goals
};

// --- Safety Filter ---
bool is_safe_refuge(int refuge, int blocker, const EvalContext& ctx,
                    const std::unordered_set<int>& reserved);

// --- Blocker Detection ---
bool is_blocking_neighbor(int i, const EvalContext& ctx);
bool is_mutual_blocking(int i, const EvalContext& ctx);

// --- Scoring ---
int get_h(const EvalContext& ctx, int from, int to);
float vertex_flow_sum(int cell, const EvalContext& ctx);
float roundtrip_detour(int blocker, int refuge, const EvalContext& ctx);
int freed_by_vacancy(int blocker, int refuge, const EvalContext& ctx);
int cascade_potential(int blocker, const EvalContext& ctx);
// Race risk: how many higher-priority neighbors can reach refuge in 1 step?
// Returns 0 (safe) to N (highly contested).
int refuge_race_risk(int blocker, int refuge, const EvalContext& ctx);

float score_refuge(int blocker, int refuge, const EvalContext& ctx,
                   const InterventionWeights& w);

// --- V1 Sequential Assignment (kept for backward compat) ---
void assign_interventions(
    std::vector<int>& blocker_set,
    const EvalContext& ctx,
    const InterventionWeights& weights,
    std::vector<InterventionResult>& results);

// ============================================================
// V2: Template-based intervention with global ranking
// ============================================================

// Action space (fixed, learning-ready)
enum class Template { SIDESTEP, BACKSTEP, POCKET, MOUTH_CLEAR, ABSTAIN };

const char* template_name(Template t);

// Candidate = instantiated (template, cell) pair for one blocker
struct V2Candidate {
    int blocker;
    Template tmpl;
    int target_cell;     // -1 for ABSTAIN
    float score;
    bool is_safe;
    // Features for logging
    int target_degree;
    int target_corridor;
};

// Instantiate all 1-step reachable candidates for a blocker.
// Deterministic: same input → same output.
std::vector<V2Candidate> v2_instantiate(
    int blocker, const EvalContext& ctx);

// Score candidates using V1 heuristic (later: learned model).
void v2_score(std::vector<V2Candidate>& cands,
              int blocker, const EvalContext& ctx,
              const InterventionWeights& w);

// Global ranking result
struct V2RankResult {
    int blocker;
    Template tmpl;
    int target_cell;
    float score;
    bool applied;
    const char* skip_reason;  // "" / "budget" / "blocker_used" / "reserved" / "low_score" / "unsafe" / "abstain"
};

// Global ranking across all blockers. Picks top-K by score.
// Resolves reserved target conflicts at apply stage.
std::vector<V2RankResult> v2_global_rank(
    const std::vector<V2Candidate>& all_candidates,
    int max_interventions,
    const EvalContext& ctx,
    const std::unordered_set<int>& reserved);

} // namespace CustomPlanner
