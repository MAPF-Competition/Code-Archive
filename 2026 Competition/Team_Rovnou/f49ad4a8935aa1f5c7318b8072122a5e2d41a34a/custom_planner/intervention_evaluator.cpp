// Intervention Evaluator: pure stateless functions for scored refuge selection.

#include "intervention_evaluator.h"

namespace CustomPlanner {

// --- Safety Filter ---

bool is_safe_refuge(int refuge, int blocker, const EvalContext& ctx,
                    const std::unordered_set<int>& reserved) {
    // 1. Occupied by another agent
    if (ctx.prev_decision[refuge] != -1 && ctx.prev_decision[refuge] != blocker)
        return false;
    // 2. Already reserved by prior intervention this cycle
    if (reserved.count(refuge))
        return false;
    // 3. Another agent's current goal
    if (ctx.goal_set.count(refuge) && ctx.agent_goals[blocker] != refuge)
        return false;
    return true;
}

// --- Blocker Detection ---

bool is_blocking_neighbor(int i, const EvalContext& ctx) {
    int loc = ctx.agent_locations[i];
    for (int nb : ctx.neighbors[loc]) {
        int occ = ctx.prev_decision[nb];
        if (occ < 0 || occ == i) continue;
        if (ctx.agent_goals[occ] != nb) return true;
    }
    return false;
}

bool is_mutual_blocking(int i, const EvalContext& ctx) {
    if (!ctx.at_goal[i]) return false;
    int loc = ctx.agent_locations[i];
    for (int nb : ctx.neighbors[loc]) {
        int occ = ctx.prev_decision[nb];
        if (occ < 0 || occ == i) continue;
        if (!ctx.at_goal[occ]) continue;
        if (ctx.stall_streak[i] > 0 || ctx.stall_streak[occ] > 0)
            return true;
    }
    return false;
}

// --- Heuristic helpers ---

int get_h(const EvalContext& ctx, int from, int to) {
    if (to >= 0 && to < static_cast<int>(ctx.heuristics.size()) &&
        !ctx.heuristics[to].htable.empty() &&
        from >= 0 && from < static_cast<int>(ctx.heuristics[to].htable.size())) {
        int v = ctx.heuristics[to].htable[from];
        if (v >= 0) return v;
    }
    // Fallback: Manhattan distance
    int r1 = from / ctx.cols, c1 = from % ctx.cols;
    int r2 = to / ctx.cols, c2 = to % ctx.cols;
    return std::abs(r1 - r2) + std::abs(c1 - c2);
}

float vertex_flow_sum(int cell, const EvalContext& ctx) {
    float sum = 0;
    for (int d = 0; d < 4; d++) sum += ctx.flow[cell].d[d];
    return sum;
}

float roundtrip_detour(int blocker, int refuge, const EvalContext& ctx) {
    int loc = ctx.agent_locations[blocker];
    int goal = ctx.agent_goals[blocker];
    int d_direct    = get_h(ctx, loc, goal);
    int d_via_refuge = get_h(ctx, loc, refuge) + get_h(ctx, refuge, goal);
    return static_cast<float>(d_via_refuge - d_direct);
}

// --- Scoring ---

int freed_by_vacancy(int blocker, int refuge, const EvalContext& ctx) {
    int blocker_loc = ctx.agent_locations[blocker];

    // Positive side: any neighbor that benefits from blocker vacating?
    // (a) stalled neighbor
    // (b) moving neighbor whose goal != their location (immediate blocking)
    bool has_blocked_neighbor = false;
    for (int nb : ctx.neighbors[blocker_loc]) {
        int occ = ctx.prev_decision[nb];
        if (occ < 0 || occ == blocker) continue;
        if (ctx.stalled[occ] || ctx.stall_streak[occ] > 0) {
            has_blocked_neighbor = true;
            break;
        }
        if (ctx.agent_goals[occ] != nb) {
            has_blocked_neighbor = true;
            break;
        }
    }
    if (!has_blocked_neighbor) return 0;

    // Negative side: does moving to refuge create new blocking?
    for (int nb : ctx.neighbors[refuge]) {
        int occ = ctx.prev_decision[nb];
        if (occ < 0 || occ == blocker) continue;

        // Case A: at-goal stalled neighbor → adjacency re-block
        if (ctx.at_goal[occ] && (ctx.stalled[occ] || ctx.stall_streak[occ] > 0)) {
            return 0;
        }

        // Case B: not-at-goal stalled neighbor → path-based re-block
        if (!ctx.at_goal[occ] && (ctx.stalled[occ] || ctx.stall_streak[occ] > 0)) {
            int d_nb_goal = get_h(ctx, nb, ctx.agent_goals[occ]);
            int d_refuge_goal = get_h(ctx, refuge, ctx.agent_goals[occ]);
            int d_nb_refuge = get_h(ctx, nb, refuge);
            if (d_nb_refuge + d_refuge_goal <= d_nb_goal + 1) {
                return 0;
            }
        }

        // Case C: moving neighbor (not stalled, goal != location) → path-based
        if (!ctx.stalled[occ] && ctx.stall_streak[occ] == 0 &&
            ctx.agent_goals[occ] != nb) {
            int d_nb_goal = get_h(ctx, nb, ctx.agent_goals[occ]);
            int d_refuge_goal = get_h(ctx, refuge, ctx.agent_goals[occ]);
            int d_nb_refuge = get_h(ctx, nb, refuge);
            if (d_nb_refuge + d_refuge_goal <= d_nb_goal + 1) {
                return 0;
            }
        }
    }

    return 1;
}

int cascade_potential(int blocker, const EvalContext& ctx) {
    int count = 0;
    int loc = ctx.agent_locations[blocker];
    for (int nb : ctx.neighbors[loc]) {
        int occ = ctx.prev_decision[nb];
        if (occ < 0 || occ == blocker) continue;
        if (ctx.stalled[occ] || ctx.stall_streak[occ] > 0) {
            count++;
            continue;
        }
        if (ctx.agent_goals[occ] != nb) {
            count++;
        }
    }
    return count;
}

int refuge_race_risk(int blocker, int refuge, const EvalContext& ctx) {
    // Count agents adjacent to refuge that:
    // (a) are not the blocker
    // (b) are not at their goal (will try to move)
    // (c) have a path that goes through or near refuge
    int risk = 0;
    for (int nb : ctx.neighbors[refuge]) {
        int occ = ctx.prev_decision[nb];
        if (occ < 0 || occ == blocker) continue;
        // Agent at nb could step into refuge on next tick
        if (!ctx.at_goal[occ]) {
            // Active agent adjacent to refuge = race risk
            risk++;
        }
    }
    return risk;
}

float score_refuge(int blocker, int refuge, const EvalContext& ctx,
                   const InterventionWeights& w) {
    float freed   = static_cast<float>(freed_by_vacancy(blocker, refuge, ctx));
    float cascade = static_cast<float>(cascade_potential(blocker, ctx));
    float rt      = roundtrip_detour(blocker, refuge, ctx);
    float cong    = vertex_flow_sum(refuge, ctx);

    float race  = static_cast<float>(refuge_race_risk(blocker, refuge, ctx));

    return w.w_freed * freed
         + w.w_cascade * cascade
         - w.w_roundtrip * rt
         - w.w_congestion * cong
         - w.w_race * race;
}

// --- Sequential Assignment ---

void assign_interventions(
    std::vector<int>& blocker_set,
    const EvalContext& ctx,
    const InterventionWeights& weights,
    std::vector<InterventionResult>& results)
{
    std::unordered_set<int> reserved;

    // Sort by cascade_potential descending
    std::sort(blocker_set.begin(), blocker_set.end(), [&](int a, int b) {
        return cascade_potential(a, ctx) > cascade_potential(b, ctx);
    });

    for (int blocker : blocker_set) {
        int blocker_loc = ctx.agent_locations[blocker];
        float best_score = -1e9f;
        int best_refuge = -1;

        for (int nb : ctx.neighbors[blocker_loc]) {
            if (!is_safe_refuge(nb, blocker, ctx, reserved)) continue;
            float s = score_refuge(blocker, nb, ctx, weights);
            if (s > best_score) {
                best_score = s;
                best_refuge = nb;
            }
        }

        if (best_refuge >= 0) reserved.insert(best_refuge);
        results.push_back({blocker, best_refuge, best_score});
    }
}

// ============================================================
// V2: Template instantiation + global ranking
// ============================================================

const char* template_name(Template t) {
    switch(t) {
        case Template::SIDESTEP: return "SIDESTEP";
        case Template::BACKSTEP: return "BACKSTEP";
        case Template::POCKET: return "POCKET";
        case Template::MOUTH_CLEAR: return "MOUTH_CLEAR";
        case Template::ABSTAIN: return "ABSTAIN";
    }
    return "UNK";
}

std::vector<V2Candidate> v2_instantiate(int blocker, const EvalContext& ctx) {
    std::vector<V2Candidate> cands;
    int bloc_loc = ctx.agent_locations[blocker];
    int bloc_deg = static_cast<int>(ctx.neighbors[bloc_loc].size());
    int bloc_cor = (bloc_loc < static_cast<int>(ctx.cell_to_corridor.size()))
                   ? ctx.cell_to_corridor[bloc_loc] : -1;
    bool at_inter = (bloc_deg >= 3);

    // Track seen (template, target) to deduplicate
    auto seen_key = [](Template t, int cell) -> long long {
        return static_cast<long long>(t) * 1000000LL + cell;
    };
    std::unordered_set<long long> seen;

    for (int nb : ctx.neighbors[bloc_loc]) {
        bool free = (ctx.prev_decision[nb] < 0 || ctx.prev_decision[nb] == blocker);
        if (!free) continue;

        int nb_deg = static_cast<int>(ctx.neighbors[nb].size());
        int nb_cor = (nb < static_cast<int>(ctx.cell_to_corridor.size()))
                     ? ctx.cell_to_corridor[nb] : -1;

        // SIDESTEP: adjacent free, deg>=3, not same corridor
        if (nb_deg >= 3 && nb_cor != bloc_cor) {
            long long k = seen_key(Template::SIDESTEP, nb);
            if (seen.insert(k).second)
                cands.push_back({blocker, Template::SIDESTEP, nb, 0.0f, true, nb_deg, nb_cor});
        }

        // BACKSTEP: blocker in corridor, nb is intersection (1-step toward hub)
        if (bloc_cor >= 0 && nb_deg >= 3) {
            long long k = seen_key(Template::BACKSTEP, nb);
            if (seen.insert(k).second)
                cands.push_back({blocker, Template::BACKSTEP, nb, 0.0f, true, nb_deg, nb_cor});
        }

        // POCKET: intersection blocker → side cell not in corridor, deg>=2
        if (at_inter && nb_deg >= 2 && nb_cor < 0) {
            long long k = seen_key(Template::POCKET, nb);
            if (seen.insert(k).second)
                cands.push_back({blocker, Template::POCKET, nb, 0.0f, true, nb_deg, nb_cor});
        }

        // MOUTH_CLEAR: corridor blocker → adjacent aisle (deg>=3)
        if (bloc_cor >= 0 && nb_deg >= 3) {
            long long k = seen_key(Template::MOUTH_CLEAR, nb);
            if (seen.insert(k).second)
                cands.push_back({blocker, Template::MOUTH_CLEAR, nb, 0.0f, true, nb_deg, nb_cor});
        }
    }

    // ABSTAIN: always available
    cands.push_back({blocker, Template::ABSTAIN, -1, 0.0f, true, 0, -1});

    return cands;
}

void v2_score(std::vector<V2Candidate>& cands,
              int blocker, const EvalContext& ctx,
              const InterventionWeights& w) {
    for (auto& c : cands) {
        if (c.tmpl == Template::ABSTAIN) {
            c.score = 0.0f;
            continue;
        }
        // V1 scorer: reuse existing score_refuge
        c.score = score_refuge(blocker, c.target_cell, ctx, w);
    }
}

std::vector<V2RankResult> v2_global_rank(
    const std::vector<V2Candidate>& all_candidates,
    int max_interventions,
    const EvalContext& ctx,
    const std::unordered_set<int>& initial_reserved)
{
    // Sort indices by score descending
    std::vector<size_t> order(all_candidates.size());
    for (size_t i = 0; i < order.size(); i++) order[i] = i;
    std::sort(order.begin(), order.end(), [&](size_t a, size_t b) {
        return all_candidates[a].score > all_candidates[b].score;
    });

    std::unordered_set<int> used_blockers;
    std::unordered_set<int> used_cells = initial_reserved;
    int applied = 0;
    std::vector<V2RankResult> results;

    for (size_t idx : order) {
        auto& c = all_candidates[idx];
        V2RankResult r{c.blocker, c.tmpl, c.target_cell, c.score, false, ""};

        if (c.tmpl == Template::ABSTAIN) {
            r.skip_reason = "abstain";
            results.push_back(r);
            continue;
        }
        if (applied >= max_interventions) {
            r.skip_reason = "budget";
            results.push_back(r);
            continue;
        }
        if (used_blockers.count(c.blocker)) {
            r.skip_reason = "blocker_used";
            results.push_back(r);
            continue;
        }
        if (c.target_cell >= 0 && used_cells.count(c.target_cell)) {
            r.skip_reason = "reserved";
            results.push_back(r);
            continue;
        }
        if (c.score <= 0) {
            r.skip_reason = "low_score";
            results.push_back(r);
            continue;
        }
        if (!c.is_safe) {
            r.skip_reason = "unsafe";
            results.push_back(r);
            continue;
        }

        // Safety filter
        std::unordered_set<int> temp_reserved = used_cells;
        if (!is_safe_refuge(c.target_cell, c.blocker, ctx, temp_reserved)) {
            r.skip_reason = "unsafe";
            results.push_back(r);
            continue;
        }

        r.applied = true;
        used_blockers.insert(c.blocker);
        if (c.target_cell >= 0) used_cells.insert(c.target_cell);
        applied++;
        results.push_back(r);
    }

    return results;
}

} // namespace CustomPlanner
