// EPIBT implementation. See epibt.h for the algorithm overview and references.
//
// Integration note: the start-kit planner re-plans every step in a multi-step
// rollout, so only the FIRST action of each chosen operation is ever
// committed. We therefore reserve the cell reached after the first action in
// `decision` (exactly like the proven causalPIBT) so the committed joint move
// is collision-free, including swap prevention. The remaining actions of the
// 3-action operation are used only to score candidates with deeper lookahead,
// which is where EPIBT's quality gain over single-step PIBT comes from.

#include "epibt.h"

#include <algorithm>
#include <cassert>
#include <numeric>

#include "pibt.h"
#include "utils.h"

namespace DefaultPlanner {

// Private module state -------------------------------------------------------

namespace {

// Per-agent currently-chosen operation.
std::vector<EpibtOp> g_chosen_ops;

// Per-agent revisit counter, reset every planning episode.
std::vector<int> g_visit_count;

// Per-agent "currently inside recursion" flag — prevents re-entering an agent
// that is already on the recursion stack.
std::vector<char> g_in_recursion;

EpibtStats g_stats;

// Convert orientation 0..3 to flat-index delta on the grid.
inline int ori_to_delta(int orientation, const SharedEnvironment* env) {
    // 0=east, 1=south, 2=west, 3=north (from inc/States.h)
    switch (orientation) {
        case 0: return 1;
        case 1: return env->cols;
        case 2: return -1;
        case 3: return -env->cols;
        default: return 0;
    }
}

// Apply a single action to a (location, orientation) state. Returns true if
// the action is legal (FW into a traversable cell); false otherwise.
// On failure, location/orientation are unchanged.
inline bool apply_action(Action a, int& loc, int& ori,
                         const SharedEnvironment* env) {
    if (a == Action::W || a == Action::NA) return true;
    if (a == Action::CR) {
        ori = (ori + 1) % 4;
        return true;
    }
    if (a == Action::CCR) {
        ori = (ori + 3) % 4;
        return true;
    }
    // FW
    int delta = ori_to_delta(ori, env);
    int next_loc = loc + delta;
    if (next_loc < 0 || next_loc >= (int)env->map.size()) return false;
    if (!validateMove(loc, next_loc, env)) return false;
    loc = next_loc;
    return true;
}

// Pre-built operation library. We generate every sequence of length
// EPIBT_OP_LEN over {FW, CR, CCR, W} and prune redundant ones:
//   - trailing rotation with no following FW (rotation at the end is wasted)
//   - adjacent cancelling rotations (CR-CCR / CCR-CR)
//   - three identical consecutive rotations (= one in the opposite direction)
struct OpTemplate {
    std::array<Action, EPIBT_OP_LEN> acts;
    int len;
    int tiebreak;  // EPIBT_TIEBREAK_FW / ROT / WAIT (smaller = preferred)
};

std::vector<OpTemplate> build_op_catalogue() {
    std::vector<OpTemplate> out;
    static const Action ALL[4] = {Action::FW, Action::CR, Action::CCR, Action::W};

    int total = 1;
    for (int i = 0; i < EPIBT_OP_LEN; ++i) total *= 4;
    for (int idx = 0; idx < total; ++idx) {
        OpTemplate t;
        t.len = EPIBT_OP_LEN;
        int rem = idx;
        for (int k = 0; k < EPIBT_OP_LEN; ++k) {
            t.acts[k] = ALL[rem % 4];
            rem /= 4;
        }

        // Trailing rotation with no FW after it.
        bool trailing_rot_only = false;
        for (int k = EPIBT_OP_LEN - 1; k >= 0; --k) {
            if (t.acts[k] == Action::FW) break;
            if (t.acts[k] == Action::CR || t.acts[k] == Action::CCR) {
                trailing_rot_only = true;
                break;
            }
        }
        if (trailing_rot_only) continue;

        // Adjacent cancelling rotations.
        bool cancel = false;
        for (int k = 0; k + 1 < EPIBT_OP_LEN; ++k) {
            if ((t.acts[k] == Action::CR && t.acts[k+1] == Action::CCR) ||
                (t.acts[k] == Action::CCR && t.acts[k+1] == Action::CR)) {
                cancel = true;
                break;
            }
        }
        if (cancel) continue;

        // Three identical consecutive rotations.
        bool triple_rot = false;
        for (int k = 0; k + 2 < EPIBT_OP_LEN; ++k) {
            if ((t.acts[k] == Action::CR && t.acts[k+1] == Action::CR && t.acts[k+2] == Action::CR) ||
                (t.acts[k] == Action::CCR && t.acts[k+1] == Action::CCR && t.acts[k+2] == Action::CCR)) {
                triple_rot = true;
                break;
            }
        }
        if (triple_rot) continue;

        if (t.acts[0] == Action::FW)
            t.tiebreak = EPIBT_TIEBREAK_FW;
        else if (t.acts[0] == Action::CR || t.acts[0] == Action::CCR)
            t.tiebreak = EPIBT_TIEBREAK_ROT;
        else
            t.tiebreak = EPIBT_TIEBREAK_WAIT;

        out.push_back(t);
    }
    return out;
}

const std::vector<OpTemplate>& op_catalogue() {
    static const std::vector<OpTemplate> CAT = build_op_catalogue();
    return CAT;
}

// A scored candidate operation for one agent.
struct ScoredOp {
    const OpTemplate* tmpl;
    long long score;   // h(end_of_op) * ALPHA + tiebreak  (lower = better)
    int step1_loc;     // cell reached after the FIRST action — the committed cell
};

// Recursive operation selector (priority inheritance with backtracking).
//
// Picks an operation for agent `id` whose first action moves it into a cell
// not claimed by any other agent. If that cell is currently occupied by an
// undecided lower-priority agent, recurse to push it out of the way.
//
// `higher_id` is the agent that recursed into us (-1 if `id` is a chain head).
//
// On success: g_chosen_ops[id] is set, next_states[id] holds the post-first-
// action cell, decision[step1_loc] == id. Returns true.
// On failure: agent waits in place, returns false.
bool epibt_select(int id, int higher_id,
                  SharedEnvironment* env,
                  std::vector<State>& prev_states,
                  std::vector<State>& next_states,
                  std::vector<int>& prev_decision,
                  std::vector<int>& decision,
                  TrajLNS& lns,
                  std::vector<double>& local_priority) {
    g_in_recursion[id] = 1;
    g_visit_count[id]++;

    const int start_loc = prev_states[id].location;
    const int start_ori = prev_states[id].orientation;

    // Score every operation in the catalogue for this agent.
    const auto& cat = op_catalogue();
    std::vector<ScoredOp> scored;
    scored.reserve(cat.size());
    for (const auto& tmpl : cat) {
        int loc = start_loc, ori = start_ori;
        // target = first cell displaced from start; stays start_loc for pure wait/rotate ops.
        int target = start_loc;
        bool legal = true;
        for (int k = 0; k < tmpl.len; ++k) {
            if (!apply_action(tmpl.acts[k], loc, ori, env)) { legal = false; break; }
            if (target == start_loc && loc != start_loc) target = loc;
        }
        if (!legal) continue;
        long long h = get_gp_h(lns, id, loc);
        ScoredOp s;
        s.tmpl = &tmpl;
        s.score = h * EPIBT_ALPHA + tmpl.tiebreak;
        s.step1_loc = target;
        scored.push_back(s);
    }
    std::sort(scored.begin(), scored.end(),
              [](const ScoredOp& a, const ScoredOp& b) {
                  return a.score < b.score;
              });

    // Try operations best-first.
    for (const auto& s : scored) {
        const int L = s.step1_loc;

        // Cell already claimed by another decided agent.
        if (decision[L] != -1) continue;

        // Swap prevention: never move into the cell of the agent pushing us.
        if (higher_id != -1 && prev_decision[L] == higher_id) continue;

        // Tentatively claim the cell and commit the operation.
        EpibtOp op;
        op.acts = s.tmpl->acts;
        op.len = s.tmpl->len;
        g_chosen_ops[id] = op;
        next_states[id] = State(L, -1, -1);
        decision[L] = id;

        // If a not-yet-decided agent is sitting on L, it must be pushed away.
        // (Standard PIBT: recurse into whoever occupies the target vertex —
        // processing order, not an explicit priority test, decides who yields.)
        int sitter = prev_decision[L];
        if (sitter != -1 && sitter != id && next_states[sitter].location == -1) {
            bool can_push = !g_in_recursion[sitter] &&
                            g_visit_count[sitter] < EPIBT_REVISIT_LIMIT;
            if (!can_push ||
                !epibt_select(sitter, id, env, prev_states, next_states,
                              prev_decision, decision, lns, local_priority)) {
                // Roll back this attempt and try the next operation.
                decision[L] = -1;
                next_states[id] = State();
                continue;
            }
            g_stats.collisions_resolved++;
        }

        g_in_recursion[id] = 0;
        return true;
    }

    // No viable operation — wait in place.
    EpibtOp wait_op;
    wait_op.acts.fill(Action::W);
    wait_op.len = EPIBT_OP_LEN;
    g_chosen_ops[id] = wait_op;
    next_states[id] = State(start_loc, -1, -1);
    if (decision[start_loc] == -1) decision[start_loc] = id;
    g_in_recursion[id] = 0;
    return false;
}

}  // anonymous namespace

// Public API ------------------------------------------------------------------

void epibt_initialize(SharedEnvironment* env) {
    const int n = env->num_of_agents;
    g_chosen_ops.assign(n, EpibtOp{});
    g_visit_count.assign(n, 0);
    g_in_recursion.assign(n, 0);
    g_stats = EpibtStats{};
    (void)op_catalogue();  // build the catalogue once, eagerly
}

void epibt_inherit_operations() {
    // Shift each agent's last operation left by one (the first action having
    // been executed) and append W. Kept for parity with the paper; the
    // selector re-scores from scratch each episode, so this is a no-op hook.
    for (auto& op : g_chosen_ops) {
        if (op.len == 0) continue;
        for (int k = 0; k + 1 < op.len; ++k) op.acts[k] = op.acts[k + 1];
        op.acts[op.len - 1] = Action::W;
    }
}

void epibt_step(SharedEnvironment* env,
                std::vector<State>& prev_states,
                std::vector<State>& next_states,
                std::vector<int>& prev_decision,
                std::vector<int>& decision,
                std::vector<bool>& occupied,
                TrajLNS& lns,
                std::vector<double>& local_priority,
                std::vector<Action>& one_step_actions) {
    (void)occupied;
    const int n = env->num_of_agents;

    std::fill(g_visit_count.begin(), g_visit_count.end(), 0);
    std::fill(g_in_recursion.begin(), g_in_recursion.end(), 0);

    // Priority-sorted agent order (descending priority).
    std::vector<int> ids(n);
    for (int i = 0; i < n; ++i) ids[i] = i;
    std::sort(ids.begin(), ids.end(), [&](int a, int b) {
        return local_priority[a] > local_priority[b];
    });

    for (int id : ids) {
        if (g_visit_count[id] > 0) continue;        // planned via recursion
        if (next_states[id].location != -1) {  // pre-committed: target already reserved
            continue;
        }
        epibt_select(id, -1, env, prev_states, next_states,
                     prev_decision, decision, lns, local_priority);
        g_stats.agents_planned++;
    }

    long long total_visits = std::accumulate(g_visit_count.begin(),
                                              g_visit_count.end(), 0LL);
    if (total_visits > n) {
        g_stats.revisits += static_cast<std::uint64_t>(total_visits - n);
    }

    // Emit the action that moves each agent toward its reserved target cell.
    // next_states[i].location stays as the target (not the actual post-action cell)
    // so that decided[].loc tracks the destination across rotate-then-move sequences.
    one_step_actions.assign(n, Action::W);
    for (int i = 0; i < n; ++i) {
        const int target = next_states[i].location;
        Action a0 = getAction(prev_states[i], target, env);
        one_step_actions[i] = a0;
        int ori = prev_states[i].orientation;
        int tmp = prev_states[i].location;
        apply_action(a0, tmp, ori, env);
        next_states[i] = State(target, -1, ori);
    }

    // Clear our decision[] reservations so the next step starts clean.
    for (int i = 0; i < n; ++i) {
        int c = next_states[i].location;
        if (c >= 0 && decision[c] == i) decision[c] = -1;
    }
}

EpibtStats epibt_last_stats() { return g_stats; }

}  // namespace DefaultPlanner
