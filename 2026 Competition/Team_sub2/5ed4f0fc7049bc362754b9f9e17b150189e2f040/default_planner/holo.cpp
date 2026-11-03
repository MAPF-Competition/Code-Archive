// Holographic PIBT implementation. See holo.h for the architecture.
//
// Per step:
//   1. Snapshot pre-commit state from refresh_multistep_step_state.
//   2. For k = 0..num_rollouts:
//        - rollout_priority := perturb(local_priority, k)
//        - run a clean PIBT pass under rollout_priority
//        - record next_locs[] and score
//        - reset decision[]/next_states[] non-precommit slots for next pass
//   3. Pick the lowest-scoring rollout; re-establish its reservation and
//      emit actions via getAction so rotations are correct.
//
// Important invariants:
//   - Pre-commit decision[].loc / next_states[] are preserved across all
//     rollouts. They were set by refresh_multistep_step_state for NOT_DONE
//     agents and represent mid-rotation commitments we must not undo.
//   - rollout 0 uses the unperturbed priority — equivalent to plain PIBT.
//     If no perturbed rollout beats it, we fall back to it for free.
//   - State constructor signature is State(location, timestep, orientation).
//     Easy to swap by accident; always use named arg comments at the call site.

#include "holo.h"

#include <algorithm>
#include <chrono>
#include <climits>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <random>
#include <vector>

#include "pibt.h"
#include "utils.h"

namespace DefaultPlanner {

namespace {

HoloStats g_stats;

// Scratch buffers reused across calls.
std::vector<int>    g_precommit_locs;
std::vector<double> g_rollout_priority;
std::vector<int>    g_rollout_ids;
std::vector<int>    g_rollout_locs;
std::vector<int>    g_best_locs;

// Stable per-process RNG. Seeded once in holo_initialize so multi-run
// benchmarks vary, but a single run is reproducible within itself.
std::mt19937 g_rng;

// Perturbation tuning, read once from env in holo_initialize.
//   g_perturb_fixed : legacy mode — fixed ±0.25 amplitude (set HOLO_PERTURB_FIXED=1).
//   g_perturb_w     : adaptive window factor; amplitude = w * stddev(priority).
//   g_ladder        : stratify per-rollout amplitude across [0.5,1.5]*amp
//                     instead of using the same scale for every rollout
//                     (set HOLO_LADDER=0 to disable).
double g_perturb_w     = 0.5;
bool   g_perturb_fixed = false;
bool   g_ladder        = true;

// Orientation-aware progress scoring (default OFF — set HOLO_ORI_SCORE=1).
// causalPIBT commits each agent to a target adjacent cell and scores it via
// get_gp_h at that target. But with oriented agents, a target the agent isn't
// already facing costs a rotation FIRST: next tick the agent only turns in
// place (getAction emits CR/CCR, location unchanged) and doesn't actually
// reach the target. The default score therefore over-credits rotation-first
// moves as if they advanced. With this flag on, score_progress evaluates each
// agent's PHYSICALLY-effective next location — the target only if it's the
// agent's forward cell (or a wait), otherwise prev_loc (rotation in place) —
// so the per-tick progress count reflects what actually happens next tick.
// NOT downside-protected: it re-scores rollout 0 too, so the winner can move
// either way; left default-off for contest A/B.
bool   g_ori_score     = false;

// Van der Corput radical inverse in base 2: bit-reverse i and scale to
// [0,1). The sequence is 0, 1/2, 1/4, 3/4, 1/8, 5/8, ... — a low-discrepancy
// sequence whose every PREFIX is spread roughly uniformly over [0,1). Used to
// schedule the amplitude ladder so it stays well-covered under early budget
// termination (see ladder_amplitude).
double radical_inverse_base2(unsigned int i) {
    i = (i << 16) | (i >> 16);
    i = ((i & 0x55555555u) << 1) | ((i & 0xAAAAAAAAu) >> 1);
    i = ((i & 0x33333333u) << 2) | ((i & 0xCCCCCCCCu) >> 2);
    i = ((i & 0x0F0F0F0Fu) << 4) | ((i & 0xF0F0F0F0u) >> 4);
    i = ((i & 0x00FF00FFu) << 8) | ((i & 0xFF00FF00u) >> 8);
    return (double)i / 4294967296.0;
}

// Amplitude ladder: spread the perturbed rollouts' amplitudes across
// [0.5,1.5]*amp instead of giving all of them the same scale. WHY THIS IS
// FREE: holo_step keeps the argmin-scoring rollout and rollout 0 is always
// UNPERTURBED (plain PIBT), so whatever rollouts 1..N-1 explore can only win
// if it scores better than plain PIBT — it can never drag the result below
// the no-perturbation baseline. So changing the 1..N-1 amplitude distribution
// is downside-protected; the only question is coverage. N i.i.d. draws at one
// scale cover that scale densely but leave the rest of the neighbourhood
// unexplored; a ladder spends the same N samples covering near-greedy
// refinements (0.5*amp) through aggressive gridlock escapes (1.5*amp). Mean
// amplitude is preserved (~amp), so average exploration is unchanged — only
// its spread improves.
//
// THE SCHEDULE MATTERS UNDER A BUDGET. holo_step breaks the rollout loop when
// time_budget_ms is exhausted, which on large maps (Boston) routinely cuts it
// short after only a prefix of the N rollouts. A monotonic ramp
// frac=(k-1)/(N-2) maps low k to low amplitude, so a truncated run samples
// ONLY the near-greedy end [0.5..]*amp and never reaches the aggressive
// gridlock-escape amplitudes (~1.5*amp) that sit at high k — exactly the
// regime where escapes matter most. Driving the ladder with a van der Corput
// sequence instead makes every prefix span the whole [0.5,1.5]*amp range, so
// coverage degrades gracefully under early termination. Full-run mean and
// endpoints are unchanged; only the ORDER in which amplitudes are visited
// improves.
double ladder_amplitude(double amp, int k, int num_rollouts) {
    if (!g_ladder || k == 0 || num_rollouts <= 2) return amp;
    double frac = radical_inverse_base2((unsigned int)(k - 1));  // [0,1), low-discrepancy
    return amp * (0.5 + frac);                                   // [0.5,1.5]*amp
}

// Adaptive perturbation amplitude (computed once per step, reused across
// rollouts). THE FIX: the priority vector is base-rank in [0,1) PLUS a
// stuck accumulator (+1/episode, +10 for dead-ends, persisted across
// episodes). So as a run progresses the priorities spread far apart, and a
// FIXED ±0.25 noise can only ever reorder agents whose priorities differ by
// < 0.5 — i.e. the fresh [0,1) cluster. The high-priority long-stuck agents
// go first in PIBT and CONSTRAIN the joint move, but fixed noise never
// swaps them, so the 32 rollouts collapse toward identical orderings and
// HOLO degenerates to plain PIBT exactly when diversity matters most.
//
// Scaling the amplitude to the std-dev of the live priority vector makes the
// noise proportional to the actual spread: tightly clustered (early) -> small
// absolute noise, widely spread (late, many stuck) -> larger noise that can
// occasionally reorder the constraining agents in proportion to their gaps.
// This is scale-invariant — it behaves the same whether the stuck agents sit
// at +2 or +50. w tunes how aggressively; a small absolute floor keeps the
// rollouts diverse if the spread ever collapses to ~0.
double perturb_amplitude(const std::vector<double>& prio)
{
    if (g_perturb_fixed) return 0.25;
    const int n = (int)prio.size();
    if (n < 2) return 0.25;
    double mean = 0.0;
    for (double p : prio) mean += p;
    mean /= n;
    double var = 0.0;
    for (double p : prio) { double d = p - mean; var += d * d; }
    var /= n;
    double amp = g_perturb_w * std::sqrt(var);
    return amp > 1e-6 ? amp : 0.25;
}

// Perturb the priority vector for rollout k. k == 0 means "no perturbation"
// (equivalent to plain PIBT — gives a strict no-regression fallback).
// For k > 0, add uniform noise of the given amplitude (see perturb_amplitude).
void perturb_priority(const std::vector<double>& base,
                      std::vector<double>& out,
                      int k, double amplitude)
{
    out.assign(base.begin(), base.end());
    if (k == 0) return;
    std::uniform_real_distribution<double> noise(-amplitude, amplitude);
    for (double& p : out) p += noise(g_rng);
}

// Score function — structurally different from LaCAM's sum-of-h.
//
// PROGRESS COUNT primary key: number of agents whose h DECREASED this tick.
// This captures the lifelong-MAPF objective (maximise per-tick throughput)
// in a way sum-of-h does not — moving more agents one step closer is
// better than letting one agent jump multiple steps while others stall.
//
// Sum-of-h secondary key: among rollouts with equal progress count, prefer
// the one closer to goals overall (so we don't pick "lots of useless
// shuffles").
//
// We pack both into a single signed score: -progress * 1e9 + sum_h. Lower
// is better. The 1e9 multiplier guarantees progress dominates as long as
// individual h values fit in ~30 bits, which they do.
long long score_progress(const std::vector<int>& locs,
                         const std::vector<State>& prev_states,
                         TrajLNS& lns) {
    long long progress = 0;
    long long sum_h    = 0;
    const int cols = lns.env->cols;
    for (int i = 0; i < (int)locs.size(); ++i) {
        int eff = locs[i];
        if (g_ori_score) {
            // Physically-effective next location: a misaligned move only
            // rotates this tick, so the agent stays at prev_loc.
            const int prev_loc = prev_states[i].location;
            if (eff != prev_loc) {
                int fwd;
                switch (prev_states[i].orientation) {
                    case 0:  fwd = prev_loc + 1;    break;  // east
                    case 1:  fwd = prev_loc + cols; break;  // south
                    case 2:  fwd = prev_loc - 1;    break;  // west
                    case 3:  fwd = prev_loc - cols; break;  // north
                    default: fwd = prev_loc;        break;
                }
                if (eff != fwd) eff = prev_loc;  // rotation in place this tick
            }
        }
        int h_after  = get_gp_h(lns, i, eff);
        int h_before = get_gp_h(lns, i, prev_states[i].location);
        if (h_after < h_before) progress++;
        sum_h += h_after;
    }
    return -progress * 1000000000LL + sum_h;
}

// Run one PIBT pass under rollout_priority, write next_locs[], score it,
// then clean up non-precommit reservations so the next rollout starts on
// a fresh decision[]/next_states[] table.
long long run_one_rollout(
    SharedEnvironment* env,
    std::vector<State>& prev_states,
    std::vector<State>& next_states,
    std::vector<int>& prev_decision,
    std::vector<int>& decision,
    std::vector<bool>& occupied,
    TrajLNS& lns,
    const std::vector<double>& rollout_priority,
    const std::vector<int>& precommit_locs,
    std::vector<int>& out_locs)
{
    const int n = env->num_of_agents;

    // Reset PIBT working state, preserve pre-commits.
    std::fill(occupied.begin(), occupied.end(), false);
    for (int i = 0; i < n; ++i) {
        if (precommit_locs[i] < 0) next_states[i] = State();
    }

    // Sort agents by perturbed priority.
    g_rollout_ids.resize(n);
    for (int i = 0; i < n; ++i) g_rollout_ids[i] = i;
    std::sort(g_rollout_ids.begin(), g_rollout_ids.end(),
              [&](int a, int b) { return rollout_priority[a] > rollout_priority[b]; });

    for (int id : g_rollout_ids) {
        if (next_states[id].location != -1) continue;
        causalPIBT(id, -1, prev_states, next_states,
                   prev_decision, decision, occupied, lns);
    }

    // Snapshot & score.
    for (int i = 0; i < n; ++i) {
        out_locs[i] = (next_states[i].location >= 0)
                      ? next_states[i].location
                      : prev_states[i].location;
    }
    long long score = score_progress(out_locs, prev_states, lns);

    // Drop non-precommit reservations so the next rollout is clean.
    for (int i = 0; i < n; ++i) {
        if (precommit_locs[i] >= 0) continue;
        int c = next_states[i].location;
        if (c >= 0 && decision[c] == i) decision[c] = -1;
        next_states[i] = State();
    }
    return score;
}

}  // anonymous namespace

void holo_initialize(SharedEnvironment* env) {
    const int n = env->num_of_agents;
    g_precommit_locs.assign(n, -1);
    g_rollout_priority.assign(n, 0.0);
    g_rollout_ids.assign(n, 0);
    g_rollout_locs.assign(n, -1);
    g_best_locs.assign(n, -1);
    g_rng.seed(0xC0FFEE);  // any fixed seed — diversity comes from the run loop
    g_stats = HoloStats{};

    g_perturb_w     = 0.5;
    g_perturb_fixed = false;
    if (const char* s = std::getenv("HOLO_PERTURB_FIXED")) g_perturb_fixed = std::atoi(s) != 0;
    if (const char* s = std::getenv("HOLO_PERTURB_W")) {
        double v = std::atof(s);
        if (v >= 0.0) g_perturb_w = v;
    }
    g_ladder = true;
    if (const char* s = std::getenv("HOLO_LADDER")) g_ladder = std::atoi(s) != 0;

    g_ori_score = false;
    if (const char* s = std::getenv("HOLO_ORI_SCORE")) g_ori_score = std::atoi(s) != 0;
}

void holo_step(
    SharedEnvironment* env,
    std::vector<State>& prev_states,
    std::vector<State>& next_states,
    std::vector<int>& prev_decision,
    std::vector<int>& decision,
    std::vector<bool>& occupied,
    TrajLNS& lns,
    std::vector<double>& local_priority,
    std::vector<Action>& one_step_actions,
    int num_rollouts,
    int time_budget_ms)
{
    const int n = env->num_of_agents;
    const auto t_start = std::chrono::steady_clock::now();
    const auto t_end   = t_start + std::chrono::milliseconds(time_budget_ms);

    // Snapshot pre-commits.
    g_precommit_locs.assign(n, -1);
    for (int i = 0; i < n; ++i) {
        if (next_states[i].location != -1) g_precommit_locs[i] = next_states[i].location;
    }

    long long best_score = LLONG_MAX;
    long long baseline_score = 0;
    int best_k = -1;

    // Amplitude scales with the live priority spread — computed once, before
    // the rollout loop, so every perturbed rollout shares the same scale.
    const double amp = perturb_amplitude(local_priority);

    for (int k = 0; k < num_rollouts; ++k) {
        if (k > 0 && std::chrono::steady_clock::now() > t_end) break;

        perturb_priority(local_priority, g_rollout_priority, k,
                         ladder_amplitude(amp, k, num_rollouts));
        long long s = run_one_rollout(env, prev_states, next_states,
                                       prev_decision, decision, occupied,
                                       lns, g_rollout_priority,
                                       g_precommit_locs, g_rollout_locs);
        g_stats.rollouts_run++;

        if (k == 0) baseline_score = s;
        if (s < best_score) {
            best_score = s;
            best_k = k;
            g_best_locs = g_rollout_locs;
        }
    }
    if (best_k == 0)      g_stats.baseline_won++;
    else if (best_k > 0)  g_stats.perturbation_won++;
    g_stats.last_baseline_score = (double)baseline_score;
    g_stats.last_best_score     = (double)best_score;

    // Emit actions and re-establish reservations from the winning rollout.
    one_step_actions.assign(n, Action::W);
    for (int i = 0; i < n; ++i) {
        int target = (g_precommit_locs[i] >= 0) ? g_precommit_locs[i] : g_best_locs[i];
        if (g_precommit_locs[i] < 0) decision[target] = i;

        Action a = getAction(prev_states[i], target, env);
        one_step_actions[i] = a;
        int ori = prev_states[i].orientation;
        if (a == Action::CR)       ori = (ori + 1) % 4;
        else if (a == Action::CCR) ori = (ori + 3) % 4;
        next_states[i] = State(target, /*timestep=*/0, /*orientation=*/ori);
    }

    // Outer rollout owns reservation lifecycle — clear so the next step
    // starts on a clean decision[] table.
    for (int i = 0; i < n; ++i) {
        int c = next_states[i].location;
        if (c >= 0 && decision[c] == i) decision[c] = -1;
    }
}

HoloStats holo_last_stats() { return g_stats; }

}  // namespace DefaultPlanner
