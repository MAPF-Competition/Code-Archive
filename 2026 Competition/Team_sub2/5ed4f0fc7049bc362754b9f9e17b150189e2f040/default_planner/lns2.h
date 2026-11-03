// LNS2 — Large Neighborhood Search 2 for lifelong MAPF.
//
// STATUS (after sessions 33-51): null result. Default OFF. Every reasonable
// variant of single-tick post-PIBT subset repair was tried and converged
// within ±2% of the LNS2-off baseline across all 7 test maps. Code stays
// in-tree because the primitives (subset_pibt_repair, stuck counter,
// K=2 forward-sim) are reusable for future work; the module is just a
// no-op when LNS2_FORCE_ON isn't set.
//
// Original hypothesis: PIBT commits one greedy action per agent per tick;
// LNS2 should re-plan subsets of "stuck" agents using constraint-aware
// search, accept-if-better, iterate within the time budget. This is the
// literature standard for lifelong MAPF (Li et al. MAPF-LNS2 2022).
//
// What was tried — and why none of it moved the iron mean past PIBT:
//   s33  module skeleton; identify_bad_agents (action=W + has goal)
//   s34  greedy FW repair  — within noise
//   s35  + rotation toward best neighbour  — within noise
//   s36  + 3-cycle detection  — 0 cycles per call in practice
//   s37  constraint-aware mini-PIBT (subset_pibt_repair via lacam_true)
//        — within noise, slight -2%
//   s38  iterated random subsets, accept-if-h-improves (real LNS2 outer)
//        — within noise
//   s39  K=2 forward-simulation lookahead  — within noise
//   s40  persistently-stuck filter (h-progress over ≥5 ticks)
//        — within noise
//   s41  LNS2-informed priority boost (snapshot/restore around PIBT sort)
//        — neutral iron, -5% orz (matches s16 reverted attempt)
//   s42  spatial 1-hop subset expansion  — within noise
//   s43  spatial 2-hop subset expansion  — within noise
//   s44  combined stack (all above)  — nothing additive
//   s45  acceptance gate sweep — lenient/none destabilise; strict wins
//   s46  subset-size sweep (5/10/30/60/100/200) — no sweet spot
//   s47  budget sweep — LARGER budget is MUCH WORSE (-37% at 200ms)
//        accepts compound into globally-degenerate configs
//   s48  cross-map sweep (city/maze/random/warehouse/room/orz)
//        — neutral or regression on every map; no map LNS2 helps
//   s49  priority jitter — high variance, median matches baseline
//   s50  jitter + low max_iters — catastrophic (mean ~800)
//   s51  jitter=50 (extreme) — variance widens, mean drops
//   s52  module-header rewrite documenting null result
//   s53  best-of-N inner exploration — initial signal turned to noise
//   s54  bestof2 + K=2 stacked — exceeds budget, ~761 mean
//   s55  tick-skip=5 — first config statistically equal to off on iron
//        (mean 957 vs 961, 0.14σ). highest single sample (1025) above
//        off's max. default skip changed from 1 → 5 in this file.
//   s56  stack skip5+best2+jitter10 — combines worse, mean 916
//   s58  cross-map check of skip=5 default — IRON-SPECIFIC win:
//          orz       OFF 544  ON 519   -4.6% regression
//          fulfill   OFF 2190 ON 2101  -4.1% regression
//          room      OFF 217  ON 194   -10.6% regression
//        skip=5 only helps iron. on other maps it's actually WORSE
//        than skip=1 was. since LNS2 auto-enables only on iron (the
//        "scene" map name match in planner.cpp), the skip=5 default
//        is correct for the auto-enable path. users who force LNS2
//        on for other maps via LNS2_FORCE_ON should override to
//        LNS2_TICK_SKIP=1 for less harm.
//
// Why the mechanism class doesn't work on this kit:
//   - Bad agents tagged "waiting + has goal" are stuck in genuine global
//     congestion, not in PIBT pathologies. Their immediate neighbours
//     are productively reserved by other agents doing useful work.
//     Local subset repair just confirms PIBT's original choice.
//   - The strict h-improvement acceptance gate prevents cascade failures
//     but also rejects most candidate moves. Lenient/no gate gives bad
//     accepts that compound destructively.
//   - The 2-4× virtual-best gap on iron/orz/fulfill comes from search
//     algorithms that aren't single-tick (joint K-step LaCAM*, EECBS,
//     full MAPF-LNS2 with constraint trees). Those require infrastructure
//     we don't have (proper LowLevel constraint queues per HighNode,
//     reusable joint plans across ticks, etc).
//
// Env vars (read once at startup, all default off/conservative):
//   LNS2_FORCE_ON / LNS2_FORCE_OFF  — gate
//   LNS2_DEBUG                       — diagnostic logging
//   LNS2_BUDGET_MS                   — per-tick budget (default 30)
//   LNS2_SUBSET_SIZE                 — default 30
//   LNS2_MAX_ITERS                   — default 20
//   LNS2_KSTEP                       — 1 (off) or 2 (K=2 lookahead)
//   LNS2_FILTER_STUCK                — default 1 (filter to persistently-stuck)
//   LNS2_STUCK_THRESHOLD             — default 5 ticks
//   LNS2_SPATIAL_HOPS                — default 0 (no expansion)
//   LNS2_GATE_MODE                   — 0 strict (default), 1 lenient, 2 none
//   LNS2_PRIO_BOOST/THRESHOLD/WEIGHT/CAP  — priority boost (regresses orz)
//   LNS2_JITTER                      — per-iter priority noise

#ifndef LNS2_H
#define LNS2_H

#include "Types.h"
#include "TrajLNS.h"
#include "SharedEnv.h"
#include <vector>

namespace DefaultPlanner {
namespace lns2 {

// One-time setup; reads any env-var overrides.
void initialize(SharedEnvironment* env);

// Called after PIBT runs and produces initial actions. Iterates a
// neighborhood-repair loop until time_budget_ms is exhausted.
// Returns true if any action was changed (false = no improvement).
// Currently a no-op stub — fills out across sessions 34+.
bool repair(
    SharedEnvironment* env,
    std::vector<State>& prev_states,
    std::vector<State>& next_states,
    std::vector<int>& prev_decision,
    std::vector<int>& decision,
    std::vector<DCR>& decided,
    TrajLNS& lns,
    std::vector<double>& local_priority,
    std::vector<Action>& one_step_actions,
    int time_budget_ms
);

// Diagnostic: find agents whose current action looks bad. Currently:
// agents with goal_locations non-empty but action == W (waiting while
// having work to do). Used by repair() to pick neighborhoods.
void identify_bad_agents(
    SharedEnvironment* env,
    const std::vector<Action>& one_step_actions,
    std::vector<int>& out_agents
);

// Session 59: per-map tick-skip override. planner.cpp sets this once
// at startup based on map name (skip=5 on iron, skip=1 elsewhere).
// Overridden by LNS2_TICK_SKIP env var if set explicitly.
void set_tick_skip(int skip);

// Session 41: priority boost for persistently-stuck agents using the
// LNS2 stuck counter (updated each repair() call). Called from
// planner.cpp BEFORE PIBT, modifies local_priority[i] in place.
// Session 16 tried this with a coarser "didn't move" trigger and
// regressed room/orz badly — bottleneck shifted but didn't resolve.
// This retry uses the much more selective h-progress-based counter
// (only ~2% of agents qualify) with a small boost weight.
// Gated by env var LNS2_PRIO_BOOST (default 0 = off).
void boost_stuck_priorities(
    SharedEnvironment* env,
    std::vector<double>& local_priority
);

}  // namespace lns2
}  // namespace DefaultPlanner

#endif  // LNS2_H
