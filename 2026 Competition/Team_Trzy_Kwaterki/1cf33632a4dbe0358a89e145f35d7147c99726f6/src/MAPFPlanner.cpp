#include <random>
#include <Entry.h>
#include <atomic>
#include <algorithm>
#include <unordered_map>

// default planner includes
#include "planner.h"
#include "const.h"
#include "../my_planner/block_oracle.h"
#include "../my_planner/my_scheduler.h"
#include "../my_planner/lever_config.h"
#include "../my_planner/stations.h"
#include "../my_planner/geo_pibt.h"
#include "../my_planner/lane_field.h"
#include "../my_planner/tfog_planner.h"
#include "../my_planner/tfog_flow.h"
#include "../my_planner/tfog_search.h"
namespace BlockOracle { void new_round(); }

// ============================================================================
// Adaptive MAPF planner wrapper.
//
// Eval lands us in a config drawn from a known range — but the exact teamSize,
// pDelay, maxCounter etc. are hidden. We can read these at runtime from
// SharedEnvironment and dispatch to per-bucket time-split strategies.
//
// The dispatch is STATIC (decided at init from map + agent count), not online,
// to keep predictable behavior across the simulation. Online estimation would
// require feedback from the executor which we can't change reliably (see
// CLAUDE.md "Executor angle — DEAD END").
//
// Buckets (by map area * agent count product, after profiling the 7 eval maps):
//   - dense_small : <= 5,000 cells, agent_density >  0.10  → 2-call ensemble
//   - sparse_small: <= 5,000 cells, agent_density <= 0.10  → single call
//   - medium     : <= 200,000 cells (city, fulfill)        → single call, 1-call min_plan_steps tweak
//   - huge       : > 200,000 cells (orz, iron)             → single call, max time, min_plan_steps=2
// ============================================================================

namespace {

enum class Bucket { DENSE_SMALL, SPARSE_SMALL, MEDIUM, HUGE };

static Bucket classify(const SharedEnvironment* env) {
    const int area = env->rows * env->cols;
    if (area <= 5000) {
        // Density = agents per traversable cell. env->map[i]==0 means traversable.
        int traversable = 0;
        for (int v : env->map) if (v == 0) ++traversable;
        if (traversable <= 0) traversable = area;
        const float density = static_cast<float>(env->num_of_agents) / traversable;
        return density > 0.10f ? Bucket::DENSE_SMALL : Bucket::SPARSE_SMALL;
    }
    if (area <= 200000) return Bucket::MEDIUM;
    return Bucket::HUGE;
}

static Bucket cached_bucket = Bucket::MEDIUM;
static bool bucket_init = false;

// Sweepable knobs (env-overridable for offline farm sweeps; once per-map
// values are tuned they get baked into a lookup on the preprocess-visible
// config: map identity + num_of_agents + max_counter + comm time).
static int knob_warm_pct = 30;     // DENSE_SMALL warm-up share of the budget
static int knob_sup_streak = 2;    // wait-locked rounds before supplementing
static int knob_sup_budget = 1024; // supplement A* expansion budget
static int knob_drift = 1;         // route unassigned starving agents toward
                                   // the nearest pooled task (LORR_DRIFT)
static int knob_stations = 0;      // preprocess staging stations + parking
                                   // drift for taskless agents (LORR_STATIONS)
static int knob_corridor_pen = 0;  // supplement A* per-cell penalty on narrow
                                   // cells, openness<=2 (LORR_CORRIDOR_PEN)
static int knob_park_medium = 0;   // relocate throttle-parked agents to
                                   // stations on MEDIUM (LORR_PARK_MEDIUM).
                                   // REFUTED locally: mobilizing 6k parked
                                   // agents re-creates the congestion the
                                   // cap removes (1889 vs 2894, -35%)
static int knob_geopibt = 1;       // v7-boot SHIP (E55b): GeoPIBT ON for iron
                                   // (area>=2M). Eval data settled it: TFOG-iron
                                   // = 16,763 (v7-baseline) vs GeoPIBT-iron
                                   // 32,648 (v6) — GeoPIBT 2x better; the farm
                                   // "collapse" to 1.5k was a THREADS=4
                                   // starvation artifact, not real at eval's 30
                                   // threads. Best config = GeoPIBT iron +
                                   // orz cap (eval +101%: 3,291->6,616) +
                                   // TFOG/batched-bootstrap elsewhere.
                                   // LORR_GEOPIBT=0 reverts to TFOG-everywhere.
static int knob_delay_freeze = 0;  // delayed agents do not accrue wait_streak
                                   // (LORR_DELAY_FREEZE). OFF: at the real orz
                                   // config freezing costs 12% (4,340 off vs
                                   // 3,875 on, E40) — a delayed convoy member
                                   // SHOULD count as wait-locked so supplements
                                   // reroute followers around it. The +2.7%
                                   // that motivated ON was a synthetic
                                   // heavy-delay iron test; under GeoPIBT iron
                                   // skips supplements, so this knob is orz-only
                                   // in practice.

// (env_knob removed — all LORR_* levers now come from lever_config / config files.)

static int knob_orz_bmax = 64;     // EVAL FIX: baked ceiling on the orz TFOG
                                   // batched-FW batch (LORR_ORZ_BMAX). 64 =
                                   // "behave as if 8 threads": on the farm
                                   // (<=8 threads, nthreads*8<=64) it is inert,
                                   // but it holds the 30-thread eval box back
                                   // from bmax=240 (the over-batch suspected of
                                   // collapsing eval orz to ~7.5k vs farm ~12k).
                                   // 0 disables. LORR_TFOG_BMAX still overrides.
static int knob_tfog = 0;  // LORR_TFOG=1: our default-planner fork (v7.1)

// every sealed-planner call routes through here so the TFOG fork is a
// drop-in (identical code today; my_planner/tfog_* is ours to upgrade)
static void seal_plan(int limit, std::vector<std::vector<Action>>& acts,
                      SharedEnvironment* env, int steps)
{
    if (knob_tfog)
        TFOG::plan(limit, acts, env, steps);
    else
        DefaultPlanner::plan(limit, acts, env, steps);
}

} // namespace

void MAPFPlanner::initialize(int preprocess_time_limit)
{
    // LORR_NOOP (single-map eval isolation): skip ALL preprocessing on a no-op
    // map; plan() emits all-wait. See MyScheduler::noop_mode.
    if (MyScheduler::noop_mode(env)) return;

    cached_bucket = classify(env);
    bucket_init = true;

    // default_planner/ (including const.h) is overwritten with the official
    // start-kit version at evaluation (Evaluation_Environment.md) — the
    // DefaultPlanner constants cannot be changed there. The rt4 all-PIBT
    // window bake on >=2M-cell maps is dropped; GeoPIBT replaces the sealed
    // planner on those maps anyway once the preprocess APSP oracle is up.

    // Per-map levers come from config/maps/<map>.json (COMBINED track). MyScheduler
    // ran first (Entry order) and applied the SCHEDULING-track values; re-load + re-apply
    // the combined-track values here, overriding. No behavior is baked in code; env wins.
    int traversable = 0;
    for (int v : env->map) if (v == 0) traversable++;
    lever_config::load(env->map_name, env->num_of_agents, traversable, "combined");
    MyScheduler::apply_config();

    knob_warm_pct     = lever_config::get_int("LORR_WARM_PCT");
    knob_sup_streak   = lever_config::get_int("LORR_SUP_STREAK");
    knob_sup_budget   = lever_config::get_int("LORR_SUP_BUDGET");
    knob_drift        = lever_config::get_int("LORR_DRIFT");
    knob_stations     = lever_config::get_int("LORR_STATIONS");
    knob_corridor_pen = lever_config::get_int("LORR_CORRIDOR_PEN");
    knob_park_medium  = lever_config::get_int("LORR_PARK_MEDIUM");
    knob_delay_freeze = lever_config::get_int("LORR_DELAY_FREEZE");
    knob_geopibt      = lever_config::get_int("LORR_GEOPIBT");
    knob_orz_bmax     = lever_config::get_int("LORR_ORZ_BMAX");
    knob_tfog         = lever_config::get_int("LORR_TFOG");

    // fat preprocess oracle: all-pairs hops over the component graph
    // (~2 s, ~3 GB on iron; ~2 MB on fulfill). Gives the supplement router
    // AND the scheduler O(1) obstacle-aware distances — the scheduler no
    // longer triggers the sealed planner's lazy per-goal BFS per candidate.
    // Supplements and drift stay HUGE-only.
    bool want_oracle = cached_bucket == Bucket::HUGE ||
                       knob_geopibt >= 3;  // GeoPIBT-everywhere A/Bs

    // TFOG guide levers — per-map values from config (warehouse >=7500 agents ->
    // OPW6/DENSW4/DENSSTUCK1; baseline 1/0/0 elsewhere). Harmless on the GeoPIBT
    // (iron) path. orz bmax cap (64) applied only where config sets it (>0).
    TFOG::set_opw(lever_config::get_int("LORR_TFOG_OPW"));
    TFOG::set_densw(lever_config::get_int("LORR_TFOG_DENSW"));
    TFOG::set_dens_stuck(lever_config::get_int("LORR_TFOG_DENSSTUCK"));
    TFOG::set_waitw(lever_config::get_int("LORR_TFOG_WAITW"));
    TFOG::set_turnw(lever_config::get_int("LORR_TFOG_TURNW"));
    TFOG::set_waitdec(lever_config::get_int("LORR_TFOG_WAITDEC"));
    if (int bm = lever_config::get_int("LORR_ORZ_BMAX")) TFOG::tfog_set_bmax_cap(bm);

    if (cached_bucket == Bucket::MEDIUM)
    {
        // STRUCTURAL: the O(1) oracle is needed when the MEDIUM fleet exceeds the
        // map's corridor capacity (~10.4% of traversable) so the scheduler can refill
        // the active set fast enough (E25). The activation cap itself is OFF here
        // (medcapoff — see config); only want_oracle is decided structurally.
        const int cap = static_cast<int>(0.104 * traversable);
        if (env->num_of_agents > cap) want_oracle = true;
        if (lever_config::get_int("LORR_ORACLE_MEDIUM")) want_oracle = true;
    }

    // All per-map scheduler tuning — room semaphore stack + 0.55N, rand/maze 0.75N,
    // orz rematch + 0.30N cap + stuck-region closure — is applied by
    // MyScheduler::apply_config() above from config/maps/<map>.json. The old
    // bucket-gated bakes (enable_room_defaults / set_active_cap / set_rematch) are gone:
    // the per-map file is now the single source of "what runs where".

    if (want_oracle)
    {
        // finer blocks on sub-2M maps: B=4 doubles corridor gradient
        // resolution (orz B=8 hop fields are flat inside long passages)
        const int bsz =
            static_cast<long long>(env->rows) * env->cols >= 2000000 ? 8 : 4;
        BlockOracle::build(env->map, env->rows, env->cols, bsz);
        BlockOracle::build_apsp();
        BlockOracle::mark_widths(env->map);  // per-node passage width for the
                                             // scheduler narrow-corridor penalty
        // staging stations: openness-preferring, spread parking sites for
        // taskless agents (tau-starved on huge maps, throttle-parked on
        // dense medium) — idle agents loiter off the corridors near future
        // work instead of standing where they finished.
        if (knob_stations)
            Stations::build(env->map, env->rows, env->cols);
    }

    int limit = preprocess_time_limit
              - std::chrono::duration_cast<milliseconds>(std::chrono::steady_clock::now() - env->plan_start_time).count()
              - DefaultPlanner::PLANNER_TIMELIMIT_TOLERANCE;
    // LORR_TFOG=1: run our TFOG fork (my_planner/tfog_*) instead of the
    // sealed planner — identical code today, ours to upgrade (v7.1). Init
    // exactly one of the two: each builds full-map heuristic state.
    if (knob_tfog)
        TFOG::initialize(limit, env);
    else
        DefaultPlanner::initialize(limit, env);
}


namespace {

// Supplemental greedy router for agents the default planner left with
// all-WAIT plans (a growing failure mode on huge maps: by late simulation the
// sealed planner wait-locks most of the fleet). Greedy manhattan descent with
// obstacle and backtrack avoidance; the geometric executor guarantees safety
// and trims anything that does not certify, so imperfect routes are harmless.
static void supplement_wait_locked(SharedEnvironment* env, Plan& plan, int steps,
                                   bool park_only = false)
{
    static const int moves_row[4] = {0, 1, 0, -1}; // E S W N
    static const int moves_col[4] = {1, 0, -1, 0};

    const int rows = env->rows, cols = env->cols;
    std::atomic<int> supplemented{0};

    // Only route agents the planner has abandoned for >=2 consecutive rounds:
    // transient congestion waits are better left to the planner (orz regressed
    // 1450->1370 with eager supplements), persistent wait-locks are not
    // (iron 1193->1712 with them).
    static std::vector<int> wait_streak;
    if (wait_streak.size() != static_cast<size_t>(env->num_of_agents))
        wait_streak.assign(env->num_of_agents, 0);
    for (int i = 0; i < env->num_of_agents; i++)
    {
        bool live = false;
        if (i < static_cast<int>(plan.actions.size()))
            for (Action a : plan.actions[i])
                if (a == Action::FW || a == Action::CR || a == Action::CCR) { live = true; break; }
        // a currently-delayed agent's stall is the delay generator's doing,
        // not the planner's — freeze (don't grow) its streak so supplements
        // don't override a good plan mid-delay
        const bool delayed = knob_delay_freeze &&
            i < static_cast<int>(env->system_states.size()) &&
            env->system_states[i].delay.inDelay;
        wait_streak[i] = live ? 0 : (delayed ? wait_streak[i] : wait_streak[i] + 1);
    }

    // serial pass: make sure oracle fields exist for all goals we will route
    // (h() is then safe to call from parallel threads, read-only). With the
    // APSP table built at preprocess this pass is unnecessary — h_direct()
    // answers any pair in O(1) from any thread.
    const bool apsp = BlockOracle::apsp_ready();
    BlockOracle::new_round();
    static std::vector<int> field_ids;
    field_ids.assign(env->num_of_agents, -1);
    if (BlockOracle::built() && !apsp)
        for (int i = 0; i < env->num_of_agents; i++)
            if (wait_streak[i] >= knob_sup_streak && !env->goal_locations[i].empty())
                field_ids[i] = BlockOracle::ensure_goal(env->goal_locations[i].front().first);

    #pragma omp parallel for schedule(dynamic, 64)
    for (int i = 0; i < env->num_of_agents; i++)
    {
        if (wait_streak[i] < knob_sup_streak)
            continue;
        if (i >= static_cast<int>(plan.actions.size()))
            continue;
        bool live = false;
        for (Action a : plan.actions[i])
            if (a == Action::FW || a == Action::CR || a == Action::CCR) { live = true; break; }
        if (live)
            continue;

        int loc = env->curr_states[i].location;
        int ori = env->curr_states[i].orientation;
        int goal;
        if (!env->goal_locations[i].empty())
        {
            if (park_only)
                continue;  // parked-relocation pass touches taskless agents only
            goal = env->goal_locations[i].front().first;
        }
        else
        {
            // Staging drift: an unassigned starving agent stands in the way
            // of convoys and is far from all pooled work (else tau would have
            // matched it). Walk it toward the nearest pooled task so it
            // enters the tau radius instead of idling (the gate then assigns
            // it normally); when nothing is pooled (reveal=1.0 steady state)
            // loiter at the nearest staging station instead. Parked agents
            // (throttle) go straight to their parking cell.
            if (!knob_drift || !apsp)
                continue;
            goal = -1;
            if (!park_only)
            {
                const std::vector<int>& pool = MyScheduler::free_task_first_errands();
                int best_t = -1, best_d = INT_MAX;
                for (int cell : pool)
                {
                    bool reach = true;
                    const int dch = BlockOracle::h_direct(loc, cell, reach);
                    if (reach && dch < best_d) { best_d = dch; best_t = cell; }
                }
                goal = best_t;
            }
            if (goal < 0 && knob_stations && Stations::built())
            {
                const int park = Stations::parking_cell(i, loc);
                if (park >= 0)
                {
                    bool reach = true;
                    const int dpark = BlockOracle::h_direct(loc, park, reach);
                    if (reach && dpark > 3)  // close enough = stay put
                        goal = park;
                }
            }
            if (goal < 0)
                continue;
        }
        if (loc == goal)
            continue;

        // budget-bounded A* (manhattan heuristic) — escapes wall pockets that
        // strict greedy descent cannot; ~128 expansions per agent is cheap.
        struct Node { int loc; int g; int parent; };
        static thread_local std::vector<Node> nodes;
        static thread_local std::vector<std::pair<int,int>> open; // (f, node idx)
        static thread_local std::unordered_map<int,int> best_g;
        nodes.clear(); open.clear(); best_g.clear();

        const int gr = goal / cols, gc = goal % cols;
        const int fid = field_ids[i];
        auto hfun = [&](int l) {
            if (apsp)
            {
                bool reach = true;
                return BlockOracle::h_direct(l, goal, reach);
            }
            if (fid >= 0)
            {
                bool reach = true;
                return BlockOracle::h(l, goal, fid, reach);
            }
            return std::abs(l / cols - gr) + std::abs(l % cols - gc);
        };
        // oracle says the goal is in another component: don't waste budget
        {
            bool reach0 = true;
            if (apsp) BlockOracle::h_direct(loc, goal, reach0);
            else if (fid >= 0) BlockOracle::h(loc, goal, fid, reach0);
            if (!reach0) continue;
        }

        nodes.push_back({loc, 0, -1});
        best_g[loc] = 0;
        open.push_back({hfun(loc), 0});
        int best_node = 0;
        int best_score = hfun(loc);
        int expansions = 0;
        bool reached = false;

        while (!open.empty() && expansions < knob_sup_budget)
        {
            auto it = std::min_element(open.begin(), open.end());
            const int ni = it->second;
            open.erase(it);
            const Node cur = nodes[ni];
            if (best_g.count(cur.loc) && best_g[cur.loc] < cur.g)
                continue;
            expansions++;
            const int h = hfun(cur.loc);
            if (h < best_score) { best_score = h; best_node = ni; }
            if (cur.loc == goal) { reached = true; best_node = ni; break; }
            const int r = cur.loc / cols, cc = cur.loc % cols;
            for (int d = 0; d < 4; d++)
            {
                const int nr = r + moves_row[d], nc = cc + moves_col[d];
                if (nr < 0 || nr >= rows || nc < 0 || nc >= cols)
                    continue;
                const int nloc = nr * cols + nc;
                if (env->map[nloc] == 1)
                    continue;
                int step_cost = 1;
                if (knob_corridor_pen > 0 && Stations::openness(nloc) <= 2)
                    step_cost += knob_corridor_pen;
                const int ng = cur.g + step_cost;
                auto bit = best_g.find(nloc);
                if (bit != best_g.end() && bit->second <= ng)
                    continue;
                best_g[nloc] = ng;
                nodes.push_back({nloc, ng, ni});
                open.push_back({ng + hfun(nloc), static_cast<int>(nodes.size()) - 1});
            }
        }
        (void)reached;

        // walk back the path from best partial node, emit first `steps` actions
        std::vector<int> rev;
        for (int ni = best_node; ni != -1; ni = nodes[ni].parent)
            rev.push_back(nodes[ni].loc);
        std::vector<Action> out;
        int budget = steps;
        for (int k = static_cast<int>(rev.size()) - 2; k >= 0 && budget > 0; k--)
        {
            const int from = rev[k + 1], to = rev[k];
            int d = -1;
            if (to == from + 1) d = 0;
            else if (to == from + cols) d = 1;
            else if (to == from - 1) d = 2;
            else if (to == from - cols) d = 3;
            if (d == -1) break;
            const int diff = (d - ori + 4) % 4;
            if (diff == 1) { out.push_back(Action::CR); budget--; }
            else if (diff == 3) { out.push_back(Action::CCR); budget--; }
            else if (diff == 2) { out.push_back(Action::CR); out.push_back(Action::CR); budget -= 2; }
            ori = d;
            if (budget <= 0) break;
            out.push_back(Action::FW);
            budget--;
        }
        if (!out.empty())
        {
            plan.actions[i] = out;
            supplemented.fetch_add(1, std::memory_order_relaxed);
        }
    }
    if (getenv("PLANCOV_DEBUG") != nullptr)
    {
        static int sup_rounds = 0;
        if (++sup_rounds % 10 == 0)
            fprintf(stderr, "[supplement r%d] filled=%d\n", sup_rounds, supplemented.load());
    }
}

} // namespace

void MAPFPlanner::plan(int time_limit, Plan & plan)
{
    // LORR_NOOP (single-map eval isolation): all-wait, enough steps to cover the
    // planning window; the map scores 0 and the round returns instantly.
    if (MyScheduler::noop_mode(env)) {
        const int steps = (int)(env->min_planner_communication_time /
                                (env->action_time * env->max_counter)) + 2;
        plan.actions.assign(env->num_of_agents,
                            std::vector<Action>(std::max(steps, 2), Action::W));
        return;
    }

    const auto plan_t0 = std::chrono::steady_clock::now();
    if (!bucket_init) {
        cached_bucket = classify(env);
        bucket_init = true;
    }

    int limit = time_limit
              - std::chrono::duration_cast<milliseconds>(std::chrono::steady_clock::now() - env->plan_start_time).count()
              - DefaultPlanner::PLANNER_TIMELIMIT_TOLERANCE;
    if (limit < 50) limit = 50;

    const int min_plan_steps = (int)(env->min_planner_communication_time / (env->action_time * env->max_counter)) + 1;

    // our own planner: every agent gets coordinated steps each round;
    // taskless agents drift to the pool/stations. Requires the APSP oracle.
    auto run_geopibt = [&]() {
        std::vector<int> goals(env->num_of_agents, -1);
        const std::vector<int>& pool = MyScheduler::free_task_first_errands();
        for (int i = 0; i < env->num_of_agents; i++) {
            if (!env->goal_locations[i].empty()) {
                goals[i] = env->goal_locations[i].front().first;
                continue;
            }
            int best_t = -1, best_d = INT_MAX;
            for (int cell : pool) {
                bool reach = true;
                const int d = BlockOracle::h_direct(
                    env->curr_states[i].location, cell, reach);
                if (reach && d < best_d) { best_d = d; best_t = cell; }
            }
            if (best_t < 0 && knob_stations && Stations::built())
                best_t = Stations::parking_cell(i, env->curr_states[i].location);
            goals[i] = best_t;
        }
        GeoPIBT::plan(env, goals, plan.actions, min_plan_steps,
                      std::max(50, limit * 8 / 10), 32);
    };
    // LORR_GEOPIBT=3: force GeoPIBT on EVERY bucket (A/B scaffolding for
    // rand/fulfill/bos-class maps; oracle is built in initialize for this).
    const bool geopibt_everywhere =
        knob_geopibt >= 3 && BlockOracle::apsp_ready();

    switch (cached_bucket) {
    case Bucket::DENSE_SMALL: {
        if (geopibt_everywhere) { run_geopibt(); break; }
        // Dense small maps (maze, room, dense random): PIBT contention is the
        // bottleneck. Spend 30% on a "warm-up" call that updates trajLNS
        // state, then 65% on the real call. The 5% margin is safety against
        // the wall-clock estimator slippage.
        const int warm = std::max(50, limit * knob_warm_pct / 100);
        const int main_limit = std::max(50, limit - warm - 5);
        Plan throwaway;
        throwaway.actions.resize(env->num_of_agents);
        seal_plan(warm, throwaway.actions, env, min_plan_steps);
        seal_plan(main_limit, plan.actions, env, min_plan_steps);
        break;
    }
    case Bucket::SPARSE_SMALL:
    case Bucket::MEDIUM: {
        if (geopibt_everywhere) { run_geopibt(); break; }
        // Default behavior: single call with full time.
        seal_plan(limit, plan.actions, env, min_plan_steps);
        break;
    }
    case Bucket::HUGE: {
        // Huge maps (iron, orz): with the pipelining executor agents consume
        // ~one action per max_counter ticks, so the plan must fill the full
        // communication window or agents idle 40% of the round (eval data:
        // Execution-track default planner with mps=4 beat our mps=2 Combined
        // on iron 14869 vs 10752 and orz 3460 vs 2609).
        // GeoPIBT wins open terrain but loses corridor mazes: iron 5000t
        // 4347 vs 2103 sealed (+107%, late-rate RISING); orz 719 vs 1637
        // (-56%, head-on convoy deadlocks in 1-wide passages that the MVP
        // cannot push out; the sealed planner's flow assignment allocates
        // corridor directions globally). Same regime split as the all-PIBT
        // window gate: area >= 2M cells = iron-like.
        // v7: a precomputed lane field (LaneField) flips a corridor map to
        // GeoPIBT — soft one-way lanes remove the head-on convoy contention
        // that made GeoPIBT lose corridor mazes. LORR_GEO_LANES=0 reverts
        // to the sealed planner (A/B switch).
        LaneField::ensure(env);
        const bool use_geopibt = knob_geopibt &&
            (static_cast<long long>(env->rows) * env->cols >= 2000000 ||
             LaneField::active() ||
             knob_geopibt >= 2 /* force for A/Bs */) &&
            BlockOracle::apsp_ready();
        // Rescue mode for the sealed-planner freeze (orz cliff, E39/E44):
        // every orz variant dies at the same tick regardless of knobs — the
        // sealed planner cannot unjam its own gridlock and we cannot modify
        // it. When the watchdog fires on the NON-GeoPIBT path, hand the
        // fleet to GeoPIBT for a window: its push chains + persistent
        // priorities are built to pry apart physical deadlock. Steady-state
        // GeoPIBT is worse on orz (1005 vs 1652) but a frozen fleet makes 0.
        // RATE-based trigger (E46): the collapse is to a ~10% crawl, never
        // zero, so zero-completion windows never occur. Track an EMA of
        // completions per round; when it falls below 30% of its own peak
        // (and the peak was substantial), engage the rescue window.
        static int rescue_pct = lever_config::get_int("LORR_ORZ_RESCUE");  // 0=off, else %threshold (30)
        static int rescue_rounds_left = 0;
        static double comp_ema = 0.0, comp_peak = 0.0;
        if (!use_geopibt && rescue_pct > 0 && BlockOracle::apsp_ready()) {
            comp_ema = 0.98 * comp_ema + 0.02 * env->new_freeagents.size();
            if (comp_ema > comp_peak) comp_peak = comp_ema;
            if (rescue_rounds_left == 0 && comp_peak > 1.0 &&
                comp_ema < comp_peak * rescue_pct / 100.0) {
                rescue_rounds_left = 300;
                GeoPIBT::trigger_recovery(0);  // fresh priorities, no strict
                comp_peak = comp_ema;  // re-arm against the post-rescue level
                if (getenv("SCHED_TIMING"))
                    fprintf(stderr, "[orz-rescue] engaged (ema=%.2f)\n", comp_ema);
            }
            if (rescue_rounds_left > 0) {
                rescue_rounds_left--;
                run_geopibt();
                break;
            }
        }
        if (use_geopibt) {
            // Cliff guard (AUDIT_deadlock.md): the livelock cliff is a
            // stochastic absorbing state — completions hit zero while the
            // fleet keeps walking. Detect W consecutive rounds with zero
            // newly-freed agents while most of the fleet holds goals, then
            // reset GeoPIBT's persistent priorities and force strict
            // h-descent for 50 rounds. Costs one counter when healthy.
            static int guard_w = lever_config::get_int("LORR_CLIFF_GUARD");
            if (guard_w > 0) {
                static int dead_rounds = 0;
                int with_goals = 0;
                for (int i = 0; i < env->num_of_agents; i++)
                    if (!env->goal_locations[i].empty()) with_goals++;
                if (env->new_freeagents.empty() &&
                    with_goals > env->num_of_agents / 2)
                    dead_rounds++;
                else
                    dead_rounds = 0;
                if (dead_rounds >= guard_w) {
                    GeoPIBT::trigger_recovery(50);
                    dead_rounds = 0;
                    if (getenv("SCHED_TIMING"))
                        fprintf(stderr, "[cliff-guard] fired\n");
                }
            }
            // Supplements are skipped (GeoPIBT covers the whole fleet).
            run_geopibt();
        } else {
            seal_plan(limit, plan.actions, env, min_plan_steps);
        }
        break;
    }
    }

    // Supplemental routing only where the sealed planner abandons agents
    // (huge maps); on dense maps congestion-blind supplements measurably hurt
    // (fulfill-dense 6963 -> 6594). On capped MEDIUM maps run the
    // parked-relocation pass only: taskless (throttle-parked) agents walk to
    // staging parking cells instead of blocking the aisles where they
    // finished their last task.
    if (cached_bucket == Bucket::HUGE &&
        !(knob_geopibt && static_cast<long long>(env->rows) * env->cols >= 2000000))
        supplement_wait_locked(env, plan, min_plan_steps + 2);
    else if (cached_bucket == Bucket::MEDIUM && knob_park_medium &&
             Stations::built())
        supplement_wait_locked(env, plan, min_plan_steps + 2, /*park_only=*/true);

    // Diagnostics (eval-safe: both paths are env-gated, no-op when unset).
    // PLANCOV_DEBUG -> every-10-rounds stderr summary (legacy).
    // LORR_PLAN_LOG=<path> -> per-round CSV for utils/analyze_run.py. This is
    // the planner-timing channel the (unmodifiable) CompetitionSystem.cpp
    // plannerTimes field never populates; capturing it here keeps it in a
    // modifiable file that survives the eval start-kit overwrite.
    {
        const bool plancov = std::getenv("PLANCOV_DEBUG") != nullptr;
        static const char* plan_log = std::getenv("LORR_PLAN_LOG");
        if (plancov || plan_log) {
            static int rounds = 0;
            rounds++;
            int no_goal = 0, no_plan = 0, all_wait = 0, has_steps = 0;
            for (int i = 0; i < env->num_of_agents; i++) {
                if (env->goal_locations[i].empty()) { no_goal++; continue; }
                if (i >= (int)plan.actions.size() || plan.actions[i].empty()) { no_plan++; continue; }
                bool live = false;
                for (Action a : plan.actions[i])
                    if (a == Action::FW || a == Action::CR || a == Action::CCR) { live = true; break; }
                if (live) has_steps++; else all_wait++;
            }
            const double plan_ms = std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - plan_t0).count();
            if (plancov && rounds % 10 == 0)
                fprintf(stderr, "[plancov r%d] no_goal=%d no_plan=%d all_wait=%d has_steps=%d plan_ms=%.0f\n",
                        rounds, no_goal, no_plan, all_wait, has_steps, plan_ms);
            if (plan_log) {
                static FILE* f = std::fopen(plan_log, "w");
                if (f) {
                    if (rounds == 1)
                        std::fprintf(f, "round,timestep,plan_ms,limit,no_goal,no_plan,all_wait,has_steps,num_agents\n");
                    std::fprintf(f, "%d,%d,%.2f,%d,%d,%d,%d,%d,%d\n",
                                 rounds, env->curr_timestep, plan_ms, limit,
                                 no_goal, no_plan, all_wait, has_steps, env->num_of_agents);
                    std::fflush(f);
                }
            }
        }
    }
}
