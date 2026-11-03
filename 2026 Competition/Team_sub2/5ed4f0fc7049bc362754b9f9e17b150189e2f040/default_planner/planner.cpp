// Default planner baseline implementation.
//
// For each planning episode, this module updates guide paths with a bounded
// traffic-flow phase (Frank-Wolfe optimisation), then runs PIBT to produce
// a multi-step plan. Internal rollout builds future steps; the environment
// snapshot is restored after planning.
//
// References:
//   Chen, Z., Harabor, D., Li, J., & Stuckey, P. J. (2024). Traffic flow
//   optimisation for lifelong multi-agent path finding. AAAI Conference on
//   Artificial Intelligence, Vol. 38, No. 18, pp. 20674-20682.
//   https://ojs.aaai.org/index.php/AAAI/article/view/30054/31856
//
//   Okumura, K., et al. (2022). Priority Inheritance with Backtracking (PIBT)
//   for iterative multi-agent path finding. Artificial Intelligence, Vol. 310.

#include "planner.h"
#include "heuristics.h"
#include "SharedEnv.h"
#include "pibt.h"
#include "epibt.h"
#include "lacam.h"
#include "lacam_true.h"
#include "holo.h"
#include "flow.h"
#include "lanes.h"
#include "routes.h"
#include "landmarks.h"
#include "regions.h"
#include "whca.h"
#include "lns2.h"
#include "const.h"
#include <chrono>
#include <cstdlib>
#include <iostream>


namespace DefaultPlanner{

    // Set to true to use EPIBT (multi-action operations + revisiting + op
    // inheritance) in place of single-step causalPIBT. Easily toggleable for
    // ablation and for emergency rollback if EPIBT regresses on some map.
    static bool EPIBT_ENABLED = false;

    // Low-congestion giant maps (iron_harvest scene): the Frank-Wolfe
    // guide-path traffic-assignment phase is net-HARMFUL here. Profiling
    // showed it eats ~530ms/tick (83% of planning) running to its deadline,
    // and on open, sparse (0.45% agent density) terrain it routes agents onto
    // congestion-avoidance detours around congestion that doesn't exist —
    // lengthening every trip. Clean sequential sweep @1000t (iron, 10k agents):
    //   FW budget 580ms(default)=300  280ms=530  80ms=535  ~0ms=528  (+78%)
    // Control on warehouse (dense, 1-wide aisles) confirms it's map-specific:
    //   FW budget 580ms=1270  80ms=946  (-25% — congested maps NEED FW).
    // When set, we raise the PIBT reservation so the flow phase is capped near
    // ~80ms (a sliver of guidance is marginally best over none).
    static bool LOW_CONGESTION_MAP = false;

    // Set to true to use LaCAM (constraint-search over PIBT). Foundation
    // module — currently single-step (depth-1). Mutually exclusive with EPIBT;
    // LaCAM wins if both are enabled.
    static bool LACAM_ENABLED = false;

    // Per-call LaCAM time budget in milliseconds. Total per-tick budget is
    // shared across all inner rollout steps, so this is roughly
    // (pibt_time / num_steps) - small overhead.
    static constexpr int LACAM_BUDGET_MS = 30;

    // Holographic PIBT — many-worlds randomized rollouts. Mutually exclusive
    // with LaCAM/EPIBT (whichever flag is on wins; HOLO has lowest priority).
    static bool HOLO_ENABLED = false;
    static constexpr int HOLO_NUM_ROLLOUTS = 32;
    static constexpr int HOLO_BUDGET_MS    = 30;

    // Full LaCAM — episode-mode search (ONE search per outer plan() call,
    // produces a multi-tick joint plan, inner ticks replay it). This is
    // the architectural fix that gives depth-K search the full episode
    // budget instead of fragmenting it across per-tick lacam_step calls.
    // Full LaCAM episode-mode benchmarked at parity-or-worse on every map.
    // The architecture is correct (search budget is now ~10x per-tick LaCAM),
    // but orientation-blind plans diverge from reality as soon as any agent
    // needs to rotate. Per-tick PIBT/HOLO is the better operating point
    // until we track full (loc, ori) state in LaCAM configurations.
    static bool LACAM_FULL_ENABLED = false;
    static constexpr int LACAM_FULL_MAX_NODES = 2000;

    // True LaCAM* (session 4): depth-K multi-step DFS. Multi-step search
    // overhead is amortised by the ~+3% lift on sparse maps but actively
    // hurts dense maps where each PIBT call is expensive. Per-map dispatch
    // below.
    static bool LACAM_TRUE_ENABLED = false;

    // Session 26: WHCA* — windowed cooperative A* per agent. New major
    // planner option. Per-map dispatch.
    static bool WHCA_ENABLED = false;
    static constexpr int WHCA_BUDGET_MS = 300;

    // Session 33: LNS2 — Large Neighborhood Search 2 for post-PIBT
    // action repair. Multi-week project. Currently scaffolding only
    // (repair is a no-op). Off by default; flag enables per-map.
    static bool LNS2_ENABLED = false;
    static int LNS2_BUDGET_MS = 30;  // session 47: runtime override
    // Session 33 diagnostic on iron (LNS2_DEBUG=1):
    //   first 100 calls (early game):  ~530 bad agents / call (5%)
    //   calls 200-400 (steady state):  ~209-249 bad agents / call (2%)
    // With 10000 agents and 2-5% bad rate, subset size 50-200 is the
    // right target for session 34's first repair attempt.
    // Session 28: runtime-tunable. Override via env var LT_BUDGET_MS.
    static int LACAM_TRUE_BUDGET_MS = 15;

    // Session 7: phantom-waypoint routing for warehouses with loaded
    // direction data. Detours agents through directional corridors at
    // task-assignment time by injecting an intermediate goal_location.
    // Per-map dispatch in initialise().
    static bool ROUTES_ENABLED = false;

    static const char* debug_action_to_string(Action action)
    {
        switch (action)
        {
            case Action::FW: return "FW";
            case Action::CR: return "CR";
            case Action::CCR: return "CCR";
            case Action::W: return "W";
            case Action::NA: return "NA";
            default: return "UNKNOWN";
        }
    }

    //default planner data
    std::vector<int> decision; 
    std::vector<int> prev_decision;
    std::vector<double> p;
    std::vector<State> prev_states;
    std::vector<State> next_states;
    std::vector<int> ids;
    std::vector<double> p_copy;
    std::vector<bool> occupied;
    std::vector<DCR> decided;
    std::vector<bool> checked;
    std::vector<bool> require_guide_path;
    std::vector<int> dummy_goals;
    TrajLNS trajLNS;
    std::mt19937 mt1;

    // Session 16 attempted blocked-time-based priority bumping: per-agent
    // counter incremented each tick the agent didn't move, weighted into
    // local_priority for PIBT ordering. Tested weight ∈ {0.5, 2.0}:
    //   weight=2.0:  iron noise, orz -14%, room -9%, warehouse -1%
    //   weight=0.5:  orz noise, room -9% (room regresses at any weight)
    // Even at weight=0.5 the mechanism causes room/orz priority churn —
    // bumping a stuck agent's priority makes whoever was behind them
    // stuck instead, shifting the bottleneck without resolving it.
    // Removed.

    // Session 17 attempted stuck-detect → guide-path replan. When agent
    // hadn't moved in 10 ticks, force require_guide_path[i] = true so
    // trajLNS would rebuild the guide path (potentially diverting around
    // the jam). Results: orz mean 306 (-22%), room mean 302 (-3%),
    // warehouse mean 3180 (-2%). Forced replan storms eat the flow-
    // assignment time budget; agents fall through to broken guide paths.
    // Removed.

    static State rollout_next_state(const State& state, Action action, const SharedEnvironment* env)
    {
        State next = state;
        next.timestep = state.timestep + 1;

        if (action == Action::CR)
        {
            next.orientation = (state.orientation + 1) % 4;
            return next;
        }
        if (action == Action::CCR)
        {
            next.orientation = (state.orientation + 3) % 4;
            return next;
        }
        if (action != Action::FW)
        {
            return next;
        }

        int delta = 0;
        if (state.orientation == 0) delta = 1;
        if (state.orientation == 1) delta = env->cols;
        if (state.orientation == 2) delta = -1;
        if (state.orientation == 3) delta = -env->cols;

        int next_loc = state.location + delta;
        if (next_loc >= 0 && next_loc < env->map.size() && validateMove(state.location, next_loc, env))
        {
            next.location = next_loc;
        }
        return next;
    }

    static void initialize_dummy_goals_if_needed(SharedEnvironment* env)
    {
        if (env->curr_timestep != 0)
            return;
        dummy_goals.resize(env->num_of_agents);
        for(int i=0; i<env->num_of_agents; i++)
        {
            dummy_goals.at(i) = env->start_states.at(i).location;
        }
    }

    static void setup_multistep_episode_state(SharedEnvironment* env, TimePoint flow_end_time,
                                              std::vector<double>& local_priority)
    {
        prev_decision.clear();
        prev_decision.resize(env->map.size(), -1);

        for(int i=0; i<env->num_of_agents; i++)
        {
            // initialise heuristic tables for goals
            if (std::chrono::steady_clock::now() < flow_end_time){
                for (int j = 0; j < env->goal_locations[i].size(); j++)
                {
                    int goal_loc = env->goal_locations[i][j].first;
                    if (trajLNS.heuristics.find(goal_loc) == trajLNS.heuristics.end() ||
                        trajLNS.heuristics[goal_loc].empty()){
                        init_heuristic(trajLNS.heuristics[goal_loc], env, goal_loc);
                    }
                }
            }

            // set goals/tasks
            if (env->goal_locations[i].empty()){
                trajLNS.tasks[i] = dummy_goals.at(i);
                local_priority[i] = p_copy[i];
            }
            else{
                trajLNS.tasks[i] = env->goal_locations[i].front().first;
            }

            // detect guide-path mismatch (goal changed or no guide path)
            require_guide_path[i] = false;
            if (trajLNS.trajs[i].empty() || trajLNS.trajs[i].back() != trajLNS.tasks[i])
                require_guide_path[i] = true;

            // update per-agent transient planning state
            assert(env->start_states[i].location >=0);
            prev_states[i] = env->start_states[i];
            next_states[i] = State();
            prev_decision[env->start_states[i].location] = i;
            if (decided[i].loc == -1){
                decided[i].loc = env->start_states[i].location;
                assert(decided[i].state == DONE::DONE);
            }
            if (prev_states[i].location == decided[i].loc){
                decided[i].state = DONE::DONE;
            }
            if (decided[i].state == DONE::NOT_DONE){
                decision.at(decided[i].loc) = i;
                next_states[i] = State(decided[i].loc,-1,-1);
            }

            // cross-episode priority update
            if(require_guide_path[i])
                local_priority[i] = p_copy[i];
            else if (!env->goal_locations[i].empty())
                local_priority[i] = local_priority[i]+1;

            if (!env->goal_locations[i].empty() && trajLNS.neighbors[env->start_states[i].location].size() == 1){
                local_priority[i] = local_priority[i] + 10;
            }
        }
    }

    static void update_guide_paths_once_for_multistep(SharedEnvironment* env, TimePoint flow_end_time)
    {
        // one-time guide-path update for goal-changed agents
        for (int i = 0; i < env->num_of_agents; i++)
        {
            if (std::chrono::steady_clock::now() > flow_end_time)
                break;
            if (require_guide_path[i]){
                std::vector<int> old_traj = trajLNS.trajs[i];
                if (!trajLNS.trajs[i].empty())
                    remove_traj(trajLNS, i);
                if (!update_traj(trajLNS, i, &flow_end_time)){
                    trajLNS.trajs[i] = old_traj;
                    if (!old_traj.empty()){
                        add_traj(trajLNS, i);
                    }
                    break;
                }
            }
        }

        // one-time FW optimization in the flow allocation phase
        std::unordered_set<int> updated;
        frank_wolfe(trajLNS, updated, flow_end_time);
    }

    static void refresh_multistep_step_state(SharedEnvironment* env, std::vector<double>& local_priority)
    {
        prev_decision.clear();
        prev_decision.resize(env->map.size(), -1);
        for(int i=0; i<env->num_of_agents; i++)
        {
            if (env->goal_locations[i].empty()){
                trajLNS.tasks[i] = dummy_goals.at(i);
                local_priority[i] = p_copy[i];
            }
            else{
                trajLNS.tasks[i] = env->goal_locations[i].front().first;
                local_priority[i] = local_priority[i] + 1;
            }

            assert(env->start_states[i].location >=0);
            prev_states[i] = env->start_states[i];
            next_states[i] = State();
            prev_decision[env->start_states[i].location] = i;

            if (prev_states[i].location == decided[i].loc){
                decided[i].state = DONE::DONE;
            }
            if (decided[i].state == DONE::NOT_DONE){
                decision.at(decided[i].loc) = i;
                next_states[i] = State(decided[i].loc,-1,-1);
            }

            if (!env->goal_locations[i].empty() && trajLNS.neighbors[env->start_states[i].location].size() == 1){
                local_priority[i] = local_priority[i] + 10;
            }
        }
    }

    // --- Stuck-as-obstacle (delay-aware) routing ---------------------------
    // The 2026 executor freezes agents stochastically (5-40 ticks) and
    // sync_shared_env scrubs inDelay before the planner sees states, so
    // freezes must be INFERRED: an agent whose location has not advanced
    // for >= K ticks even though we emitted a forward command — and whose
    // front cell is EMPTY, so the stall is not explained by a queue — is
    // in a delay. While inferred frozen, the agent is pinned through the
    // pre-commit mechanism (decided NOT_DONE + decision[] reservation +
    // next_states), which every solver path (PIBT, EPIBT, HOLO, LaCAM*)
    // already honors: the agent emits W and its cell becomes terrain that
    // other agents route around instead of a queue anchor they pile behind.
    //
    // NOT the graveyarded s17 (priority bump, which shifts the jam): this
    // changes the topology other agents plan over.
    //
    // Gated by STUCK_OBS=<K> (unset/0 = off, contest default unchanged).
    //
    // DETECTION (two modes):
    //  * direct (default, STUCK_DIRECT=1): the simulator's sync_shared_env
    //    copies curr_states verbatim into env->system_states, INCLUDING the
    //    true delay.inDelay flag (Simulator.cpp:343 — the scrub at :319-320
    //    only runs in set_delay_enabled(false)). So the freeze signal is
    //    directly observable, exact, and latency-free. The old HANDOFF
    //    claim that inDelay is scrubbed before the planner sees it is WRONG.
    //  * inferred (STUCK_DIRECT=0 fallback, in case a future server build
    //    does scrub): an agent stalled >= K ticks despite an emitted FW,
    //    with an EMPTY front cell, is treated as frozen. STUCK_MAX_PIN
    //    bounds the pin before a forward probe (inference can't see the
    //    delay end; a pinned agent is commanded W, so without the probe it
    //    would never demonstrate recovery).
    namespace stuck {
        int K = 0;             // STUCK_OBS: master gate (also K for inferred mode)
        int DIRECT = 1;        // STUCK_DIRECT: read env->system_states inDelay
        int MAX_PIN = 8;       // STUCK_MAX_PIN: pin duration before a forward probe
        int EXP_DUR = 12;      // STUCK_DUR: expected delay duration in ticks
                               //   (0 = pin for the whole episode, no expiry)
        int ADAPT = 0;         // STUCK_ADAPT: learn the duration floor online
                               //   (overrides STUCK_DUR; pin only up to the
                               //   observed minimum delay duration, which
                               //   converges to the generator's hard floor —
                               //   the contest delay config is not readable
                               //   by the planner, so a fixed STUCK_DUR can't
                               //   ship. Overshooting the real duration costs
                               //   real ticks: staged waits left over when
                               //   the delay ends execute as post-delay idle
                               //   (Simulator only absorbs a staged W while
                               //   inDelay forces W). Measured: STUCK_DUR=30
                               //   on 20-40 delays = -3.8%; STUCK_DUR=20
                               //   (the floor) = +1.8% over 3 seeds.)
        int DBG = 0;           // STUCK_DEBUG: periodic stderr counters
        int min_dur = 1 << 20; // adaptive: shortest observed delay duration
        int dur_samples = 0;   // adaptive: completed-delay observations
        int last_obs_t = -1;   // adaptive: previous observe() tick (granularity)
        int obs_gap = 0;       // ticks between consecutive observe() calls.
                               // The conservative per-sample duration bound
                               // underestimates the true floor by up to
                               // (gap-1): onset can be recorded late by
                               // gap-1 and release early by the same. With
                               // many samples min_dur converges to exactly
                               // floor-gap+1, so STUCK_ADAPT=2 adds the gap
                               // back to recover the true floor (measured:
                               // min_dur=11 on a 20-floor at 10-tick
                               // episodes — bang on the bound).
        int last_timestep = -1;
        std::vector<int> onset;        // system tick the current delay began
        std::vector<int> pin_horizon;  // rollout steps to keep the pin alive
        long long dbg_frozen_ticks = 0;   // cumulative agent-ticks spent pinned
        long long dbg_freeze_events = 0;  // distinct not-frozen -> frozen flips
        long long dbg_suppressed = 0;     // stalls vetoed by head-of-queue filter
        int dbg_calls = 0;
        std::vector<int>  last_loc;
        std::vector<char> emitted_fw;   // last episode's actions contained a FW
        std::vector<int>  stall;        // consecutive stalled ticks
        std::vector<char> frozen;

        void init(SharedEnvironment* env) {
            K = 0;
            if (const char* s = std::getenv("STUCK_OBS"))     K = std::max(0, std::atoi(s));
            if (const char* s = std::getenv("STUCK_DIRECT"))  DIRECT = std::atoi(s);
            if (const char* s = std::getenv("STUCK_MAX_PIN")) MAX_PIN = std::max(1, std::atoi(s));
            if (const char* s = std::getenv("STUCK_DUR"))     EXP_DUR = std::max(0, std::atoi(s));
            if (const char* s = std::getenv("STUCK_ADAPT"))   ADAPT = std::atoi(s);
            if (const char* s = std::getenv("STUCK_DEBUG"))   DBG = std::atoi(s);
            min_dur = 1 << 20;
            dur_samples = 0;
            last_obs_t = -1;
            obs_gap = 0;
            last_timestep = -1;
            last_loc.assign(env->num_of_agents, -1);
            emitted_fw.assign(env->num_of_agents, 0);
            stall.assign(env->num_of_agents, 0);
            frozen.assign(env->num_of_agents, 0);
            onset.assign(env->num_of_agents, -1);
            pin_horizon.assign(env->num_of_agents, 1 << 20);
        }

        int front_cell(SharedEnvironment* env, int loc, int ori) {
            const int cols = env->cols;
            const int rows = (int)env->map.size() / cols;
            const int r = loc / cols, c = loc % cols;
            switch (ori) {
                case 0: return (c + 1 < cols) ? loc + 1    : -1; // E
                case 1: return (r + 1 < rows) ? loc + cols : -1; // S
                case 2: return (c - 1 >= 0)   ? loc - 1    : -1; // W
                case 3: return (r - 1 >= 0)   ? loc - cols : -1; // N
            }
            return -1;
        }

        // plan() entry, on REALIZED states (before the internal rollout).
        void observe(SharedEnvironment* env) {
            if (K <= 0) return;
            const int n = env->num_of_agents;

            if (DIRECT && (int)env->system_states.size() == n) {
                const int t = env->system_timestep;
                // Effective pin duration. Adaptive mode learns the duration
                // floor from completed delays and refuses to pin until it
                // has a few samples (an unpinned delay just behaves like
                // the base planner, so the warm-up is free).
                int D = EXP_DUR;
                if (ADAPT) {
                    D = (dur_samples >= 3) ? min_dur : -1;
                    // ADAPT=2: undo the observation-quantization bias.
                    // min_dur converges to max(1, floor - gap + 1), so
                    // adding (gap-1) reconstructs the true floor — but
                    // ONLY when floor >= gap. When floor < gap the raw
                    // estimate saturates at 1 and a blind +9 would pin
                    // PAST the floor (the -3.8% overshoot failure mode,
                    // e.g. stock 5-20 delays at 10-tick episodes -> D=10
                    // > floor=5). Cap at 2*min_dur-1, which is <= floor
                    // in every regime at convergence: exact for floor >=
                    // 2*gap-1, partial in between, inert for floor <= gap.
                    // At contest cadence (small gap) it is exact nearly
                    // everywhere.
                    if (ADAPT >= 2 && D > 0)
                        D = std::min(D + std::max(0, obs_gap - 1), 2 * D - 1);
                }
                for (int i = 0; i < n; ++i) {
                    const bool f = env->system_states[i].delay.inDelay;
                    if (f && !frozen[i]) ++dbg_freeze_events;
                    if (f) ++dbg_frozen_ticks;
                    if (f && onset[i] < 0)  onset[i] = t;
                    if (!f && frozen[i] && onset[i] >= 0 && last_obs_t >= onset[i]) {
                        // Delay completed somewhere in (last_obs_t, t].
                        // Conservative (shortest-possible) duration: it
                        // could have ended right after the previous
                        // observation. Underestimating the floor only
                        // shrinks the pin window — never wastes ticks.
                        const int d = last_obs_t + 1 - onset[i];
                        if (d >= 1 && d < min_dur) min_dur = d;
                        ++dur_samples;
                    }
                    if (!f)                 onset[i] = -1;
                    frozen[i] = f;

                    // Duration-aware pin horizon. The plan being built now
                    // starts executing only after the agent's still-staged
                    // actions run out (lag), and the delay has already been
                    // running for (t - onset) ticks — so the pin should
                    // survive only for the EXPECTED REMAINDER of the delay
                    // at execution time. Whole-episode pinning measured
                    // -7% on hi-delay orz: it converts every short freeze
                    // into a full-stage freeze and pins agents that have
                    // already recovered (plan-time state is one stage stale).
                    if (f && D > 0) {
                        const int e   = t - onset[i];
                        const int lag = (i < (int)env->staged_actions.size())
                                      ? (int)env->staged_actions[i].size() : 0;
                        pin_horizon[i] = std::max(0, D - e - lag);
                    } else if (ADAPT) {
                        pin_horizon[i] = 0;         // still estimating: no pin
                    } else {
                        pin_horizon[i] = 1 << 20;   // fixed mode, DUR=0: no expiry
                    }
                }
                if (last_obs_t >= 0 && t > last_obs_t) obs_gap = t - last_obs_t;
                last_obs_t = t;
                if (DBG && (++dbg_calls % std::max(1, 100 / std::max(1, DBG)) == 0)) {
                    int now = 0; long long lag_sum = 0, hor_sum = 0;
                    for (int i = 0; i < n; ++i) {
                        if (!frozen[i]) continue;
                        ++now;
                        if (i < (int)env->staged_actions.size())
                            lag_sum += (long long)env->staged_actions[i].size();
                        hor_sum += std::min(pin_horizon[i], 1 << 10);
                    }
                    fprintf(stderr, "[stuck] t=%d frozen_now=%d events=%lld "
                            "pin_ticks=%lld avg_lag=%.1f avg_horizon=%.1f "
                            "min_dur=%d samples=%d (direct)\n",
                            env->system_timestep, now, dbg_freeze_events,
                            dbg_frozen_ticks,
                            now ? (double)lag_sum / now : 0.0,
                            now ? (double)hor_sum / now : 0.0,
                            (min_dur == 1 << 20) ? -1 : min_dur, dur_samples);
                }
                return;
            }

            // --- inferred mode (fallback) ---
            // NB: the planner-facing clock is system_timestep;
            // curr_timestep is left at 0 by sync_shared_env.
            const int elapsed = (last_timestep >= 0)
                              ? env->system_timestep - last_timestep : 0;
            last_timestep = env->system_timestep;

            static std::vector<int> occ;
            occ.assign(env->map.size(), -1);
            for (int i = 0; i < n; ++i)
                occ[env->start_states[i].location] = i;

            for (int i = 0; i < n; ++i) {
                const int cur = env->start_states[i].location;
                if (elapsed > 0) {
                    // A pinned agent is commanded W, so keep its stall
                    // clock running while frozen; everyone else needs an
                    // emitted FW for the stall to count as suspicious.
                    if (cur == last_loc[i] && (emitted_fw[i] || frozen[i]))
                        stall[i] += elapsed;
                    else
                        stall[i] = 0;
                }
                last_loc[i] = cur;

                if (stall[i] >= K + MAX_PIN) {  // probe: release, retry FW
                    stall[i] = 0;
                    frozen[i] = 0;
                    continue;
                }
                bool f = stall[i] >= K;
                if (f && !frozen[i]) {
                    // Head-of-queue filter: if the cell straight ahead is
                    // occupied, the stall is explained by blockage —
                    // pinning queued agents would cascade fake freezes
                    // down the whole line.
                    const State& st = env->start_states[i];
                    const int fwd = front_cell(env, st.location, st.orientation);
                    if (fwd < 0 || env->map[fwd] != 0 || occ[fwd] != -1) {
                        f = false;
                        ++dbg_suppressed;
                    }
                }
                if (f && !frozen[i]) ++dbg_freeze_events;
                if (f) dbg_frozen_ticks += elapsed > 0 ? elapsed : 1;
                frozen[i] = f;
            }

            if (DBG && (++dbg_calls % std::max(1, 100 / std::max(1, DBG)) == 0)) {
                int now = 0;
                for (int i = 0; i < n; ++i) now += frozen[i];
                fprintf(stderr, "[stuck] t=%d frozen_now=%d events=%lld "
                        "pin_ticks=%lld suppressed=%lld\n",
                        env->system_timestep, now, dbg_freeze_events,
                        dbg_frozen_ticks, dbg_suppressed);
            }
        }

        // After setup/refresh of each inner step, before the solver runs.
        // Mimics exactly the NOT_DONE pre-commit state those functions set
        // for agents mid-execution, which all solver paths skip + respect.
        // `step` is the rollout depth: pins lapse once the expected delay
        // remainder is exhausted, so later inner steps plan the agent (and
        // its cell) as live again.
        void pin(SharedEnvironment* env, int step) {
            if (K <= 0) return;
            for (int i = 0; i < env->num_of_agents; ++i) {
                if (!frozen[i] || step >= pin_horizon[i]) continue;
                const int loc = prev_states[i].location;
                decided[i] = DCR({loc, DONE::NOT_DONE});
                decision.at(loc) = i;
                next_states[i] = State(loc, -1, -1);
            }
        }

        // End of plan(): remember whether we asked each agent to advance.
        void record(SharedEnvironment* env,
                    const std::vector<std::vector<Action>>& actions) {
            if (K <= 0) return;
            for (int i = 0; i < env->num_of_agents; ++i) {
                emitted_fw[i] = 0;
                for (const Action a : actions[i])
                    if (a == Action::FW) { emitted_fw[i] = 1; break; }
            }
        }
    } // namespace stuck

    static void run_multistep_pibt_once(SharedEnvironment* env, std::vector<double>& local_priority,
                                        std::vector<Action>& one_step_actions)
    {
        const auto start_time = std::chrono::steady_clock::now();
        // Session 41: optional LNS2-informed priority boost for
        // persistently-stuck agents (gated by env var LNS2_PRIO_BOOST).
        // Apply the boost only for the sort, then restore — otherwise the
        // boost would accumulate across ticks since refresh_multistep_step_state
        // mutates local_priority in-place. Snapshot/restore is the cleanest
        // way to keep the boost local to this PIBT call.
        //
        // Session 74: cache the env-var lookup — it was called twice per
        // PIBT-once invocation. on iron 10k @ 1500 ticks that's ~75k×2 =
        // 150k getenv syscalls per simulation. small but measurable
        // overhead since this is on the hot path.
        static int boost_active_cached = -1;
        if (boost_active_cached < 0) {
            const char* s = std::getenv("LNS2_PRIO_BOOST");
            boost_active_cached = (s && std::atoi(s) > 0) ? 1 : 0;
        }
        std::vector<double> priority_snapshot;
        if (boost_active_cached) {
            priority_snapshot = local_priority;
            lns2::boost_stuck_priorities(env, local_priority);
        }
        std::sort(ids.begin(), ids.end(), [&](int a, int b) {
                return local_priority.at(a) > local_priority.at(b);
            }
        );
        if (boost_active_cached) {
            local_priority.swap(priority_snapshot);
        }
        //clear reset occupied
        std::fill(occupied.begin(), occupied.end(), false);

        for (int i : ids){
            if (decided[i].state == DONE::NOT_DONE){
                continue;
            }
            if (next_states[i].location==-1){
                assert(prev_states[i].location >=0 && prev_states[i].location < env->map.size());
                causalPIBT(i,-1,prev_states,next_states,
                    prev_decision,decision,
                    occupied, trajLNS);
            }
        }

        one_step_actions.resize(env->num_of_agents);
        for (int id : ids){
            if (next_states.at(id).location!= -1)
                decision.at(next_states.at(id).location) = -1;
            if (next_states.at(id).location >=0){
                decided.at(id) = DCR({next_states.at(id).location,DONE::NOT_DONE});
            }
            one_step_actions.at(id) = getAction(prev_states.at(id),decided.at(id).loc, env);
            checked.at(id) = false;
            // Session 21 attempted rotate-while-wait (PIBT wait → CR/CCR
            // toward task direction so the next FW costs 1 tick instead
            // of CR+FW=2). Results: iron noise, orz -35% (catastrophic),
            // room -5%, warehouse -2%. Rotation in tight passages locks
            // the wrong orientation next tick → thrashing. Removed.
        }

        // Session 22: auto-sidestep post-process. For agents whose action
        // is W (PIBT couldn't find a useful move), if a perpendicular cell
        // is free AND no one else is targeting it, step there. Gated to
        // iron only (g_pibt_autosidestep). Tracks reserved destinations
        // first to avoid collisions.
        if (g_pibt_autosidestep) {
            std::vector<int> reserved_dest((int)env->map.size(), -1);
            for (int id : ids) {
                int dest = decided.at(id).loc;
                if (dest >= 0) reserved_dest[dest] = id;
            }
            for (int id : ids) {
                if (one_step_actions.at(id) != Action::W) continue;
                int prev_loc = prev_states[id].location;
                if (prev_loc < 0) continue;
                int cols = env->cols;
                int rows = (int)env->map.size() / cols;
                int task = trajLNS.tasks[id];
                if (task < 0 || task == prev_loc) continue;
                int dr_task = task / cols - prev_loc / cols;
                int dc_task = task % cols - prev_loc % cols;
                // Perpendicular directions to the dominant task axis.
                bool task_horiz = std::abs(dc_task) >= std::abs(dr_task);
                int perp_offsets[2];
                if (task_horiz) {
                    perp_offsets[0] = cols;    // south
                    perp_offsets[1] = -cols;   // north
                } else {
                    perp_offsets[0] = 1;       // east
                    perp_offsets[1] = -1;      // west
                }
                int pr = prev_loc / cols, pc = prev_loc % cols;
                for (int k = 0; k < 2; ++k) {
                    int off = perp_offsets[k];
                    int target_loc = prev_loc + off;
                    // Bounds + map free + not reserved + cell-edge valid.
                    int tr = target_loc / cols, tc = target_loc % cols;
                    if (target_loc < 0 || target_loc >= (int)env->map.size()) continue;
                    if (std::abs(tr - pr) + std::abs(tc - pc) != 1) continue;  // wraparound guard
                    if (env->map[target_loc] != 0) continue;
                    if (reserved_dest[target_loc] != -1) continue;
                    // Take it. Update bookkeeping.
                    one_step_actions[id] = getAction(prev_states[id], target_loc, env);
                    decided.at(id) = DCR({target_loc, DONE::NOT_DONE});
                    reserved_dest[prev_loc] = -1;
                    reserved_dest[target_loc] = id;
                    break;
                }
            }
        }

        // Session 33: LNS2 repair pass BEFORE moveCheck so any action
        // change goes through chain validation.
        if (LNS2_ENABLED) {
            lns2::repair(env, prev_states, next_states, prev_decision,
                         decision, decided, trajLNS, local_priority,
                         one_step_actions, LNS2_BUDGET_MS);
        }

        for (int id=0;id < env->num_of_agents ; id++){
            if (!checked.at(id) && one_step_actions.at(id) == Action::FW){
                moveCheck(id,checked,decided,one_step_actions,prev_decision);
            }
        }

        prev_states = next_states;

        const auto elapsed_us = std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::steady_clock::now() - start_time).count();
    }

    // EPIBT variant of run_multistep_pibt_once. Mirrors the same I/O contract
    // (one_step_actions sized to num_of_agents) but uses multi-action ops.
    static void run_multistep_epibt_once(SharedEnvironment* env,
                                          std::vector<double>& local_priority,
                                          std::vector<Action>& one_step_actions)
    {
        const auto start_time = std::chrono::steady_clock::now();

        // Reset working buffers — same as causalPIBT prep.
        std::fill(occupied.begin(), occupied.end(), false);

        // Run EPIBT. It populates one_step_actions and updates next_states.
        epibt_step(env, prev_states, next_states, prev_decision, decision,
                   occupied, trajLNS, local_priority, one_step_actions);

        // Stamp `decided` so the per-step rollout (refresh_multistep_step_state)
        // can flip agents back to DONE once their location matches.
        //
        // Note: moveCheck is intentionally NOT run here. epibt_select already
        // guarantees the committed (first-action) joint move is collision-free
        // via decision[] reservations and recursion-based swap prevention.
        // Running moveCheck would downgrade FW->W *after* next_states is set,
        // desyncing next_states/decided from the emitted action and leaving
        // stale decision[] reservations that freeze other agents.
        for (int id = 0; id < env->num_of_agents; ++id) {
            if (next_states.at(id).location != -1) {
                decided.at(id) = DCR({next_states.at(id).location, DONE::NOT_DONE});
            }
            checked.at(id) = false;
        }

        prev_states = next_states;

        const auto elapsed_us = std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::steady_clock::now() - start_time).count();
        (void)elapsed_us;
    }

    // LaCAM variant of run_multistep_pibt_once. Searches over alternative
    // joint moves via constraint-aware PIBT, picks the lowest-h next config.
    // Same decided[] / next_states bookkeeping as the EPIBT variant; the
    // outer rollout doesn't know it called LaCAM.
    static void run_multistep_lacam_once(SharedEnvironment* env,
                                          std::vector<double>& local_priority,
                                          std::vector<Action>& one_step_actions)
    {
        std::fill(occupied.begin(), occupied.end(), false);

        lacam_step(env, prev_states, next_states, prev_decision, decision,
                   occupied, trajLNS, local_priority, one_step_actions,
                   LACAM_BUDGET_MS);

        for (int id = 0; id < env->num_of_agents; ++id) {
            if (next_states.at(id).location != -1) {
                decided.at(id) = DCR({next_states.at(id).location, DONE::NOT_DONE});
            }
            checked.at(id) = false;
        }

        prev_states = next_states;
    }

    // Holographic PIBT variant — N randomized rollouts, pick the lowest-h one.
    static void run_multistep_holo_once(SharedEnvironment* env,
                                         std::vector<double>& local_priority,
                                         std::vector<Action>& one_step_actions)
    {
        std::fill(occupied.begin(), occupied.end(), false);

        holo_step(env, prev_states, next_states, prev_decision, decision,
                  occupied, trajLNS, local_priority, one_step_actions,
                  HOLO_NUM_ROLLOUTS, HOLO_BUDGET_MS);

        for (int id = 0; id < env->num_of_agents; ++id) {
            if (next_states.at(id).location != -1) {
                decided.at(id) = DCR({next_states.at(id).location, DONE::NOT_DONE});
            }
            checked.at(id) = false;
        }

        prev_states = next_states;
    }

    // True LaCAM* — Phase 1: orientation-aware PIBT.
    static void run_multistep_lacam_true_once(SharedEnvironment* env,
                                               std::vector<double>& local_priority,
                                               std::vector<Action>& one_step_actions)
    {
        std::fill(occupied.begin(), occupied.end(), false);

        lacam_true::step(env, prev_states, next_states, prev_decision, decision,
                          occupied, trajLNS, local_priority, one_step_actions,
                          LACAM_TRUE_BUDGET_MS);

        for (int id = 0; id < env->num_of_agents; ++id) {
            if (next_states.at(id).location != -1) {
                decided.at(id) = DCR({next_states.at(id).location, DONE::NOT_DONE});
            }
            checked.at(id) = false;
        }

        prev_states = next_states;
    }

    // Session 26: WHCA* runner.
    static void run_multistep_whca_once(SharedEnvironment* env,
                                         std::vector<double>& local_priority,
                                         std::vector<Action>& one_step_actions)
    {
        std::fill(occupied.begin(), occupied.end(), false);
        whca::step(env, prev_states, next_states, prev_decision, decision,
                   occupied, trajLNS, local_priority, one_step_actions,
                   WHCA_BUDGET_MS);
        for (int id = 0; id < env->num_of_agents; ++id) {
            if (next_states.at(id).location != -1) {
                decided.at(id) = DCR({next_states.at(id).location, DONE::NOT_DONE});
            }
            checked.at(id) = false;
        }
        prev_states = next_states;
    }

    static void append_actions_and_rollout_states(SharedEnvironment* env,
                                                   std::vector<std::vector<Action>> & actions,
                                                   const std::vector<Action>& one_step_actions)
    {
        for (int aid = 0; aid < env->num_of_agents; aid++){
            actions[aid].push_back(one_step_actions[aid]);
        }

        std::vector<State> rolled_states(env->num_of_agents);
        for (int aid = 0; aid < env->num_of_agents; aid++){
            rolled_states[aid] = rollout_next_state(env->start_states[aid], one_step_actions[aid], env);
        }
        env->start_states = rolled_states;
        env->curr_timestep += 1;
    }

    /**
     * @brief Default planner initialization
     * 
     * @param preprocess_time_limit time limit for preprocessing in milliseconds
     * @param env shared environment object
     * 
     * The initialization function initializes the default planner data structures and heuristics tables.
     */
    void initialize(int preprocess_time_limit, SharedEnvironment* env){
            //initialise all required data structures
            assert(env->num_of_agents != 0);
            p.resize(env->num_of_agents);
            decision.resize(env->map.size(), -1);
            prev_states.resize(env->num_of_agents);
            next_states.resize(env->num_of_agents);
            decided.resize(env->num_of_agents,DCR({-1,DONE::DONE}));
            occupied.resize(env->map.size(),false);
            checked.resize(env->num_of_agents,false);
            ids.resize(env->num_of_agents);
            require_guide_path.resize(env->num_of_agents,false);
            for (int i = 0; i < ids.size();i++){
                ids[i] = i;
            }

            // initialise the heuristics tables containers
            init_heuristics(env);
            mt1.seed(0);
            srand(0);

            new (&trajLNS) TrajLNS(env, global_heuristictable, global_neighbors);
            trajLNS.init_mem();

            stuck::init(env);   // delay-aware routing state (STUCK_OBS gate)

            //assign intial priority to each agent
            std::shuffle(ids.begin(), ids.end(), mt1);
            for (int i = 0; i < ids.size();i++){
                p[ids[i]] = ((double)(ids.size() - i))/((double)(ids.size()+1));
            }
            p_copy = p;

            // Enable EPIBT on maps where multi-action operations help.
            // Benchmarked locally (500 steps): orz +5%. Warehouse/room regress due to
            // extra-step reservation in narrow corridors — keep baseline there.
            const std::string& mn = env->map_name;
            // Enable EPIBT on maps where multi-action operations help.
            // Benchmarked locally (500 steps):
            //   orz (game)  +5%    bos (city)  +16%
            //   maze        -13%   room        -9%   random -2%   fulfill -10%
            // Enable EPIBT on maps where multi-action operations give a real gain.
            // Benchmarked 3 runs each (500 steps):
            //   orz (game)     EPIBT ~129  baseline ~125  (+3-4%)  ← enabled
            //   bos (city)     EPIBT ~76   baseline ~79   (noise)  ← baseline
            //   room           EPIBT ~85   baseline ~93   (-9%)    ← baseline
            //   random         EPIBT ~333  baseline ~339  (-2%)    ← baseline
            //   fulfill/wh     EPIBT ~894  baseline ~988  (-10%)   ← baseline
            EPIBT_ENABLED = (mn.find("orz") != std::string::npos);

            // Iron-harvest scene maps: starve the harmful Frank-Wolfe phase.
            // See LOW_CONGESTION_MAP declaration for the sweep evidence (+78%).
            LOW_CONGESTION_MAP = (mn.find("scene") != std::string::npos);

            // LaCAM now carries the HOLO Stage 1 scoring lesson (progress-count
            // primary, sum-h tiebreaker). A/B vs HOLO showed they give the
            // SAME +8% on bos because the gain comes from the scorer, not
            // depth-K search. HOLO is cheaper. Flag stays off; LaCAM module
            // is kept as foundation for any future session that figures out
            // a way to make depth-K search add value beyond the scorer.
            LACAM_ENABLED = false;
            // Holographic PIBT (Stage 1: serial CPU reference + progress-
            // count scoring). N=32 randomized PIBT rollouts; pick the one
            // that moves the most agents closer to their tasks (ties on
            // sum-of-h). Per-map dispatch from 5-run avg @ 500 steps:
            //   bos     HOLO 84   baseline 78   +7.7%   ← enabled
            //   random  HOLO 347  baseline 342  +1.5%   (within noise)
            //   orz     HOLO 126  baseline 125  parity
            //   room    HOLO 88   baseline 93   -5.4%   ← keep baseline
            // The key insight is the scoring: sum-of-h gives parity (since
            // it picks the rollout closest to goals NOW, missing cases
            // where short-term waits prevent downstream gridlock). Counting
            // progressing agents primary, sum-h secondary, makes diversity
            // pay off.
            HOLO_ENABLED = (mn.find("Boston") != std::string::npos);
            // Testing hook: HOLO_FORCE_MAP=substring forces HOLO on when
            // env->map_name contains that substring (mirrors LT_FORCE_MAP).
            // Lets us re-evaluate HOLO on room/warehouse/random now that the
            // perturbation amplitude is scale-invariant (it previously lost
            // there partly because the fixed +-0.25 noise was mis-scaled).
            if (const char* hm = std::getenv("HOLO_FORCE_MAP")) {
                if (mn.find(hm) != std::string::npos) HOLO_ENABLED = true;
            }

            // Sessions 4-6: lacam_true active only on random (+1.7%).
            // Warehouse directional bias attempted in session 6 regressed
            // because round-trip traffic needs goal-conditional routing;
            // requires phantom-waypoint scheduler integration (future).
            // Session 10: re-tested action-time solvers on warehouse with
            // session 8's direction-aware A* active. None compound:
            //   lacam_true  3233   noise vs pen=32 mean 3240
            //   EPIBT       2871   -11.4% (same regression as session 2)
            //   HOLO        3231   noise
            // Conclusion: with corridor-aware guide-paths, the bottleneck
            // has shifted off the action-time solver. Baseline PIBT is
            // sufficient on warehouse; the static-flow penalty does the work.
            //
            // Session 12: probed orz (contest 0.226) and iron (0.263).
            // Orz at 1800 agents, 1000 ticks — 3-run means with std~2-7:
            //   baseline PIBT      393.0           ← canonical
            //   EPIBT              394.3   +0.3%   ← currently shipped
            //   HOLO               391.7   -0.3%
            //   lacam_true         394.0
            // All four within 1-σ of each other. The action-time solver
            // doesn't matter on orz at this scale — the local benchmark
            // is saturated near 394 regardless. Also tried lowering
            // is_large_map threshold so orz gets a real BFS heuristic
            // table: -8.5% (HT eats time budget). Iron 1000 ticks:
            // baseline 356, HOLO 356, lacam_true 351 — same saturation.
            // The contest scores (orz 0.226, iron 0.263) reflect something
            // my local instance doesn't capture; nothing locally measured
            // shifts the needle. Dispatch unchanged.
            // Session 23: tried LaCAM* on EVERY map as architectural pivot.
            // Results vs current per-map baselines:
            //   iron      452, 442, 479  mean 458  flat (s22 was 458)
            //   orz       304, 224, 387  mean 305  -22%  wild variance
            //   room      284, 324, 303  mean 304  -2%
            //   warehouse 2964, 3220, 3199 mean 3128 -3.6%
            // The algorithm doesn't beat PIBT-based pipelines on the maps
            // where we already have map-specific tuning. Reverted to random
            // only. The path to 7+ is NOT swapping the planner whole-sale.
            // Sessions 26-27: WHCA* prototype tested on room across multiple
            // configurations:
            //   v1 (location only):                   89   -71%
            //   v1 + orientation-aware:              172   -45%
            //   v2 (no padding + greedy fallback):   111   -64%
            //   v2 (padding + greedy fallback):       87   -72%
            //   v2 (padding, no fallback) 6 runs:    181   -42%
            // WHCA* with priority + A* consistently underperforms PIBT
            // by 40-70% on room. Literature confirms: PIBT (2018) and
            // LaCAM (2022) supersede WHCA* (2005) because they explore
            // Pareto-frontier joint moves via collision recursion that
            // greedy per-agent A* can't match. Disabled. Module kept
            // for reference; not the right architecture for this problem.
            WHCA_ENABLED = false;
            if (WHCA_ENABLED) {
                LACAM_TRUE_ENABLED = false;
                HOLO_ENABLED = false;
                EPIBT_ENABLED = false;
                LACAM_ENABLED = false;
                LACAM_FULL_ENABLED = false;
                whca::initialize(env);
            }
            LACAM_TRUE_ENABLED = (mn.find("random") != std::string::npos) && !WHCA_ENABLED;
            // Session 28: env var LT_FORCE_MAP=substring forces LaCAM* on
            // when env->map_name contains that substring (for sweeps).
            if (const char* fm = std::getenv("LT_FORCE_MAP")) {
                if (mn.find(fm) != std::string::npos && !WHCA_ENABLED) {
                    LACAM_TRUE_ENABLED = true;
                }
            }
            // Session 28: env var LT_BUDGET_MS overrides budget.
            if (const char* bs = std::getenv("LT_BUDGET_MS")) {
                int v = std::atoi(bs);
                if (v > 0) LACAM_TRUE_BUDGET_MS = v;
            }
            if (LACAM_TRUE_ENABLED) {
                HOLO_ENABLED = false;
                EPIBT_ENABLED = false;
                LACAM_ENABLED = false;
                LACAM_FULL_ENABLED = false;
                lacam_true::initialize(env);
            } else if (HOLO_ENABLED) {
                EPIBT_ENABLED = false;
                LACAM_ENABLED = false;
                holo_initialize(env);
            } else if (LACAM_ENABLED) {
                EPIBT_ENABLED = false;
                lacam_initialize(env);
            } else if (EPIBT_ENABLED) {
                epibt_initialize(env);
            }

            // Session 7: warehouse phantom-waypoint routing.
            // Implemented and benchmarked on fulfill-2500 / 2000 ticks:
            //   baseline           2952, 2971       (mean 2962)
            //   routes (aggressive) 2680             (-9.5%)
            //   routes (conservative MIN_SPAN=50)   2824 (-4.7%)
            //   routes (conflict-only gate)         2927, 2953, 2953 (~2944, -0.6%)
            // The most-restrictive gate (only inject when agent's current
            // cell has direction opposite to needed travel) lands at
            // noise-parity. The strategy doesn't add value because the
            // A* heuristic to the phantom waypoint still picks shortest
            // path — agents reach the waypoint cell but may take a route
            // that doesn't ride the intended directional corridor.
            // Module stays compiled and dispatch left OFF; future sessions
            // can iterate (e.g., bias the heuristic instead of injecting
            // goals, or condition on per-agent stuck-detection).
            ROUTES_ENABLED = false;
            // Session 9 retest with direction-aware A* active: phantoms ON +
            // pen=32 → 3187 vs pen=32 alone 3236. Phantoms slightly hurt;
            // the new search already routes through corridors organically,
            // so the destination-hijack just adds an unnecessary detour.
            if (ROUTES_ENABLED) {
                lanes::load_for_map(env);
                routes::build_corridor_index(env);
                routes::reset_state(env->num_of_agents);
                if (!routes::active()) {
                    // No direction data found — disable so plan() stays
                    // a no-op rather than scanning every tick.
                    ROUTES_ENABLED = false;
                }
            }

            // Session 8: direction-aware A* heuristic.
            // Always load lanes (idempotent, no-op for maps without data).
            // search.cpp's astar() reads lanes::preferred_dir(next) when
            // dirs_available() and adds a wrong-way penalty to op_flow.
            // The penalty rides on the same priority lever as the existing
            // traffic-flow term, so corridor preference propagates back
            // through the guide-path search itself — fixing session 7's
            // root cause (phantom waypoint only changed the destination,
            // not the route to it).
            lanes::load_for_map(env);

            // Session 14: ALT landmark heuristic for is_large_map maps.
            // Tightens get_h() from raw manhattan to max(manhattan, landmark_h),
            // which propagates into the scheduler's task_cost_exact ranking
            // and unblocks scheduler-side improvements on orz/iron that
            // session 13b proved couldn't work with manhattan-only signal.
            // L=20 landmarks; init cost ~hundreds of ms, memory L * V * 2B.
            // Restricted to orz/scene to keep memory in check; warehouse
            // already gains via session 8 and doesn't need the scheduler
            // signal to be tighter.
            // Session 15: bump L=20→40 on orz/scene. Warehouse tested at L=40
            // with the get_h bypass: 3 runs mean 3180 vs session 8 baseline
            // 3236 → -1.7% (likely noise but trending negative). Skipped.
            if (mn.find("orz") != std::string::npos) {
                landmarks::init(env, 40);
            } else if (mn.find("scene") != std::string::npos) {
                // Session 31: L=80 on iron. Tested L=40 (mean 458),
                // L=80 (479, 492, 470 mean 480 +5%), L=160 (415, 472,
                // 467 mean 451, worse — too much init time + memory).
                landmarks::init(env, 80);
            }
            // Session 69: tried extending landmarks to untouched maps
            // (city L=40, maze L=20, random L=20) + g_pibt_tight_fallback.
            // city regressed -1.5%, maze/random within noise. tightening
            // hurts city like it hurt orz/room in s16/20/21 — corridors
            // steer agents into dead-ends. reverted both load + enable.
            //
            // Session 78: try landmarks on room. now that s77 flipped room
            // to spatial scheduler, landmarks feed get_gp_h's fallback
            // path. tighter h might help PIBT find better moves in
            // room's narrow corridors. enabled via SCHED_ROOM_LANDMARKS=1
            // for ablation before flipping default.
            else if (mn.find("room") != std::string::npos) {
                if (const char* s = std::getenv("SCHED_ROOM_LANDMARKS")) {
                    if (std::atoi(s) > 0) {
                        landmarks::init(env, 20);
                        // also enable tight_fallback so landmarks are used
                        g_pibt_tight_fallback = true;
                    }
                }
            }

            // Session 18: hierarchical regions for orz / iron.
            // region_side picks granularity. For iron (1912x1800) at side=128
            // we get ~15x14 = 210 regions, ~88KB region_dists matrix.
            // For orz (656x1491) at side=64 we get ~11x24 = 264 regions.
            // Session 18 dispatch:
            //   iron (side=128, 197/225 regions placed): +5.3% (380, 370, 368 mean 372.7 vs ~354 baseline)
            //   orz  (side=64,  92/264 placed):          noise (392, 396, 396 mean 395 vs 393 baseline)
            //   orz at side=32 (272/987 placed):         392, 367, 397 mean 385 — slightly down, wider variance
            // Iron is the win; orz left at side=64 as a no-op pass-through
            // (loaded but adds no measurable lift).
            if (mn.find("orz") != std::string::npos) {
                regions::init(env, 64);
            } else if (mn.find("scene") != std::string::npos) {
                regions::init(env, 128);
                // Session 20: enable PIBT manhattan fallback tightening on
                // iron only. Tested with 6 runs: 447,432,439,435,460,472
                // mean 447 vs session 18 mean 372.7 → +20% additive lift.
                // Orz regresses badly (-34%) with this; warehouse noise.
                g_pibt_tight_fallback = true;
                // Session 22: also try auto-sidestep on iron.
                g_pibt_autosidestep = true;
            }
            // Session 19: tried regions for room (side=16) — -5% noise band.
            // Session 19b: try warehouse regions (140x500, side=64) → 5x8=40
            // regions. Warehouse uses lazy HT (exact) so regions::h ≤ HT
            // mathematically, but if HT isn't fully expanded yet, regions
            // provides a non-zero lower bound where HT would block on BFS.
            else if (mn.find("warehouse") != std::string::npos) {
                regions::init(env, 64);
                // Session 31: try session 20 tightening on warehouse with
                // regions loaded. Warehouse is non-large so tightening
                // fires in the non-large-map branch of get_gp_h.
                g_pibt_tight_fallback = true;
            }
            // Session 69: enable tight_fallback only where it doesn't
            // regress. tested on city/maze/random:
            //   city (Boston, 6 samples): 689 → 679, -1.5% regression
            //     (same pattern as orz/room in s16/20/21 — tight
            //      heuristic steers agents into corridor dead-ends)
            //   maze (6 samples): 145 → 143, -1.4% within noise
            //   random (6 samples): 1108 → 1113, +0.4% within noise
            // None is a clear win. Disabled on all three.
            // Landmarks loaded but unused — keep loaded for diagnostic
            // value (LNS2_DUMP_CONFIG etc) and future research.

            // Session 66: set per-map default BEFORE initialize so the
            // env-var-read in initialize() uses the per-map fallback.
            // (env var LNS2_TICK_SKIP still takes precedence over both.)
            //
            // Session 55-58: tick-skip=5 makes LNS2 statistically equal
            // to off on iron (mean 961 across 15 samples) but REGRESSES
            // 4-10% on warehouse/room/orz. Per-map dispatch: skip=5 on
            // iron only, skip=1 elsewhere if forced on.
            if (mn.find("scene") != std::string::npos) {
                lns2::set_tick_skip(5);
            } else {
                lns2::set_tick_skip(1);
            }
            // Session 33: LNS2 init (always — module is no-op when
            // LNS2_ENABLED is false, but init reads env vars).
            lns2::initialize(env);
            // Session 68 verification: LNS2 has been default-OFF for all
            // maps since session 37 (when the iron auto-enable was
            // removed in favour of LNS2_FORCE_ON gate). 34 sessions of
            // experimentation confirmed no LNS2 config helps measurably
            // (best on iron: -1.5% median in paired tests, s63 ON 927 vs
            // OFF 941). Code stays in-tree as an opt-in research module.
            // Contest path: LNS2 OFF everywhere by default. Per-map
            // tick_skip dispatch above only matters if LNS2_FORCE_ON
            // is set explicitly.
            if (const char* s = std::getenv("LNS2_FORCE_ON")) {
                if (std::atoi(s) > 0) LNS2_ENABLED = true;
            }
            if (const char* s = std::getenv("LNS2_BUDGET_MS")) {
                int v = std::atoi(s);
                if (v > 0) LNS2_BUDGET_MS = v;
            }
            if (const char* s = std::getenv("LNS2_FORCE_OFF")) {
                if (std::atoi(s) > 0) LNS2_ENABLED = false;
            }
            return;
    };

    /**
     * @brief Default planner plan function
     * 
     * @param time_limit time limit for planning in milliseconds
     * @param actions vector of actions to be populated by the planner
     * @param env shared environment object
     * @param num_steps number of steps to plan
     * 
     * The plan function is the main function of the default planner. 
     * It computes the actions for the agents based on the current state of the environment.
     * The function first checks assignments/goal location changes and perform the necessary updates.
     * It then computes and optimises traffic flow optimised guide paths for the agents.
     * Finally, it computes the actions for the agents using PIBT that follows the guide path heuristics and returns the actions.
     * Note that the default planner ignores the turning action costs, and post-processes turning actions as additional delays on top of original plan.
     */
    void plan(int time_limit, std::vector<std::vector<Action>> & actions,
                         SharedEnvironment* env, int num_steps){
        actions.clear();
        //cout<<"num of steps to plan "<<num_steps<<endl;
        if (env == nullptr || env->num_of_agents <= 0){
            return;
        }

        actions.resize(env->num_of_agents);
        if (num_steps <= 0){
            return;
        }

        // Delay inference must read REALIZED states, before the internal
        // rollout starts mutating env->start_states.
        stuck::observe(env);

        // Reset True-LaCAM*'s episode-mode cache: this is a new outer
        // planning episode, so any cached multi-step plan from the
        // previous one is stale.
        if (LACAM_TRUE_ENABLED) {
            lacam_true::reset_episode_cache();
        }

        const auto episode_start = std::chrono::steady_clock::now();
        const TimePoint episode_deadline = episode_start + std::chrono::milliseconds(std::max(0, time_limit));
        // Budget-split tuning. The PIBT reservation (kit defaults
        // PIBT_RUNTIME_PER_100_AGENTS=1, MIN_PIBT_TIME=100) is what's left for
        // the action solver; everything else funds frank_wolfe guide-path
        // replanning. A baseline causalPIBT pass costs single-digit ms, so the
        // flat 100ms floor likely over-reserves and starves the traffic-
        // assignment iteration. Cached env overrides let us sweep the split
        // without a recompile per value (read once — no per-tick syscall).
        static const int min_pibt_time = [](){
            if (const char* s = std::getenv("MIN_PIBT_TIME")) return std::max(0, std::atoi(s));
            return MIN_PIBT_TIME; }();
        static const int pibt_per_100 = [](){
            if (const char* s = std::getenv("PIBT_PER100")) return std::max(0, std::atoi(s));
            return PIBT_RUNTIME_PER_100_AGENTS; }();
        int pibt_time = pibt_per_100 * env->num_of_agents/100;
        if (pibt_time <= 0){
            pibt_time = 1;
        }
        // On low-congestion giant maps (iron scene), raise the PIBT
        // reservation so the harmful Frank-Wolfe phase is capped near 10% of
        // the tick budget (sweep sweet spot ~80ms @1000ms ticks). An explicit
        // MIN_PIBT_TIME env override still wins, so sweeps are unaffected.
        static const bool min_pibt_env_set = (std::getenv("MIN_PIBT_TIME") != nullptr);
        int eff_min_pibt = min_pibt_time;
        if (LOW_CONGESTION_MAP && !min_pibt_env_set) {
            eff_min_pibt = std::max(min_pibt_time, time_limit * 9 / 10);
        }
        const int flow_budget_ms = std::max(0, time_limit - std::max(eff_min_pibt, pibt_time * num_steps) - TRAFFIC_FLOW_ASSIGNMENT_END_TIME_TOLERANCE);
        TimePoint flow_end_time = episode_start + std::chrono::milliseconds(flow_budget_ms);

        std::vector<double> local_priority = p;

        const std::vector<State> original_states = env->start_states;
        const int original_timestep = env->curr_timestep;
        const std::vector<DCR> original_decided = decided;

        // Fresh execution tracking for each multi-step planning episode:
        // no ongoing orientation-compensation actions are carried across episodes.
        decided.assign(env->num_of_agents, DCR({-1, DONE::DONE}));

        // --- One-time setup for this planning episode ---
        initialize_dummy_goals_if_needed(env);

        // Session 7: warehouse phantom-waypoint injection. Must run
        // BEFORE setup_multistep_episode_state, because the latter snapshots
        // trajLNS.tasks from env->goal_locations.front() — and we want the
        // phantom waypoint to be the visible front task.
        if (ROUTES_ENABLED) {
            routes::inject_phantoms(env);
        }

        // Env-gated phase profiler (PROF_TIMING=1). Prints one line per
        // plan() episode: setup / guide-path(frank-wolfe) / pibt-loop ms.
        static const bool g_prof = [](){
            if (const char* s = std::getenv("PROF_TIMING")) return std::atoi(s) != 0;
            return false; }();
        const auto t_phase0 = std::chrono::steady_clock::now();

        setup_multistep_episode_state(env, flow_end_time, local_priority);
        stuck::pin(env, 0);   // after setup: pin inferred-frozen agents in place
        const auto t_phase1 = std::chrono::steady_clock::now();
        update_guide_paths_once_for_multistep(env, flow_end_time);
        const auto t_phase2 = std::chrono::steady_clock::now();

        // Inherit each agent's operation from the previous planning episode
        // (shift-left-by-one, append W). Only relevant for EPIBT.
        if (EPIBT_ENABLED) {
            epibt_inherit_operations();
        }

        const auto after_setup = std::chrono::steady_clock::now();
        const auto setup_elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(after_setup - episode_start).count();
        // commit only cross-episode priority update (internal rollout keeps using local_priority only)
        p = local_priority;

        // Full LaCAM episode mode: one big search at episode entry, then
        // replay the joint plan across inner ticks. Bypasses the per-tick
        // search/refresh machinery.
        std::vector<std::vector<int>> lacam_full_plan;
        bool lacam_full_active = false;
        std::vector<int> agent_plan_depth;  // per-agent: depth reached in plan
        if (LACAM_FULL_ENABLED) {
            const auto now = std::chrono::steady_clock::now();
            int remaining_ms = std::max(1,
                (int)std::chrono::duration_cast<std::chrono::milliseconds>(
                    episode_deadline - now).count());
            int search_budget = std::max(1, remaining_ms - 50);
            lacam_full_active = lacam_episode_search(
                env, prev_states, next_states, prev_decision, decision,
                occupied, trajLNS, local_priority,
                num_steps,
                LACAM_FULL_MAX_NODES,
                search_budget,
                lacam_full_plan);
            if (lacam_full_active) {
                agent_plan_depth.assign(env->num_of_agents, 0);
            }
        }

        for (int step = 0; step < num_steps; step++){
            if (std::chrono::steady_clock::now() >= episode_deadline){
                break;
            }
            std::vector<Action> one_step_actions;

            if (lacam_full_active && lacam_full_plan.size() >= 2) {
                // REPLAY mode: each agent's target is the next plan step
                // relative to where they've physically reached. Per-agent
                // depth advances only after the agent's actual location
                // matches the planned cell — rotations don't advance it.
                const int n_agents = env->num_of_agents;
                one_step_actions.assign(n_agents, Action::W);
                const int max_d = (int)lacam_full_plan.size() - 1;
                for (int i = 0; i < n_agents; ++i) {
                    int d_next = std::min(agent_plan_depth[i] + 1, max_d);
                    int target = lacam_full_plan[d_next][i];
                    int cur_loc = env->start_states[i].location;
                    // Defensive: if the agent has drifted off the plan
                    // (e.g., rotation produced an unexpected location),
                    // emit a wait rather than gambling on a non-adjacent
                    // target.
                    if (cur_loc != lacam_full_plan[agent_plan_depth[i]][i]) {
                        one_step_actions[i] = Action::W;
                    } else {
                        one_step_actions[i] = getAction(env->start_states[i], target, env);
                    }
                }
            } else {
                if (step > 0){
                    refresh_multistep_step_state(env, local_priority);
                    stuck::pin(env, step);   // refresh cleared the pre-commits
                }
                if (WHCA_ENABLED) {
                    run_multistep_whca_once(env, local_priority, one_step_actions);
                } else if (LACAM_TRUE_ENABLED) {
                    run_multistep_lacam_true_once(env, local_priority, one_step_actions);
                } else if (HOLO_ENABLED) {
                    run_multistep_holo_once(env, local_priority, one_step_actions);
                } else if (LACAM_ENABLED) {
                    run_multistep_lacam_once(env, local_priority, one_step_actions);
                } else if (EPIBT_ENABLED) {
                    run_multistep_epibt_once(env, local_priority, one_step_actions);
                } else {
                    run_multistep_pibt_once(env, local_priority, one_step_actions);
                }
            }
            append_actions_and_rollout_states(env, actions, one_step_actions);

            // After rollout: advance per-agent plan depth where the agent
            // physically reached its target cell.
            if (lacam_full_active && lacam_full_plan.size() >= 2) {
                const int max_d = (int)lacam_full_plan.size() - 1;
                for (int i = 0; i < env->num_of_agents; ++i) {
                    int d_next = std::min(agent_plan_depth[i] + 1, max_d);
                    if (env->start_states[i].location == lacam_full_plan[d_next][i]) {
                        agent_plan_depth[i] = d_next;
                    }
                }
            }
        }

        if (g_prof) {
            const auto t_phase3 = std::chrono::steady_clock::now();
            auto ms = [](auto a, auto b){ return std::chrono::duration_cast<std::chrono::microseconds>(b - a).count() / 1000.0; };
            std::fprintf(stderr,
                "[prof] t=%d setup=%.1f guide=%.1f pibtloop=%.1f total=%.1f steps=%d agents=%d\n",
                original_timestep, ms(t_phase0, t_phase1), ms(t_phase1, t_phase2),
                ms(t_phase2, t_phase3), ms(t_phase0, t_phase3), num_steps, env->num_of_agents);
        }

        // restore env state after internal rollout simulation
        env->start_states = original_states;
        env->curr_timestep = original_timestep;
        decided = original_decided;

        stuck::record(env, actions);   // remember who was told to advance
    }

    // --- Flow-guidance hooks for external planners (WLNS) ---
    // Replays exactly the episode-entry guidance phase of plan() — dummy
    // goals, task/guide-path bookkeeping, guide-path rebuilds, and one
    // bounded Frank-Wolfe flow update — without the PIBT rollout. Lets a
    // planner that bypasses DefaultPlanner::plan() ride the same flow
    // field the default pipeline is tuned on.
    void update_flow_guidance(int time_limit, SharedEnvironment* env)
    {
        if (env == nullptr || env->num_of_agents <= 0)
            return;
        const auto start = std::chrono::steady_clock::now();
        TimePoint flow_end_time = start + std::chrono::milliseconds(std::max(0, time_limit));
        std::vector<double> local_priority = p;

        // Mirror plan()'s pre-setup reset: setup_multistep_episode_state
        // reads/writes `decided`, which is PIBT execution state an external
        // planner never advances.
        decided.assign(env->num_of_agents, DCR({-1, DONE::DONE}));

        initialize_dummy_goals_if_needed(env);
        setup_multistep_episode_state(env, flow_end_time, local_priority);
        update_guide_paths_once_for_multistep(env, flow_end_time);

        p = local_priority;
    }

    // Guide-path heuristic: distance-to-trajectory + remaining distance
    // along the flow-optimised trajectory (0 only at the trajectory's
    // goal end). get_gp_h keys on trajLNS.tasks[agent], so guard against
    // a goal the trajectory wasn't built for (e.g. dummy-goal agents or
    // a goal change between flow update and query) and fall back to the
    // static map heuristic.
    int flow_guide_h(int agent, int loc, int goal)
    {
        if (agent >= 0 && agent < (int)trajLNS.tasks.size()
            && trajLNS.tasks[agent] == goal)
            return get_gp_h(trajLNS, agent, loc);
        return get_h(trajLNS.env, loc, goal);
    }

    // Directed-edge penalty from the Frank-Wolfe flow field, mirroring the
    // guide-path search's edge scoring (search.cpp): contraflow term
    // (own flow + 1) * opposing flow on the target cell, plus a vertex
    // crowding term. Zero on uncontested edges.
    int flow_edge_penalty(int from, int to, int dir)
    {
        if (from < 0 || to < 0
            || (size_t)from >= trajLNS.flow.size()
            || (size_t)to >= trajLNS.flow.size()
            || dir < 0 || dir > 3)
            return 0;
        const int contra = (trajLNS.flow[from].d[dir] + 1)
                         * trajLNS.flow[to].d[(dir + 2) % 4];
        int vertex = 0;
        for (int j = 0; j < 4; ++j)
            vertex += trajLNS.flow[to].d[j];
        return contra + std::max(0, (vertex - 1) / 2);
    }
}
