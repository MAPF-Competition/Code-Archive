#pragma once
// ============================================================================
// src/dp_fork/rollout_ctx.h -- PER-ROLLOUT mutable context for the PIBT
// multi-step rollout (the prerequisite for parallel restart racing,
// LORR_RESTARTS_PAR).
//
// THE PROBLEM. The sequential restart racing (planner.cpp run_restart_racing)
// re-runs the FULL multi-step PIBT rollout up to kMaxRestarts times. Each
// rollout MUTATES process-wide shared state:
//   * the 8 file-static planner vectors (decision / prev_decision /
//     prev_states / next_states / occupied / decided / checked / ids), and
//   * env->start_states + env->curr_timestep (advanced every rollout step in
//     append_actions_and_rollout_states), and
//   * a per-rollout tie-break source `tb` (legacy rand() for ordinary
//     rollouts, deterministic splitmix64 for parallel restart workers; see
//     tiebreak_rng.h).
// Running K rollouts concurrently on that shared state is a data race. The fix
// is to lift every per-rollout-mutated datum into ONE struct passed by
// reference, so each thread owns its own RolloutCtx and writes only into it.
//
// WHAT STAYS SHARED (read-only, never copied into the ctx): env->map / cols /
// rows / goal_locations, and trajLNS heuristics / trajs / traj_dists /
// neighbors / tasks. trajLNS.tasks is set ONCE by setup_multistep_episode_state
// before the rollout loop and is constant within an episode (goal_locations is
// fixed), so causalPIBT / get_gp_h read it race-free across threads -- the
// per-rollout refresh no longer re-writes it (the write was a value no-op but a
// data race). Heuristics caches are drained (LORR_PRACE seal) so reads stay
// read-only. Memory: per-ctx is O(agents + cells) ints/bools -- tens of MB at
// 32 threads x 10k agents, well within budget.
//
// DETERMINISM (R5): parallel workers seed `tb` from seed_for(episode, restart)
// -- call order derived, never a thread id or wall clock -- so a restart's
// tie-break stream is independent of which worker executes it. Non-parallel
// rollouts intentionally keep the legacy rand() stream for production parity.
//
// This struct does NOT own env or trajLNS; it borrows the per-rollout scratch.
// The framework State / DefaultPlanner::DCR / Action types come from the same
// headers planner.cpp includes (SharedEnv.h pulls States.h; Types.h defines
// DCR/DONE), so this header is included AFTER those in planner.cpp.
// ============================================================================

#include <cstdint>
#include <memory>
#include <vector>

#include "SharedEnv.h"   // State, SharedEnvironment, Action
#include "Types.h"       // DefaultPlanner::DCR, DONE
#include "errand_lookthrough.h"
#include "tiebreak_rng.h"
#include "portal_route_guidance.h"

namespace DPFork {

// Per-rollout mutable planning context. One instance per concurrent rollout.
// All fields are sized to the env (num_of_agents agents, map.size() cells) and
// reset to the episode's t0 snapshot before each rollout (init_for_rollout).
struct RolloutCtx {
    // --- the 8 file-static planner vectors, now per-rollout ---
    std::vector<int> decision;        // cell -> agent that claimed it (-1 none)
    std::vector<int> prev_decision;   // cell -> agent occupying it at step start
    std::vector<State> prev_states;   // per-agent state at step start
    std::vector<State> next_states;   // per-agent state PIBT decided this step
    std::vector<bool> occupied;       // cell -> reserved this PIBT pass
    std::vector<DefaultPlanner::DCR> decided;  // per-agent committed cell + flag
    std::vector<bool> checked;        // per-agent moveCheck visited flag
    std::vector<int> ids;             // agent ids, sorted by priority each pass

    // --- env rollout state, advanced per step (was env->start_states /
    //     curr_timestep), so the shared env is never mutated by a rollout ---
    std::vector<State> start_states;  // current rollout positions (t0..tN)
    int curr_timestep = 0;            // current rollout timestep

    // --- tie-break source for causalPIBT ---
    // Default rollouts preserve the legacy rand() stream; parallel restart
    // workers switch to deterministic splitmix64 to avoid rand() data races.
    TiebreakSource tb;

    // ERRAND LOOK-THROUGH (errand_lookthrough.h, LORR_ERRAND_LOOKTHROUGH): the
    // per-rollout steering override. task_override[a] >= 0 means agent a reached
    // its front goal earlier in THIS rollout and should now steer toward its
    // next errand cell (the latched value). Per-ctx so racing rollouts stay
    // independent (each thread latches into its own vector); left EMPTY and
    // unread when the knob is OFF (planner passes nullptr to causalPIBT), so the
    // OFF path is byte-identical. resize() intentionally does NOT touch it --
    // init_ctx_from_globals sizes/resets it only when the knob is on.
    std::vector<int> task_override;

    // Immutable planning-boundary copy. The asynchronous Simulator may advance
    // task_pool while candidate workers are running, so workers must not read
    // live task progress when deciding whether to latch the next errand.
    std::vector<ErrandLookthrough::TaskChainSnapshot> task_chain_snapshot;

    // A0 fixed-work candidates must not observe asynchronous task completion
    // through live env->goal_locations while the Simulator advances. Empty on
    // the production path; otherwise one immutable boundary flag per agent.
    std::vector<unsigned char> goal_activity_snapshot;

    // ROOM PORTAL ROUTE FAMILY (inside LORR_ANNEAL_EXEC): immutable catalog
    // shared by all candidate workers, plus candidate-local route indices and
    // progress cursors. Empty/null is the exact incumbent guide path.
    std::shared_ptr<const PortalRoutes::Catalog> portal_catalog;
    std::vector<int> portal_selection;
    std::vector<int> portal_cursor;

    void clear_portal_guidance() {
        portal_catalog.reset();
        portal_selection.clear();
        portal_cursor.clear();
    }

    void set_portal_guidance(
            const std::shared_ptr<const PortalRoutes::Catalog>& catalog,
            const std::vector<int>& selection) {
        portal_catalog = catalog;
        portal_selection = selection;
        portal_cursor.resize(selection.size());
        for (std::size_t agent = 0; agent < selection.size(); ++agent) {
            portal_cursor[agent] = selection[agent] >= 0 ? 0 : -1;
        }
    }

    // Global errand counters describe the executor-bound/live rollout only.
    // Speculative restart/refine workers set this false before rolling so
    // parallel candidates neither race nor inflate executor-facing telemetry.
    bool record_errand_stats = true;

    // Allocate/size every field to the env. Cheap reuse: only resizes when the
    // sizes change (a worker ctx is reused across episodes).
    void resize(int num_agents, std::size_t num_cells) {
        if (static_cast<int>(prev_states.size()) != num_agents) {
            prev_states.assign(static_cast<std::size_t>(num_agents), State());
            next_states.assign(static_cast<std::size_t>(num_agents), State());
            decided.assign(static_cast<std::size_t>(num_agents),
                           DefaultPlanner::DCR(
                               {-1, DefaultPlanner::DONE::DONE}));
            checked.assign(static_cast<std::size_t>(num_agents), false);
            ids.assign(static_cast<std::size_t>(num_agents), 0);
        }
        if (decision.size() != num_cells) {
            decision.assign(num_cells, -1);
            prev_decision.assign(num_cells, -1);
            occupied.assign(num_cells, false);
        }
    }
};

}  // namespace DPFork
