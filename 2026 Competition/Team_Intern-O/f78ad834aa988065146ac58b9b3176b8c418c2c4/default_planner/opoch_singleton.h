/*
 * opoch_singleton.h
 *
 * Cross-component singleton holding the OpochPlannerCtx* so the
 * default_planner code (PIBT, scheduler) can consult the receipt-derived
 * pipeline lookup without having to thread the ctx through every
 * function signature.
 *
 * per docs/lorr/05_audit_register.md item A9 (receipt-aware MAPFPlanner;
 * audit verdict 2026-04-27 — "the receipt exists, but the planner barely
 * consumes it") and docs/lorr/07_evaluation_environment_and_scoring.md §6
 * (Combined track allows default_planner modification — bias is the
 * next leaderboard lever).
 *
 * Contract (split across two agents in this audit cycle):
 *
 *   - Agent A (Bias Wiring) populates the singleton from inside
 *     src/TaskScheduler::initialize() once the OpochPlannerCtx has been
 *     constructed via opoch_planner_init_from_problem().
 *   - Agent A9 (this commit, planner-A9) consumes it from inside
 *     default_planner/pibt.cpp::causalPIBT() to bias each robot's
 *     neighbor preference toward its assigned pipeline pickup cell.
 *
 * If Agent A has not yet landed when this header is built, this file
 * provides a minimal stub whose get_global_ctx() returns NULL — PIBT
 * then falls back to the unmodified heuristic and the C++ link
 * succeeds. Once Agent A lands, the .cpp can be replaced (or the stub
 * can simply be left in place if Agent A's wiring re-uses the same
 * symbol — both implementations satisfy the same ABI).
 *
 * The header is intentionally header-only on the type (forward declare
 * the opaque OpochPlannerCtx) so consumers do not have to include the
 * full opoch_planner.h transitively.
 */

#ifndef OPOCH_SINGLETON_H
#define OPOCH_SINGLETON_H

// Opaque forward declaration. The full type lives in
// crates/lorr-adapter/include/opoch_planner.h; consumers that need to
// call FFI methods on the ctx must include that header explicitly.
typedef struct OpochPlannerCtx OpochPlannerCtx;

namespace opoch_singleton {

/**
 * Install the planner ctx for the duration of the run. Pass NULL to
 * clear (used by teardown). Thread-safety: Agent A's wiring is expected
 * to set this exactly once during TaskScheduler::initialize() before
 * any planner thread starts; subsequent reads are race-free.
 */
void set_global_ctx(OpochPlannerCtx* ctx);

/**
 * Look up the currently installed ctx, or NULL if none has been set
 * (in which case PIBT falls back to its unmodified behaviour).
 */
OpochPlannerCtx* get_global_ctx();

} // namespace opoch_singleton

#endif /* OPOCH_SINGLETON_H */
