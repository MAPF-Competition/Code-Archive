/*
 * opoch_planner.h
 *
 * C ABI exposed by the lorr-adapter cdylib.
 * Per docs/lorr/04_submission_pipeline_2026.md §4 (Rust ↔ C++ bridge)
 * and docs/lorr/05_audit_register.md A2.3-receipt-scheduler (the
 * minimum useful FFI slice: receipt-driven pipeline lookup).
 *
 * The modified src/TaskScheduler.cpp (Combined track) includes this
 * header and links against liblorr_adapter.{so,dylib}. Signatures must
 * mirror crates/lorr-adapter/src/ffi.rs exactly.
 */

#ifndef OPOCH_PLANNER_H
#define OPOCH_PLANNER_H

#ifdef __cplusplus
extern "C" {
#endif

/* Opaque planner context owned by the Rust side. */
typedef struct OpochPlannerCtx OpochPlannerCtx;

/* Status codes returned across the FFI boundary. Stable. */
typedef enum {
    OPOCH_OK              = 0,
    OPOCH_NOT_IMPLEMENTED = 1,
    OPOCH_INVALID_INPUT   = 2,
    OPOCH_INTERNAL_ERROR  = 3
} OpochStatus;

/*
 * Initialise a planner context from a JSON snapshot of the problem
 * instance (the fulfill-example_*.json shape — mapFile/agentFile/etc.).
 * Returns NULL on any failure (malformed JSON, missing/unparseable map,
 * receipt build error). Caller MUST handle NULL by falling back to the
 * default scheduler.
 *
 * Caller must opoch_planner_free the returned non-null pointer.
 */
OpochPlannerCtx* opoch_planner_init(const char* shared_env_json);

/*
 * Initialise a planner context directly from a map file path. Useful for
 * call sites that already have an absolute map path (the start-kit
 * resolves it as base_folder + mapFile inside src/driver.cpp). Returns
 * NULL on any failure. Backward-compat: only attempts the warehouse
 * EmitterToService strategy. For non-warehouse maps prefer
 * opoch_planner_init_from_problem(map, agents, tasks).
 */
OpochPlannerCtx* opoch_planner_init_from_map(const char* map_file_path);

/*
 * Initialise a planner context from the full LoRR problem triple:
 * .map + .agents + .tasks paths. This is the audit A6 entry point that
 * generalizes the receipt to non-warehouse maps (city, game,
 * iron_harvest, maze, random, room): when the grid has no E/S markers,
 * the receipt is built from unique agent-start cells (sources) and the
 * top-K most-frequent first-errand cells across the task pool (sinks).
 *
 * agents_path / tasks_path may each be NULL — in that case behaves
 * identically to opoch_planner_init_from_map (warehouse-only path).
 *
 * Returns NULL on any failure (missing/unparseable files, no strategy
 * applies). Caller MUST handle NULL by falling back to the default
 * scheduler.
 *
 * Caller must opoch_planner_free the returned non-null pointer.
 */
OpochPlannerCtx* opoch_planner_init_from_problem(const char* map_path,
                                                 const char* agents_path,
                                                 const char* tasks_path);

/*
 * Look up the pipeline id for a robot at cell robot_loc. Returns a
 * pipeline id in [0, e_count) or -1 if no pipeline is suitable (or the
 * context is NULL). Cached per robot_id so the assignment is stable
 * across ticks.
 */
int opoch_planner_get_pipeline_for_robot(OpochPlannerCtx* ctx,
                                         int robot_id,
                                         int robot_loc);

/*
 * Return the head (emitter) cell of pipeline pipeline_id, or -1 if out
 * of range / context NULL.
 */
int opoch_planner_get_pipeline_pickup(const OpochPlannerCtx* ctx,
                                      int pipeline_id);

/*
 * Return the emitter count |E| decoded into the receipt, or 0 if the
 * context is NULL.
 */
int opoch_planner_get_e_count(const OpochPlannerCtx* ctx);

/*
 * Return the detected MapKind discriminant for ctx (per the audit
 * "Bias wiring" deliverable, 2026-04-27). Discriminant ordering matches
 * the Rust enum MapKind in crates/lorr-adapter/src/strategies/strategy.rs:
 *
 *   Warehouse   = 0
 *   IronHarvest = 1
 *   GameOrz     = 2
 *   Maze        = 3
 *   Room        = 4
 *   Random      = 5
 *   City        = 6
 *   Generic     = 7
 *
 * Returns -1 if ctx is NULL. The ordering is part of the FFI ABI —
 * appending a new MapKind variant must extend (not reshuffle) this list.
 */
int opoch_planner_get_map_kind(OpochPlannerCtx* ctx);

/*
 * Return the strategy's per-map scheduler bias weight (the value
 * Strategy::scheduler_bias_weight() returns). 1.0 is neutral; >1.0 means
 * "trust the receipt" (Warehouse 1.5, IronHarvest 2.0); <1.0 means
 * "let PIBT win" (Maze 0.5). Returns 1.0 if ctx is NULL or kind ==
 * Generic.
 */
float opoch_planner_get_strategy_bias(OpochPlannerCtx* ctx);

/*
 * Run a planning episode under time_limit_ms. STUB — full plan-level FFI
 * is later A2.3 work. The minimum useful slice today is the scheduler
 * bias above; this still returns OPOCH_NOT_IMPLEMENTED.
 */
OpochStatus opoch_planner_plan(OpochPlannerCtx* ctx,
                               int time_limit_ms,
                               int* out_actions_buf,
                               int* out_len);

/* Free a planner context. Safe to call with NULL. */
void opoch_planner_free(OpochPlannerCtx* ctx);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* OPOCH_PLANNER_H */
