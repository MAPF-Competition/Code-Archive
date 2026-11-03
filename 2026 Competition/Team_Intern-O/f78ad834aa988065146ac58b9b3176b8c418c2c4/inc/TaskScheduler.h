#pragma once
#include "Tasks.h"
#include "SharedEnv.h"

// Forward declaration of the OPOCH FFI opaque planner context.
// Defined in crates/lorr-adapter (cdylib), header
// crates/lorr-adapter/include/opoch_planner.h. Per Prepare_Your_Submission.md:
// public TaskScheduler API signatures (initialize / plan) are unchanged;
// the OPOCH context is held as a private member and is NULL when the
// receipt cannot be loaded for the current map (the scheduler then falls
// back to the default greedy assignment).
struct OpochPlannerCtx;


class TaskScheduler
{
    public:
        SharedEnvironment* env;

        TaskScheduler(SharedEnvironment* env): env(env){};
        TaskScheduler(){env = new SharedEnvironment();};
        virtual ~TaskScheduler();
        virtual void initialize(int preprocess_time_limit);
        virtual void plan(int time_limit, std::vector<int> & proposed_schedule);

    private:
        // OPOCH receipt-driven pipeline lookup context (audit
        // A2.3-receipt-scheduler). NULL until initialize() runs OR if the
        // receipt cannot be built for env->map_name (e.g. non-warehouse
        // map). When NULL, plan() falls back to default greedy.
        OpochPlannerCtx* opoch_ctx = nullptr;

        // Strategy classification + per-strategy scheduler bias weight
        // captured at initialize() once opoch_ctx is non-NULL (audit
        // verdict 2026-04-27 — "Bias wiring": the FFI now surfaces both
        // values via opoch_planner_get_map_kind / get_strategy_bias).
        // Discriminant ordering matches the C header: Warehouse=0,
        // IronHarvest=1, GameOrz=2, Maze=3, Room=4, Random=5, City=6,
        // Generic=7; -1 = no ctx loaded. opoch_bias defaults to 1.0
        // (neutral) so weighted-scoring math is sound even before the
        // receipt loads.
        int   opoch_map_kind = -1;
        float opoch_bias     = 1.0f;
};
