/*
 * opoch_singleton.cpp
 *
 * Minimal stub implementation of the cross-component planner-ctx
 * singleton. Returns NULL until Agent A's bias-wiring commit lands and
 * supplies a real ctx via set_global_ctx() inside
 * src/TaskScheduler::initialize().
 *
 * per docs/lorr/05_audit_register.md item A9 (receipt-aware
 * MAPFPlanner). This stub is committed by the planner-A9 agent so the
 * C++ link succeeds even if Agent A has not yet landed (the brief
 * explicitly authorises this fallback). When Agent A's commit arrives
 * with its own opoch_singleton.cpp, the symbols here will be silently
 * superseded — both implementations satisfy the same ABI.
 *
 * Storage: a single function-local static pointer. No locking — the
 * contract is "set exactly once during init, read freely afterwards"
 * (see opoch_singleton.h docstring).
 */

#include "opoch_singleton.h"

namespace opoch_singleton {

namespace {
// Function-local static so the storage is zero-initialised on first
// access (no static initialisation order fiasco against
// TaskScheduler::initialize()). The slot is NULL by default — PIBT
// then short-circuits its receipt-bias path.
OpochPlannerCtx*& slot() {
    static OpochPlannerCtx* ctx_ptr = nullptr;
    return ctx_ptr;
}
} // namespace

void set_global_ctx(OpochPlannerCtx* ctx) {
    slot() = ctx;
}

OpochPlannerCtx* get_global_ctx() {
    return slot();
}

} // namespace opoch_singleton
