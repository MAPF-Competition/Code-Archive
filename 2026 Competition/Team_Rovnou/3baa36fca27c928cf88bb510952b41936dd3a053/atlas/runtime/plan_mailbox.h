#pragma once
// atlas::PlanMailbox -- the single-slot immutable generation handoff between the
// slow planning domain and the fast execution domain (A4_A5_CORRECTNESS_RECOVERY
// 4.3 "Immutable handoff types"; EXECUTOR.md 4 "Shared planner/executor handoff").
//
// WHY a mailbox and not a shared vector. Defect D1 was a stale planner overwriting
// live shared state; defect D3 was two owners of execution state. The mailbox
// closes the handoff-side of both: the planner NEVER writes execution state, it
// only drops an immutable, fully-constructed PlanGeneration into a single slot; the
// executor picks it up on its own thread and decides -- alone -- whether to adopt
// it. Because the handle is `shared_ptr<const PlanGeneration>`, a generation is
// frozen at publication: a stale generation the executor rejects cannot mutate the
// live staged state, because there is nothing mutable to reach through the handle.
//
// Single slot, latest-wins. The planner publishes at the slow planning cadence and
// the executor reads at the fast tick cadence, so at most one unread generation is
// meaningful; an older unread handle is simply superseded (it was never adopted, so
// no visit is lost -- the executor's conservation ledger only accounts adopted
// visits). Publication is a short non-hot-path critical section (recovery 4.1: "an
// atomic immutable handle or a short non-hot-path mutex"). This slot is read once
// per PLANNING WINDOW, at adoption, not on the per-tick GO/STOP path.
//
// THE INVARIANT ABOVE WAS TRUE OF THIS SLOT AND FALSE OF THE PROGRAM. "The planner
// NEVER writes execution state" is what this type exists to guarantee, and B3 found
// the planner writing execution state anyway -- straight past the mailbox, through
// ExecutionRuntime::set_assignment_generation, into a live vector the executor was
// reading inside its fleet loop. The fix was not a new mechanism: it was to route the
// remaining planner->executor channel (the COMMAND INPUTS: the accepted assignment
// generations, the M0 dispositions, the errand flags and the errand-leg reset request)
// through THIS SAME handoff. So the mechanism now lives in runtime/immutable_mailbox.h
// -- extracted unchanged, same mutex, same shared_ptr<const T>, same latest-wins -- and
// PlanMailbox is one instantiation of it, ExecutionRuntime's CommandInputs slot the
// other. One mechanism, two slots. A parallel atomics-based path beside a working
// mailbox is how the mixed-generation hazard gets reintroduced.
//
// Framework-FREE: C++ standard library + atlas headers only.
#include "core/plan_generation.h"
#include "runtime/immutable_mailbox.h"

namespace atlas {

using PlanMailbox = ImmutableMailbox<PlanGeneration>;

}  // namespace atlas
