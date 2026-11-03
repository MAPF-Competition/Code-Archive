#pragma once
// atlas::ExecutionRuntime -- the SINGLE Atlas owner of execution-side state
// (A4_A5_CORRECTNESS_RECOVERY defect D3; recovery 4.2 "ExecutionRuntime", 4.3
// immutable handoff, 6.4 conservation, 7-R3). Framework-FREE: C++ standard library
// + atlas headers only.
//
// WHY this type exists. D3 was split queue ownership: the tested ControllerRuntime
// owned the residual queue in unit tests, but the production bridge built its own
// ExecutorCore and reconstructed queue state from the protected staged_actions, so
// the tested lifecycle proved nothing about production and an A5 change in the wrong
// owner could have no effect. R3 removes the execution state from ControllerRuntime
// entirely: ExecutionRuntime is the ONE owner the integration bridge delegates to.
// It runs only on the execution/main thread and is the SOLE WRITER of the residual
// staged queues and their cursors. The planner never reaches this state; it only
// drops an immutable PlanGeneration into a PlanMailbox, and this runtime -- alone --
// decides whether to adopt it.
//
// TRANSACTIONAL COMPOSITION (R3, recovery 4.2/7-R3). The planner plans a fresh
// suffix FROM the predicted post-residual state, so when the residual is UNCHANGED
// since planning, "old residual ++ fresh suffix" is the intended queue. A generation
// therefore carries an optional SOURCE RESIDUAL DIGEST (PlanGeneration source
// identity): the digest of the residual the planner assumed. adopt() computes the
// CURRENT residual digest and:
//   * identity holds  (source digest == current digest): stage old ++ fresh as ONE
//     transaction -- the fresh continuation is APPENDED, never rejected, and the
//     committed front is never trimmed (this REPLACES the old keep-old-and-reject
//     branch that capped queue depth at 1);
//   * identity fails  (source digest != current digest, or a public-plan/generation
//     mismatch): REJECT the whole generation with the queue UNCHANGED (no partial
//     stage) -- a true transaction;
//   * no identity claimed (five-arg / sentinel generation): fall back to the safe
//     extend/trim behaviour below.
//
// Ownership boundary (recovery 4.2). The residual StagedQueue vector here is Atlas's
// view; the protected staged_actions remain the physical source of truth, and the
// bridge keeps the two in sync (the integration owner wires that). Every residual
// transition this runtime produces is expressible as a valid protected
// validate_staged_actions_prefix triple: an adoption either EXTENDS the old queue
// (keep all of old ++ append the fresh tail) or TRIMS it (return a shorter prefix of
// old); it never trims-and-replaces in one step, because that is not a prefix of
// old ++ new_plan. A started (committed) action is never trimmed.
//
// FAIL-CLOSED reconcile (R3 finding 4/5). reconcile_executed detects a protected
// staged queue that is not a clean front-suffix of the residual this runtime last
// wrote. On such an anomaly the affected robot is marked DEGRADED and next_command
// emits STOP for it (a safe stall) instead of silently trusting the divergent
// protected queue.
//
// It reuses ExecutorCore for GO/STOP and does NOT duplicate the certificate: the
// certificate fixed point is ExecutorCore's contract, proven differentially there.
//
// Non-copyable and non-movable: it owns an ExecutorCore that holds the GridView
// (whose map pointer must outlive the runtime), plus a PlanMailbox mutex.
#include <cstdint>
#include <memory>
#include <vector>

#include "core/action.h"           // Act, StagedEntry, TickCommand, is_motion
#include "core/agent_size.h"       // AgentSize
#include "core/plan_generation.h"  // PlanGeneration, plan_digest, plan_public_digest
#include "core/robot_state.h"      // RobotState
#include "exec/executor_core.h"    // ExecutorCore
#include "exec/staged_queue.h"     // StagedQueue
#include "exec/temporal_order.h"   // TemporalOrder (P9: the TPG that makes depth buyable)
#include "geom/box_motion.h"       // GridView
#include "runtime/command_inputs.h"     // CommandInputs (the ONE command-plane snapshot)
#include "runtime/exec_status.h"        // ExecStatus (its MIRROR: executor -> planner)
#include "runtime/immutable_mailbox.h"  // ImmutableMailbox (the ONE handoff mechanism)
#include "runtime/plan_mailbox.h"       // PlanMailbox == ImmutableMailbox<PlanGeneration>

namespace atlas {

// The deterministic digest of a residual staged queue vector (recovery 7-R3 "source
// residual/cursor digest"). It fingerprints the per-robot MOTION sequence still
// resident in each queue -- which, because a consumed front is dropped from the
// queue, encodes the cursor position as well. A planner stamps this on a generation
// as the residual it assumed; adoption recomputes it over the live residual and
// composes iff they match. FNV-1a over (queue count, then per robot: motion count,
// each motion code +1, a separator), FORCED NONZERO so 0 stays the "no identity"
// sentinel that PlanGeneration::has_source_identity() keys off.
inline std::uint64_t residual_digest(const std::vector<StagedQueue>& queues) {
    std::uint64_t h = 1469598103934665603ull;  // FNV offset basis
    const std::uint64_t prime = 1099511628211ull;
    auto mix = [&](std::uint64_t v) {
        for (int b = 0; b < 8; ++b) {
            h ^= (v & 0xffu);
            h *= prime;
            v >>= 8;
        }
    };
    mix(static_cast<std::uint64_t>(queues.size()));
    for (const StagedQueue& q : queues) {
        int motions = 0;
        for (const StagedEntry& e : q.entries()) {
            if (e.is_motion()) ++motions;
        }
        mix(static_cast<std::uint64_t>(motions));
        for (const StagedEntry& e : q.entries()) {
            if (e.is_motion()) {
                mix(static_cast<std::uint64_t>(to_int(e.action())) + 1u);
            }
        }
        mix(0xFFu);  // per-robot separator: [[FW],[]] must not alias [[],[FW]]
    }
    return h == 0 ? 1u : h;  // reserve 0 as the "no residual identity" sentinel
}

// ============================ THE TWO STARVE LEDGERS ============================
//
// M0 books an empty queue whose planner "produced a motion" as STARVED and hands the bill to
// PUBLICATION. Starved is the largest loss class on three of six maps -- and it names no owner,
// for two independent reasons that must both be fixed before any mechanism is chosen.
//
// (1) THE ORIGIN IS AMBIGUOUS. `PlanDisposition` is decided ONCE PER PLANNING WINDOW and then read
//     on every execution tick of that window. So a robot that was staged and drained normally is
//     indistinguishable, at tick level, from one whose motions never reached a queue at all. At
//     least six different histories land in STARVED today.
//
// (2) A CAUSE IS NOT A RECOVERABLE AMOUNT. "The order cut this queue to zero" is a fact about the
//     PAST. It does not say the robot could have MOVED had we kept the motions -- if the blocker
//     never moves, retaining the suffix buys exactly nothing. Booking every CUT_TO_ZERO tick as
//     headroom for an order mechanism is the same error that produced an invalid gate for P1:
//     quoting a bucket's size as if it were an opportunity.
//
// So there are two ledgers, and BOTH must close against the starved count.

// WHAT EMPTIED THE QUEUE. History, not opportunity.
enum class StarveOrigin : std::uint8_t {
    kNone = 0,               // not empty: there is work in the queue
    kAtErrand = 1,           // standing on its errand cell; no motion was produced and none needed
    kNoPrefix = 2,           // the planner produced NOTHING for it. No supply, not starvation.
    kCutToZero = 3,          // THE ORDER refused every motion the planner produced for it
    kCutThenDrained = 4,     // the order left it k > 0; it ran them and ran out inside the window
    kStagedThenDrained = 5,  // nothing was cut: it ran everything it was given. THE HORIZON's.
    kNotAdoptedStale = 6,    // the generation that would have filled it was older than the last
    kNotAdoptedDigest = 7,   // ... or its digest did not verify
    kNotAdoptedResidual = 8, // ... or its source residual no longer matched
    kNotAdoptedDiverged = 9, // ... or THIS robot's compose diverged (per-robot reject)
    kStallReleased = 10,     // the stall-release dropped the queue
    kSuperseded = 11,        // an unstarted suffix was trimmed by a newer generation
    kReconcileDivergence = 12,  // the protected queue diverged; the robot is degraded
    kUnknown = 13,           // MUST be 0. The bucket that lets a ledger close while explaining
                             // nothing -- including a cause stamped in a generation that is no
                             // longer the one on the queue.
    kCount = 14,
};

inline const char* starve_origin_name(StarveOrigin c) {
    switch (c) {
        case StarveOrigin::kNone: return "none";
        case StarveOrigin::kAtErrand: return "at_errand";
        case StarveOrigin::kNoPrefix: return "no_prefix";
        case StarveOrigin::kCutToZero: return "cut_to_zero";
        case StarveOrigin::kCutThenDrained: return "cut_then_drained";
        case StarveOrigin::kStagedThenDrained: return "staged_then_drained";
        case StarveOrigin::kNotAdoptedStale: return "not_adopted_stale";
        case StarveOrigin::kNotAdoptedDigest: return "not_adopted_digest";
        case StarveOrigin::kNotAdoptedResidual: return "not_adopted_residual";
        case StarveOrigin::kNotAdoptedDiverged: return "not_adopted_diverged";
        case StarveOrigin::kStallReleased: return "stall_released";
        case StarveOrigin::kSuperseded: return "superseded";
        case StarveOrigin::kReconcileDivergence: return "reconcile_divergence";
        case StarveOrigin::kUnknown: return "unknown";
        default: return "?";
    }
}

// WOULD IT HAVE MOVED? The counterfactual, and the ONLY thing that is headroom.
//
// For a starved robot, put its RETAINED FRONT back -- the first motion the order refused -- and
// run it through the SAME two authorities the real tick runs every command through: the EXACT
// CERTIFICATE (ExecutorCore, the fleet fixed point) and the ORDER GATE (may_enter). The real
// decisions are not touched; the shadow result is read and discarded.
//
// Only kRetainedFrontWouldGo is recoverable. A robot whose retained front the certificate would
// refuse anyway, or whose turn has genuinely not come, gains NOTHING from retention -- and a
// mechanism aimed at it would be aimed at nothing.
enum class StarveOpportunity : std::uint8_t {
    kNone = 0,                   // not starved this tick
    kRetainedFrontWouldGo = 1,   // ** THE RECOVERABLE AMOUNT **
    kBlockedByOrder = 2,         // its turn had not come: retention changes nothing
    kBlockedByCertificate = 3,   // the move was not safe: retention changes nothing
    kNoLegalRetainedFront = 4,   // there was nothing to retain, or it is no longer legal
    kCount = 5,
};

inline const char* starve_opportunity_name(StarveOpportunity c) {
    switch (c) {
        case StarveOpportunity::kNone: return "none";
        case StarveOpportunity::kRetainedFrontWouldGo: return "would_go";
        case StarveOpportunity::kBlockedByOrder: return "blocked_by_order";
        case StarveOpportunity::kBlockedByCertificate: return "blocked_by_certificate";
        case StarveOpportunity::kNoLegalRetainedFront: return "no_legal_front";
        default: return "?";
    }
}

// Why an adoption attempt did (not) change the runtime. A rejection NEVER mutates
// the staged state; only Accepted does.
enum class AdoptStatus : int {
    Accepted = 0,          // a strictly-newer, digest-consistent generation was adopted
    AlreadyAdopted = 1,    // the SAME generation id -- a true no-op, nothing re-counted
    Stale = 2,             // an OLDER generation id -- rejected, staged state unchanged
    DigestMismatch = 3,    // the stored digest disagreed with the actions -- rejected
    NoPending = 4,         // nothing published in the mailbox yet
    ResidualMismatch = 5,  // R3: identity claimed, but the source residual digest did
                           // NOT match the current residual -- rejected, unchanged
};

inline const char* name(AdoptStatus s) {
    switch (s) {
        case AdoptStatus::Accepted: return "Accepted";
        case AdoptStatus::AlreadyAdopted: return "AlreadyAdopted";
        case AdoptStatus::Stale: return "Stale";
        case AdoptStatus::DigestMismatch: return "DigestMismatch";
        case AdoptStatus::NoPending: return "NoPending";
        case AdoptStatus::ResidualMismatch: return "ResidualMismatch";
    }
    return "?";
}

// The disposition of ONE adoption attempt. The three motion tallies are what THIS
// call did; the cumulative run ledger is ExecutionRuntime::conservation_ledger.
struct AdoptOutcome {
    AdoptStatus status;
    long long generation_id;  // the candidate id (or the last adopted id on no-op)
    int newly_staged;         // motions appended to a residual this call
    int superseded;           // unstarted-suffix motions trimmed this call
    int rejected;             // published motions rejected at adoption this call
    bool accepted() const { return status == AdoptStatus::Accepted; }
};

// The conservation ledger (recovery 6.4), as an immutable snapshot. It closes the
// two documented equations. All counts are spatial-VISIT (motion) counts:
//
//   published = rejected_at_adoption + staged + superseded_unstarted        (eq1)
//   staged    = completed + committed_front + retained_suffix               (eq2)
//
// where published() := rejected_at_adoption + newly_staged is the total of spatial
// visits the runtime dispositioned (each visit is either rejected at adoption or
// appended to a residual), and staged() := completed + in_queue is the recovery
// "staged" cohort (an appended visit that was not superseded before it started).
// committed_front + retained_suffix == in_queue, split by whether the front is a
// STARTED (committed) action or an unstarted queued one. Because published() is a
// derived total, eq1 holds exactly when eq2 does; the substantive, independently
// tracked invariant is eq2 -- no appended visit vanishes: it is completed, or
// superseded before starting, or still resident in a queue.
//
// INDEPENDENT PROOF (R3 finding 6). closes() alone is a self-derivation from
// rejected+newly_staged. ExecutionRuntime ALSO counts published visits INDEPENDENTLY
// from the generations actually offered (published_visits()), and the production
// path asserts published() == published_visits() -- an external witness that the
// self-derived ledger is not merely internally consistent.
struct ExecutionLedger {
    long long newly_staged = 0;          // motions appended over the run
    long long superseded_unstarted = 0;  // appended-then-trimmed-before-start
    long long completed = 0;             // appended-then-completed (cursor advanced)
    long long rejected_at_adoption = 0;  // published-but-rejected motions
    long long in_queue = 0;              // motions currently resident in all queues
    long long committed_front = 0;       // resident fronts that are STARTED actions
    long long retained_suffix = 0;       // resident unstarted queued motions

    // recovery "staged" cohort and "published" total (see the type comment).
    long long staged() const { return completed + committed_front + retained_suffix; }
    long long published() const { return rejected_at_adoption + newly_staged; }

    // in_queue is exactly the committed-front + retained-suffix split.
    bool split_consistent() const {
        return in_queue == committed_front + retained_suffix;
    }
    // eq2: every appended visit is completed, superseded, or still in a queue.
    bool staged_closes() const {
        return newly_staged == completed + superseded_unstarted + in_queue;
    }
    // eq1: published = rejected + staged + superseded.
    bool published_closes() const {
        return published() == rejected_at_adoption + staged() + superseded_unstarted;
    }
    bool closes() const {
        return split_consistent() && staged_closes() && published_closes();
    }
};

class ExecutionRuntime;

#ifdef ATLAS_COMMAND_SEAM
// ---------------------------------------------------------------------------------------------
// TEST-ONLY LINEARIZATION SEAM (B3/I2). COMPILED OUT OF EVERY PRODUCTION AND EVALUATION BUILD.
//
// WHY IT EXISTS. The reassignment barrier in next_command() walks the fleet reading the accepted
// assignment generation and turning a GO into a STOP on it. That load is a PUBLISHED COMMAND
// INPUT. It used to read a live member vector the PLANNER thread wrote through
// set_assignment_generation(), so nothing pinned it to one generation for the whole fleet, and
// ThreadSanitizer named exactly that load on the real lifelong binary. It now reads the
// CommandInputs snapshot the caller acquired at the top of the tick.
//
// THE SEAM DID NOT GO AWAY WITH THE DEFECT, AND MUST NOT. It is the instrument that proves the
// fix: the fixture lands a REAL planner publish (publish_command_inputs -- the same call
// framework_bridge_entry.cpp makes) strictly between robot k-1 and robot k of one tick, and the
// oracle then demands that the published command vector be a COMPLETE old generation or a
// COMPLETE new one. Before the fix that produced a hybrid; after it, a complete old generation.
// A green oracle that stopped ENTERING the interleaving would be worthless, so the seam still
// fires once per robot, from inside the loop, every tick.
//
// A second thread racing that loop would be a TIMING test instead: it would go green by luck of
// scheduling on the day it mattered, which is this repository's signature failure. So the
// interleaving is a fact of the program rather than a hope about the scheduler.
//
// WHY IT CANNOT CHANGE PRODUCTION BEHAVIOUR. `ATLAS_COMMAND_SEAM` is defined on exactly one
// compile line in the tree (atlas/Makefile, the command_linearization_test rule). Everywhere else
// the call site below does not exist in the emitted code -- not a null check, not a branch. The
// seam is a FREE function, never a member: the layout of ExecutionRuntime is identical with and
// without the macro, so a TU compiled without it and a TU compiled with it cannot disagree about
// this class.
namespace testing {

// Called once per robot, at the TOP of the barrier's fleet-loop iteration for `robot` -- i.e.
// AFTER robots [0, robot) have already read their generation and BEFORE `robot` reads its own.
// A publish performed here lands strictly between two robots of the same tick.
using CommandFleetSeam = void (*)(ExecutionRuntime& rt, int robot);

void set_command_fleet_seam(CommandFleetSeam fn);
void run_command_fleet_seam(ExecutionRuntime& rt, int robot);

}  // namespace testing
#endif  // ATLAS_COMMAND_SEAM

class ExecutionRuntime {
public:
    // `grid` is the fixed map; its map pointer must outlive the runtime (ExecutorCore
    // holds it). `agent_size` is the resolved geometry box side. `robot_count` sizes
    // all per-robot state. `certify_max_rounds` is passed through to ExecutorCore (0
    // == unbounded). Throws std::invalid_argument on a negative robot_count.
    ExecutionRuntime(GridView grid, AgentSize agent_size, int robot_count,
                     int certify_max_rounds = 0);

    ExecutionRuntime(const ExecutionRuntime&) = delete;
    ExecutionRuntime& operator=(const ExecutionRuntime&) = delete;
    ExecutionRuntime(ExecutionRuntime&&) = delete;
    ExecutionRuntime& operator=(ExecutionRuntime&&) = delete;

    // ---- generation handoff --------------------------------------------------

    // Drop an immutable generation into the mailbox (planner thread). A null handle
    // is ignored (a failed planning cycle never clears a good pending generation).
    void publish(std::shared_ptr<const PlanGeneration> generation);

    // ---- the command-plane snapshot (B3) -------------------------------------
    //
    // THE SECOND SLOT OF THE SAME MAILBOX. Everything the planner produces that MAIN reads on
    // the command path travels here, as ONE immutable value, and nowhere else. See
    // runtime/command_inputs.h for why it is one snapshot and not four atomics.

    // PLANNER THREAD, once per window, after the schedule+plan pair. A null handle is ignored,
    // so a failed planning cycle leaves the previous complete snapshot standing rather than
    // leaving the executor with nothing to read.
    void publish_command_inputs(std::shared_ptr<const CommandInputs> inputs);

    // MAIN THREAD, EXACTLY ONCE, AT THE TOP OF THE TICK. The caller must hold the returned
    // handle for the whole tick and pass it down; re-acquiring inside the fleet loop would
    // reintroduce precisely the hybrid generation this type exists to forbid. Never null: the
    // constructor seeds the slot with an all-zero snapshot, so the command path never has to
    // branch on "nothing published yet".
    std::shared_ptr<const CommandInputs> acquire_command_inputs() const;

    // ---- the executor->planner snapshot (B3 repair) --------------------------
    //
    // THE MIRROR OF THE ABOVE, AND IT IS NOT TELEMETRY. See runtime/exec_status.h. The planner
    // used to reach into this object and WALK residual_ (robot_residual_digest, counter_in_queue)
    // while MAIN was reassigning those very vectors in reconcile_executed -- a heap
    // use-after-free that ThreadSanitizer named on the real lifelong binary -- and to read the
    // conservation counters one at a time while MAIN incremented them, which is how a
    // cross-counter identity can fail with a NEGATIVE residue without a single motion being lost.
    //
    // MAIN THREAD, at a quiescent commit point (end of tick, end of adoption): build the whole
    // executor-visible state as one immutable value and hand it over. Cost is one pass over the
    // residual queues -- the same pass counter_in_queue was already doing, moved to the thread
    // that owns them.
    // `fleet_starved_share` is a MAIN-owned datum the ExecutionRuntime does not itself keep (the
    // FleetUtilization ledger lives in the bridge). It is passed IN, by value, from the thread that
    // owns it, so it lands in the snapshot at the same quiescent instant as everything else -- and
    // so the planner has somewhere to read it that is not MAIN's live counters. See
    // ExecStatus::fleet_starved_share for why this one is not simply deleted like the rest.
    void publish_exec_status(double fleet_starved_share);

    // ANY THREAD. The planner acquires ONE handle per window and reads everything from it. Never
    // null: the constructor seeds the slot.
    std::shared_ptr<const ExecStatus> acquire_exec_status() const;

    // Adopt the latest published generation, reconciling against `states` (execution
    // thread). NoPending when nothing has been published. `public_rows` is the
    // per-robot motion-row content of the framework Plan the caller ACTUALLY
    // received (owner 2nd review finding 4): when the generation carries a
    // public-plan claim, adoption verifies the claim against these observed rows --
    // the external identity check binding generation to Plan. A claimed generation
    // offered with no observed rows is unverifiable and is rejected fail-closed.
    AdoptOutcome adopt_pending(const std::vector<RobotState>& states,
                               const std::vector<std::vector<Act>>* public_rows =
                                   nullptr);

    // Adopt a specific immutable generation handle against `states`. This is the
    // core adoption path; adopt_pending is a thin wrapper over the mailbox. Adoption
    // is exactly-once by generation id: the SAME id is a no-op, an OLDER id is stale,
    // and a digest that disagrees with the actions is rejected -- none of these
    // mutate the staged state. When the generation carries a R4 PER-ROBOT continuation
    // (has_per_robot_continuation()) the per-robot compose path runs: each robot whose
    // live residual is a front-suffix of its assumed residual gets its fresh multi-action
    // prefix appended, and a diverged robot is left unchanged (rejected for that robot
    // only). Otherwise, when the generation carries a global R3 source identity
    // (has_source_identity()) the global transactional compose/reject path runs;
    // otherwise the safe extend/trim behaviour runs. Throws std::invalid_argument on a
    // robot-count mismatch between the generation, `states`, and this runtime.
    AdoptOutcome adopt(std::shared_ptr<const PlanGeneration> generation,
                       const std::vector<RobotState>& states,
                       const std::vector<std::vector<Act>>* public_rows = nullptr);

    // ---- execution tick ------------------------------------------------------

    // Emit one GO/STOP per robot for the current residual queues against `states`,
    // by reusing ExecutorCore (the exact certificate). A DEGRADED robot (a reconcile
    // anomaly, finding 5) is forced to STOP regardless of what the certificate would
    // allow -- a safe stall. Fills `out` with robot_count commands. Requires
    // states.size() == robot_count.
    // EXECUTOR-STALL RELEASE (owner 2nd review finding 1; the random end-gridlock
    // mechanism). Independently staged per-robot routes can interlock at execution
    // time (mutual certificate STOPs among stale staged motions); the queues can
    // never drain, the post-residual PREDICTION keeps telling the planner the
    // robot already stands at its errand, so no fresh route is ever produced and
    // the fleet freezes forever. next_command() counts consecutive STOP ticks for
    // a robot sitting at an action boundary with a non-empty (hence UNSTARTED)
    // residual; release_stalled() then drops such a robot's whole unstarted queue
    // once the count reaches stall_release_ticks. The dropped motions are
    // SUPERSEDED (conservation eq1 closes unchanged), the framework-visible staged
    // queue shrinks to a valid prefix at the next writeback, and the planner
    // replans the robot from its PHYSICAL state. A committed (mid-action) robot is
    // never touched. Returns the number of robots released this call.
    int release_stalled(const std::vector<RobotState>& states);
    long long stall_releases() const { return stall_releases_; }

    // P9 (the TPG) -- knobs and telemetry.
    void set_order_enabled(bool on) { order_enabled_ = on; }
    void set_window_size(int w) { window_size_ = w > 0 ? w : 1; }
    bool order_enabled() const { return order_enabled_; }
    // MAIN-THREAD COUNTERS. Read on MAIN (controller_process_new_plan) and by unit tests, which
    // are single-threaded. The PLANNER reads these from ExecStatus and never from here.
    long long order_truncated() const { return order_truncated_; }
    long long order_stops() const { return order_stops_; }

    // ---- PLANNER-INACCESSIBLE BY CONSTRUCTION ------------------------------------------------
    // The M0-cut ledger and the order's timers were read from the PLANNER thread, in
    // print_plan_summary, while MAIN was incrementing them inside next_command -- the A4 row of
    // the TSan census. They travel in ExecStatus now, so these accessors are PRIVATE: a comment
    // asking the next author not to call them from the planner is exactly the device that failed
    // four times in this file's history. The compiler says no instead.
private:
    // WHY THE ORDER CUT -- M0-cut v2, THE CAUSAL LEDGER. In MOTIONS, after the committed
    // floor, every chain booked at its ROOT. These six sum to order_truncated() with ZERO
    // residue (eq3), and a decomposition that does not close cannot refuse a node -- v1
    // closed to 52-74% and refused P1 on the difference.
    long long cut_oversupply() const { return cut_oversupply_; }
    long long cut_contended() const { return cut_contended_; }
    long long cut_no_supply() const { return cut_no_supply_; }
    long long cut_turning_root() const { return cut_turning_root_; }
    long long cut_held_root() const { return cut_held_root_; }
    long long cut_unknown() const { return cut_unknown_; }
    // AXIS 2. Of the motions cut, those still a LEGAL WALK from where the robot ended the
    // window: exactly what a persistent route store would carry into the next window instead
    // of re-searching. Orthogonal to WHY they were cut -- a CONTENDED robot's suffix is as
    // retainable as anyone's, which is the fact v1 could not see.
    long long retainable_motions() const { return retainable_motions_; }

public:
    // Which robots the order cut in the WINDOW JUST STAGED. The route layer reads this to
    // price the re-search those robots are about to pay (the other half of axis 2).
    //
    // STILL A REFERENCE INTO A MUTABLE VECTOR, and the one raw pointer the design's own rule
    // ("no raw pointer into a mutable vector may survive across a tick") still permits:
    // ControllerRuntime holds &cut_last_ across windows. It is not a live defect and TSan agrees
    // -- cut_last_ is written ONLY inside apply_order, reached only from adopt(), which the
    // framework runs on MAIN strictly between the planner join and the next planner launch
    // (CompetitionSystem.cpp:195 -> :218 -> :226), so the thread lifecycle supplies the
    // happens-before. It is recorded here because the safety rests on a framework ordering that
    // nothing in atlas asserts, and the day that ordering changes this is where it will bite.
    const std::vector<char>& cut_last_window() const { return cut_last_; }

    // WHY IS THIS ROBOT'S QUEUE EMPTY? M0 books an empty queue whose planner DID produce a motion
    // as STARVED, and names PUBLICATION as the owner -- and starved is the largest loss class on
    // three of six maps. But "the motion was lost between plan and queue" is not one failure. The
    // ORDER'S CUT destroys 19-41% of every motion published, and a robot it cuts to zero does not
    // become "stopped by the order" (class 5a, where the executor honestly holds it): it becomes
    // STARVED, which leaves the order's own account entirely. A cut and a per-tick gate enforce the
    // same order; only the cut also starves, because it is permanent for the window while the gate
    // is not -- and the simulator injects delays, so the order's delay-free forecast is wrong
    // constantly. Until these are separated, "starved = 26%" nominates no mechanism.
    StarveOrigin starve_origin(int robot) const {
        const std::size_t ri = static_cast<std::size_t>(robot);
        if (ri >= starve_origin_.size()) return StarveOrigin::kUnknown;
        const StarveOrigin c = static_cast<StarveOrigin>(starve_origin_[ri]);
        // kNone MEANS "THERE IS WORK IN THE QUEUE". If the queue is empty and the origin still says
        // kNone, then the thing that emptied it never stamped a cause -- and reporting kNone would
        // book that tick to a bucket whose own definition denies it is starved. That is how a
        // ledger closes to 100% while explaining nothing, and it is exactly what happened: the
        // drain stamp sat in observe_transition, which production never calls, and 35-68% of every
        // starved tick came back NONE. It says UNKNOWN, so the gate can catch it.
        if (residual_[ri].empty() && c == StarveOrigin::kNone) return StarveOrigin::kUnknown;
        // And a cause stamped against a generation that is no longer the one on this queue is not
        // a cause, it is a memory.
        if (origin_gen_[ri] != last_adopted_gen_id_) return StarveOrigin::kUnknown;
        return c;
    }
    StarveOpportunity starve_opportunity(int robot) const {
        const std::size_t ri = static_cast<std::size_t>(robot);
        return ri < starve_opportunity_.size()
                   ? static_cast<StarveOpportunity>(starve_opportunity_[ri])
                   : StarveOpportunity::kNone;
    }
    // DEFAULT-OFF. The probe runs a SECOND full certificate pass per tick; it is a measurement
    // arm, not a shipped path, and it must never be the reason a window misses its deadline.
    void set_starve_probe(bool on) { starve_probe_ = on; }
    bool starve_probe() const { return starve_probe_; }
    // Run the counterfactual. Call AFTER next_command, so the order it consults is the one the
    // real tick just used.
    void probe_starve_opportunity(const std::vector<RobotState>& states);
    long long ordered_cells() const { return order_.ordered_cells(); }
    // Per-tick: was THIS robot's STOP the ORDER's doing (as opposed to the exact
    // certificate's)? The two are different defects with different owners, and the
    // fleet ledger cannot attribute a stall without knowing which one fired.
    const std::vector<char>& order_stopped_this_tick() const { return order_stopped_; }

    // Which of exec_decision.h's six exclusive decisions produced each robot's command this
    // tick. Captured inside next_command, BEFORE probe_starve_opportunity re-enters the
    // executor on a shadow fleet and overwrites its scratch. Read only by the default-OFF
    // A-lite cross-tab; nothing here feeds back into a decision.
    const std::vector<std::uint8_t>& decision_shapes() const { return decision_shapes_; }

private:
    long long order_build_us() const { return order_build_us_; }
    long long order_gate_us() const { return order_gate_us_; }

    // P10: the conservation counters WITHOUT a states vector. conservation_ledger()
    // needs one (it separates a committed front from the rest), and passing it a bogus
    // one throws -- which is exactly what a telemetry line must never do. These four are
    // pure counters; the residency count is read straight off the queues.
    //
    // PRIVATE (B3 repair). print_plan_summary read all five FROM THE PLANNER THREAD while MAIN
    // was incrementing completed_ inside reconcile_executed -- and counter_in_queue() is worse
    // than a torn scalar: it WALKS residual_, whose buffers MAIN frees in that same function
    // (`residual_[ri] = protected_staged[ri]`). A heap use-after-free is not "only telemetry",
    // because a SIGSEGV is not a std::exception and a dead process publishes no commands at all.
    // They are published in ExecStatus, from MAIN, at a quiescent point where the ledger
    // identities actually hold -- which is also why eq1/eq2 can be believed now: six counters
    // sampled at six instants of a live tick can fail an identity, with a negative residue,
    // without one motion having been lost.
    long long counter_newly_staged() const { return newly_staged_; }
    long long counter_superseded() const { return superseded_unstarted_; }
    long long counter_completed() const { return completed_; }
    long long counter_rejected() const { return rejected_at_adoption_; }
    long long counter_in_queue() const {
        long long n = 0;
        for (const StagedQueue& q : residual_) {
            for (const StagedEntry& e : q.entries()) {
                if (e.is_motion()) ++n;
            }
        }
        return n;
    }

public:
    // <= 0 disables the release (the pre-S5 behaviour).
    void set_stall_release_ticks(int ticks) { stall_release_ticks_ = ticks; }

    // THE COMMAND PATH. `inputs` is the ONE generation this tick executes -- acquired once, by
    // the caller, at the top of the tick, and passed down. The whole fleet is judged against
    // THIS value: there is no path from inside the fleet loop back to the mailbox, so a planner
    // publish that lands mid-loop cannot split one command vector across two generations. The
    // caller's shared_ptr keeps this buffer alive for the whole tick, so a concurrent publish
    // never rewrites a slot this call is reading.
    void next_command(const std::vector<RobotState>& states,
                      std::vector<TickCommand>& out, const CommandInputs& inputs);
    // Convenience overloads: they perform THE ONE acquire themselves and delegate. Use them only
    // where the caller has no other use for the snapshot; the bridge needs the handle for its own
    // per-tick reads (dispositions, errand flags), so it acquires explicitly and passes it in.
    void next_command(const std::vector<RobotState>& states,
                      std::vector<TickCommand>& out);
    std::vector<TickCommand> next_command(const std::vector<RobotState>& states);

    // Observe the realized transition and advance each residual cursor ONLY on an
    // observed completion (StagedQueue::advance_on_completion). A completed motion
    // front is reconciled EXACTLY ONCE -- a repeated observation of an already
    // drained queue does not re-count. Throws on a robot-count mismatch.
    void observe_transition(const std::vector<RobotState>& before,
                            const std::vector<RobotState>& after,
                            const std::vector<Act>& executed_actions);

    // Reconcile the residual with the protected staged actions AFTER the simulator
    // has physically executed (the simulator, not this runtime, advances the queue).
    // The protected queues are a front-suffix of what this runtime last staged, so
    // each consumed front motion is counted as completed EXACTLY ONCE (advancing the
    // conservation ledger) and the residual is reset to the protected truth. This is
    // the framework-truth analogue of observe_transition for the integration bridge:
    // the bridge calls it at each execution entry so the single-owner residual tracks
    // what the protected simulator actually consumed. A robot whose protected queue
    // is NOT a clean front-suffix (an action divergence, or protected longer than the
    // residual) is a genuine desync: it increments reconcile_mismatches() AND marks
    // the robot DEGRADED (fail closed -- next_command STOPs it). Throws on a
    // robot-count mismatch. Motion counts only decrease on a clean suffix, so it never
    // double-counts on a repeated call with the same truth.
    void reconcile_executed(const std::vector<StagedQueue>& protected_staged);

    // The preallocated emergency deadline tier: all-STOP, no certification.
    std::vector<TickCommand> emergency_all_stop();

    // ---- read-only views -----------------------------------------------------
    int robot_count() const { return robot_count_; }
    const std::vector<StagedQueue>& staged_queues() const { return residual_; }

    // S0e: the identity of ONE robot's unstarted suffix. The whole-vector residual_digest cannot
    // serve: a transaction that touches two robots must be able to say what IT expects of THEM,
    // and a digest that moves whenever ANY robot's queue moves would reject every transaction the
    // moment any unrelated robot took a step.
    //
    // PRIVATE (B3 repair), AND THIS IS THE COMMAND PATH. controller_schedule called this ON THE
    // PLANNER THREAD to build the reassignment transaction's RobotSuffixIdentity, so it walked
    // residual_[robot].entries() while MAIN, inside reconcile_executed, ran
    // `residual_[ri] = protected_staged[ri]` -- a vector copy-assign that FREES the buffer under
    // the walk. TSan: "Location is heap block of size 960 allocated by main thread in
    // ExecutionRuntime::adopt". And the value is not a log line: it decides whether the
    // transaction applies, which decides whether the accepted assignment generation moves, which
    // is the branch in next_command whose fall-through is `out[ri] = STOP`. It is published in
    // ExecStatus, computed on the thread that owns the queues, PAIRED with the staged plan
    // generation it is only meaningful beside.
private:
    std::uint64_t robot_residual_digest(int robot) const {
        if (robot < 0 || robot >= robot_count_) return 0;
        std::uint64_t h = 1469598103934665603ull;
        const std::uint64_t prime = 1099511628211ull;
        for (const StagedEntry& e : residual_[static_cast<std::size_t>(robot)].entries()) {
            if (!e.is_motion()) continue;
            h ^= static_cast<std::uint64_t>(to_int(e.action())) + 1u;
            h *= prime;
        }
        return h == 0 ? 1u : h;   // 0 stays the "no identity" sentinel
    }

public:
    bool has_adopted() const { return have_adopted_; }
    long long last_adopted_generation() const { return last_adopted_gen_id_; }

    // ---- S0e: THE REASSIGNMENT INGRESS BARRIER -------------------------------------------------
    //
    // The protected framework applies an accepted schedule and THEN attempts plan ingress. Those
    // are ADJACENT boundaries, not one atomic callback (SCHEDULER.md 6.4.2). So there is a window
    // in which a robot's accepted assignment has already changed -- its task was taken and given to
    // someone else -- while its STAGED PLAN is still the one generated FOR THE TASK IT NO LONGER
    // HAS. Every unstarted action in that queue is spatial work toward a destination that now
    // belongs to another robot, and if it runs, the reassignment has not moved a task: it has sent
    // two robots to the same errand.
    //
    // So a robot whose ACCEPTED ASSIGNMENT GENERATION is newer than its STAGED PLAN GENERATION
    // STOPs at the first UNSTARTED boundary. It finishes a committed action -- an in-progress
    // FW/CR/CCR is the tube model's, and aborting it is not caution but an unsafe abort -- and it
    // begins no other. Only ingress of the MATCHING PlanGeneration releases it, and an ingress
    // TIMEOUT IS NOT PERMISSION: the queue is retained physically, but the released task's
    // unstarted suffix still may not run.
    //
    // The barrier only ever ADDS a STOP, so it can never make an unsafe action safe.
    //
    // WHERE THE ACCEPTED GENERATION LIVES, AND WHY IT IS NOT A SETTER ANY MORE (B3). It used to
    // be a plain vector here, and `set_assignment_generation(robot, gen)` wrote it FROM THE
    // PLANNER THREAD while MAIN read it inside the fleet loop below -- the data race
    // ThreadSanitizer named on the real lifelong binary, whose raced load is the branch that
    // turns a GO into a STOP. It now arrives INSIDE the CommandInputs snapshot (see
    // runtime/command_inputs.h), as a whole-fleet value published once per window and acquired
    // once per tick. The setter is GONE rather than deprecated, so that the compiler -- not a
    // comment -- finds any caller that still thinks it may write execution state from the
    // planning thread.
    //
    // INGRESS. The plan that just arrived was PLANNED AGAINST this assignment generation -- the
    // bridge knows both and stamps it here, because the PlanGeneration's own id counts plans, not
    // assignments, and comparing two different counters is how a barrier lifts on the wrong plan.
    // Stamping an OLDER generation cannot release a barrier: the comparison is <=, not ==.
    void set_staged_plan_generation(int robot, long long planned_against) {
        if (robot < 0 || robot >= robot_count_) return;
        staged_plan_gen_[static_cast<std::size_t>(robot)] = planned_against;
    }
    long long staged_plan_generation(int robot) const {
        return (robot >= 0 && robot < robot_count_)
                   ? staged_plan_gen_[static_cast<std::size_t>(robot)]
                   : 0;
    }
    long long reassign_barrier_stops() const { return barrier_stops_; }
    bool barrier_held(int robot) const {
        return robot >= 0 && robot < robot_count_ &&
               barrier_held_[static_cast<std::size_t>(robot)] != 0;
    }

    // The cumulative conservation ledger (recovery 6.4). `states` classifies each
    // resident front as a started (committed) action or an unstarted queued one.
    // Requires states.size() == robot_count.
    ExecutionLedger conservation_ledger(const std::vector<RobotState>& states) const;

    // INDEPENDENT published-visit count (finding 6): every spatial visit a generation
    // OFFERED to adoption (accepted, rejected stale/digest/residual, or composed),
    // counted from the generations themselves -- NOT from rejected+newly_staged. The
    // production path asserts conservation_ledger().published() == published_visits(),
    // so the ledger closing is proven against an external witness. A re-adopt of the
    // same id (AlreadyAdopted) and a NoPending call publish nothing.
    long long published_visits() const { return published_visits_; }

    // Reconciliation anomalies (finding 4): the number of robot-cycles where the
    // protected staged actions were NOT a clean front-suffix of the residual this
    // runtime last wrote. Must stay 0 on a correct run; a nonzero value is a genuine
    // desync between the Atlas queue and the physical simulator truth.
    long long reconcile_mismatches() const { return reconcile_mismatch_; }

    // Fail-closed degradation (finding 5). A robot marked degraded by a reconcile
    // anomaly is STOPped by next_command until the process ends (a safe stall, never
    // a wrong spatial action). degraded_count() is how many robots are degraded.
    bool is_degraded(int robot) const {
        return robot >= 0 && robot < robot_count_ &&
               degraded_[static_cast<std::size_t>(robot)] != 0;
    }
    long long degraded_count() const {
        long long c = 0;
        for (char d : degraded_) c += (d != 0) ? 1 : 0;
        return c;
    }

private:
    GridView grid_;
    AgentSize agent_size_;
    int robot_count_;
    ExecutorCore executor_;      // reused GO/STOP certificate; NOT duplicated
    PlanMailbox mailbox_;        // immutable single-slot generation handoff
    // THE COMMAND-PLANE SLOT. Same mechanism as mailbox_ above (one class, two slots): the
    // planner publishes a complete immutable CommandInputs once per window; MAIN acquires it
    // once per tick. This is the ONLY channel by which planner-produced data reaches a
    // published command, and it replaces the raw planner writes into execution state that B3
    // found (accepted_asg_gen_, m0_disposition, eff_forwards, the errand flags).
    ImmutableMailbox<CommandInputs> command_inputs_;
    // THE MIRROR SLOT (B3 repair). Same mechanism again, in the other direction: MAIN publishes a
    // complete immutable ExecStatus at each of its quiescent commit points; the PLANNER acquires it
    // once per window. This is the ONLY channel by which executor-owned data reaches the planner,
    // and it replaces the planner's live reads of this object -- the residual-queue WALKS
    // (robot_residual_digest for the reassignment transaction, counter_in_queue for the ledger),
    // which were heap use-after-frees, and the conservation/order counters, whose cross-counter
    // identities cannot even be stated about a state read at six different instants.
    ImmutableMailbox<ExecStatus> exec_status_;
    long long exec_status_id_ = 0;   // MAIN-owned: one per publication

    std::vector<StagedQueue> residual_;  // SINGLE-WRITER residual staged queues
    std::vector<char> degraded_;         // finding 5: fail-closed per-robot STOP latch
    // Executor-stall release state (finding 1): consecutive boundary-STOP ticks per
    // robot with a non-empty unstarted residual, the release threshold, and the
    // cumulative release count (telemetry).
    std::vector<int> stall_ticks_;
    int stall_release_ticks_ = 8;
    long long stall_releases_ = 0;
    // One-cycle suppression latch: a released robot must write back an EMPTY queue
    // this sync cycle (the framework validator accepts only a prefix of old ++ new),
    // so its fresh prefix is rejected for exactly one adoption.
    std::vector<char> release_latch_;

    // P9: THE ORDER. A joint plan says "A crosses this cell, then B"; the per-tick
    // certificate is a SAFETY check with no memory of that sentence, so a delay lets B
    // take the cell A was holding and the plan dies. The TPG remembers. Rebuilt from the
    // physical truth every adoption, consulted on every tick.
    TemporalOrder order_;
    int apply_order(const std::vector<RobotState>& states,
                    std::vector<StagedQueue>& queues,
                    const std::vector<RobotContinuation>* conts,
                    const std::vector<char>& accepted,
                    const std::vector<RobotState>& predicted);
    int window_size_ = 4;   // min_comm_time / (action_time * max_counter) + 1
    // G1: DEFAULT-ON, as half of the deep-prefix policy. The sanctioned A/B/C is done
    // (6 seeds, both arms banner-verified, evidence/p11_abc re-derives itself), and it
    // settled the DESIGN as well as the number: the order ALONE is NULL, and the depth
    // WITHOUT it is destructive. This is one mechanism with two halves. The per-map-pin
    // rule governs MAP-CONDITIONAL levers; a structural repair that wins on every
    // registered map (+27.5% to +80.2%, every CI excluding zero) is not one.
    bool order_enabled_ = true;
    long long order_truncated_ = 0;   // staged motions the ORDER cut (never staged, so
                                      // never destroyed 24 stall-ticks later)
    long long order_stops_ = 0;       // per-tick GOs the order held back
    std::vector<char> order_stopped_;  // per-tick: this robot's STOP came from the ORDER
    std::vector<std::uint8_t> decision_shapes_;  // per-tick: which exec_decision.h shape
    long long order_build_us_ = 0;    // time spent BUILDING the order (per adoption)
    long long order_gate_us_ = 0;     // time spent GATING with it (per tick)
    // M0-cut v2 -- AXIS 1. In MOTIONS, summing to order_truncated_ with zero residue.
    long long cut_oversupply_ = 0;
    long long cut_contended_ = 0;
    long long cut_no_supply_ = 0;
    long long cut_turning_root_ = 0;
    long long cut_held_root_ = 0;
    long long cut_unknown_ = 0;
    // M0-cut v2 -- AXIS 2, and the robots that will pay its other half next window.
    long long retainable_motions_ = 0;
    std::vector<char> cut_last_;         // the order cut this robot in the window just staged
    std::vector<int> retainable_last_;   // reserved: its retainable suffix length
    std::vector<char> cut_to_zero_;      // ... and cut it to NOTHING (per adopt cycle)
    std::vector<std::uint8_t> starve_origin_;   // what emptied this queue
    std::vector<long long> origin_gen_;         // ... and in WHICH generation it was stamped
    std::vector<std::vector<Act>> cut_suffix_;  // what the order REFUSED: the retained front
    std::vector<std::uint8_t> starve_opportunity_;   // per tick: would the retained front go?
    bool starve_probe_ = false;                 // DEFAULT-OFF measurement arm

    // Called once per adopt, AFTER the order has cut and the queues are installed: every robot
    // with an empty queue names the thing that emptied it.
    void classify_empty_queues(const std::vector<char>& accepted);
    void stamp_origin(std::size_t ri, StarveOrigin c) {
        starve_origin_[ri] = static_cast<std::uint8_t>(c);
        origin_gen_[ri] = last_adopted_gen_id_;
    }
    bool have_adopted_ = false;
    long long last_adopted_gen_id_ = 0;
    // S0e. Per robot, the PLAN generation whose actions this robot is holding. When the ACCEPTED
    // ASSIGNMENT generation -- which arrives in the CommandInputs snapshot, NOT as a member here --
    // outruns it, the queue is work for a task the robot no longer has.
    //
    // WHY THIS ONE IS STILL A MEMBER AND ITS PARTNER IS NOT. staged_plan_gen_ is MAIN-OWNED:
    // it is written only by controller_process_new_plan, which the framework runs AFTER the
    // planner thread joins and BEFORE it launches the next one, so the thread lifecycle itself
    // supplies the happens-before. It was never raced. accepted_asg_gen was written by the
    // PLANNER, live, and was. That asymmetry is the whole finding, and keeping the two in
    // different places is what makes it impossible to forget.
    std::vector<long long> staged_plan_gen_;
    std::vector<char> barrier_held_;
    long long barrier_stops_ = 0;

    // Cumulative spatial-visit (motion) conservation counters (recovery 6.4).
    long long newly_staged_ = 0;
    long long superseded_unstarted_ = 0;
    long long completed_ = 0;
    long long rejected_at_adoption_ = 0;
    long long published_visits_ = 0;    // finding 6: independent published-visit count
    long long reconcile_mismatch_ = 0;  // finding 4: non-front-suffix reconciliations
};

}  // namespace atlas
