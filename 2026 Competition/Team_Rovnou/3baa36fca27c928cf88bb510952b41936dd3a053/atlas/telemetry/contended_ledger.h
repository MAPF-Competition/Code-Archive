#pragma once
// THE CONTENDED-WAIT COUNTERFACTUAL LEDGER (W0). Framework-FREE: stdlib + atlas headers only.
//
// WHY IT EXISTS. S2 proved -- twice, expensively -- that a wait counter is not recoverable
// throughput until a counterfactual says so. `no_errand` was 9.2% of the fleet and filling it was
// HARM. `held_contended` is now the largest ACTIONABLE hold in the default arm (7.4%, and it rose
// to 8.1% the moment idle was filled). Before one line of a congestion-rematch mechanism is
// written, W0 answers the only question that licenses it:
//
//   of the ticks a robot GAVE WAY because a rival took the one cell that closed its distance, how
//   many would have received GO under a different assignment of the SAME active fleet -- and how
//   many are structural, a queue or a shared bottleneck no permutation of tasks can dissolve?
//
// This is behaviour-free. It changes no PIBT decision, no command, no published action. It only
// classifies a hold the joint layer already made (pibt.cpp:416, the `best_nb_h < h_own_v` branch)
// using facts the joint layer already has: who holds the wanted cell, whether that blocker is
// itself advancing, whether it shares this robot's errand, and how the two desired steps relate on
// the contended edge.
//
// THE PARTITION IS EXCLUSIVE AND MUST CLOSE. recoverable + structural + unknown == total, and
// `unknown` must be zero -- an unexplained hold is an unclosed ledger, and a ledger that does not
// close nominates nothing. Two shares are reported apart on purpose:
//
//   recoverable      any hold a different ASSIGNMENT of the same fleet could turn into GO.
//   opposite_edge    the SUBSET of recoverable that is a head-on / opposing-edge conflict -- the
//                    only part the reference planner's edge mechanism (the A2 candidate) can act on.
//
// Reporting them apart is the S2 discipline: A2 must never be credited with headroom (shared-goal,
// crossing) that its opposite-edge objective structurally cannot reach.
#include <cstddef>
#include <cstdio>

namespace atlas {

// How this robot's desired step relates to the blocker's desired step, on the contended edge.
enum class EdgeRelation {
    kOpposing,    // the blocker traverses the same edge AGAINST us (a corridor head-on)
    kSameDir,     // the blocker moves the SAME way, ahead of us (a following queue)
    kCrossing,    // the two steps are perpendicular / to different places (paths merely cross)
    kStationary,  // the blocker is not stepping (parked); relation is undefined
};

// The facts available at the PIBT contended hold. Primitive only, so the classifier is pure and
// unit-testable without any joint-layer type.
struct ContendFacts {
    bool blocker_identified = false;  // a nameable robot holds/claims the cell we wanted
    bool blocker_has_errand = false;  // that robot has an errand (is not idle)
    bool blocker_is_moving = false;   // that robot claimed a cell other than its own (it advanced)
    bool blocker_wants_my_cell = false;  // it claimed MY cell: a pure swap (head-on)
    bool blocker_same_goal = false;      // its current errand cell equals mine
    EdgeRelation edge_relation = EdgeRelation::kCrossing;
};

// The exclusive verdict on one contended hold.
enum class ContendClass {
    kHeadOnSwap,     // recoverable, opposite-edge: it wants my cell and I want its
    kOpposingEdge,   // recoverable, opposite-edge: opposite-direction traffic on the edge
    kSharedGoal,     // recoverable, NOT opposite-edge: both routed to the same errand cell
    kCrossing,       // recoverable (timing), NOT opposite-edge: paths merely cross
    kSameDirQueue,   // structural: a following queue, no permutation removes the robot ahead
    kBlockerHeld,    // structural: the blocker is itself stuck (charged at its own root)
    kBlockerIdle,    // structural: an idle robot in the path -- the S2 shape, proven HARM to fill
    kUnknown,        // closure alarm: the hold could not be explained. MUST be zero.
};

// PURE. Order matters: swap and opposing edges are decided before the same-goal / crossing split,
// and a blocker that is idle or not advancing short-circuits first because its wait is not ours.
inline ContendClass classify_contended(const ContendFacts& f) {
    if (!f.blocker_identified) return ContendClass::kUnknown;
    if (!f.blocker_has_errand) return ContendClass::kBlockerIdle;
    if (!f.blocker_is_moving) return ContendClass::kBlockerHeld;
    if (f.blocker_wants_my_cell) return ContendClass::kHeadOnSwap;
    if (f.edge_relation == EdgeRelation::kOpposing) return ContendClass::kOpposingEdge;
    if (f.blocker_same_goal) return ContendClass::kSharedGoal;
    if (f.edge_relation == EdgeRelation::kSameDir) return ContendClass::kSameDirQueue;
    return ContendClass::kCrossing;  // moving, errand-holding, different goal, not opposing
}

// Any hold a different ASSIGNMENT of the same fleet could turn into GO.
inline bool is_recoverable(ContendClass c) {
    return c == ContendClass::kHeadOnSwap || c == ContendClass::kOpposingEdge ||
           c == ContendClass::kSharedGoal || c == ContendClass::kCrossing;
}

// The subset the reference planner's edge mechanism (A2) can actually act on.
inline bool is_opposite_edge(ContendClass c) {
    return c == ContendClass::kHeadOnSwap || c == ContendClass::kOpposingEdge;
}

// Accumulates one run's contended holds and closes them.
struct ContendLedger {
    long long head_on = 0;
    long long opposing = 0;
    long long shared_goal = 0;
    long long crossing = 0;
    long long same_dir_queue = 0;
    long long blocker_held = 0;
    long long blocker_idle = 0;
    long long unknown = 0;

    void note(ContendClass c) {
        switch (c) {
            case ContendClass::kHeadOnSwap: head_on += 1; break;
            case ContendClass::kOpposingEdge: opposing += 1; break;
            case ContendClass::kSharedGoal: shared_goal += 1; break;
            case ContendClass::kCrossing: crossing += 1; break;
            case ContendClass::kSameDirQueue: same_dir_queue += 1; break;
            case ContendClass::kBlockerHeld: blocker_held += 1; break;
            case ContendClass::kBlockerIdle: blocker_idle += 1; break;
            case ContendClass::kUnknown: unknown += 1; break;
        }
    }

    // Fold a per-window ledger into a per-run one (the bridge sums PibtTelemetry each window).
    void merge(const ContendLedger& o) {
        head_on += o.head_on;
        opposing += o.opposing;
        shared_goal += o.shared_goal;
        crossing += o.crossing;
        same_dir_queue += o.same_dir_queue;
        blocker_held += o.blocker_held;
        blocker_idle += o.blocker_idle;
        unknown += o.unknown;
    }

    long long recoverable() const { return head_on + opposing + shared_goal + crossing; }
    long long opposite_edge() const { return head_on + opposing; }
    long long structural() const { return same_dir_queue + blocker_held + blocker_idle; }
    long long total() const { return recoverable() + structural() + unknown; }
    bool closes() const { return unknown == 0; }
};

// Renders the ledger WITHOUT a trailing newline. Returns characters written, or -1 if it did not
// fit. `errand_ticks` is the denominator the two shares are quoted against (the same actionable
// base [ATLAS:FLEET] uses), so a reader compares recoverable headroom to the fleet-episode directly.
inline int format_contend_line(char* buf, std::size_t cap, const ContendLedger& led,
                               long long errand_ticks) {
    if (buf == nullptr || cap == 0) return -1;
    const double denom = errand_ticks > 0 ? static_cast<double>(errand_ticks) : 1.0;
    const int written = std::snprintf(
        buf, cap,
        "[ATLAS:CONTEND] contended_n=%lld errand_ticks=%lld closes=%d "
        "recoverable_share=%.4f opposite_edge_share=%.4f "
        "head_on_n=%lld opposing_edge_n=%lld shared_goal_n=%lld crossing_n=%lld "
        "same_dir_queue_n=%lld blocker_held_n=%lld blocker_idle_n=%lld unknown_n=%lld "
        "recoverable_n=%lld opposite_edge_n=%lld structural_n=%lld",
        led.total(), errand_ticks, led.closes() ? 1 : 0,
        static_cast<double>(led.recoverable()) / denom,
        static_cast<double>(led.opposite_edge()) / denom,
        led.head_on, led.opposing, led.shared_goal, led.crossing,
        led.same_dir_queue, led.blocker_held, led.blocker_idle, led.unknown,
        led.recoverable(), led.opposite_edge(), led.structural());
    if (written < 0 || static_cast<std::size_t>(written) >= cap) return -1;
    return written;
}

}  // namespace atlas
