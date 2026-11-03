#pragma once
// THE ASSIGNMENT ROUTE PROFILE (A0). Framework-FREE: stdlib only.
//
// A2 will minimize, over a permutation of unopened tasks, the OPPOSITE-DIRECTION overlap of two
// robots on the same edge during overlapping nominal execution intervals (plan 7.2). That objective
// needs, per (robot, task) pair, WHICH directed grid edges the predicted route uses and WHEN. This
// header owns that profile's semantics and the exact-integer overlap arithmetic, and NOTHING else:
//
//   * it does not replay an Atlas Route. Reproducing the FW/CR/CCR motion rule here would be a
//     second, drifting copy of it. A1 turns a real Route into ProfileSteps using Atlas's own
//     replay; this turns ProfileSteps into a profile.
//   * every quantity is nominal SUCCESSFUL EXECUTION TICKS (each motion costs the robot's d), not
//     cells or planning calls. A rotation advances the clock but crosses no edge. The committed
//     remainder offsets the whole suffix so two robots align on one clock.
//   * arithmetic is integer and the digest is order-independent: the profile names a SET of
//     directed edge-time uses, not the vector that held them.
//
// `reachable` and `deadline_cut` are DISTINCT states. A walled-off pair (no route) and a pair whose
// search merely ran out of time are different facts: a full matching may never be built on a row
// that timed out, so the two can never be folded into one "no edges" case.
#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace atlas {

// A canonical, direction-free name for the undirected edge between two adjacent cells. Both
// traversals (a->b and b->a) map to the same key, so the overlap check can compare directions.
inline long long canonical_edge(int a, int b) {
    const long long lo = a < b ? a : b;
    const long long hi = a < b ? b : a;
    return (lo << 32) | hi;  // cell ids are non-negative and well under 2^31
}

// One directed use of one grid edge over the half-open nominal interval [enter_tick, leave_tick).
struct DirectedEdgeInterval {
    long long undirected_edge = 0;  // canonical_edge(from, to)
    int direction = 0;              // +1 if from < to, -1 if from > to
    long long enter_tick = 0;       // the move begins here
    long long leave_tick = 0;       // and completes d ticks later (the robot then holds `to`)
};

// One step of an ALREADY-REPLAYED route: a forward move across from_cell->to_cell, or a rotation
// (from_cell == to_cell) that advances the clock without crossing an edge. A1 produces these from an
// Atlas Route; the motion rule lives there, once.
struct ProfileStep {
    bool is_move = false;
    int from_cell = -1;
    int to_cell = -1;
};

// A (robot, task) predicted-route profile: the boundary-to-first-errand suffix as directed
// edge-time intervals, its pickup ETA, and an order-independent digest.
struct AssignmentRouteProfile {
    int robot_id = -1;
    int task_id = -1;
    bool reachable = false;
    bool deadline_cut = false;             // the search timed out: NOT the same as unreachable
    long long boundary_offset_ticks = 0;   // committed remainder before the suffix begins
    long long pickup_eta_ticks = 0;        // offset + suffix ticks to reach the errand
    std::vector<DirectedEdgeInterval> intervals;
    std::uint64_t digest = 0;
};

// FNV-1a over one interval's four fields; folded commutatively into the running digest so the
// result names the SET of intervals, never their vector order.
inline std::uint64_t fold_interval(std::uint64_t acc, const DirectedEdgeInterval& e) {
    std::uint64_t h = 1469598103934665603ULL;
    const auto mix = [&h](std::uint64_t v) {
        for (int i = 0; i < 8; ++i) {
            h ^= (v & 0xFF);
            h *= 1099511628211ULL;
            v >>= 8;
        }
    };
    mix(static_cast<std::uint64_t>(e.undirected_edge));
    mix(static_cast<std::uint64_t>(e.direction));
    mix(static_cast<std::uint64_t>(e.enter_tick));
    mix(static_cast<std::uint64_t>(e.leave_tick));
    return acc ^ h;  // XOR is commutative: step order cannot change the digest
}

// Build a profile from replayed steps. `reachable` false with no steps is an unreachable pair; use
// deadline_cut_profile() for a timed-out one. Every motion (move OR rotation) costs `d` ticks.
inline AssignmentRouteProfile build_route_profile(int robot_id, int task_id, bool reachable,
                                                  long long boundary_offset, int d,
                                                  const std::vector<ProfileStep>& steps) {
    AssignmentRouteProfile p;
    p.robot_id = robot_id;
    p.task_id = task_id;
    p.reachable = reachable;
    p.boundary_offset_ticks = boundary_offset;
    if (!reachable) return p;

    long long t = boundary_offset;
    for (const ProfileStep& s : steps) {
        if (s.is_move && s.from_cell != s.to_cell) {
            DirectedEdgeInterval e;
            e.undirected_edge = canonical_edge(s.from_cell, s.to_cell);
            e.direction = s.from_cell < s.to_cell ? +1 : -1;
            e.enter_tick = t;
            e.leave_tick = t + d;
            p.intervals.push_back(e);
        }
        t += d;  // a rotation advances the clock too, but pushed no edge above
    }
    p.pickup_eta_ticks = t;
    for (const DirectedEdgeInterval& e : p.intervals) p.digest = fold_interval(p.digest, e);
    return p;
}

// A profile whose search ran out of time. Distinct from unreachable: it carries no edges and is not
// reachable, but deadline_cut is set so a matching is never built on a merely-timed-out row.
inline AssignmentRouteProfile deadline_cut_profile(int robot_id, int task_id) {
    AssignmentRouteProfile p;
    p.robot_id = robot_id;
    p.task_id = task_id;
    p.reachable = false;
    p.deadline_cut = true;
    return p;
}

// The exact integer count of ticks the two profiles occupy the SAME edge in OPPOSITE directions
// during overlapping intervals. Same-direction and disjoint uses contribute nothing. This is the
// per-pair term of A2's objective (plan 7.2), and it is symmetric.
inline long long opposite_edge_overlap_ticks(const AssignmentRouteProfile& a,
                                             const AssignmentRouteProfile& b) {
    long long total = 0;
    for (const DirectedEdgeInterval& ea : a.intervals) {
        for (const DirectedEdgeInterval& eb : b.intervals) {
            if (ea.undirected_edge != eb.undirected_edge) continue;
            if (ea.direction == eb.direction) continue;  // same way: a queue, not a head-on
            const long long lo = std::max(ea.enter_tick, eb.enter_tick);
            const long long hi = std::min(ea.leave_tick, eb.leave_tick);
            if (hi > lo) total += hi - lo;               // exact integer overlap of [enter,leave)
        }
    }
    return total;
}

}  // namespace atlas
