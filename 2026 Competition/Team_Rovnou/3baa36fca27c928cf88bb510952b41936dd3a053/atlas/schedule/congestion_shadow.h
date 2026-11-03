#pragma once
// THE CONGESTION SHADOW OBJECTIVE (A1, part 2). Framework-FREE: stdlib + atlas headers only.
//
// A2 will minimize, over a permutation of unopened tasks, the OPPOSITE-DIRECTION overlap of two
// robots on the same edge during overlapping nominal execution intervals. A1 measures that same
// objective for the assignment the scheduler ALREADY made -- changing no decision -- so the plan can
// see, before any behaviour code, whether there is nonzero predicted opportunity to reduce.
//
// Per the shadow gate (plan 17.3): if the predicted opportunity is zero on both requested maps, A2
// is KILL without implementation. This is the aggregate of A0's per-pair overlap over every
// unordered reachable pair, plus a closure: each assigned robot's profile is reachable, unreachable,
// or deadline-cut, and the three must account for all of them (`unknown` == 0), because an assigned
// robot the shadow cannot place is a hole the objective is silently blind to.
#include <cstddef>
#include <cstdio>
#include <vector>

#include "schedule/assignment_route_profile.h"

namespace atlas {

struct CongestionShadow {
    long long opposite_overlap_ticks = 0;  // the objective: total head-on overlap of the assignment
    int assigned = 0;         // robots that hold a task (one profile each was offered)
    int profiles_built = 0;   // reachable, non-cut profiles that entered the sum
    int unreachable = 0;      // assigned but walled off from the errand
    int deadline_cut = 0;     // assigned but the route search timed out

    // Every assigned robot is reachable, unreachable, or cut. If not, the objective is blind to it.
    int unknown() const { return assigned - profiles_built - unreachable - deadline_cut; }
    bool closes() const { return unknown() == 0; }
};

// Sum A0's opposite-edge overlap over every unordered pair of the assignment's profiles, and account
// for each profile by kind. `profiles` holds exactly one entry per ASSIGNED robot.
inline CongestionShadow compute_congestion_shadow(
    const std::vector<AssignmentRouteProfile>& profiles) {
    CongestionShadow sh;
    sh.assigned = static_cast<int>(profiles.size());
    for (const AssignmentRouteProfile& p : profiles) {
        if (p.deadline_cut) {
            ++sh.deadline_cut;
        } else if (!p.reachable) {
            ++sh.unreachable;
        } else {
            ++sh.profiles_built;
        }
    }
    for (std::size_t i = 0; i < profiles.size(); ++i) {
        if (!profiles[i].reachable) continue;
        for (std::size_t j = i + 1; j < profiles.size(); ++j) {
            if (!profiles[j].reachable) continue;
            sh.opposite_overlap_ticks += opposite_edge_overlap_ticks(profiles[i], profiles[j]);
        }
    }
    return sh;
}

// Renders the shadow line WITHOUT a trailing newline. Returns characters written, or -1 if it did
// not fit. `windows`/`deadline_cut_windows` report how many scheduling windows the shadow ran in and
// how many hit the deadline before finishing -- the "bounded work inside the scheduler half-window"
// receipt the shadow gate requires.
inline int format_shadow_congest_line(char* buf, std::size_t cap, const CongestionShadow& sh,
                                      long long errand_ticks, long long windows,
                                      long long deadline_cut_windows) {
    if (buf == nullptr || cap == 0) return -1;
    const double denom = errand_ticks > 0 ? static_cast<double>(errand_ticks) : 1.0;
    const int written = std::snprintf(
        buf, cap,
        "[ATLAS:SHADOW_CONGEST] opposite_overlap_ticks=%lld overlap_share=%.4f "
        "assigned=%lld profiles_built=%lld unreachable=%lld deadline_cut=%lld unknown=%lld "
        "closes=%d windows=%lld deadline_cut_windows=%lld errand_ticks=%lld",
        sh.opposite_overlap_ticks, static_cast<double>(sh.opposite_overlap_ticks) / denom,
        static_cast<long long>(sh.assigned), static_cast<long long>(sh.profiles_built),
        static_cast<long long>(sh.unreachable), static_cast<long long>(sh.deadline_cut),
        static_cast<long long>(sh.unknown()), sh.closes() ? 1 : 0, windows, deadline_cut_windows,
        errand_ticks);
    if (written < 0 || static_cast<std::size_t>(written) >= cap) return -1;
    return written;
}

}  // namespace atlas
