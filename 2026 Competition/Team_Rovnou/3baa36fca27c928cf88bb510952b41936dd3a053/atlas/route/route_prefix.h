#pragma once
// atlas::route_prefix_motions -- the bounded multi-action prefix of an oriented Route
// (A4_A5_CORRECTNESS_RECOVERY §4.7 rolling-horizon coverage; §7-R4 "duration/cadence-
// derived prefix depth" + "dependency-bearing W normalization").
//
// R4 stages more than one action per robot per planning cycle so a robot's queue does
// not empty before the next plan is adopted. The staged prefix is the first K SPATIAL
// route actions. This helper does exactly one job: turn a Route's action list into a
// motion-only, length-bounded Act prefix.
//
// DEPENDENCY-W (recovery §4.7). A Route may carry a RouteAction that is a wait HINT --
// order metadata for the joint layer, NOT a spatial edge. Ordinary waiting is the
// executor's STOP, never a staged step, so a wait hint is DROPPED from the staged
// prefix. Crucially, an EMPTY route (no motions) yields an EMPTY prefix: a fabricated W
// is never inserted, so repeated W can never conceal a dead or empty route supply (the
// exact failure §4.7 forbids). The caller sees "no work" honestly and STOPs.
//
// Framework-free: standard library + atlas core/route headers only. Header-inline so
// the single-TU unit tests link it without a library object.
#include <cstddef>
#include <vector>

#include "core/action.h"   // Act, RouteAction, is_motion
#include "route/route.h"   // Route

namespace atlas {

// The first `max_actions` SPATIAL motions of `route`'s new suffix, in order. Wait hints
// are skipped (never staged); an empty/motionless route yields an empty vector. A
// `max_actions <= 0` also yields an empty prefix (a degenerate horizon requests nothing).
inline std::vector<Act> route_prefix_motions(const Route& route, int max_actions) {
    std::vector<Act> out;
    if (max_actions <= 0) return out;
    out.reserve(static_cast<std::size_t>(max_actions));
    for (const RouteAction& r : route.actions()) {
        if (!r.is_motion()) continue;  // drop a wait hint -- STOP handles waiting
        out.push_back(r.action());
        if (static_cast<int>(out.size()) >= max_actions) break;  // bounded depth
    }
    return out;
}

}  // namespace atlas
