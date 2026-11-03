#ifndef FLOW_SOURCE_H
#define FLOW_SOURCE_H

// THE CONGESTION SOURCE — one interface, a different implementation per track.
//
// Our scheduler's congestion cost term (CONG_W, src/our_scheduler.cpp) prices a candidate task
// by how much guide-path traffic runs through its first errand cell. That needs a traffic-flow
// field — and whether one EXISTS depends entirely on the track:
//
//   Combined   : OUR planner runs, so we own a TrajLNS -> src/our_planner.cpp returns its flow.
//   Scheduling : the REFERENCE planner runs. It does NOT expose its flow field in any header,
//                and we may not modify it (default_planner/ is overwritten by the evaluator).
//                -> src/flow_none.cpp returns nullptr, and the scheduler's `have_flow` guard
//                degrades the congestion term off. That is not a bug; it is the reality of that
//                track, and it is why the tracks need separate branches.
//   Execution  : the reference scheduler runs; neither file is linked.
//
// Exactly ONE translation unit per branch defines flow_view(). Consumers MUST handle a nullptr
// or empty result.
//
// (This is C81's "capability detection" design, finally expressed as a link-time choice rather
// than a runtime guess.)

#include "Types.h"
#include <vector>

namespace DefaultPlanner {

    // Read-only view of the traffic-flow map (per cell: guide-path usage in 4 directions).
    // Returns nullptr, or a pointer to an EMPTY vector, when no flow field is available.
    const std::vector<Int4>* flow_view();

}

#endif
