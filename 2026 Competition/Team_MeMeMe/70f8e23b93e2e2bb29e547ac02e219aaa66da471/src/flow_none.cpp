#include "flow_source.h"

// SCHEDULING TRACK — there is no traffic-flow field here.
//
// The REFERENCE planner runs in this track. It does not expose its flow field in any header,
// and we may not modify it (default_planner/ is overwritten by the evaluator, and touching it
// breaches Rule 5). So the congestion source is empty: our_scheduler.cpp's `have_flow` guard
// sees nullptr and degrades the CONG_W congestion term off.
//
// This is not a workaround — it is the reality of this track, and it is exactly why the tracks
// live on separate branches. The Combined branch links src/our_planner.cpp instead, which does
// return a real flow field (our own planner's).
namespace DefaultPlanner {
    const std::vector<Int4>* flow_view() { return nullptr; }
}
