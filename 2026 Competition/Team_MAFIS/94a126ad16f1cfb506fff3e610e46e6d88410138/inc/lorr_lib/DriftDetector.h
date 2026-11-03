#pragma once

#include "lorr_lib/AgentExecState.h"

namespace lorr {

// Detects stale actions when predicted state diverges from actual state for
// at least `drift_threshold` ticks AND cell positions no longer match.
// Default threshold matches agentCounter (3).
class DriftDetector {
public:
    DriftDetector() = default;

    void set_drift_threshold(int t) { drift_threshold_ = t; }
    int  drift_threshold() const { return drift_threshold_; }

    // Returns true if the agent's plan is stale and next action should be W.
    bool is_stale(const AgentExecState& s) const;

private:
    int drift_threshold_ = 3;  // agentCounter default
};

}  // namespace lorr
