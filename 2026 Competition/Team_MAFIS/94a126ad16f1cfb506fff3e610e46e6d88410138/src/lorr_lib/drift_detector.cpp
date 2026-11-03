#include "lorr_lib/DriftDetector.h"

namespace lorr {

bool DriftDetector::is_stale(const AgentExecState& s) const {
    if (s.drift_ticks < drift_threshold_) return false;
    return s.predicted_cell != s.actual_cell;
}

}  // namespace lorr
