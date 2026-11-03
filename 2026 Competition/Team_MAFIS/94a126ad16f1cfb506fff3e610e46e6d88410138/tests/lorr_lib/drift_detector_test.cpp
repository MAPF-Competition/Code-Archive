#include <cassert>
#include <iostream>
#include "lorr_lib/AgentExecState.h"
#include "lorr_lib/DriftDetector.h"

int main() {
    lorr::DriftDetector d;
    d.set_drift_threshold(3);   // agentCounter default = 3

    lorr::AgentExecState s;
    s.agent_id = 0;
    s.predicted_cell = 100;
    s.actual_cell = 100;
    s.drift_ticks = 0;

    // Matching states: not stale
    assert(d.is_stale(s) == false);

    // Drift 2 ticks but same cell: still not stale (drift<threshold)
    s.drift_ticks = 2;
    assert(d.is_stale(s) == false);

    // Drift 3 ticks but same cell: NOT stale (cell match)
    s.drift_ticks = 3;
    s.actual_cell = 100;
    s.predicted_cell = 100;
    assert(d.is_stale(s) == false);

    // Drift 3 ticks AND cell mismatch: stale
    s.drift_ticks = 3;
    s.actual_cell = 105;
    s.predicted_cell = 100;
    assert(d.is_stale(s) == true);

    // Drift >= threshold AND cell mismatch: stale
    s.drift_ticks = 7;
    assert(d.is_stale(s) == true);

    std::cout << "drift_detector_test ok\n";
    return 0;
}
