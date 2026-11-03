#include <cassert>
#include <iostream>
#include "lorr_lib/AgentExecState.h"

int main() {
    lorr::AgentExecState s;
    s.agent_id = 3;
    s.predicted_cell = 100;
    s.predicted_orientation = 2;
    s.actual_cell = 100;
    s.actual_orientation = 2;
    s.plan_cursor = 0;
    s.drift_ticks = 0;
    s.on_bottleneck_path = false;
    s.next_bottleneck_tick = -1;
    s.consecutive_delay_events = 0;

    assert(s.agent_id == 3);
    assert(s.predicted_cell == 100);
    assert(!s.on_bottleneck_path);

    s.drift_ticks = 5;
    s.actual_cell = 102;
    assert(s.predicted_cell != s.actual_cell);

    std::cout << "agent_exec_state_test ok\n";
    return 0;
}
