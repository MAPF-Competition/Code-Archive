#pragma once

namespace lorr {

// Per-agent runtime state used by Executor + GoStopPolicy.
// Updated each tick from SharedEnvironment snapshot.
struct AgentExecState {
    int agent_id = -1;

    // Predicted state (from last GO decision — where framework expects agent next tick)
    int predicted_cell = -1;
    int predicted_orientation = 0;   // 0=east, 1=south, 2=west, 3=north

    // Actual state (from env->curr_states)
    int actual_cell = -1;
    int actual_orientation = 0;

    // Plan tracking
    int plan_cursor = 0;             // index into staged_actions[agent_id]
    int drift_ticks = 0;             // consecutive ticks actual != predicted

    // Bottleneck tracking
    bool on_bottleneck_path = false;
    int  next_bottleneck_tick = -1;

    // Delay tracking
    int consecutive_delay_events = 0;
};

}  // namespace lorr
