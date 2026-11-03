// Standalone test for inc/TickDump.h.
//
// Compiled twice by `make test-standalone`:
//   1. -DENABLE_TICK_DUMP=1  -> emits 4 ndjson ticks; the Makefile validates
//      the stream with python (schema v2, agent tuple width, task fields).
//      Run again with TICKDUMP_PATH set to verify the dedicated-stream mode.
//   2. (no flag, default 0)  -> emit() must compile to a no-op and produce
//      zero output (zero-cost-when-disabled guarantee).
#include <vector>

#include "TickDump.h"

int main() {
    const int rows = 4, cols = 5;

    std::vector<State> states(3);
    for (int i = 0; i < 3; ++i) {
        states[i].location = i * cols + i;  // (i, i)
        states[i].timestep = 0;
        states[i].orientation = i % 4;
        states[i].counter.count = i;
        states[i].delay.inDelay = (i == 2);
    }

    std::vector<ExecutionCommand> commands = {ExecutionCommand::GO,
                                              ExecutionCommand::STOP,
                                              ExecutionCommand::GO};
    std::vector<std::vector<std::pair<int, int>>> goals = {
        {{7, 0}}, {{13, 0}}, {}};
    std::vector<int> task_schedule = {11, -1, 12};
    std::vector<int> dist_to_goal = {3, 2, -1};
    std::vector<int> t_revealed = {0, -1, 1};
    std::vector<int> queued_goals = {6, 9};
    std::vector<int> task_phase = {0, -1, 1};

    for (int tick = 0; tick < 4; ++tick) {
        TickDump::emit(tick, rows, cols, states, commands, goals,
                       task_schedule, dist_to_goal, t_revealed,
                       /*task_queue_count=*/2, /*task_assigned_count=*/2,
                       /*task_dist_sum=*/5, queued_goals, task_phase);
    }
    return 0;
}
