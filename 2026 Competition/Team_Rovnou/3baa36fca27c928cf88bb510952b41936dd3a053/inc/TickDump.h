#pragma once
// Per-tick state dump for LiveViz visualization.
// Emits one ndjson line per tick with all agent states.
// Gated by ENABLE_TICK_DUMP (default OFF; the call site in src/Executor.cpp is
// itself #if-gated, so competition builds carry zero cost — no branch, no
// string construction).
//
// Stream selection: TICKDUMP_PATH environment variable, if set, names a file
// that receives the ndjson stream (keeps it separate from free-text logs);
// otherwise the stream goes to stderr. The whole tick is serialized into one
// buffer and written with a single fwrite, so the I/O cost inside the
// 100ms-budgeted Executor::next_command path stays at one syscall per tick
// instead of ~2*N_agents.
//
// Output format (schema version "v"; bump it whenever a field is added,
// removed, or the agent tuple changes width — "_td" stays 1 forever because
// consumers use it as a stream marker, not a version):
// {"_td":1,"v":2,"t":N,"r":R,"c":C,"tq":Q,"ta":A,"td":D,"qg":[loc,...],"a":[[row,col,ori,cmd,ctr,del,goal,task_id,dist,trev,phase],...]}
//
// Where:
//   t = tick number
//   r = map rows, c = map cols
//   tq = queued tasks count (in task_pool, unassigned) -- emitted only if >= 0
//   ta = assigned tasks count -- emitted only if >= 0
//   td = sum of Manhattan distances for assigned tasks -- emitted only if >= 0
//   qg = queued task goal locations (linearized cells) -- emitted only if non-empty
//   a = array of per-agent data:
//     row  = agent row (location / cols)
//     col  = agent col (location % cols)
//     ori  = orientation (0=E, 1=S, 2=W, 3=N)
//     cmd  = ExecutionCommand: 1=GO, 0=STOP
//     ctr  = counter.count (progress through current action)
//     del  = delay.inDelay ? 1 : 0
//     goal = goal location (linearized), -1 if no goal
//     task_id = assigned task (-1 if none)
//     dist = Manhattan distance from agent to goal (-1 if no goal)
//     trev = tick when current task was revealed (-1 if no task)
//     phase = task waypoint index (0 = pickup / first leg, 1+ = delivery, -1 = no task)

#ifndef ENABLE_TICK_DUMP
#define ENABLE_TICK_DUMP 0
#endif

#include <vector>
#include "States.h"

#if ENABLE_TICK_DUMP

#include <cstdio>
#include <cstdlib>
#include <string>

namespace TickDump {

constexpr int SCHEMA_VERSION = 2;

inline FILE* stream() {
    static FILE* f = [] {
        const char* path = std::getenv("TICKDUMP_PATH");
        if (path != nullptr && *path != '\0') {
            FILE* fp = std::fopen(path, "w");
            if (fp != nullptr) return fp;
        }
        return stderr;
    }();
    return f;
}

inline void emit(int tick, int rows, int cols,
                 const std::vector<State>& states,
                 const std::vector<ExecutionCommand>& commands,
                 const std::vector<std::vector<std::pair<int,int>>>& goals,
                 const std::vector<int>& task_schedule = {},
                 const std::vector<int>& dist_to_goal = {},
                 const std::vector<int>& t_revealed = {},
                 int task_queue_count = -1,
                 int task_assigned_count = -1,
                 int task_dist_sum = -1,
                 const std::vector<int>& queued_goals = {},
                 const std::vector<int>& task_phase = {}) {
    static thread_local std::string buf;
    buf.clear();
    buf.reserve(96 + states.size() * 56 + queued_goals.size() * 8);

    char tmp[192];
    int m = snprintf(tmp, sizeof tmp, "{\"_td\":1,\"v\":%d,\"t\":%d,\"r\":%d,\"c\":%d",
                     SCHEMA_VERSION, tick, rows, cols);
    buf.append(tmp, m);
    if (task_queue_count >= 0) {
        m = snprintf(tmp, sizeof tmp, ",\"tq\":%d", task_queue_count);
        buf.append(tmp, m);
    }
    if (task_assigned_count >= 0) {
        m = snprintf(tmp, sizeof tmp, ",\"ta\":%d", task_assigned_count);
        buf.append(tmp, m);
    }
    if (task_dist_sum >= 0) {
        m = snprintf(tmp, sizeof tmp, ",\"td\":%d", task_dist_sum);
        buf.append(tmp, m);
    }
    if (!queued_goals.empty()) {
        buf += ",\"qg\":[";
        for (size_t i = 0; i < queued_goals.size(); ++i) {
            if (i > 0) buf.push_back(',');
            m = snprintf(tmp, sizeof tmp, "%d", queued_goals[i]);
            buf.append(tmp, m);
        }
        buf.push_back(']');
    }
    buf += ",\"a\":[";

    int n = static_cast<int>(states.size());
    for (int i = 0; i < n; ++i) {
        if (i > 0) buf.push_back(',');

        int loc = states[i].location;
        int row = (loc >= 0 && cols > 0) ? loc / cols : -1;
        int col = (loc >= 0 && cols > 0) ? loc % cols : -1;
        int ori = states[i].orientation;
        int cmd = (i < static_cast<int>(commands.size()) && commands[i] == ExecutionCommand::GO) ? 1 : 0;
        int ctr = states[i].counter.count;
        int del = states[i].delay.inDelay ? 1 : 0;

        int goal = -1;
        if (i < static_cast<int>(goals.size()) && !goals[i].empty()) {
            goal = goals[i][0].first;
        }

        int tid = (i < static_cast<int>(task_schedule.size())) ? task_schedule[i] : -1;
        int dist = (i < static_cast<int>(dist_to_goal.size())) ? dist_to_goal[i] : -1;
        int trev = (i < static_cast<int>(t_revealed.size())) ? t_revealed[i] : -1;
        int phase = (i < static_cast<int>(task_phase.size())) ? task_phase[i] : -1;

        m = snprintf(tmp, sizeof tmp, "[%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d]",
                     row, col, ori, cmd, ctr, del, goal, tid, dist, trev, phase);
        buf.append(tmp, m);
    }

    buf += "]}\n";
    fwrite(buf.data(), 1, buf.size(), stream());
    fflush(stream());
}

} // namespace TickDump

#else // ENABLE_TICK_DUMP == 0

namespace TickDump {
inline void emit(int, int, int,
                 const std::vector<State>&,
                 const std::vector<ExecutionCommand>&,
                 const std::vector<std::vector<std::pair<int,int>>>&,
                 const std::vector<int>& = {},
                 const std::vector<int>& = {},
                 const std::vector<int>& = {},
                 int = -1,
                 int = -1,
                 int = -1,
                 const std::vector<int>& = {},
                 const std::vector<int>& = {}) {}
}

#endif // ENABLE_TICK_DUMP
