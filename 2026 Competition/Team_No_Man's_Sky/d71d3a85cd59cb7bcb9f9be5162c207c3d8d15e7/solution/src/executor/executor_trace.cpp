#include "executor_trace.hpp"

#include <utils/log.hpp>

#include <atomic>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <mutex>
#include <string>


namespace straple {
namespace exec_trace {

namespace {

struct TraceState {
    bool resolved = false;
    bool active = false;
    std::string path;
    std::ofstream out;
    std::mutex mtx;
};

TraceState &state() {
    static TraceState s;
    return s;
}

void resolve_once(TraceState &s) {
    if (s.resolved) {
        return;
    }
    const char *p = std::getenv("LORR_EXECUTOR_TRACE");
    if (p == nullptr || p[0] == '\0') {
        s.active = false;
        s.resolved = true;
        return;
    }
    s.path = p;
    s.out.open(s.path, std::ios::out | std::ios::trunc);
    if (!s.out.is_open()) {
        LOG(EXEC, ERROR, "[exec_trace] FAILED to open ", s.path, " for writing — disabling");
        s.active = false;
        s.resolved = true;
        return;
    }
    s.active = true;
    s.resolved = true;
    LOG(EXEC, DEBUG, "[exec_trace] writing NDJSON trace to ", s.path);
}

inline const char *action_to_str(int act) {
    switch (act) {
    case 0: return "FW";
    case 1: return "CR";
    case 2: return "CCR";
    case 3: return "W";
    case 4: return "NA";
    default: return "UNKNOWN";
    }
}

void emit(TraceState &s, std::string &&line) {
    std::lock_guard<std::mutex> guard(s.mtx);
    if (!s.active) {
        return;
    }
    s.out.write(line.data(), static_cast<std::streamsize>(line.size()));
    s.out.put('\n');
}

inline void append_int(std::string &dst, int v) {
    char buf[32];
    const int n = std::snprintf(buf, sizeof(buf), "%d", v);
    if (n > 0) {
        dst.append(buf, static_cast<size_t>(n));
    }
}

} // namespace


bool enabled() {
    auto &s = state();
    if (!s.resolved) {
        std::lock_guard<std::mutex> guard(s.mtx);
        resolve_once(s);
    }
    return s.active;
}


void log_init(const char *executor_type,
              int agents_total,
              int rows,
              int cols,
              int max_counter,
              int action_time,
              int min_planner_communication_time,
              int window_size) {
    if (!enabled()) {
        return;
    }
    std::string line;
    line.reserve(256);
    line.append("{\"type\":\"init\",\"executor\":\"");
    if (executor_type != nullptr) {
        line.append(executor_type);
    }
    line.append("\",\"agents_total\":");
    append_int(line, agents_total);
    line.append(",\"rows\":");
    append_int(line, rows);
    line.append(",\"cols\":");
    append_int(line, cols);
    line.append(",\"max_counter\":");
    append_int(line, max_counter);
    line.append(",\"action_time\":");
    append_int(line, action_time);
    line.append(",\"min_comm\":");
    append_int(line, min_planner_communication_time);
    line.append(",\"window_size\":");
    append_int(line, window_size);
    line.append("}");
    emit(state(), std::move(line));
}


void log_plan(int system_timestep,
              int agents_total,
              int max_plan_length,
              int window_size,
              int mcp_iters,
              int agents_with_empty_staged,
              int agents_with_empty_plan) {
    if (!enabled()) {
        return;
    }
    std::string line;
    line.reserve(224);
    line.append("{\"type\":\"plan\",\"system_timestep\":");
    append_int(line, system_timestep);
    line.append(",\"agents_total\":");
    append_int(line, agents_total);
    line.append(",\"plan_length\":");
    append_int(line, max_plan_length);
    line.append(",\"window_size\":");
    append_int(line, window_size);
    line.append(",\"mcp_iters\":");
    append_int(line, mcp_iters);
    line.append(",\"empty_staged\":");
    append_int(line, agents_with_empty_staged);
    line.append(",\"empty_plan\":");
    append_int(line, agents_with_empty_plan);
    line.append("}");
    emit(state(), std::move(line));
}


void log_robot(int tick,
               int agent,
               int loc,
               int ori,
               int action_req,
               const char *command,
               const char *reason,
               int blocked_count,
               int staged_size,
               int next_loc,
               int tpg_front_at_next,
               int cell_occupant) {
    if (!enabled()) {
        return;
    }
    std::string line;
    line.reserve(256);
    line.append("{\"type\":\"robot\",\"tick\":");
    append_int(line, tick);
    line.append(",\"agent\":");
    append_int(line, agent);
    line.append(",\"loc\":");
    append_int(line, loc);
    line.append(",\"ori\":");
    append_int(line, ori);
    line.append(",\"action_req\":\"");
    line.append(action_to_str(action_req));
    line.append("\",\"command\":\"");
    line.append(command != nullptr ? command : "");
    line.append("\",\"reason\":\"");
    line.append(reason != nullptr ? reason : "");
    line.append("\",\"blocked\":");
    append_int(line, blocked_count);
    line.append(",\"staged_size\":");
    append_int(line, staged_size);
    line.append(",\"next_loc\":");
    append_int(line, next_loc);
    line.append(",\"tpg_front\":");
    append_int(line, tpg_front_at_next);
    line.append(",\"cell_occupant\":");
    append_int(line, cell_occupant);
    line.append("}");
    emit(state(), std::move(line));
}


void log_tick(int tick,
              int agents_total,
              int go_count,
              int stop_count,
              int fw_blocked,
              int swap_detected,
              int empty_staged_count) {
    if (!enabled()) {
        return;
    }
    std::string line;
    line.reserve(192);
    line.append("{\"type\":\"tick\",\"tick\":");
    append_int(line, tick);
    line.append(",\"agents_total\":");
    append_int(line, agents_total);
    line.append(",\"go\":");
    append_int(line, go_count);
    line.append(",\"stop\":");
    append_int(line, stop_count);
    line.append(",\"fw_blocked\":");
    append_int(line, fw_blocked);
    line.append(",\"swap_detected\":");
    append_int(line, swap_detected);
    line.append(",\"empty_staged\":");
    append_int(line, empty_staged_count);
    line.append("}");
    emit(state(), std::move(line));
}


namespace {

inline void append_int64(std::string &dst, long long v) {
    char buf[32];
    const int n = std::snprintf(buf, sizeof(buf), "%lld", v);
    if (n > 0) {
        dst.append(buf, static_cast<size_t>(n));
    }
}

} // namespace


void log_predict_quality(int system_timestep,
                         int agents_total,
                         int agents_compared,
                         int pos_miss,
                         int ori_miss,
                         int node_miss,
                         long long manhattan_sum,
                         int manhattan_max,
                         int worst_agent) {
    if (!enabled()) {
        return;
    }
    std::string line;
    line.reserve(256);
    line.append("{\"type\":\"predict\",\"system_timestep\":");
    append_int(line, system_timestep);
    line.append(",\"agents_total\":");
    append_int(line, agents_total);
    line.append(",\"agents_compared\":");
    append_int(line, agents_compared);
    line.append(",\"pos_miss\":");
    append_int(line, pos_miss);
    line.append(",\"ori_miss\":");
    append_int(line, ori_miss);
    line.append(",\"node_miss\":");
    append_int(line, node_miss);
    line.append(",\"manhattan_sum\":");
    append_int64(line, manhattan_sum);
    line.append(",\"manhattan_max\":");
    append_int(line, manhattan_max);
    line.append(",\"worst_agent\":");
    append_int(line, worst_agent);
    line.append("}");
    emit(state(), std::move(line));
}

} // namespace exec_trace
} // namespace straple
