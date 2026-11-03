#pragma once

// [ROUTE_EFF] route-efficiency rail (docs/ROOT_IMPROVEMENT_PLAN.md §3 M1).
// Gated by LORR_ROUTE_EFF=on, default OFF. The hot-path hooks are no-ops until
// enabled. Leg accounting is split into pickup and delivery so fulfill-C can be
// attributed to scheduler assignment vs routing.

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <iomanip>
#include <iostream>
#include <numeric>
#include <ostream>
#include <sstream>
#include <string>
#include <vector>

namespace DPFork::RouteEff {

enum class LegKind { Pickup, Deliver };

inline const char* leg_name(LegKind leg) {
    return leg == LegKind::Pickup ? "pickup" : "deliver";
}

struct LegSample {
    LegKind leg = LegKind::Pickup;
    int realized = 0;
    int oracle = 0;

    double ratio() const {
        if (oracle <= 0) return realized == 0 ? 1.0 : 0.0;
        return static_cast<double>(realized) / static_cast<double>(oracle);
    }
};

struct LegStats {
    std::vector<double> ratios;

    void add(const LegSample& sample) {
        if (sample.oracle < 0) return;
        ratios.push_back(sample.ratio());
    }

    int n() const { return static_cast<int>(ratios.size()); }

    double mean() const {
        if (ratios.empty()) return 0.0;
        const double sum = std::accumulate(ratios.begin(), ratios.end(), 0.0);
        return sum / static_cast<double>(ratios.size());
    }

    double p90() const {
        if (ratios.empty()) return 0.0;
        std::vector<double> sorted = ratios;
        std::sort(sorted.begin(), sorted.end());
        const std::size_t idx =
            static_cast<std::size_t>((sorted.size() - 1) * 9 / 10);
        return sorted[idx];
    }
};

// [TURNAROUND] instrument (docs/ERRAND_LOOKTHROUGH_PLAN.md §2 v0): the tick gap
// between a leg starting (waypoint reached / task assigned) and the agent's
// FIRST actual move on that leg. This is the mechanism KPI for the
// errand-turnaround tax -- the before/after measured when LORR_ERRAND_LOOKTHROUGH
// flips. Samples are ints (whole ticks); one sample per leg that ever moves.
struct TurnaroundStats {
    std::vector<int> samples;

    void add(int ticks) {
        if (ticks >= 0) samples.push_back(ticks);
    }

    int n() const { return static_cast<int>(samples.size()); }

    double mean() const {
        if (samples.empty()) return 0.0;
        const long long sum =
            std::accumulate(samples.begin(), samples.end(), 0LL);
        return static_cast<double>(sum) / static_cast<double>(samples.size());
    }

    int p90() const {
        if (samples.empty()) return 0;
        std::vector<int> sorted = samples;
        std::sort(sorted.begin(), sorted.end());
        const std::size_t idx =
            static_cast<std::size_t>((sorted.size() - 1) * 9 / 10);
        return sorted[idx];
    }
};

struct Summary {
    LegStats pickup;
    LegStats deliver;
    TurnaroundStats turnaround;
};

struct MapState {
    int rows = 0;
    int cols = 0;
    std::vector<int> map;
};

struct AgentLeg {
    bool active = false;
    int task_id = -1;
    int next_idx = 0;
    int target = -1;
    int realized = 0;
    int oracle = 0;
    LegKind leg = LegKind::Pickup;
    // [TURNAROUND] accounting: the tick this leg started, and the tick of the
    // agent's first actual move on it (-1 until it moves).
    int start_tick = -1;
    int first_move_tick = -1;
};

struct State {
    MapState map;
    std::vector<int> current_loc;
    std::vector<AgentLeg> agents;
    Summary summary;
    // Current simulation tick, supplied once per Simulator::move via set_tick().
    int tick = 0;
};

inline bool enabled() {
    static const bool v = [] {
        const char* p = std::getenv("LORR_ROUTE_EFF");
        return p != nullptr &&
               (std::strcmp(p, "on") == 0 || std::strcmp(p, "1") == 0);
    }();
    return v;
}

inline State& state() {
    static State s;
    return s;
}

inline void reset_for_test() { state() = State(); }

inline void configure_map(int rows, int cols, const std::vector<int>& map) {
    if (!enabled()) return;
    State& s = state();
    if (s.map.rows == rows && s.map.cols == cols && s.map.map.size() == map.size())
        return;
    s.map.rows = rows;
    s.map.cols = cols;
    s.map.map = map;
}

inline bool valid_cell(const MapState& m, int loc) {
    return loc >= 0 && loc < static_cast<int>(m.map.size()) &&
           (m.map.empty() || m.map[loc] == 0);
}

inline int manhattan(int cols, int a, int b) {
    if (cols <= 0 || a < 0 || b < 0) return -1;
    return std::abs(a / cols - b / cols) + std::abs(a % cols - b % cols);
}

inline int shortest_distance(int start, int goal) {
    const MapState& m = state().map;
    if (start == goal) return 0;
    if (m.rows <= 0 || m.cols <= 0 || m.map.empty()) {
        return manhattan(std::max(1, m.cols), start, goal);
    }
    if (!valid_cell(m, start) || !valid_cell(m, goal)) return -1;

    std::vector<int> dist(m.map.size(), -1);
    std::deque<int> q;
    dist[start] = 0;
    q.push_back(start);
    const int dr[4] = {-1, 1, 0, 0};
    const int dc[4] = {0, 0, -1, 1};
    while (!q.empty()) {
        const int cur = q.front();
        q.pop_front();
        const int r = cur / m.cols;
        const int c = cur % m.cols;
        for (int k = 0; k < 4; ++k) {
            const int nr = r + dr[k];
            const int nc = c + dc[k];
            if (nr < 0 || nr >= m.rows || nc < 0 || nc >= m.cols) continue;
            const int nxt = nr * m.cols + nc;
            if (!valid_cell(m, nxt) || dist[nxt] >= 0) continue;
            dist[nxt] = dist[cur] + 1;
            if (nxt == goal) return dist[nxt];
            q.push_back(nxt);
        }
    }
    return -1;
}

inline void ensure_agent(int agent) {
    if (agent < 0) return;
    State& s = state();
    const std::size_t n = static_cast<std::size_t>(agent + 1);
    if (s.current_loc.size() < n) s.current_loc.resize(n, -1);
    if (s.agents.size() < n) s.agents.resize(n);
}

inline void observe_position(int agent, int loc) {
    if (!enabled()) return;
    ensure_agent(agent);
    if (agent >= 0) state().current_loc[static_cast<std::size_t>(agent)] = loc;
}

// Supply the current simulation tick once per Simulator::move. No-op when the
// rail is off, so the observer effect is confined to LORR_ROUTE_EFF=on runs.
inline void set_tick(int tick) {
    if (!enabled()) return;
    state().tick = tick;
}

inline LegKind leg_kind_for_index(int next_idx) {
    return next_idx <= 0 ? LegKind::Pickup : LegKind::Deliver;
}

inline void start_leg(int agent, int task_id, const std::vector<int>& locations,
                      int next_idx, int start_loc) {
    if (!enabled()) return;
    if (agent < 0 || next_idx < 0 ||
        next_idx >= static_cast<int>(locations.size())) return;
    ensure_agent(agent);
    AgentLeg leg;
    leg.active = true;
    leg.task_id = task_id;
    leg.next_idx = next_idx;
    leg.target = locations[static_cast<std::size_t>(next_idx)];
    leg.realized = 0;
    leg.oracle = shortest_distance(start_loc, leg.target);
    leg.leg = leg_kind_for_index(next_idx);
    leg.start_tick = state().tick;   // [TURNAROUND] leg clock starts now
    leg.first_move_tick = -1;
    state().agents[static_cast<std::size_t>(agent)] = leg;
}

inline void assign(int agent, int task_id, const std::vector<int>& locations,
                   int next_idx, int start_loc) {
    if (!enabled()) return;
    if (task_id < 0 || locations.empty()) {
        ensure_agent(agent);
        if (agent >= 0) state().agents[static_cast<std::size_t>(agent)] = AgentLeg();
        return;
    }
    observe_position(agent, start_loc);
    start_leg(agent, task_id, locations, next_idx, start_loc);
}

inline void add_move(int agent, int from, int to) {
    if (!enabled()) return;
    ensure_agent(agent);
    State& s = state();
    s.current_loc[static_cast<std::size_t>(agent)] = to;
    if (from == to) return;
    AgentLeg& leg = s.agents[static_cast<std::size_t>(agent)];
    if (leg.active) {
        ++leg.realized;
        // [TURNAROUND]: the first real move on this leg closes the tax window.
        if (leg.first_move_tick < 0) {
            leg.first_move_tick = s.tick;
            s.summary.turnaround.add(s.tick - leg.start_tick);
        }
    }
}

inline void add_sample(const LegSample& sample) {
    Summary& summary = state().summary;
    if (sample.leg == LegKind::Pickup) {
        summary.pickup.add(sample);
    } else {
        summary.deliver.add(sample);
    }
}

inline void finish_current_leg(int agent) {
    if (!enabled() || agent < 0) return;
    ensure_agent(agent);
    AgentLeg& leg = state().agents[static_cast<std::size_t>(agent)];
    if (!leg.active) return;
    add_sample({leg.leg, leg.realized, leg.oracle});
    leg = AgentLeg();
}

inline void reach_waypoint(int agent, int task_id,
                           const std::vector<int>& locations,
                           int reached_idx, int next_idx_after) {
    if (!enabled()) return;
    ensure_agent(agent);
    AgentLeg& leg = state().agents[static_cast<std::size_t>(agent)];
    if (leg.active && leg.task_id == task_id && leg.next_idx == reached_idx) {
        add_sample({leg.leg, leg.realized, leg.oracle});
        leg = AgentLeg();
    }
    if (next_idx_after >= 0 &&
        next_idx_after < static_cast<int>(locations.size())) {
        const int start_loc = state().current_loc[static_cast<std::size_t>(agent)];
        start_leg(agent, task_id, locations, next_idx_after, start_loc);
    }
}

inline const Summary& current_summary() { return state().summary; }

inline void emit_one(std::ostream& out, const char* window,
                     const char* leg, const LegStats& stats) {
    out << "[ROUTE_EFF] window=" << window
        << " legs=" << leg
        << " n=" << stats.n()
        << " mean=" << std::fixed << std::setprecision(4) << stats.mean()
        << " p90=" << std::fixed << std::setprecision(4) << stats.p90()
        << "\n";
}

inline void emit_turnaround(std::ostream& out, const char* window,
                            const TurnaroundStats& stats) {
    out << "[TURNAROUND] window=" << window
        << " n=" << stats.n()
        << " mean=" << std::fixed << std::setprecision(4) << stats.mean()
        << " p90=" << stats.p90()
        << "\n";
}

inline void emit(std::ostream& out, const char* window = "all") {
    const Summary& s = current_summary();
    emit_one(out, window, "pickup", s.pickup);
    emit_one(out, window, "deliver", s.deliver);
    emit_turnaround(out, window, s.turnaround);
}

inline void emit_if_nonempty(std::ostream& out, const char* window = "all") {
    const Summary& s = current_summary();
    if (s.pickup.n() == 0 && s.deliver.n() == 0 && s.turnaround.n() == 0) return;
    emit(out, window);
}

struct DumpAtExit {
    ~DumpAtExit() {
        if (!enabled()) return;
        emit_if_nonempty(std::cerr);
    }
};

inline DumpAtExit& dump_at_exit() {
    static DumpAtExit d;
    return d;
}

inline void touch() {
    if (enabled()) (void)dump_at_exit();
}

}  // namespace DPFork::RouteEff
