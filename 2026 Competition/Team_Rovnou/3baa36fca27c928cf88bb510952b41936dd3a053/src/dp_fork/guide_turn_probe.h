#pragma once

// Read-only guide-turn counterfactual core.
//
// Production planning only records completed guide paths. The exact
// (cell,orientation) reference below is intentionally an offline diagnostic:
// running it inside the 1000 ms planning window would reduce guide supply and
// invalidate the measurement it is meant to explain.

#include <cstdint>
#include <cstdlib>
#include <limits>
#include <queue>
#include <string>
#include <utility>
#include <vector>

namespace DPFork::GuideTurnProbe {

struct Grid {
    int rows = 0;
    int cols = 0;
    std::vector<std::uint8_t> walkable;
};

struct PathCost {
    int forward = 0;
    int rotations = 0;
    bool reachable = false;

    int action_ticks() const {
        return reachable ? forward + rotations : -1;
    }
};

struct SearchMetrics {
    std::uint64_t expanded = 0;
    std::uint64_t generated = 0;
    std::size_t peak_open = 0;
    std::size_t state_capacity = 0;
};

struct ExactResult {
    PathCost cost;
    SearchMetrics metrics;
};

struct Receipt {
    bool received = false;
    int excess_rotations = 0;
    int length_delta = 0;
    int action_delta = 0;
};

struct GuideEvent {
    int tick = -1;
    int agent = -1;
    int start = -1;
    int start_orientation = -1;
    int goal = -1;
    int g = 0;
    int op_flow = 0;
    int vertex_flow = 0;
    std::size_t sequence = 0;
    std::vector<int> path;
};

struct ExecEvent {
    int tick = -1;
    int agent = -1;
    int location = -1;
    int orientation = -1;
    int command = -1;
    int goal = -1;
    int staged_action = -1;
    int counter = -1;
    std::size_t sequence = 0;
};

inline bool valid_grid(const Grid& grid) {
    if (grid.rows <= 0 || grid.cols <= 0) return false;
    const auto cells = static_cast<std::size_t>(grid.rows) *
                       static_cast<std::size_t>(grid.cols);
    return grid.walkable.size() == cells;
}

inline bool valid_cell(const Grid& grid, int cell) {
    return valid_grid(grid) && cell >= 0 &&
           cell < static_cast<int>(grid.walkable.size()) &&
           grid.walkable[static_cast<std::size_t>(cell)] != 0;
}

inline int quarter_turns(int from, int to) {
    if (from < 0 || from > 3 || to < 0 || to > 3) return -1;
    const int clockwise = (to - from + 4) & 3;
    return clockwise <= 2 ? clockwise : 4 - clockwise;
}

inline int direction_between(int from, int to, const Grid& grid) {
    if (!valid_cell(grid, from) || !valid_cell(grid, to)) return -1;
    const int from_row = from / grid.cols;
    const int from_col = from % grid.cols;
    const int to_row = to / grid.cols;
    const int to_col = to % grid.cols;
    if (to_row == from_row && to_col == from_col + 1) return 0;
    if (to_row == from_row + 1 && to_col == from_col) return 1;
    if (to_row == from_row && to_col == from_col - 1) return 2;
    if (to_row == from_row - 1 && to_col == from_col) return 3;
    return -1;
}

inline PathCost path_cost(const std::vector<int>& path,
                          int start_orientation, const Grid& grid) {
    if (path.empty() || start_orientation < 0 || start_orientation > 3 ||
        !valid_cell(grid, path.front())) {
        return {};
    }
    PathCost result{0, 0, true};
    int orientation = start_orientation;
    for (std::size_t i = 1; i < path.size(); ++i) {
        const int direction = direction_between(path[i - 1], path[i], grid);
        if (direction < 0) return {};
        result.rotations += quarter_turns(orientation, direction);
        ++result.forward;
        orientation = direction;
    }
    return result;
}

namespace detail {

struct QueueNode {
    int actions = 0;
    int rotations = 0;
    int state = -1;
};

struct QueueGreater {
    bool operator()(const QueueNode& lhs, const QueueNode& rhs) const {
        if (lhs.actions != rhs.actions) return lhs.actions > rhs.actions;
        if (lhs.rotations != rhs.rotations)
            return lhs.rotations > rhs.rotations;
        return lhs.state > rhs.state;
    }
};

inline bool improves(int actions, int rotations, int old_actions,
                     int old_rotations) {
    return actions < old_actions ||
           (actions == old_actions && rotations < old_rotations);
}

inline int forward_cell(const Grid& grid, int cell, int orientation) {
    const int row = cell / grid.cols;
    const int col = cell % grid.cols;
    int next_row = row;
    int next_col = col;
    if (orientation == 0) ++next_col;
    else if (orientation == 1) ++next_row;
    else if (orientation == 2) --next_col;
    else --next_row;
    if (next_row < 0 || next_row >= grid.rows ||
        next_col < 0 || next_col >= grid.cols) {
        return -1;
    }
    const int next = next_row * grid.cols + next_col;
    return valid_cell(grid, next) ? next : -1;
}

inline int search_state_count(const Grid& grid, int start,
                              int start_orientation, int goal) {
    if (!valid_cell(grid, start) || !valid_cell(grid, goal) ||
        start_orientation < 0 || start_orientation > 3) {
        return -1;
    }
    if (grid.walkable.size() >
        static_cast<std::size_t>(std::numeric_limits<int>::max() / 4)) {
        return -1;
    }
    return static_cast<int>(grid.walkable.size()) * 4;
}

}  // namespace detail

inline ExactResult exact_fastest_actions(const Grid& grid, int start,
                                         int start_orientation, int goal) {
    const int states = detail::search_state_count(
        grid, start, start_orientation, goal);
    if (states < 0) return {};
    const int infinity = std::numeric_limits<int>::max() / 4;
    std::vector<int> best_actions(static_cast<std::size_t>(states), infinity);
    std::vector<int> best_rotations(static_cast<std::size_t>(states), infinity);
    std::priority_queue<detail::QueueNode, std::vector<detail::QueueNode>,
                        detail::QueueGreater> open;
    const int root = start * 4 + start_orientation;
    best_actions[root] = 0;
    best_rotations[root] = 0;
    open.push({0, 0, root});
    SearchMetrics metrics{0, 1, 1, static_cast<std::size_t>(states)};

    const auto relax = [&](int state, int actions, int rotations,
                           auto& queue) {
        if (!detail::improves(actions, rotations, best_actions[state],
                              best_rotations[state])) return;
        best_actions[state] = actions;
        best_rotations[state] = rotations;
        queue.push({actions, rotations, state});
        ++metrics.generated;
        metrics.peak_open = std::max(metrics.peak_open, queue.size());
    };
    while (!open.empty()) {
        const detail::QueueNode current = open.top();
        open.pop();
        if (current.actions != best_actions[current.state] ||
            current.rotations != best_rotations[current.state]) continue;
        ++metrics.expanded;
        const int cell = current.state / 4;
        const int orientation = current.state & 3;
        if (cell == goal) {
            return {{current.actions - current.rotations,
                     current.rotations, true}, metrics};
        }
        relax(cell * 4 + ((orientation + 1) & 3), current.actions + 1,
              current.rotations + 1, open);
        relax(cell * 4 + ((orientation + 3) & 3), current.actions + 1,
              current.rotations + 1, open);
        const int next = detail::forward_cell(grid, cell, orientation);
        if (next >= 0)
            relax(next * 4 + orientation, current.actions + 1,
                  current.rotations, open);
    }
    return {{}, metrics};
}

inline Receipt make_receipt(const PathCost& current, const PathCost& exact,
                            int planned_first_action, int executor_action,
                            bool guide_valid) {
    if (!guide_valid || !current.reachable || !exact.reachable ||
        current.forward == 0 ||
        planned_first_action != executor_action) {
        return {};
    }
    return {true, current.rotations - exact.rotations,
            current.forward - exact.forward,
            current.action_ticks() - exact.action_ticks()};
}

inline bool integer_field(const std::string& line, const char* key, int& out) {
    const std::string marker = std::string("\"") + key + "\":";
    const std::size_t pos = line.find(marker);
    if (pos == std::string::npos) return false;
    const char* begin = line.c_str() + pos + marker.size();
    char* end = nullptr;
    const long value = std::strtol(begin, &end, 10);
    if (end == begin || value < std::numeric_limits<int>::min() ||
        value > std::numeric_limits<int>::max()) return false;
    out = static_cast<int>(value);
    return true;
}

inline bool integer_array_field(const std::string& line, const char* key,
                                std::vector<int>& out) {
    const std::string marker = std::string("\"") + key + "\":[";
    std::size_t pos = line.find(marker);
    if (pos == std::string::npos) return false;
    pos += marker.size();
    std::vector<int> parsed;
    while (pos < line.size() && line[pos] != ']') {
        char* end = nullptr;
        const long value = std::strtol(line.c_str() + pos, &end, 10);
        if (end == line.c_str() + pos ||
            value < std::numeric_limits<int>::min() ||
            value > std::numeric_limits<int>::max()) return false;
        parsed.push_back(static_cast<int>(value));
        pos = static_cast<std::size_t>(end - line.c_str());
        if (pos >= line.size()) return false;
        if (line[pos] == ',') ++pos;
        else if (line[pos] != ']') return false;
    }
    if (pos >= line.size() || line[pos] != ']') return false;
    out = std::move(parsed);
    return true;
}

inline bool parse_guide_event(const std::string& line, GuideEvent& event) {
    if (line.find("\"layer\":\"guide\"") == std::string::npos ||
        line.find("\"event\":\"path\"") == std::string::npos) return false;
    GuideEvent parsed;
    if (!integer_field(line, "tick", parsed.tick) ||
        !integer_field(line, "agent", parsed.agent) ||
        !integer_field(line, "start", parsed.start) ||
        !integer_field(line, "start_ori", parsed.start_orientation) ||
        !integer_field(line, "goal", parsed.goal) ||
        !integer_field(line, "g", parsed.g) ||
        !integer_field(line, "op_flow", parsed.op_flow) ||
        !integer_field(line, "vertex_flow", parsed.vertex_flow) ||
        !integer_array_field(line, "path", parsed.path)) return false;
    event = std::move(parsed);
    return true;
}

inline bool parse_exec_event(const std::string& line, int cols,
                             ExecEvent& event) {
    if (cols <= 0 ||
        line.find("\"layer\":\"exec\"") == std::string::npos ||
        line.find("\"event\":\"tick\"") == std::string::npos) return false;
    ExecEvent parsed;
    int x = -1;
    int y = -1;
    if (!integer_field(line, "tick", parsed.tick) ||
        !integer_field(line, "agent", parsed.agent) ||
        !integer_field(line, "x", x) || !integer_field(line, "y", y) ||
        !integer_field(line, "ori", parsed.orientation) ||
        !integer_field(line, "cmd", parsed.command) ||
        !integer_field(line, "counter", parsed.counter) ||
        !integer_field(line, "goal", parsed.goal) ||
        !integer_field(line, "act", parsed.staged_action) || x < 0 || y < 0)
        return false;
    parsed.location = y * cols + x;
    event = parsed;
    return true;
}

inline int first_action(int orientation, int current_loc, int selected_loc,
                        const Grid& grid) {
    if (orientation < 0 || orientation > 3) return -1;
    if (current_loc == selected_loc) return 3;  // W
    const int direction = direction_between(current_loc, selected_loc, grid);
    if (direction < 0) return -1;
    const int clockwise = (direction - orientation + 4) & 3;
    if (clockwise == 0) return 0;  // FW
    if (clockwise == 3) return 2;  // CCR
    return 1;                      // CR, including the deterministic 180 case
}

inline int guide_action_at(const std::vector<int>& path, int location,
                           int orientation, const Grid& grid) {
    int match = -1;
    bool found = false;
    for (std::size_t i = 0; i + 1 < path.size(); ++i) {
        if (path[i] != location) continue;
        if (found) return -1;
        found = true;
        match = first_action(orientation, path[i], path[i + 1], grid);
    }
    return match;
}

inline bool is_executor_action_start(const ExecEvent& executed) {
    constexpr int kGo = 0;
    constexpr int kForward = 0;
    constexpr int kCounterClockwise = 2;
    return executed.command == kGo && executed.counter == 0 &&
           executed.staged_action >= kForward &&
           executed.staged_action <= kCounterClockwise;
}

inline int received_guide_index(const std::vector<GuideEvent>& guides,
                                const ExecEvent& executed, const Grid& grid,
                                int& planned_action) {
    planned_action = -1;
    if (!is_executor_action_start(executed)) return -1;
    for (int i = static_cast<int>(guides.size()) - 1; i >= 0; --i) {
        const GuideEvent& guide = guides[static_cast<std::size_t>(i)];
        if (guide.sequence >= executed.sequence || guide.goal != executed.goal)
            continue;
        const int action = guide_action_at(
            guide.path, executed.location, executed.orientation, grid);
        if (action < 0) continue;
        if (action != executed.staged_action) return -1;
        planned_action = action;
        return i;
    }
    return -1;
}

inline std::string guide_path_data(int start, int start_orientation, int goal,
                                   int g, int op_flow, int vertex_flow,
                                   const std::vector<int>& path) {
    std::string data = "\"start\":" + std::to_string(start) +
                       ",\"start_ori\":" +
                           std::to_string(start_orientation) +
                       ",\"goal\":" + std::to_string(goal) +
                       ",\"g\":" + std::to_string(g) +
                       ",\"op_flow\":" + std::to_string(op_flow) +
                       ",\"vertex_flow\":" + std::to_string(vertex_flow) +
                       ",\"path\":[";
    for (std::size_t i = 0; i < path.size(); ++i) {
        if (i != 0) data += ',';
        data += std::to_string(path[i]);
    }
    data += ']';
    return data;
}

}  // namespace DPFork::GuideTurnProbe
