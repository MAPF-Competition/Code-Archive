#pragma once

// Framework-free, single-writer oriented guide search.
//
// The primary objective is the caller-provided forward move cost plus flow
// prices. Rotations are the secondary objective and never alter that primary
// cost. The heuristic callback must be a lower bound in primary-cost units.
// The caller supplies only immutable callbacks; Scratch owns all mutable state
// and may be reused by one thread across searches.

#include <algorithm>
#include <cstdint>
#include <limits>
#include <utility>
#include <vector>

namespace DPFork::OrientedGuideSearch {

struct Grid {
    int rows = 0;
    int cols = 0;
    std::vector<std::uint8_t> walkable;
};

struct ForwardCost {
    int move = 1;
    int op_flow = 0;
    int vertex_flow = 0;
    double tie_breaker = 0.0;
};

struct Metrics {
    std::uint64_t expanded = 0;
    std::uint64_t generated = 0;
    std::size_t peak_open = 0;
    std::size_t state_capacity = 0;
};

struct Result {
    bool found = false;
    bool deadline_hit = false;
    int forward = 0;
    int rotations = 0;
    int actions = 0;
    long long move_cost = 0;
    long long op_flow = 0;
    long long vertex_flow = 0;
    std::vector<int> path;
    Metrics metrics;
};

namespace detail {

struct Record {
    long long move_cost = 0;
    long long op_flow = 0;
    long long vertex_flow = 0;
    int forward = 0;
    int rotations = 0;
    int parent = -1;
    double tie_breaker = 0.0;

    long long primary() const {
        return move_cost + op_flow + vertex_flow;
    }
};

struct QueueEntry {
    long long estimate = 0;
    long long primary = 0;
    int rotations = 0;
    double tie_breaker = 0.0;
    int state = -1;
};

struct QueueWorse {
    bool operator()(const QueueEntry& lhs, const QueueEntry& rhs) const {
        if (lhs.estimate != rhs.estimate)
            return lhs.estimate > rhs.estimate;
        if (lhs.primary != rhs.primary) return lhs.primary > rhs.primary;
        if (lhs.rotations != rhs.rotations)
            return lhs.rotations > rhs.rotations;
        if (lhs.tie_breaker != rhs.tie_breaker)
            return lhs.tie_breaker > rhs.tie_breaker;
        return lhs.state > rhs.state;
    }
};

inline bool improves(const Record& candidate, const Record& incumbent) {
    return candidate.primary() < incumbent.primary() ||
           (candidate.primary() == incumbent.primary() &&
            candidate.rotations < incumbent.rotations);
}

inline bool valid_grid(const Grid& grid) {
    if (grid.rows <= 0 || grid.cols <= 0) return false;
    const std::size_t cells = static_cast<std::size_t>(grid.rows) *
                              static_cast<std::size_t>(grid.cols);
    return cells <= static_cast<std::size_t>(
                        std::numeric_limits<int>::max() / 4) &&
           grid.walkable.size() == cells;
}

inline bool valid_cell(const Grid& grid, int cell) {
    return valid_grid(grid) && cell >= 0 &&
           cell < static_cast<int>(grid.walkable.size()) &&
           grid.walkable[static_cast<std::size_t>(cell)] != 0;
}

inline int forward_cell(const Grid& grid, int cell, int orientation) {
    const int row = cell / grid.cols;
    const int col = cell % grid.cols;
    const int next_row = row + (orientation == 1) - (orientation == 3);
    const int next_col = col + (orientation == 0) - (orientation == 2);
    if (next_row < 0 || next_row >= grid.rows || next_col < 0 ||
        next_col >= grid.cols) return -1;
    const int next = next_row * grid.cols + next_col;
    return valid_cell(grid, next) ? next : -1;
}

}  // namespace detail

class Scratch {
public:
    void begin(int states) {
        if (static_cast<int>(records_.size()) != states) {
            records_.resize(static_cast<std::size_t>(states));
            stamps_.assign(static_cast<std::size_t>(states), 0);
            generation_ = 0;
        }
        if (++generation_ == 0) {
            std::fill(stamps_.begin(), stamps_.end(), 0);
            generation_ = 1;
        }
        open_.clear();
    }

    bool seen(int state) const {
        return stamps_[static_cast<std::size_t>(state)] == generation_;
    }

    const detail::Record& record(int state) const {
        return records_[static_cast<std::size_t>(state)];
    }

    void write(int state, const detail::Record& record) {
        const std::size_t index = static_cast<std::size_t>(state);
        stamps_[index] = generation_;
        records_[index] = record;
    }

    void push(const detail::QueueEntry& entry) {
        open_.push_back(entry);
        std::push_heap(open_.begin(), open_.end(), detail::QueueWorse{});
    }

    detail::QueueEntry pop() {
        std::pop_heap(open_.begin(), open_.end(), detail::QueueWorse{});
        const detail::QueueEntry result = open_.back();
        open_.pop_back();
        return result;
    }

    const detail::QueueEntry& top() const { return open_.front(); }
    bool empty() const { return open_.empty(); }
    std::size_t open_size() const { return open_.size(); }

private:
    std::vector<detail::Record> records_;
    std::vector<std::uint32_t> stamps_;
    std::vector<detail::QueueEntry> open_;
    std::uint32_t generation_ = 0;
};

namespace detail {

template <typename ForwardFn, typename HeuristicFn, typename DeadlineFn>
class Runner {
public:
    Runner(const Grid& grid, int start, int orientation, int goal,
           Scratch& scratch, const ForwardFn& forward,
           const HeuristicFn& heuristic, const DeadlineFn& deadline)
        : grid_(grid), start_(start), orientation_(orientation), goal_(goal),
          scratch_(scratch), forward_(forward), heuristic_(heuristic),
          deadline_(deadline) {}

    Result run() {
        if (!valid_input()) return result_;
        if (deadline_()) return deadline_result();
        const int states = static_cast<int>(grid_.walkable.size()) * 4;
        scratch_.begin(states);
        result_.metrics.state_capacity = static_cast<std::size_t>(states);
        seed();
        while (!scratch_.empty()) {
            if (deadline_()) return deadline_result();
            if (best_goal_ >= 0 &&
                scratch_.top().estimate > best_goal_primary_) break;
            const QueueEntry current = scratch_.pop();
            if (stale(current)) continue;
            if (current.state / 4 == goal_) {
                consider_goal(current.state);
                continue;
            }
            ++result_.metrics.expanded;
            expand(current.state);
        }
        return finish();
    }

private:
    bool valid_input() const {
        return valid_cell(grid_, start_) && valid_cell(grid_, goal_) &&
               orientation_ >= 0 && orientation_ < 4;
    }

    Result deadline_result() {
        result_.deadline_hit = true;
        return result_;
    }

    void seed() {
        const int root = start_ * 4 + orientation_;
        scratch_.write(root, Record{});
        push(root, Record{});
        result_.metrics.generated = 1;
    }

    bool stale(const QueueEntry& entry) const {
        if (!scratch_.seen(entry.state)) return true;
        const Record& record = scratch_.record(entry.state);
        return entry.primary != record.primary() ||
               entry.rotations != record.rotations;
    }

    void push(int state, const Record& record) {
        const int cell = state / 4;
        const int orientation = state & 3;
        const int raw_h = heuristic_(cell, orientation);
        const long long h = raw_h > 0 ? raw_h : 0;
        scratch_.push({record.primary() + h, record.primary(),
                       record.rotations, record.tie_breaker, state});
        result_.metrics.peak_open =
            std::max(result_.metrics.peak_open, scratch_.open_size());
    }

    void relax(int state, const Record& candidate) {
        if (scratch_.seen(state) &&
            !improves(candidate, scratch_.record(state))) return;
        scratch_.write(state, candidate);
        push(state, candidate);
        ++result_.metrics.generated;
    }

    void expand(int state) {
        const Record current = scratch_.record(state);
        const int cell = state / 4;
        const int orientation = state & 3;
        relax_rotation(cell * 4 + ((orientation + 1) & 3), state, current);
        relax_rotation(cell * 4 + ((orientation + 3) & 3), state, current);
        const int next = forward_cell(grid_, cell, orientation);
        if (next >= 0) relax_forward(next, orientation, state, current);
    }

    void relax_rotation(int next_state, int parent, Record candidate) {
        ++candidate.rotations;
        candidate.parent = parent;
        candidate.tie_breaker = 0.0;
        relax(next_state, candidate);
    }

    void relax_forward(int next, int orientation, int parent,
                       Record candidate) {
        const int from = parent / 4;
        const ForwardCost edge = forward_(from, next, orientation);
        if (edge.move < 1 || edge.op_flow < 0 || edge.vertex_flow < 0) return;
        candidate.move_cost += edge.move;
        candidate.op_flow += edge.op_flow;
        candidate.vertex_flow += edge.vertex_flow;
        ++candidate.forward;
        candidate.parent = parent;
        candidate.tie_breaker = edge.tie_breaker;
        relax(next * 4 + orientation, candidate);
    }

    void consider_goal(int state) {
        const Record& candidate = scratch_.record(state);
        if (best_goal_ < 0 || candidate.primary() < best_goal_primary_ ||
            (candidate.primary() == best_goal_primary_ &&
             candidate.rotations < best_goal_rotations_)) {
            best_goal_ = state;
            best_goal_primary_ = candidate.primary();
            best_goal_rotations_ = candidate.rotations;
        }
    }

    Result finish() {
        if (best_goal_ < 0) return result_;
        const Record& goal = scratch_.record(best_goal_);
        result_.found = true;
        result_.forward = goal.forward;
        result_.rotations = goal.rotations;
        result_.actions = goal.forward + goal.rotations;
        result_.move_cost = goal.move_cost;
        result_.op_flow = goal.op_flow;
        result_.vertex_flow = goal.vertex_flow;
        reconstruct();
        return result_;
    }

    void reconstruct() {
        std::vector<int> reversed;
        for (int state = best_goal_; state >= 0;
             state = scratch_.record(state).parent) {
            const int cell = state / 4;
            if (reversed.empty() || reversed.back() != cell)
                reversed.push_back(cell);
        }
        result_.path.assign(reversed.rbegin(), reversed.rend());
    }

    const Grid& grid_;
    int start_;
    int orientation_;
    int goal_;
    Scratch& scratch_;
    const ForwardFn& forward_;
    const HeuristicFn& heuristic_;
    const DeadlineFn& deadline_;
    Result result_;
    int best_goal_ = -1;
    long long best_goal_primary_ = std::numeric_limits<long long>::max();
    int best_goal_rotations_ = std::numeric_limits<int>::max();
};

}  // namespace detail

template <typename ForwardFn, typename HeuristicFn, typename DeadlineFn>
Result find_path(const Grid& grid, int start, int orientation, int goal,
                 Scratch& scratch, const ForwardFn& forward,
                 const HeuristicFn& heuristic, const DeadlineFn& deadline) {
    return detail::Runner<ForwardFn, HeuristicFn, DeadlineFn>(
        grid, start, orientation, goal, scratch, forward, heuristic,
        deadline).run();
}

}  // namespace DPFork::OrientedGuideSearch
