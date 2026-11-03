#pragma once

// Exact whole-route optimization over (cell, orientation) states.
//
// Move price may spend the incumbent's saved rotations only when the combined
// weighted action cost does not increase. Forward distance may use the same
// search envelope, but it is not the objective because move prices are not
// necessarily uniform.
// Dynamic edge and vertex flow prices are independent hard ceilings: reducing
// turns must not buy a more congested route. Among feasible routes the objective
// is lexicographic: weighted action cost, rotations, then legacy primary cost.
// Multiple non-dominated labels are retained for each state because no single
// record can represent these resource tradeoffs.

#include <algorithm>
#include <cstdint>
#include <limits>
#include <tuple>
#include <utility>
#include <vector>

#include "oriented_guide_search.h"

namespace DPFork::OrientedRouteFrontier {

namespace Search = OrientedGuideSearch;

struct Budget {
    long long move_limit = 0;
    long long op_flow_limit = 0;
    long long vertex_flow_limit = 0;
    int forward_limit = 0;
};

namespace detail {

struct Label {
    int state = -1;
    int parent = -1;
    long long move_cost = 0;
    long long op_flow = 0;
    long long vertex_flow = 0;
    int forward = 0;
    int rotations = 0;
    bool active = true;

    long long primary() const {
        return move_cost + op_flow + vertex_flow;
    }

    long long weighted_action_cost() const {
        const long long rotation_cost = rotations;
        if (move_cost >
            std::numeric_limits<long long>::max() - rotation_cost)
            return std::numeric_limits<long long>::max();
        return move_cost + rotation_cost;
    }

    int actions() const { return forward + rotations; }
};

struct QueueEntry {
    long long weighted_action_cost = 0;
    int rotations = 0;
    long long primary = 0;
    int state = -1;
    int label = -1;
};

struct QueueWorse {
    bool operator()(const QueueEntry& lhs, const QueueEntry& rhs) const {
        return std::tie(lhs.weighted_action_cost, lhs.rotations, lhs.primary,
                        lhs.state, lhs.label) >
               std::tie(rhs.weighted_action_cost, rhs.rotations, rhs.primary,
                        rhs.state, rhs.label);
    }
};

inline bool within_budget(const Label& label, const Budget& budget) {
    return label.move_cost <= budget.move_limit &&
           label.op_flow <= budget.op_flow_limit &&
           label.vertex_flow <= budget.vertex_flow_limit &&
           label.forward <= budget.forward_limit;
}

inline bool dominates(const Label& lhs, const Label& rhs) {
    const bool no_worse =
        lhs.weighted_action_cost() <= rhs.weighted_action_cost() &&
        lhs.rotations <= rhs.rotations && lhs.move_cost <= rhs.move_cost &&
        lhs.op_flow <= rhs.op_flow && lhs.vertex_flow <= rhs.vertex_flow &&
        lhs.forward <= rhs.forward;
    const bool strict =
        lhs.weighted_action_cost() < rhs.weighted_action_cost() ||
        lhs.rotations < rhs.rotations || lhs.move_cost < rhs.move_cost ||
        lhs.op_flow < rhs.op_flow || lhs.vertex_flow < rhs.vertex_flow ||
        lhs.forward < rhs.forward;
    return no_worse && strict;
}

inline bool equivalent(const Label& lhs, const Label& rhs) {
    return lhs.weighted_action_cost() == rhs.weighted_action_cost() &&
           lhs.rotations == rhs.rotations &&
           lhs.move_cost == rhs.move_cost && lhs.op_flow == rhs.op_flow &&
           lhs.vertex_flow == rhs.vertex_flow && lhs.forward == rhs.forward;
}

inline auto objective(const Label& label) {
    return std::make_tuple(label.weighted_action_cost(), label.rotations,
                           label.primary(), label.state);
}

inline long long saturating_add(long long lhs, long long rhs) {
    if (rhs > 0 && lhs > std::numeric_limits<long long>::max() - rhs)
        return std::numeric_limits<long long>::max();
    return lhs + rhs;
}

inline long long result_primary(const Search::Result& result) {
    return saturating_add(
        saturating_add(result.move_cost, result.op_flow),
        result.vertex_flow);
}

inline long long result_weighted_action_cost(const Search::Result& result) {
    return saturating_add(result.move_cost, result.rotations);
}

inline bool improves_result(const Search::Result& candidate,
                            const Search::Result& incumbent) {
    return std::make_tuple(result_weighted_action_cost(candidate),
                           candidate.rotations,
                           result_primary(candidate)) <
           std::make_tuple(result_weighted_action_cost(incumbent),
                           incumbent.rotations,
                           result_primary(incumbent));
}

}  // namespace detail

class Scratch {
public:
    void begin(int states) {
        frontiers_.assign(static_cast<std::size_t>(states), {});
        labels_.clear();
        open_.clear();
    }

    int add(const detail::Label& label) {
        const int index = static_cast<int>(labels_.size());
        labels_.push_back(label);
        frontiers_[static_cast<std::size_t>(label.state)].push_back(index);
        return index;
    }

    detail::Label& label(int index) {
        return labels_[static_cast<std::size_t>(index)];
    }

    const detail::Label& label(int index) const {
        return labels_[static_cast<std::size_t>(index)];
    }

    const std::vector<int>& frontier(int state) const {
        return frontiers_[static_cast<std::size_t>(state)];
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
    std::vector<std::vector<int>> frontiers_;
    std::vector<detail::Label> labels_;
    std::vector<detail::QueueEntry> open_;
};

namespace detail {

template <typename ForwardFn, typename DeadlineFn>
class Runner {
public:
    Runner(const Search::Grid& grid, int start, int orientation, int goal,
           Budget budget, Scratch& scratch, const ForwardFn& forward,
           const DeadlineFn& deadline)
        : grid_(grid), start_(start), orientation_(orientation), goal_(goal),
          budget_(budget), scratch_(scratch), forward_(forward),
          deadline_(deadline) {}

    Search::Result run() {
        if (!valid_input()) return result_;
        if (deadline_()) return deadline_result();
        const int states = static_cast<int>(grid_.walkable.size()) * 4;
        scratch_.begin(states);
        result_.metrics.state_capacity = static_cast<std::size_t>(states);
        seed();
        while (!scratch_.empty()) {
            if (deadline_()) return deadline_result();
            if (past_best_goal()) break;
            const QueueEntry current = scratch_.pop();
            if (!scratch_.label(current.label).active) continue;
            if (current.state / 4 == goal_) {
                consider_goal(current.label);
                continue;
            }
            ++result_.metrics.expanded;
            expand(current.label);
        }
        return finish();
    }

private:
    bool valid_input() const {
        return Search::detail::valid_cell(grid_, start_) &&
               Search::detail::valid_cell(grid_, goal_) &&
               orientation_ >= 0 && orientation_ < 4 &&
               budget_.move_limit >= 0 && budget_.op_flow_limit >= 0 &&
               budget_.vertex_flow_limit >= 0 &&
               budget_.forward_limit >= 0;
    }

    Search::Result deadline_result() {
        result_.deadline_hit = true;
        return result_;
    }

    void seed() {
        Label root;
        root.state = start_ * 4 + orientation_;
        const int index = scratch_.add(root);
        push(index);
        result_.metrics.generated = 1;
    }

    bool past_best_goal() const {
        return best_goal_ >= 0 &&
               scratch_.top().weighted_action_cost >
                   scratch_.label(best_goal_).weighted_action_cost();
    }

    void push(int index) {
        const Label& label = scratch_.label(index);
        scratch_.push({label.weighted_action_cost(), label.rotations,
                       label.primary(), label.state, index});
        result_.metrics.peak_open =
            std::max(result_.metrics.peak_open, scratch_.open_size());
    }

    bool rejected(const Label& candidate) const {
        if (!within_budget(candidate, budget_)) return true;
        for (const int index : scratch_.frontier(candidate.state)) {
            const Label& incumbent = scratch_.label(index);
            if (!incumbent.active) continue;
            if (dominates(incumbent, candidate) ||
                equivalent(incumbent, candidate)) return true;
        }
        return false;
    }

    void remove_dominated(const Label& candidate) {
        for (const int index : scratch_.frontier(candidate.state)) {
            Label& incumbent = scratch_.label(index);
            if (incumbent.active && dominates(candidate, incumbent))
                incumbent.active = false;
        }
    }

    void relax(const Label& candidate) {
        if (rejected(candidate)) return;
        remove_dominated(candidate);
        const int index = scratch_.add(candidate);
        push(index);
        ++result_.metrics.generated;
    }

    void expand(int label_index) {
        const Label current = scratch_.label(label_index);
        const int cell = current.state / 4;
        const int orientation = current.state & 3;
        relax_rotation(current, label_index, (orientation + 1) & 3);
        relax_rotation(current, label_index, (orientation + 3) & 3);
        const int next =
            Search::detail::forward_cell(grid_, cell, orientation);
        if (next >= 0)
            relax_forward(current, label_index, next, orientation);
    }

    void relax_rotation(Label candidate, int parent, int orientation) {
        candidate.state = (candidate.state / 4) * 4 + orientation;
        candidate.parent = parent;
        ++candidate.rotations;
        relax(candidate);
    }

    void relax_forward(Label candidate, int parent, int next,
                       int orientation) {
        const int from = candidate.state / 4;
        const Search::ForwardCost edge = forward_(from, next, orientation);
        if (edge.move < 1 || edge.op_flow < 0 || edge.vertex_flow < 0) return;
        candidate.state = next * 4 + orientation;
        candidate.parent = parent;
        candidate.move_cost += edge.move;
        candidate.op_flow += edge.op_flow;
        candidate.vertex_flow += edge.vertex_flow;
        ++candidate.forward;
        relax(candidate);
    }

    void consider_goal(int index) {
        if (best_goal_ < 0 ||
            objective(scratch_.label(index)) <
                objective(scratch_.label(best_goal_)))
            best_goal_ = index;
    }

    Search::Result finish() {
        if (best_goal_ < 0) return result_;
        const Label& goal = scratch_.label(best_goal_);
        result_.found = true;
        result_.forward = goal.forward;
        result_.rotations = goal.rotations;
        result_.actions = goal.actions();
        result_.move_cost = goal.move_cost;
        result_.op_flow = goal.op_flow;
        result_.vertex_flow = goal.vertex_flow;
        reconstruct();
        return result_;
    }

    void reconstruct() {
        std::vector<int> reversed;
        for (int index = best_goal_; index >= 0;
             index = scratch_.label(index).parent) {
            const int cell = scratch_.label(index).state / 4;
            if (reversed.empty() || reversed.back() != cell)
                reversed.push_back(cell);
        }
        result_.path.assign(reversed.rbegin(), reversed.rend());
    }

    const Search::Grid& grid_;
    int start_;
    int orientation_;
    int goal_;
    Budget budget_;
    Scratch& scratch_;
    const ForwardFn& forward_;
    const DeadlineFn& deadline_;
    Search::Result result_;
    int best_goal_ = -1;
};

}  // namespace detail

template <typename ForwardFn, typename DeadlineFn>
Search::Result find_path(const Search::Grid& grid, int start,
                         int orientation, int goal, Budget budget,
                         Scratch& scratch, const ForwardFn& forward,
                         const DeadlineFn& deadline) {
    return detail::Runner<ForwardFn, DeadlineFn>(
        grid, start, orientation, goal, budget, scratch, forward,
        deadline).run();
}

inline Budget budget_from_incumbent(const Search::Result& incumbent) {
    const long long rotation_budget = std::max(0, incumbent.rotations);
    const long long forward_budget =
        static_cast<long long>(std::max(0, incumbent.forward)) +
        rotation_budget;
    return {detail::saturating_add(
                std::max<long long>(0, incumbent.move_cost), rotation_budget),
            std::max<long long>(0, incumbent.op_flow),
            std::max<long long>(0, incumbent.vertex_flow),
            static_cast<int>(std::min<long long>(
                std::numeric_limits<int>::max(), forward_budget))};
}

template <typename ForwardFn, typename DeadlineFn>
Search::Result refine_path(const Search::Grid& grid, int start,
                           int orientation, int goal,
                           const Search::Result& incumbent, Scratch& scratch,
                           const ForwardFn& forward,
                           const DeadlineFn& deadline) {
    if (!incumbent.found || incumbent.deadline_hit || incumbent.forward < 0 ||
        incumbent.rotations < 0 || incumbent.move_cost < 0 ||
        incumbent.op_flow < 0 || incumbent.vertex_flow < 0)
        return incumbent;
    const Search::Result candidate = find_path(
        grid, start, orientation, goal, budget_from_incumbent(incumbent),
        scratch, forward, deadline);
    if (!candidate.found || candidate.deadline_hit ||
        !detail::improves_result(candidate, incumbent))
        return incumbent;
    return candidate;
}

}  // namespace DPFork::OrientedRouteFrontier
