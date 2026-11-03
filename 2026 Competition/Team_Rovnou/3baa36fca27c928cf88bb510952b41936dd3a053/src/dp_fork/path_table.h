#pragma once

#include <algorithm>
#include <cstdint>
#include <vector>

#include "lacam_grid.h"
#include "lacam_state.h"

namespace DPFork {
namespace WLns {

namespace L = ::DPFork::Lacam;
using Path = std::vector<L::State>;

// Location-major reservation table with touched-slot clearing. It provides the
// data layer the winner-style PP/ALNS repair needs: O(1) vertex/swap constraint
// checks, O(path) insert/delete, exact total conflict pairs, and conflict-agent
// extraction without rebuilding the whole joint plan.
class PathTable {
   public:
    PathTable() = default;

    void reset(const L::Grid& grid, int window, int agents) {
        if (grid_ == &grid && cells_ == grid.cells() && window_ == window &&
            agents_ == agents) {
            clear();
            return;
        }
        grid_ = &grid;
        cells_ = grid.cells();
        window_ = window;
        agents_ = agents;
        const std::size_t vertex_slots =
            static_cast<std::size_t>(cells_) * (window_ + 1);
        const std::size_t edge_slots =
            static_cast<std::size_t>(cells_) * window_ * 4;
        head_vertex_.assign(vertex_slots, -1);
        vertex_count_.assign(vertex_slots, 0);
        vertex_touched_.assign(vertex_slots, 0);
        head_edge_.assign(edge_slots, -1);
        edge_count_.assign(edge_slots, 0);
        edge_touched_.assign(edge_slots, 0);
        next_vertex_.assign(static_cast<std::size_t>(agents_) * (window_ + 1), -1);
        next_edge_.assign(static_cast<std::size_t>(agents_) * window_, -1);
        touched_vertices_.clear();
        touched_edges_.clear();
        vertex_pairs_ = 0;
        swap_pairs_ = 0;
    }

    void clear() {
        for (std::size_t idx : touched_vertices_) {
            head_vertex_[idx] = -1;
            vertex_count_[idx] = 0;
            vertex_touched_[idx] = 0;
        }
        for (std::size_t idx : touched_edges_) {
            head_edge_[idx] = -1;
            edge_count_[idx] = 0;
            edge_touched_[idx] = 0;
        }
        touched_vertices_.clear();
        touched_edges_.clear();
        std::fill(next_vertex_.begin(), next_vertex_.end(), -1);
        std::fill(next_edge_.begin(), next_edge_.end(), -1);
        vertex_pairs_ = 0;
        swap_pairs_ = 0;
    }

    int window() const { return window_; }
    int cells() const { return cells_; }
    std::size_t vertex_slots() const { return vertex_count_.size(); }
    std::size_t edge_slots() const { return edge_count_.size(); }
    long long total_conflicts() const { return vertex_pairs_ + swap_pairs_; }

    int vertex_count(int t, int loc) const {
        if (!valid_vertex(t, loc)) return 0;
        return vertex_count_[vertex_at(t, loc)];
    }

    int edge_count(int t, int from, int dir) const {
        if (!valid_edge(t, from, dir)) return 0;
        return edge_count_[edge_at(t, from, dir)];
    }

    int opposing_edge_count(int t, int from, int to) const {
        if (from == to || !valid_time(t, false)) return 0;
        const int dir = move_dir(from, to);
        if (dir < 0) return 0;
        return edge_count(t, to, (dir + 2) & 3);
    }

    bool constrained_vertex(int t, int loc) const {
        return vertex_count(t, loc) > 0;
    }

    bool constrained_move(int t, int from, int to) const {
        return to != from && opposing_edge_count(t, from, to) > 0;
    }

    void insert_path(int agent, const Path& path) {
        const int horizon = std::min(window_, static_cast<int>(path.size()) - 1);
        for (int t = 0; t <= horizon; ++t) insert_vertex(agent, t, path[t].loc);
        for (int t = horizon + 1; t <= window_; ++t)
            insert_vertex(agent, t, path[horizon].loc);
        for (int t = 0; t < window_; ++t) {
            const L::State from = path[std::min(t, horizon)];
            const L::State to = path[std::min(t + 1, horizon)];
            insert_edge(agent, t, from.loc, to.loc);
        }
    }

    void delete_path(int agent, const Path& path) {
        const int horizon = std::min(window_, static_cast<int>(path.size()) - 1);
        for (int t = 0; t <= horizon; ++t) delete_vertex(agent, t, path[t].loc);
        for (int t = horizon + 1; t <= window_; ++t)
            delete_vertex(agent, t, path[horizon].loc);
        for (int t = 0; t < window_; ++t) {
            const L::State from = path[std::min(t, horizon)];
            const L::State to = path[std::min(t + 1, horizon)];
            delete_edge(agent, t, from.loc, to.loc);
        }
    }

    long long path_conflicts(const Path& path) const {
        return path_conflicts_impl(path, -1);
    }

    long long path_conflicts_for_agent(int agent, const Path& path) const {
        return path_conflicts_impl(path, agent);
    }

    std::vector<int> conflicting_agents(const Path& path, int ignore_agent = -1) const {
        std::vector<int> out;
        if (agents_ <= 0) return out;
        std::vector<std::uint8_t> seen(static_cast<std::size_t>(agents_), 0);
        auto add_agent = [&](int a) {
            if (a < 0 || a == ignore_agent || a >= agents_ || seen[a]) return;
            seen[a] = 1;
            out.push_back(a);
        };
        const int horizon = std::min(window_, static_cast<int>(path.size()) - 1);
        for (int t = 0; t <= window_; ++t) {
            const int loc = path[std::min(t, horizon)].loc;
            for_each_vertex_agent(t, loc, add_agent);
            if (t < window_) {
                const L::State from = path[std::min(t, horizon)];
                const L::State to = path[std::min(t + 1, horizon)];
                for_each_opposing_edge_agent(t, from.loc, to.loc, add_agent);
            }
        }
        return out;
    }

   private:
    bool valid_time(int t, bool include_window) const {
        return t >= 0 && (include_window ? t <= window_ : t < window_);
    }
    bool valid_vertex(int t, int loc) const {
        return valid_time(t, true) && loc >= 0 && loc < cells_;
    }
    bool valid_edge(int t, int from, int dir) const {
        return valid_time(t, false) && from >= 0 && from < cells_ && dir >= 0 &&
               dir < 4;
    }
    std::size_t vertex_at(int t, int loc) const {
        return static_cast<std::size_t>(loc) * (window_ + 1) + t;
    }
    std::size_t edge_at(int t, int from, int dir) const {
        return (static_cast<std::size_t>(from) * window_ + t) * 4 +
               static_cast<std::size_t>(dir);
    }
    std::size_t vertex_node(int agent, int t) const {
        return static_cast<std::size_t>(agent) * (window_ + 1) + t;
    }
    std::size_t edge_node(int agent, int t) const {
        return static_cast<std::size_t>(agent) * window_ + t;
    }
    int move_dir(int from, int to) const {
        if (from == to || grid_ == nullptr) return -1;
        for (int d = 0; d < 4; ++d)
            if (grid_->forward_cell(from, d) == to) return d;
        return -1;
    }

    void touch_vertex(std::size_t idx) {
        if (!vertex_touched_[idx]) {
            vertex_touched_[idx] = 1;
            touched_vertices_.push_back(idx);
        }
    }
    void touch_edge(std::size_t idx) {
        if (!edge_touched_[idx]) {
            edge_touched_[idx] = 1;
            touched_edges_.push_back(idx);
        }
    }

    void insert_vertex(int agent, int t, int loc) {
        if (!valid_vertex(t, loc)) return;
        const std::size_t idx = vertex_at(t, loc);
        touch_vertex(idx);
        vertex_pairs_ += vertex_count_[idx];
        ++vertex_count_[idx];
        const std::size_t node = vertex_node(agent, t);
        next_vertex_[node] = head_vertex_[idx];
        head_vertex_[idx] = agent;
    }

    void delete_vertex(int agent, int t, int loc) {
        if (!valid_vertex(t, loc)) return;
        const std::size_t idx = vertex_at(t, loc);
        touch_vertex(idx);
        remove_from_list(head_vertex_[idx], next_vertex_[vertex_node(agent, t)],
                         agent, next_vertex_, window_ + 1, t);
        --vertex_count_[idx];
        vertex_pairs_ -= vertex_count_[idx];
    }

    void insert_edge(int agent, int t, int from, int to) {
        if (from == to) return;
        const int dir = move_dir(from, to);
        if (!valid_edge(t, from, dir)) return;
        const std::size_t idx = edge_at(t, from, dir);
        touch_edge(idx);
        swap_pairs_ += opposing_edge_count(t, from, to);
        ++edge_count_[idx];
        const std::size_t node = edge_node(agent, t);
        next_edge_[node] = head_edge_[idx];
        head_edge_[idx] = agent;
    }

    void delete_edge(int agent, int t, int from, int to) {
        if (from == to) return;
        const int dir = move_dir(from, to);
        if (!valid_edge(t, from, dir)) return;
        const std::size_t idx = edge_at(t, from, dir);
        touch_edge(idx);
        swap_pairs_ -= opposing_edge_count(t, from, to);
        remove_from_list(head_edge_[idx], next_edge_[edge_node(agent, t)], agent,
                         next_edge_, window_, t);
        --edge_count_[idx];
    }

    void remove_from_list(int& head, int& node_next, int agent,
                          std::vector<int>& next, int stride, int t) {
        int* cur = &head;
        while (*cur != -1) {
            if (*cur == agent) {
                *cur = node_next;
                node_next = -1;
                return;
            }
            cur = &next[static_cast<std::size_t>(*cur) * stride + t];
        }
    }

    bool slot_contains_agent(int head, const std::vector<int>& next, int stride,
                             int t, int agent) const {
        for (int a = head; a != -1;
             a = next[static_cast<std::size_t>(a) * stride + t])
            if (a == agent) return true;
        return false;
    }

    long long path_conflicts_impl(const Path& path, int ignore_agent) const {
        long long conflicts = 0;
        const int horizon = std::min(window_, static_cast<int>(path.size()) - 1);
        for (int t = 0; t <= window_; ++t) {
            const int loc = path[std::min(t, horizon)].loc;
            int vc = vertex_count(t, loc);
            if (ignore_agent >= 0 && valid_vertex(t, loc) &&
                slot_contains_agent(head_vertex_[vertex_at(t, loc)], next_vertex_,
                                    window_ + 1, t, ignore_agent))
                --vc;
            conflicts += vc;
            if (t < window_) {
                const L::State from = path[std::min(t, horizon)];
                const L::State to = path[std::min(t + 1, horizon)];
                conflicts += opposing_edge_count(t, from.loc, to.loc);
            }
        }
        return conflicts;
    }

    template <class Fn>
    void for_each_vertex_agent(int t, int loc, Fn&& fn) const {
        if (!valid_vertex(t, loc)) return;
        const std::size_t idx = vertex_at(t, loc);
        for (int a = head_vertex_[idx]; a != -1;
             a = next_vertex_[static_cast<std::size_t>(a) * (window_ + 1) + t])
            fn(a);
    }

    template <class Fn>
    void for_each_opposing_edge_agent(int t, int from, int to, Fn&& fn) const {
        if (from == to) return;
        const int dir = move_dir(from, to);
        if (dir < 0) return;
        const int op_dir = (dir + 2) & 3;
        if (!valid_edge(t, to, op_dir)) return;
        const std::size_t idx = edge_at(t, to, op_dir);
        for (int a = head_edge_[idx]; a != -1;
             a = next_edge_[static_cast<std::size_t>(a) * window_ + t])
            fn(a);
    }

    const L::Grid* grid_ = nullptr;
    int cells_ = 0;
    int window_ = 0;
    int agents_ = 0;
    std::vector<int> head_vertex_;
    std::vector<int> vertex_count_;
    std::vector<std::uint8_t> vertex_touched_;
    std::vector<int> head_edge_;
    std::vector<int> edge_count_;
    std::vector<std::uint8_t> edge_touched_;
    std::vector<int> next_vertex_;
    std::vector<int> next_edge_;
    std::vector<std::size_t> touched_vertices_;
    std::vector<std::size_t> touched_edges_;
    long long vertex_pairs_ = 0;
    long long swap_pairs_ = 0;
};

}  // namespace WLns
}  // namespace DPFork
