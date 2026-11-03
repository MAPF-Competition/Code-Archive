#pragma once
// ============================================================================
// Sparse reservation and greedy operation sampler.
//
// The dense EPIBT table is indexed by layer * map_cells + cell. This helper
// keeps only occupied (layer, cell) slots, so storage scales with agents * op
// length instead of map cells * op length. It is framework-free on purpose:
// candidate generation can stay with EPIBT, while this module owns the joint
// assignment rules and the memory-light reservation representation.
// ============================================================================

#include <algorithm>
#include <cstdint>
#include <unordered_map>
#include <utility>
#include <vector>

namespace DPFork {
namespace OpReservation {

constexpr int kNoOwner = -1;

struct OpCandidate {
    int op = kNoOwner;
    std::vector<int> cells;
    long long score = 0;
};

struct AgentOptions {
    int start_cell = kNoOwner;
    std::vector<OpCandidate> candidates;
};

struct GreedyResult {
    std::vector<int> chosen_index;
    std::vector<int> chosen_op;
    long long score = 0;
    bool complete = false;
};

class SparseReservation {
public:
    void reset(int op_len, int agents) {
        op_len_ = std::max(0, op_len);
        owner_.clear();
        paths_.assign(static_cast<std::size_t>(std::max(0, agents)),
                      std::vector<int>(static_cast<std::size_t>(op_len_) + 1,
                                       kNoOwner));
    }

    int op_len() const { return op_len_; }
    std::size_t reservation_slots() const { return owner_.size(); }

    int owner_at(int layer, int cell) const {
        const auto it = owner_.find(slot_key(layer, cell));
        return it == owner_.end() ? kNoOwner : it->second;
    }

    bool can_place(int agent, const std::vector<int>& cells) const {
        if (!valid_agent(agent) || !valid_path(cells)) return false;
        for (int t = 1; t <= op_len_; ++t) {
            const int vertex_owner = owner_at(t, cells[static_cast<std::size_t>(t)]);
            if (vertex_owner != kNoOwner && vertex_owner != agent) return false;

            const int prev = cells[static_cast<std::size_t>(t - 1)];
            const int next = cells[static_cast<std::size_t>(t)];
            if (prev == next) continue;
            const int edge_owner = owner_at(t - 1, next);
            if (edge_owner == kNoOwner || edge_owner == agent) continue;
            const std::vector<int>& other = paths_[static_cast<std::size_t>(edge_owner)];
            if (valid_path(other) && other[static_cast<std::size_t>(t)] == prev) {
                return false;
            }
        }
        return true;
    }

    bool place(int agent, const std::vector<int>& cells) {
        if (!valid_agent(agent) || !valid_path(cells)) {
            return false;
        }
        std::vector<int> previous = paths_[static_cast<std::size_t>(agent)];
        remove_future(agent);
        if (!can_place(agent, cells)) {
            restore_future(agent, previous);
            return false;
        }
        paths_[static_cast<std::size_t>(agent)] = cells;
        for (int t = 0; t <= op_len_; ++t) {
            owner_[slot_key(t, cells[static_cast<std::size_t>(t)])] = agent;
        }
        return true;
    }

    void remove_future(int agent) {
        if (!valid_agent(agent)) return;
        const std::vector<int>& cells = paths_[static_cast<std::size_t>(agent)];
        if (!valid_path(cells)) return;
        for (int t = 1; t <= op_len_; ++t) {
            const std::int64_t key =
                slot_key(t, cells[static_cast<std::size_t>(t)]);
            const auto it = owner_.find(key);
            if (it != owner_.end() && it->second == agent) owner_.erase(it);
        }
    }

private:
    static std::int64_t slot_key(int layer, int cell) {
        return (static_cast<std::int64_t>(layer) << 32) ^
               static_cast<std::uint32_t>(cell);
    }

    bool valid_agent(int agent) const {
        return agent >= 0 && agent < static_cast<int>(paths_.size());
    }

    bool valid_path(const std::vector<int>& cells) const {
        return static_cast<int>(cells.size()) == op_len_ + 1 &&
               std::all_of(cells.begin(), cells.end(),
                           [](int cell) { return cell >= 0; });
    }

    void restore_future(int agent, const std::vector<int>& cells) {
        if (!valid_agent(agent) || !valid_path(cells)) return;
        for (int t = 1; t <= op_len_; ++t) {
            owner_[slot_key(t, cells[static_cast<std::size_t>(t)])] = agent;
        }
    }

    int op_len_ = 0;
    std::unordered_map<std::int64_t, int> owner_;
    std::vector<std::vector<int>> paths_;
};

inline std::vector<int> wait_path(int start_cell, int op_len) {
    return std::vector<int>(static_cast<std::size_t>(std::max(0, op_len)) + 1,
                            start_cell);
}

inline GreedyResult run_greedy(const std::vector<AgentOptions>& agents,
                               const std::vector<int>& order,
                               int op_len) {
    GreedyResult result;
    result.chosen_index.assign(agents.size(), kNoOwner);
    result.chosen_op.assign(agents.size(), kNoOwner);
    SparseReservation reservation;
    reservation.reset(op_len, static_cast<int>(agents.size()));

    for (std::size_t i = 0; i < agents.size(); ++i) {
        const std::vector<int> stay = wait_path(agents[i].start_cell, op_len);
        if (!reservation.place(static_cast<int>(i), stay)) return result;
    }

    for (int agent : order) {
        if (agent < 0 || agent >= static_cast<int>(agents.size())) return result;
        reservation.remove_future(agent);
        const AgentOptions& options = agents[static_cast<std::size_t>(agent)];
        int chosen = kNoOwner;
        for (int ci = 0; ci < static_cast<int>(options.candidates.size()); ++ci) {
            const OpCandidate& candidate =
                options.candidates[static_cast<std::size_t>(ci)];
            if (!reservation.can_place(agent, candidate.cells)) continue;
            chosen = ci;
            break;
        }
        if (chosen == kNoOwner) return result;
        const OpCandidate& candidate =
            options.candidates[static_cast<std::size_t>(chosen)];
        if (!reservation.place(agent, candidate.cells)) return result;
        result.chosen_index[static_cast<std::size_t>(agent)] = chosen;
        result.chosen_op[static_cast<std::size_t>(agent)] = candidate.op;
        result.score += candidate.score;
    }

    for (std::size_t i = 0; i < agents.size(); ++i) {
        if (result.chosen_index[i] != kNoOwner) continue;
        result.chosen_index[i] = 0;
        result.chosen_op[i] = agents[i].candidates.empty()
                                  ? kNoOwner
                                  : agents[i].candidates.front().op;
    }
    result.complete = true;
    return result;
}

}  // namespace OpReservation
}  // namespace DPFork
