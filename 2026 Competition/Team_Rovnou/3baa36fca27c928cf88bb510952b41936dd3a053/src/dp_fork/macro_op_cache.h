#pragma once

#include <algorithm>
#include <functional>
#include <limits>
#include <vector>

namespace DPFork::MacroOpCache {

constexpr int kNoOp = -1;
constexpr long long kInvalidScore = std::numeric_limits<long long>::min() / 4;

class ScoreCache {
public:
    void reset(int agents, int ops) {
        agents_ = std::max(0, agents);
        ops_ = std::max(0, ops);
        scores_.assign(static_cast<std::size_t>(agents_) *
                           static_cast<std::size_t>(ops_),
                       kInvalidScore);
    }

    int agents() const { return agents_; }
    int ops() const { return ops_; }

    void set_score(int agent, int op, long long score) {
        if (!valid(agent, op)) return;
        scores_[index(agent, op)] = score;
    }

    long long score(int agent, int op) const {
        if (!valid(agent, op)) return kInvalidScore;
        return scores_[index(agent, op)];
    }

private:
    bool valid(int agent, int op) const {
        return agent >= 0 && agent < agents_ && op >= 0 && op < ops_;
    }

    std::size_t index(int agent, int op) const {
        return static_cast<std::size_t>(agent) * static_cast<std::size_t>(ops_) +
               static_cast<std::size_t>(op);
    }

    int agents_ = 0;
    int ops_ = 0;
    std::vector<long long> scores_;
};

class AssignmentScore {
public:
    explicit AssignmentScore(int agents)
        : ops_(static_cast<std::size_t>(std::max(0, agents)), kNoOp),
          scores_(ops_.size(), 0) {}

    long long total() const { return total_; }

    int op(int agent) const {
        if (agent < 0 || agent >= static_cast<int>(ops_.size())) return kNoOp;
        return ops_[static_cast<std::size_t>(agent)];
    }

    long long delta_if_set(int agent, int new_op, long long new_score) const {
        if (agent < 0 || agent >= static_cast<int>(ops_.size()))
            return kInvalidScore;
        (void)new_op;
        return new_score - scores_[static_cast<std::size_t>(agent)];
    }

    void set(int agent, int new_op, long long new_score) {
        if (agent < 0 || agent >= static_cast<int>(ops_.size())) return;
        const std::size_t i = static_cast<std::size_t>(agent);
        total_ += new_score - scores_[i];
        scores_[i] = new_score;
        ops_[i] = new_op;
    }

    void clear(int agent) {
        if (agent < 0 || agent >= static_cast<int>(ops_.size())) return;
        const std::size_t i = static_cast<std::size_t>(agent);
        total_ -= scores_[i];
        scores_[i] = 0;
        ops_[i] = kNoOp;
    }

private:
    std::vector<int> ops_;
    std::vector<long long> scores_;
    long long total_ = 0;
};

inline ScoreCache build_baked_distance_cache(
        const std::vector<int>& starts,
        const std::vector<int>& goals,
        const std::vector<int>& op_endpoints,
        const std::function<int(int cell, int goal)>& distance_to_goal) {
    const int agents = static_cast<int>(std::min(starts.size(), goals.size()));
    const int ops = static_cast<int>(op_endpoints.size());
    ScoreCache cache;
    cache.reset(agents, ops);
    for (int agent = 0; agent < agents; ++agent) {
        const int start_h = distance_to_goal(
            starts[static_cast<std::size_t>(agent)],
            goals[static_cast<std::size_t>(agent)]);
        for (int op = 0; op < ops; ++op) {
            const int end_h = distance_to_goal(
                op_endpoints[static_cast<std::size_t>(op)],
                goals[static_cast<std::size_t>(agent)]);
            cache.set_score(agent, op,
                            static_cast<long long>(start_h) -
                                static_cast<long long>(end_h));
        }
    }
    return cache;
}

}  // namespace DPFork::MacroOpCache
