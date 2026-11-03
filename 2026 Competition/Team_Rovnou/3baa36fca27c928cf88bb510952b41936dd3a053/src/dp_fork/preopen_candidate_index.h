#pragma once

// Exact top-K candidate pruning for pickup costs whose lower bound is grid
// Manhattan distance. Tasks are bucketed once per immutable scheduler snapshot.
// A query expands bucket rings and stops only when every unvisited pickup has a
// strictly larger Manhattan lower bound than the current worst candidate.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <queue>
#include <utility>
#include <vector>

namespace dp_fork::preopen {

class SpatialCandidateIndex {
public:
    using Candidate = std::pair<double, int>;  // (cost, task id)

    struct QueryResult {
        std::vector<Candidate> candidates;
        std::size_t evaluated_tasks = 0;
    };

    static constexpr int kDefaultBucketSide = 16;

    SpatialCandidateIndex() = default;

    SpatialCandidateIndex(int rows, int cols, const std::vector<int>& tasks,
                          const std::vector<int>& pickups,
                          int bucket_side = kDefaultBucketSide)
        : rows_(std::max(0, rows)), cols_(std::max(0, cols)),
          bucket_side_(std::max(1, bucket_side)) {
        if (rows_ == 0 || cols_ == 0 || tasks.size() != pickups.size()) return;
        bucket_rows_ = (rows_ + bucket_side_ - 1) / bucket_side_;
        bucket_cols_ = (cols_ + bucket_side_ - 1) / bucket_side_;
        buckets_.resize(static_cast<std::size_t>(bucket_rows_) * bucket_cols_);
        for (std::size_t i = 0; i < tasks.size(); ++i) {
            if (pickups[i] < 0 || pickups[i] >= rows_ * cols_) continue;
            const int x = pickups[i] % cols_;
            const int y = pickups[i] / cols_;
            buckets_[bucket_index(x / bucket_side_, y / bucket_side_)]
                .push_back({tasks[i], pickups[i]});
        }
        for (auto& bucket : buckets_) {
            std::sort(bucket.begin(), bucket.end(), [](const TaskPoint& lhs,
                                                       const TaskPoint& rhs) {
                return lhs.task < rhs.task;
            });
        }
    }

    // `cost(task, pickup)` must be >= Manhattan(agent_loc, pickup). This holds
    // for exact obstacle distance and for the Manhattan fallback used by the
    // batch scheduler. The returned ordering is identical to a dense sort by
    // (cost, task id), including ties.
    template <typename CostFunction>
    QueryResult nearest(int agent_loc, int limit, CostFunction cost) const {
        QueryResult result;
        if (limit <= 0 || agent_loc < 0 || agent_loc >= rows_ * cols_ ||
            buckets_.empty()) {
            return result;
        }

        std::priority_queue<Candidate, std::vector<Candidate>, BetterCandidate>
            best;
        const int agent_x = agent_loc % cols_;
        const int agent_y = agent_loc / cols_;
        const int origin_x = agent_x / bucket_side_;
        const int origin_y = agent_y / bucket_side_;
        const int max_radius = std::max(
            {origin_x, bucket_cols_ - 1 - origin_x, origin_y,
             bucket_rows_ - 1 - origin_y});

        for (int radius = 0; radius <= max_radius; ++radius) {
            visit_ring(origin_x, origin_y, radius,
                       [&](const TaskPoint& point) {
                double value = cost(point.task, point.pickup);
                if (!std::isfinite(value)) {
                    value = std::numeric_limits<double>::infinity();
                }
                const Candidate candidate{value, point.task};
                ++result.evaluated_tasks;
                if (static_cast<int>(best.size()) < limit) {
                    best.push(candidate);
                } else if (BetterCandidate{}(candidate, best.top())) {
                    best.pop();
                    best.push(candidate);
                }
            });

            if (static_cast<int>(best.size()) == limit &&
                outside_lower_bound(agent_x, agent_y, origin_x, origin_y,
                                    radius) > best.top().first) {
                break;
            }
        }

        result.candidates.reserve(best.size());
        while (!best.empty()) {
            result.candidates.push_back(best.top());
            best.pop();
        }
        std::sort(result.candidates.begin(), result.candidates.end());
        return result;
    }

private:
    struct TaskPoint {
        int task = -1;
        int pickup = -1;
    };

    struct BetterCandidate {
        bool operator()(const Candidate& lhs, const Candidate& rhs) const {
            if (lhs.first != rhs.first) return lhs.first < rhs.first;
            return lhs.second < rhs.second;
        }
    };

    std::size_t bucket_index(int bucket_x, int bucket_y) const {
        return static_cast<std::size_t>(bucket_y) * bucket_cols_ + bucket_x;
    }

    template <typename Visitor>
    void visit_ring(int origin_x, int origin_y, int radius,
                    Visitor visitor) const {
        const int min_x = std::max(0, origin_x - radius);
        const int max_x = std::min(bucket_cols_ - 1, origin_x + radius);
        const int min_y = std::max(0, origin_y - radius);
        const int max_y = std::min(bucket_rows_ - 1, origin_y + radius);
        for (int bucket_y = min_y; bucket_y <= max_y; ++bucket_y) {
            for (int bucket_x = min_x; bucket_x <= max_x; ++bucket_x) {
                if (std::max(std::abs(bucket_x - origin_x),
                             std::abs(bucket_y - origin_y)) != radius) {
                    continue;
                }
                for (const TaskPoint& point :
                     buckets_[bucket_index(bucket_x, bucket_y)]) {
                    visitor(point);
                }
            }
        }
    }

    double outside_lower_bound(int agent_x, int agent_y, int origin_x,
                               int origin_y, int radius) const {
        double lower = std::numeric_limits<double>::infinity();
        const int min_x = std::max(0, origin_x - radius);
        const int max_x = std::min(bucket_cols_ - 1, origin_x + radius);
        const int min_y = std::max(0, origin_y - radius);
        const int max_y = std::min(bucket_rows_ - 1, origin_y + radius);
        if (min_x > 0) {
            lower = std::min(lower, static_cast<double>(
                agent_x - (min_x * bucket_side_ - 1)));
        }
        if (max_x + 1 < bucket_cols_) {
            lower = std::min(lower, static_cast<double>(
                (max_x + 1) * bucket_side_ - agent_x));
        }
        if (min_y > 0) {
            lower = std::min(lower, static_cast<double>(
                agent_y - (min_y * bucket_side_ - 1)));
        }
        if (max_y + 1 < bucket_rows_) {
            lower = std::min(lower, static_cast<double>(
                (max_y + 1) * bucket_side_ - agent_y));
        }
        return lower;
    }

    int rows_ = 0;
    int cols_ = 0;
    int bucket_side_ = kDefaultBucketSide;
    int bucket_rows_ = 0;
    int bucket_cols_ = 0;
    std::vector<std::vector<TaskPoint>> buckets_;
};

}  // namespace dp_fork::preopen
