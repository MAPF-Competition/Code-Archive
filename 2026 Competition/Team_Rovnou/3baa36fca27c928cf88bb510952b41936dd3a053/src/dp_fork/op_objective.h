#pragma once
// ============================================================================
// Throughput-aligned operation objective.
//
// The score is lexicographic in one scalar:
//   1. tasks completed in the current window,
//   2. tasks that the committed endpoint leaves completable next window,
//   3. distance progress as a bounded tie-break.
//
// This keeps endpoint distance from dominating the task-throughput signal while
// preserving deterministic ordering among equal-completion candidates.
// ============================================================================

#include <algorithm>
#include <vector>

namespace DPFork {
namespace OpObjective {

constexpr long long kDistanceTieBreakClamp = 999999LL;
constexpr long long kCompoundingCompletionWeight = 2000000LL;
constexpr long long kPrimaryCompletionWeight = 3000000000000LL;

inline long long clamp_distance_progress(long long distance_progress) {
    return std::max(-kDistanceTieBreakClamp,
                    std::min(kDistanceTieBreakClamp, distance_progress));
}

inline long long throughput_aligned_score(int completions,
                                          int compounding_completions,
                                          long long distance_progress) {
    const long long current =
        static_cast<long long>(std::max(0, completions));
    const long long future =
        static_cast<long long>(std::max(0, compounding_completions));
    return current * kPrimaryCompletionWeight +
           future * kCompoundingCompletionWeight +
           clamp_distance_progress(distance_progress);
}

// OP3 compounding acceptance for the EPIBT op-SA: build the throughput-aligned
// score directly from per-agent guide distances before (h0) and after (h_end)
// a round's op assignment. h_end == 0 counts a completion; h_end within the
// next-window budget counts as compounding (completable next window); the sum
// of progress is the bounded distance tie-break. This is the C2 replacement for
// weighted_progress (distance-only) as the Metropolis acceptance objective.
inline long long round_throughput_score(const std::vector<int>& h0,
                                        const std::vector<int>& h_end,
                                        int window) {
    const std::size_t n = std::min(h0.size(), h_end.size());
    int completions = 0;
    int compounding = 0;
    long long distance_progress = 0;
    for (std::size_t k = 0; k < n; ++k) {
        distance_progress +=
            static_cast<long long>(h0[k]) - static_cast<long long>(h_end[k]);
        if (h_end[k] <= 0) {
            ++completions;
        } else if (h_end[k] <= window) {
            ++compounding;
        }
    }
    return throughput_aligned_score(completions, compounding, distance_progress);
}

inline long long round_throughput_score_v2(
    const std::vector<int>& h0,
    const std::vector<int>& h_end,
    const std::vector<unsigned char>& goal_reached,
    int window) {
    const std::size_t n = std::min(
        std::min(h0.size(), h_end.size()), goal_reached.size());
    int completions = 0;
    int compounding = 0;
    long long distance_progress = 0;
    for (std::size_t k = 0; k < n; ++k) {
        distance_progress +=
            static_cast<long long>(h0[k]) - static_cast<long long>(h_end[k]);
        const bool completed = goal_reached[k] != 0 || h_end[k] <= 0;
        if (completed) {
            ++completions;
        } else if (h_end[k] <= window) {
            ++compounding;
        }
    }
    return throughput_aligned_score(completions, compounding, distance_progress);
}

}  // namespace OpObjective
}  // namespace DPFork
