#pragma once

// Framework-free A0 diagnostic core. It keeps per-future hindsight, the best
// candidate fixed across futures, and later cross-boundary rankers as distinct
// quantities. This file neither reads tasks nor changes production adoption.

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <utility>
#include <vector>

namespace DPFork::A0Race {

constexpr int kGeneratedSourceIdLimit = 256;
constexpr int kProductionSourceId = kGeneratedSourceIdLimit;
constexpr int kNegativeControlSourceId = 239;
constexpr int kProductionCohortId = 0;
constexpr std::size_t kRaceCohortSize = 32;
constexpr std::size_t kGeneratedCohortSize = kRaceCohortSize - 1;
constexpr std::size_t kHoldoutCohortSize = 8;
constexpr std::size_t kCalibrationFutureCount = 4;
constexpr std::size_t kHoldoutFutureCount = 8;
constexpr std::size_t kLowerQuantileNumerator = 1;
constexpr std::size_t kLowerQuantileDenominator = 4;

enum class CandidateRole {
    kProduction,
    kGenerated,
    kNegativeControl,
};

struct CandidateIdentity {
    int cohort_id = -1;
    int source_id = -1;
    CandidateRole role = CandidateRole::kGenerated;
};

struct FutureSplit {
    std::vector<std::uint64_t> calibration;
    std::vector<std::uint64_t> holdout;
};

struct Outcome {
    int cohort_id = -1;
    std::uint64_t future_id = 0;
    int final_tasks = 0;
    std::int64_t completion_area = 0;
    bool exact_boundary = false;
    bool prefix_executed = false;
    std::uint64_t boundary_digest = 0;
    int source_id = -1;
    std::uint64_t installed_prefix_digest = 0;
    std::int64_t generator_native_score = 0;
    int generator_rank = -1;
    std::uint64_t evaluation_us = 0;
};

struct CandidateSummary {
    int cohort_id = -1;
    int wins = 0;
    int ties = 0;
    int losses = 0;
    int lower_quartile_delta = 0;
    int worst_delta = 0;
    std::int64_t task_delta_sum = 0;
    std::int64_t area_delta_sum = 0;
    bool valid = false;
};

struct HindsightWinner {
    std::uint64_t future_id = 0;
    int cohort_id = -1;
    int task_uplift = 0;
    std::int64_t area_uplift = 0;
};

struct RaceReport {
    std::vector<CandidateSummary> fixed_summaries;
    std::vector<HindsightWinner> hindsight_winners;
    CandidateSummary best_fixed;
    std::int64_t hindsight_task_uplift = 0;
    bool valid = false;
};

namespace detail {

template <class Value>
inline bool all_unique(const std::vector<Value>& values) {
    for (std::size_t index = 0; index < values.size(); ++index) {
        if (std::find(values.begin(), values.begin() + index, values[index]) !=
            values.begin() + index) {
            return false;
        }
    }
    return true;
}

inline bool valid_cohort(const std::vector<CandidateIdentity>& cohort) {
    if (cohort.empty()) return false;
    std::vector<int> cohort_ids;
    int production_count = 0;
    int negative_count = 0;
    for (const CandidateIdentity& candidate : cohort) {
        const bool production = candidate.role == CandidateRole::kProduction;
        const bool negative = candidate.role == CandidateRole::kNegativeControl;
        if (candidate.cohort_id < 0 ||
            (production && (candidate.cohort_id != kProductionCohortId ||
                            candidate.source_id != kProductionSourceId)) ||
            (negative && candidate.source_id != kNegativeControlSourceId) ||
            (!production && !negative &&
             (candidate.source_id < 0 ||
              candidate.source_id >= kGeneratedSourceIdLimit ||
              candidate.source_id == kNegativeControlSourceId))) {
            return false;
        }
        production_count += production;
        negative_count += negative;
        cohort_ids.push_back(candidate.cohort_id);
    }
    return production_count == 1 && negative_count == 1 &&
           all_unique(cohort_ids);
}

inline const Outcome* find_outcome(const std::vector<Outcome>& outcomes,
                                   int cohort_id,
                                   std::uint64_t future_id) {
    const Outcome* result = nullptr;
    for (const Outcome& outcome : outcomes) {
        if (outcome.cohort_id != cohort_id ||
            outcome.future_id != future_id) {
            continue;
        }
        if (result != nullptr) return nullptr;
        result = &outcome;
    }
    return result;
}

inline int production_id(const std::vector<CandidateIdentity>& cohort) {
    const auto production = std::find_if(
        cohort.begin(), cohort.end(), [](const CandidateIdentity& candidate) {
            return candidate.role == CandidateRole::kProduction;
        });
    return production == cohort.end() ? -1 : production->cohort_id;
}

inline bool has_join_metadata(const std::vector<Outcome>& outcomes) {
    return std::any_of(
        outcomes.begin(), outcomes.end(), [](const Outcome& outcome) {
            return outcome.source_id >= 0 ||
                   outcome.installed_prefix_digest != 0;
        });
}

inline bool valid_join_identities(
        const std::vector<CandidateIdentity>& cohort,
        const std::vector<std::uint64_t>& futures,
        const std::vector<Outcome>& outcomes) {
    std::vector<std::pair<int, std::uint64_t>> identities;
    for (const CandidateIdentity& candidate : cohort) {
        std::optional<std::uint64_t> prefix_digest;
        for (std::uint64_t future_id : futures) {
            const Outcome* outcome = find_outcome(
                outcomes, candidate.cohort_id, future_id);
            if (outcome == nullptr ||
                outcome->source_id != candidate.source_id) {
                return false;
            }
            if (prefix_digest.has_value() &&
                *prefix_digest != outcome->installed_prefix_digest) {
                return false;
            }
            prefix_digest = outcome->installed_prefix_digest;
        }
        if (!prefix_digest.has_value()) return false;
        identities.emplace_back(candidate.source_id, *prefix_digest);
    }
    return all_unique(identities);
}

inline bool complete_matrix(const std::vector<CandidateIdentity>& cohort,
                            const std::vector<std::uint64_t>& futures,
                            const std::vector<Outcome>& outcomes) {
    if (!valid_cohort(cohort) || futures.empty() || !all_unique(futures) ||
        outcomes.size() != cohort.size() * futures.size()) {
        return false;
    }
    const std::uint64_t boundary_digest = outcomes.front().boundary_digest;
    if (std::any_of(outcomes.begin(), outcomes.end(),
                    [&](const Outcome& outcome) {
                        return outcome.boundary_digest != boundary_digest;
                    })) {
        return false;
    }
    for (const CandidateIdentity& candidate : cohort) {
        for (std::uint64_t future_id : futures) {
            const Outcome* outcome = find_outcome(
                outcomes, candidate.cohort_id, future_id);
            if (outcome == nullptr || !outcome->exact_boundary ||
                !outcome->prefix_executed) {
                return false;
            }
        }
    }
    if (has_join_metadata(outcomes)) {
        return valid_join_identities(cohort, futures, outcomes);
    }
    std::vector<int> source_ids;
    for (const CandidateIdentity& candidate : cohort) {
        source_ids.push_back(candidate.source_id);
    }
    return all_unique(source_ids);
}

inline std::optional<CandidateSummary> summarize_candidate(
        int cohort_id, int production_cohort_id,
        const std::vector<std::uint64_t>& futures,
        const std::vector<Outcome>& outcomes) {
    CandidateSummary summary;
    summary.cohort_id = cohort_id;
    std::vector<int> deltas;
    for (std::uint64_t future_id : futures) {
        const Outcome* baseline = find_outcome(
            outcomes, production_cohort_id, future_id);
        const Outcome* candidate = find_outcome(
            outcomes, cohort_id, future_id);
        if (baseline == nullptr || candidate == nullptr) return std::nullopt;
        const int delta = candidate->final_tasks - baseline->final_tasks;
        summary.wins += delta > 0;
        summary.ties += delta == 0;
        summary.losses += delta < 0;
        summary.task_delta_sum += delta;
        summary.area_delta_sum +=
            candidate->completion_area - baseline->completion_area;
        deltas.push_back(delta);
    }
    std::sort(deltas.begin(), deltas.end());
    const std::size_t lower_index =
        (deltas.size() - 1) * kLowerQuantileNumerator /
        kLowerQuantileDenominator;
    summary.lower_quartile_delta = deltas[lower_index];
    summary.worst_delta = deltas.front();
    summary.valid = true;
    return summary;
}

inline bool fixed_better(const CandidateSummary& candidate,
                         const CandidateSummary& incumbent) {
    if (!candidate.valid) return false;
    if (!incumbent.valid) return true;
    if (candidate.wins != incumbent.wins) {
        return candidate.wins > incumbent.wins;
    }
    if (candidate.lower_quartile_delta != incumbent.lower_quartile_delta) {
        return candidate.lower_quartile_delta > incumbent.lower_quartile_delta;
    }
    if (candidate.worst_delta != incumbent.worst_delta) {
        return candidate.worst_delta > incumbent.worst_delta;
    }
    if (candidate.area_delta_sum != incumbent.area_delta_sum) {
        return candidate.area_delta_sum > incumbent.area_delta_sum;
    }
    return candidate.cohort_id < incumbent.cohort_id;
}

inline std::optional<HindsightWinner> hindsight_winner(
        const std::vector<CandidateIdentity>& cohort,
        std::uint64_t future_id, int production_cohort_id,
        const std::vector<Outcome>& outcomes) {
    const Outcome* baseline = find_outcome(
        outcomes, production_cohort_id, future_id);
    if (baseline == nullptr) return std::nullopt;
    const Outcome* best = baseline;
    for (const CandidateIdentity& candidate : cohort) {
        const Outcome* outcome = find_outcome(
            outcomes, candidate.cohort_id, future_id);
        if (outcome == nullptr) return std::nullopt;
        const bool better = outcome->final_tasks > best->final_tasks ||
            (outcome->final_tasks == best->final_tasks &&
             outcome->completion_area > best->completion_area) ||
            (outcome->final_tasks == best->final_tasks &&
             outcome->completion_area == best->completion_area &&
             outcome->cohort_id < best->cohort_id);
        if (better) best = outcome;
    }
    return HindsightWinner{
        future_id, best->cohort_id, best->final_tasks - baseline->final_tasks,
        best->completion_area - baseline->completion_area};
}

}  // namespace detail

inline std::optional<std::vector<CandidateIdentity>> build_cohort(
        const std::vector<int>& generated_source_ids) {
    if (generated_source_ids.size() != kGeneratedCohortSize ||
        !detail::all_unique(generated_source_ids) ||
        std::find(generated_source_ids.begin(), generated_source_ids.end(),
                  kNegativeControlSourceId) == generated_source_ids.end()) {
        return std::nullopt;
    }
    std::vector<CandidateIdentity> result{
        {kProductionCohortId, kProductionSourceId,
         CandidateRole::kProduction}};
    for (int source_id : generated_source_ids) {
        if (source_id < 0 || source_id >= kGeneratedSourceIdLimit) {
            return std::nullopt;
        }
        const CandidateRole role = source_id == kNegativeControlSourceId
            ? CandidateRole::kNegativeControl
            : CandidateRole::kGenerated;
        result.push_back({static_cast<int>(result.size()), source_id, role});
    }
    return result;
}

inline bool valid_future_split(const FutureSplit& split) {
    if (split.calibration.size() != kCalibrationFutureCount ||
        split.holdout.size() != kHoldoutFutureCount ||
        !detail::all_unique(split.calibration) ||
        !detail::all_unique(split.holdout)) {
        return false;
    }
    return std::none_of(
        split.calibration.begin(), split.calibration.end(),
        [&](std::uint64_t future_id) {
            return std::find(split.holdout.begin(), split.holdout.end(),
                             future_id) != split.holdout.end();
        });
}

inline RaceReport analyze_fixed_boundary(
        const std::vector<CandidateIdentity>& cohort,
        const std::vector<std::uint64_t>& futures,
        const std::vector<Outcome>& outcomes) {
    RaceReport report;
    if (!detail::complete_matrix(cohort, futures, outcomes)) return report;
    const int production_cohort_id = detail::production_id(cohort);
    for (const CandidateIdentity& candidate : cohort) {
        const auto summary = detail::summarize_candidate(
            candidate.cohort_id, production_cohort_id, futures, outcomes);
        if (!summary.has_value()) return RaceReport{};
        report.fixed_summaries.push_back(*summary);
        if (detail::fixed_better(*summary, report.best_fixed)) {
            report.best_fixed = *summary;
        }
    }
    for (std::uint64_t future_id : futures) {
        const auto winner = detail::hindsight_winner(
            cohort, future_id, production_cohort_id, outcomes);
        if (!winner.has_value()) return RaceReport{};
        report.hindsight_task_uplift += winner->task_uplift;
        report.hindsight_winners.push_back(*winner);
    }
    report.valid = true;
    return report;
}

inline std::optional<std::vector<int>> select_holdout_cohort(
        const std::vector<CandidateIdentity>& cohort,
        const FutureSplit& split,
        const std::vector<Outcome>& calibration_outcomes) {
    if (cohort.size() != kRaceCohortSize || !valid_future_split(split)) {
        return std::nullopt;
    }
    const RaceReport report = analyze_fixed_boundary(
        cohort, split.calibration, calibration_outcomes);
    if (!report.valid) return std::nullopt;
    const auto negative = std::find_if(
        cohort.begin(), cohort.end(), [](const CandidateIdentity& candidate) {
            return candidate.role == CandidateRole::kNegativeControl;
        });
    if (negative == cohort.end()) return std::nullopt;
    std::vector<CandidateSummary> ranked = report.fixed_summaries;
    ranked.erase(std::remove_if(
        ranked.begin(), ranked.end(), [&](const CandidateSummary& summary) {
            return summary.cohort_id == kProductionCohortId ||
                   summary.cohort_id == negative->cohort_id;
        }), ranked.end());
    std::sort(ranked.begin(), ranked.end(), detail::fixed_better);
    std::vector<int> result{kProductionCohortId, negative->cohort_id};
    const std::size_t ranked_slots = kHoldoutCohortSize - result.size();
    if (ranked.size() < ranked_slots) return std::nullopt;
    for (std::size_t index = 0; index < ranked_slots; ++index) {
        result.push_back(ranked[index].cohort_id);
    }
    return result;
}

}  // namespace DPFork::A0Race
