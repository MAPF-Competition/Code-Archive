#include <algorithm>
#include <cassert>
#include <cstdint>
#include <vector>

#include "../../src/dp_fork/a0_fixed_boundary_race.h"

namespace {

using DPFork::A0Race::CandidateIdentity;
using DPFork::A0Race::CandidateRole;
using DPFork::A0Race::FutureSplit;
using DPFork::A0Race::Outcome;

std::vector<int> generated_source_ids() {
    std::vector<int> result;
    for (int source_id = 0; source_id < 30; ++source_id) {
        result.push_back(source_id);
    }
    result.push_back(DPFork::A0Race::kNegativeControlSourceId);
    return result;
}

std::vector<CandidateIdentity> small_cohort() {
    return {
        {DPFork::A0Race::kProductionCohortId,
         DPFork::A0Race::kProductionSourceId,
         CandidateRole::kProduction},
        {1, 7, CandidateRole::kGenerated},
        {2, 11, CandidateRole::kGenerated},
        {3, DPFork::A0Race::kNegativeControlSourceId,
         CandidateRole::kNegativeControl},
    };
}

void append_future(std::vector<Outcome>& outcomes, std::uint64_t future_id,
                   const std::vector<int>& tasks,
                   const std::vector<std::int64_t>& areas) {
    assert(tasks.size() == areas.size());
    for (std::size_t index = 0; index < tasks.size(); ++index) {
        outcomes.push_back({static_cast<int>(index), future_id, tasks[index],
                            areas[index], true, true});
    }
}

void test_cohort_identity_is_explicit_and_collision_free() {
    const auto cohort = DPFork::A0Race::build_cohort(generated_source_ids());
    assert(cohort.has_value());
    assert(cohort->size() == DPFork::A0Race::kRaceCohortSize);
    assert((*cohort)[0].cohort_id == DPFork::A0Race::kProductionCohortId);
    assert((*cohort)[0].source_id == DPFork::A0Race::kProductionSourceId);
    assert((*cohort)[0].role == CandidateRole::kProduction);

    const auto raw_zero = std::find_if(
        cohort->begin(), cohort->end(), [](const CandidateIdentity& candidate) {
            return candidate.source_id == 0;
        });
    assert(raw_zero != cohort->end());
    assert(raw_zero->cohort_id != DPFork::A0Race::kProductionCohortId);

    const auto negative = std::find_if(
        cohort->begin(), cohort->end(), [](const CandidateIdentity& candidate) {
            return candidate.role == CandidateRole::kNegativeControl;
        });
    assert(negative != cohort->end());
    assert(negative->source_id == DPFork::A0Race::kNegativeControlSourceId);

    auto missing_negative = generated_source_ids();
    missing_negative.back() = 30;
    assert(!DPFork::A0Race::build_cohort(missing_negative).has_value());

    auto duplicate = generated_source_ids();
    duplicate.back() = duplicate.front();
    assert(!DPFork::A0Race::build_cohort(duplicate).has_value());
}

void test_future_split_requires_disjoint_preregistered_streams() {
    const FutureSplit valid{{10, 11, 12, 13},
                            {20, 21, 22, 23, 24, 25, 26, 27}};
    assert(DPFork::A0Race::valid_future_split(valid));

    FutureSplit overlap = valid;
    overlap.holdout.back() = 10;
    assert(!DPFork::A0Race::valid_future_split(overlap));

    FutureSplit duplicate = valid;
    duplicate.calibration.back() = 10;
    assert(!DPFork::A0Race::valid_future_split(duplicate));

    FutureSplit short_calibration = valid;
    short_calibration.calibration.pop_back();
    assert(!DPFork::A0Race::valid_future_split(short_calibration));
}

void test_hindsight_luck_is_not_reported_as_fixed_uplift() {
    const std::vector<std::uint64_t> futures{20, 21, 22, 23};
    std::vector<Outcome> outcomes;
    append_future(outcomes, 20, {10, 11, 9, 9}, {100, 101, 99, 90});
    append_future(outcomes, 21, {10, 9, 11, 9}, {100, 99, 101, 90});
    append_future(outcomes, 22, {10, 10, 10, 9}, {100, 100, 100, 90});
    append_future(outcomes, 23, {10, 10, 10, 9}, {100, 100, 100, 90});

    const auto report = DPFork::A0Race::analyze_fixed_boundary(
        small_cohort(), futures, outcomes);
    assert(report.valid);
    assert(report.hindsight_task_uplift == 2);
    assert(report.hindsight_winners.size() == futures.size());
    assert(report.hindsight_winners[0].cohort_id == 1);
    assert(report.hindsight_winners[1].cohort_id == 2);
    assert(report.best_fixed.cohort_id == 1);
    assert(report.best_fixed.task_delta_sum == 0);
    assert(report.best_fixed.worst_delta == -1);
    assert(report.best_fixed.cohort_id != 3);
}

void test_fixed_comparator_uses_survival_before_area() {
    const std::vector<std::uint64_t> futures{30, 31, 32, 33};
    std::vector<Outcome> outcomes;
    append_future(outcomes, 30, {10, 11, 11, 9}, {100, 0, 1000, 0});
    append_future(outcomes, 31, {10, 11, 11, 9}, {100, 0, 1000, 0});
    append_future(outcomes, 32, {10, 11, 10, 9}, {100, 0, 1000, 0});
    append_future(outcomes, 33, {10, 9, 10, 9}, {100, 0, 1000, 0});

    const auto report = DPFork::A0Race::analyze_fixed_boundary(
        small_cohort(), futures, outcomes);
    assert(report.valid);
    assert(report.best_fixed.cohort_id == 1);
    assert(report.best_fixed.wins == 3);
    assert(report.best_fixed.area_delta_sum < 0);
}

std::vector<Outcome> downside_matrix(
        const std::vector<int>& first_deltas,
        const std::vector<int>& second_deltas) {
    assert(first_deltas.size() == second_deltas.size());
    std::vector<Outcome> outcomes;
    for (std::size_t index = 0; index < first_deltas.size(); ++index) {
        const std::uint64_t future_id = 50 + index;
        append_future(outcomes, future_id,
                      {10, 10 + first_deltas[index],
                       10 + second_deltas[index], 9},
                      {100, 0, 10000, 0});
    }
    return outcomes;
}

void test_fixed_comparator_uses_lower_tail_before_area() {
    const std::vector<std::uint64_t> futures{50, 51, 52, 53,
                                             54, 55, 56, 57};
    const std::vector<int> first{-1, 0, 0, 0, 1, 1, 1, 1};

    const auto lower_quartile_report =
        DPFork::A0Race::analyze_fixed_boundary(
            small_cohort(), futures,
            downside_matrix(first, {-2, -1, 0, 0, 1, 1, 1, 1}));
    assert(lower_quartile_report.valid);
    assert(lower_quartile_report.best_fixed.cohort_id == 1);
    assert(lower_quartile_report.best_fixed.lower_quartile_delta == 0);

    const auto worst_report = DPFork::A0Race::analyze_fixed_boundary(
        small_cohort(), futures,
        downside_matrix(first, {-2, 0, 0, 0, 1, 1, 1, 1}));
    assert(worst_report.valid);
    assert(worst_report.best_fixed.cohort_id == 1);
    assert(worst_report.best_fixed.worst_delta == -1);
}

std::vector<Outcome> calibration_matrix(
        const std::vector<CandidateIdentity>& cohort,
        const std::vector<std::uint64_t>& futures) {
    std::vector<Outcome> outcomes;
    for (std::uint64_t future_id : futures) {
        for (const CandidateIdentity& candidate : cohort) {
            int tasks = 100;
            if (candidate.role == CandidateRole::kNegativeControl) tasks = 90;
            if (candidate.role == CandidateRole::kGenerated) {
                tasks += candidate.cohort_id % 7;
            }
            outcomes.push_back({candidate.cohort_id, future_id, tasks,
                                static_cast<std::int64_t>(tasks) * 10,
                                true, true});
        }
    }
    return outcomes;
}

void test_calibration_selection_reserves_both_controls() {
    const auto cohort = DPFork::A0Race::build_cohort(generated_source_ids());
    assert(cohort.has_value());
    const FutureSplit split{{10, 11, 12, 13},
                            {20, 21, 22, 23, 24, 25, 26, 27}};
    const auto selection = DPFork::A0Race::select_holdout_cohort(
        *cohort, split,
        calibration_matrix(*cohort, split.calibration));
    assert(selection.has_value());
    assert(selection->size() == DPFork::A0Race::kHoldoutCohortSize);
    assert(std::find(selection->begin(), selection->end(),
                     DPFork::A0Race::kProductionCohortId) !=
           selection->end());

    const int negative_id = cohort->back().cohort_id;
    assert(cohort->back().role == CandidateRole::kNegativeControl);
    assert(std::find(selection->begin(), selection->end(), negative_id) !=
           selection->end());

    auto leaked = calibration_matrix(*cohort, split.calibration);
    leaked.front().future_id = split.holdout.front();
    assert(!DPFork::A0Race::select_holdout_cohort(
        *cohort, split, leaked).has_value());
}

void test_incomplete_or_unexecuted_matrix_fails_closed() {
    const std::vector<std::uint64_t> futures{40, 41, 42, 43};
    std::vector<Outcome> outcomes;
    for (std::uint64_t future_id : futures) {
        append_future(outcomes, future_id, {10, 11, 10, 9},
                      {100, 101, 100, 90});
    }
    outcomes.pop_back();
    assert(!DPFork::A0Race::analyze_fixed_boundary(
        small_cohort(), futures, outcomes).valid);

    append_future(outcomes, 43, {9}, {90});
    outcomes.back().cohort_id = 3;
    outcomes.back().prefix_executed = false;
    assert(!DPFork::A0Race::analyze_fixed_boundary(
        small_cohort(), futures, outcomes).valid);
}

void test_mixed_boundary_matrix_fails_closed() {
    const std::vector<std::uint64_t> futures{70, 71};
    std::vector<Outcome> outcomes;
    for (std::uint64_t future_id : futures) {
        append_future(outcomes, future_id, {10, 11, 10, 9},
                      {100, 101, 100, 90});
    }
    for (Outcome& outcome : outcomes) {
        outcome.boundary_digest = 0xabc;
    }
    outcomes.back().boundary_digest = 0xdef;
    assert(!DPFork::A0Race::analyze_fixed_boundary(
        small_cohort(), futures, outcomes).valid);
}

void test_regenerated_source_uses_prefix_digest_as_identity() {
    const std::vector<CandidateIdentity> regenerated_cohort{
        {0, DPFork::A0Race::kProductionSourceId,
         CandidateRole::kProduction},
        {1, 7, CandidateRole::kGenerated},
        {2, 7, CandidateRole::kGenerated},
        {3, DPFork::A0Race::kNegativeControlSourceId,
         CandidateRole::kNegativeControl},
    };
    const std::vector<std::uint64_t> futures{80, 81};
    std::vector<Outcome> outcomes;
    for (std::uint64_t future_id : futures) {
        append_future(outcomes, future_id, {10, 11, 12, 9},
                      {100, 101, 102, 90});
        const std::size_t offset = outcomes.size() - regenerated_cohort.size();
        for (std::size_t index = 0; index < regenerated_cohort.size(); ++index) {
            Outcome& outcome = outcomes[offset + index];
            outcome.boundary_digest = 0xabc;
            outcome.source_id = regenerated_cohort[index].source_id;
        }
        outcomes[offset].installed_prefix_digest = 0x100;
        outcomes[offset + 1].installed_prefix_digest = 0x701;
        outcomes[offset + 2].installed_prefix_digest = 0x702;
        outcomes[offset + 3].installed_prefix_digest = 0x239;
    }

    const auto report = DPFork::A0Race::analyze_fixed_boundary(
        regenerated_cohort, futures, outcomes);
    assert(report.valid);
    assert(report.best_fixed.cohort_id == 2);

    auto unstable = outcomes;
    unstable[5].installed_prefix_digest = 0x777;
    assert(!DPFork::A0Race::analyze_fixed_boundary(
        regenerated_cohort, futures, unstable).valid);

    auto duplicate = outcomes;
    duplicate[2].installed_prefix_digest =
        duplicate[1].installed_prefix_digest;
    duplicate[6].installed_prefix_digest =
        duplicate[5].installed_prefix_digest;
    assert(!DPFork::A0Race::analyze_fixed_boundary(
        regenerated_cohort, futures, duplicate).valid);
}

}  // namespace

int main() {
    test_cohort_identity_is_explicit_and_collision_free();
    test_future_split_requires_disjoint_preregistered_streams();
    test_hindsight_luck_is_not_reported_as_fixed_uplift();
    test_fixed_comparator_uses_survival_before_area();
    test_fixed_comparator_uses_lower_tail_before_area();
    test_calibration_selection_reserves_both_controls();
    test_incomplete_or_unexecuted_matrix_fails_closed();
    test_mixed_boundary_matrix_fails_closed();
    test_regenerated_source_uses_prefix_digest_as_identity();
    return 0;
}
