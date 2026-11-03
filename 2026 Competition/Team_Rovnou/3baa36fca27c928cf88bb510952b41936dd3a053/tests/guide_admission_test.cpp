#include <cassert>
#include <cstdlib>
#include <cstring>
#include <vector>

#include "../src/dp_fork/guide_admission.h"

static void test_progress_resets_and_accumulates_stuck_score() {
    DPFork::GuideAdmission::ProgressTracker tracker(3);

    tracker.observe(0, 10, 50, false);
    assert(tracker.score(0) == 0);

    tracker.observe(0, 10, 49, false);
    assert(tracker.score(0) == 0);

    tracker.observe(0, 10, 49, false);
    assert(tracker.score(0) == 1);

    tracker.observe(0, 10, 51, false);
    assert(tracker.score(0) == 2);

    tracker.observe(0, 10, 45, false);
    assert(tracker.score(0) == 0);
}

static void test_delay_and_frozen_observations_are_excluded() {
    DPFork::GuideAdmission::ProgressTracker tracker(1);

    tracker.observe(0, 10, 50, false);
    tracker.observe(0, 10, 50, true);
    assert(tracker.score(0) == 0);
    assert(tracker.last_h(0) == 50);

    tracker.observe(0, 10, 50, false);
    assert(tracker.score(0) == 1);
}

static void test_goal_change_resets_score() {
    DPFork::GuideAdmission::ProgressTracker tracker(1);

    tracker.observe(0, 10, 50, false);
    tracker.observe(0, 10, 50, false);
    assert(tracker.score(0) == 1);

    tracker.observe(0, 11, 80, false);
    assert(tracker.score(0) == 0);
    assert(tracker.last_goal(0) == 11);
    assert(tracker.last_h(0) == 80);
}

static void test_stuck_rank_preserves_base_order_on_ties() {
    DPFork::GuideAdmission::ProgressTracker tracker(5);
    tracker.set_score_for_test(0, 2);
    tracker.set_score_for_test(1, 5);
    tracker.set_score_for_test(2, 5);
    tracker.set_score_for_test(3, 0);
    tracker.set_score_for_test(4, 2);

    const std::vector<int> base_order = {4, 2, 1, 0, 3};
    const std::vector<bool> require = {
        true, true, true, false, true,
    };

    const std::vector<int> ranked =
        DPFork::GuideAdmission::rank_stuck_first(
            base_order, require, tracker);

    const std::vector<int> expected = {2, 1, 4, 0};
    assert(ranked == expected);
}

static void test_fill_to_deadline_appends_missing_required_backlog() {
    const std::vector<int> quota_order = {3, 1};
    const std::vector<bool> require = {
        true, true, true, true, true,
    };

    const std::vector<int> filled =
        DPFork::GuideAdmission::fill_to_deadline_order(
            quota_order, require);

    const std::vector<int> expected = {3, 1, 0, 2, 4};
    assert(filled == expected);
}

static void test_fill_to_deadline_preserves_off_quota_order() {
    const std::vector<int> quota_order = {3, 1};
    const std::vector<bool> require = {
        true, true, true, true, true,
    };

    const std::vector<int> admitted =
        DPFork::GuideAdmission::admission_order(
            quota_order, require, /*fill_to_deadline=*/false);

    assert(admitted == quota_order);
}

static void test_fill_to_deadline_composes_with_stuck_priority() {
    DPFork::GuideAdmission::ProgressTracker tracker(5);
    tracker.set_score_for_test(0, 2);
    tracker.set_score_for_test(1, 1);
    tracker.set_score_for_test(2, 5);
    tracker.set_score_for_test(3, 0);
    tracker.set_score_for_test(4, 5);

    const std::vector<int> quota_order = {3, 1};
    const std::vector<bool> require = {
        true, true, true, true, true,
    };

    const std::vector<int> filled =
        DPFork::GuideAdmission::admission_order(
            quota_order, require, /*fill_to_deadline=*/true);
    const std::vector<int> ranked =
        DPFork::GuideAdmission::rank_stuck_first(
            filled, require, tracker);

    const std::vector<int> expected = {2, 4, 0, 1, 3};
    assert(ranked == expected);
}

static void test_fill_to_deadline_gate_defaults_and_env_override() {
    unsetenv("LORR_GUIDE_ADMIT_FILL");
    DPFork::GuideAdmission::admit_fill_map_default() = false;
    assert(!DPFork::GuideAdmission::admit_fill_enabled());

    DPFork::GuideAdmission::admit_fill_map_default() = true;
    assert(DPFork::GuideAdmission::admit_fill_enabled());
    assert(!DPFork::GuideAdmission::admit_fill_enabled(
        /*guide_share_active=*/false));

    setenv("LORR_GUIDE_ADMIT_FILL", "off", 1);
    assert(!DPFork::GuideAdmission::admit_fill_enabled());

    setenv("LORR_GUIDE_ADMIT_FILL", "on", 1);
    DPFork::GuideAdmission::admit_fill_map_default() = false;
    assert(DPFork::GuideAdmission::admit_fill_enabled());
    assert(DPFork::GuideAdmission::admit_fill_enabled(
        /*guide_share_active=*/false));

    unsetenv("LORR_GUIDE_ADMIT_FILL");
    DPFork::GuideAdmission::admit_fill_map_default() = false;
}

static void test_anti_osc_backtrack_tiebreak() {
    assert(DPFork::GuideAdmission::anti_osc_penalty(17, 17) == 1);
    assert(DPFork::GuideAdmission::anti_osc_penalty(18, 17) == 0);
    assert(DPFork::GuideAdmission::anti_osc_penalty(17, -1) == 0);
    assert(DPFork::GuideAdmission::anti_osc_prefers(
        /*a_loc=*/18, /*b_loc=*/17, /*last_loc=*/17));
    assert(!DPFork::GuideAdmission::anti_osc_prefers(
        /*a_loc=*/17, /*b_loc=*/18, /*last_loc=*/17));
    assert(!DPFork::GuideAdmission::anti_osc_prefers(
        /*a_loc=*/18, /*b_loc=*/19, /*last_loc=*/17));
}

int main(int argc, char** argv) {
    const char* arm = argc > 1 ? argv[1] : "logic";
    if (std::strcmp(arm, "gate") == 0) {
        assert(DPFork::GuideAdmission::stuck_enabled());
        return 0;
    }
    if (std::strcmp(arm, "off") == 0) {
        assert(!DPFork::GuideAdmission::stuck_enabled());
        return 0;
    }

    test_progress_resets_and_accumulates_stuck_score();
    test_delay_and_frozen_observations_are_excluded();
    test_goal_change_resets_score();
    test_stuck_rank_preserves_base_order_on_ties();
    test_fill_to_deadline_appends_missing_required_backlog();
    test_fill_to_deadline_preserves_off_quota_order();
    test_fill_to_deadline_composes_with_stuck_priority();
    test_fill_to_deadline_gate_defaults_and_env_override();
    test_anti_osc_backtrack_tiebreak();
    return 0;
}
