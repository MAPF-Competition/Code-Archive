// Tests for the serial guide-loop break-reason taxonomy (FWRB26 C0a).
//
// The diagnostic value under test: distinguishing a time-bound supply gap
// (deadline break, an untried tail that a budget re-split can recover) from a
// structurally-bound one (search-failure break, a dropped tail that more time
// cannot fix). dropped() and reason must separate those two so the consumer
// gate does not misattribute the fix.

#include <cassert>
#include <cstring>

#include "../../src/dp_fork/guide_taxonomy.h"

namespace {

using DPFork::GuideTaxonomy::AttemptStats;
using DPFork::GuideTaxonomy::BreakReason;
using DPFork::GuideTaxonomy::dropped;
using DPFork::GuideTaxonomy::failed;
using DPFork::GuideTaxonomy::reason_name;

void test_completed_loop_has_no_dropped_and_no_failure() {
    AttemptStats stats{100, 100, 100, BreakReason::kCompleted};
    assert(dropped(stats) == 0);
    assert(failed(stats) == 0);
    assert(std::strcmp(reason_name(stats.reason), "completed") == 0);
}

void test_deadline_break_drops_the_untried_tail_with_no_failure() {
    // The loop timed out after 40 successful attempts; agents 41..100 were
    // never tried. Every attempt succeeded, so this is purely time-bound.
    AttemptStats stats{100, 40, 40, BreakReason::kDeadline};
    assert(dropped(stats) == 60);
    assert(failed(stats) == 0);
    assert(std::strcmp(reason_name(stats.reason), "deadline") == 0);
}

void test_search_failure_break_has_one_failure_and_drops_the_rest() {
    // Agent 40's A* failed: 40 succeeded, 1 failed, and 59 were never tried.
    // A budget re-split cannot recover them; this is the signature that the
    // fix is a break-style change, not more time.
    AttemptStats stats{100, 41, 40, BreakReason::kSearchFailure};
    assert(dropped(stats) == 59);
    assert(failed(stats) == 1);
    assert(std::strcmp(reason_name(stats.reason), "search_failure") == 0);
}

void test_dropped_and_failed_are_clamped_nonnegative() {
    AttemptStats stats{10, 20, 25, BreakReason::kCompleted};
    assert(dropped(stats) == 0);
    assert(failed(stats) == 0);
}

}  // namespace

int main() {
    test_completed_loop_has_no_dropped_and_no_failure();
    test_deadline_break_drops_the_untried_tail_with_no_failure();
    test_search_failure_break_has_one_failure_and_drops_the_rest();
    test_dropped_and_failed_are_clamped_nonnegative();
    return 0;
}
