// Unit tests for opt-in guide-path refresh budgeting.
//
// The planner has a hard per-episode guide-path deadline. When many agents have
// no real task, rebuilding dummy-goal guide paths consumes scarce A* budget
// without improving task throughput. Remote A/B did not improve task score, so
// these tests keep the policy available but disabled by default.
#include <cassert>
#include <cstdlib>

#include "../src/dp_fork/guide_budget.h"

static void unset_skip_idle_env() {
    unsetenv("LORR_SKIP_IDLE_GUIDE");
}

static void unset_stale_bypass_env() {
    unsetenv("LORR_STALE_GUIDE_BYPASS");
}

static void unset_guide_ms_env() {
    unsetenv("LORR_GUIDE_MS");
}

static void test_default_gate_is_opt_in() {
    unset_skip_idle_env();
    assert(!DPFork::GuideBudget::skip_idle_guide_enabled(true));
    assert(!DPFork::GuideBudget::skip_idle_guide_enabled(false));
}

static void test_env_override() {
    setenv("LORR_SKIP_IDLE_GUIDE", "off", 1);
    assert(!DPFork::GuideBudget::skip_idle_guide_enabled(true));
    setenv("LORR_SKIP_IDLE_GUIDE", "on", 1);
    assert(DPFork::GuideBudget::skip_idle_guide_enabled(false));
    unset_skip_idle_env();
}

static void test_stale_bypass_gate_is_opt_in() {
    unset_stale_bypass_env();
    assert(!DPFork::GuideBudget::stale_guide_bypass_enabled());

    setenv("LORR_STALE_GUIDE_BYPASS", "off", 1);
    assert(!DPFork::GuideBudget::stale_guide_bypass_enabled());
    setenv("LORR_STALE_GUIDE_BYPASS", "on", 1);
    assert(DPFork::GuideBudget::stale_guide_bypass_enabled());
    unset_stale_bypass_env();
}

static void test_guide_ms_cap() {
    unset_guide_ms_env();
    assert(DPFork::GuideBudget::guide_ms_cap() == -1);

    setenv("LORR_GUIDE_MS", "0", 1);
    assert(DPFork::GuideBudget::guide_ms_cap() == 0);

    setenv("LORR_GUIDE_MS", "7", 1);
    assert(DPFork::GuideBudget::guide_ms_cap() == 7);

    setenv("LORR_GUIDE_MS", "-1", 1);
    assert(DPFork::GuideBudget::guide_ms_cap() == -1);

    setenv("LORR_GUIDE_MS", "bad", 1);
    assert(DPFork::GuideBudget::guide_ms_cap() == -1);
    unset_guide_ms_env();
}

static void test_guide_ms_cap_waits_for_warm_coverage() {
    using DPFork::GuideBudget::guide_ms_cap_active;

    assert(!guide_ms_cap_active(-1, 10, 10));
    assert(!guide_ms_cap_active(1, 8, 10));
    assert(guide_ms_cap_active(1, 9, 10));
    assert(!guide_ms_cap_active(1, 89, 100));
    assert(guide_ms_cap_active(1, 90, 100));
    assert(guide_ms_cap_active(1, 0, 0));
}

static void test_idle_agent_clears_stale_guide_without_rebuild() {
    const auto decision = DPFork::GuideBudget::decide_refresh(
        true,   // skip idle guide enabled
        false,  // stale-guide rank bypass disabled
        false,  // no real task
        true,   // stale guide path exists
        false,  // does not end at current dummy task
        false);
    assert(!decision.require_rebuild);
    assert(decision.clear_idle_guide);
}

static void test_idle_agent_without_stale_guide_stays_out_of_budget() {
    const auto decision = DPFork::GuideBudget::decide_refresh(
        true, false, false, false, false, false);
    assert(!decision.require_rebuild);
    assert(!decision.clear_idle_guide);
}

static void test_real_task_still_gets_rebuild_budget() {
    const auto empty_path = DPFork::GuideBudget::decide_refresh(
        true, false, true, false, false, false);
    assert(empty_path.require_rebuild);
    assert(!empty_path.clear_idle_guide);

    const auto goal_changed = DPFork::GuideBudget::decide_refresh(
        true, false, true, true, false, false);
    assert(goal_changed.require_rebuild);

    const auto frozen_hit = DPFork::GuideBudget::decide_refresh(
        true, false, true, true, true, true);
    assert(frozen_hit.require_rebuild);

    const auto already_valid = DPFork::GuideBudget::decide_refresh(
        true, false, true, true, true, false);
    assert(!already_valid.require_rebuild);
}

static void test_opt_out_preserves_baseline_idle_rebuild() {
    const auto decision = DPFork::GuideBudget::decide_refresh(
        false, false, false, true, false, false);
    assert(decision.require_rebuild);
    assert(!decision.clear_idle_guide);
}

static void test_stale_real_task_bypasses_only_rank_consumer() {
    const auto decision = DPFork::GuideBudget::decide_refresh(
        false,  // preserve baseline idle budgeting
        true,   // stale-guide rank bypass enabled
        true,   // real task exists
        true,   // retained path exists
        false,  // retained path ends at an old task
        false);
    assert(decision.require_rebuild);
    assert(!decision.clear_idle_guide);
    assert(decision.bypass_stale_rank);
}

static void test_stale_bypass_preserves_current_goal_and_empty_fallback() {
    const auto current_goal_frozen = DPFork::GuideBudget::decide_refresh(
        false, true, true, true, true, true);
    assert(current_goal_frozen.require_rebuild);
    assert(!current_goal_frozen.bypass_stale_rank);

    const auto no_path = DPFork::GuideBudget::decide_refresh(
        false, true, true, false, false, false);
    assert(no_path.require_rebuild);
    assert(!no_path.bypass_stale_rank);
}

int main() {
    test_default_gate_is_opt_in();
    test_env_override();
    test_stale_bypass_gate_is_opt_in();
    test_guide_ms_cap();
    test_guide_ms_cap_waits_for_warm_coverage();
    test_idle_agent_clears_stale_guide_without_rebuild();
    test_idle_agent_without_stale_guide_stays_out_of_budget();
    test_real_task_still_gets_rebuild_budget();
    test_opt_out_preserves_baseline_idle_rebuild();
    test_stale_real_task_bypasses_only_rank_consumer();
    test_stale_bypass_preserves_current_goal_and_empty_fallback();
    return 0;
}
