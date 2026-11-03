#include <cassert>
#include <cstdint>
#include <memory>
#include <vector>

#include "../../src/dp_fork/executor_causal_lease.h"
#include "../../src/dp_fork/executor_causal_selection.h"
#include "../../src/dp_fork/executor_execution_receipt.h"
#include "../../src/dp_fork/executor_stage_kernel.h"

namespace EC = DPFork::ExecutorCausal;
namespace ER = DPFork::ExecutorReceipt;
namespace EK = DPFork::ExecutorStage;

static EK::KernelInput two_agent_input();

static EC::PreviewReceipt receipt(
        int tasks, int errands, long long task_area,
        long long errand_area, int reached_actions) {
    return EC::PreviewReceipt{
        {tasks, errands, task_area, errand_area}, reached_actions};
}

static void test_executor_snapshot_is_immutable_and_monotonic() {
    EC::ExecutorSnapshotMailbox mailbox;
    EC::ExecutorSnapshot first;
    first.generation = 7;
    first.system_timestep = 10;
    first.stage_input = two_agent_input();
    mailbox.publish(std::move(first));

    const std::shared_ptr<const EC::ExecutorSnapshot> held = mailbox.latest();
    assert(held != nullptr);
    assert(held->generation == 7);

    EC::ExecutorSnapshot stale;
    stale.generation = 6;
    stale.system_timestep = 11;
    stale.stage_input = two_agent_input();
    mailbox.publish(std::move(stale));
    assert(mailbox.latest()->generation == 7);

    EC::ExecutorSnapshot next;
    next.generation = 8;
    next.system_timestep = 12;
    next.stage_input = two_agent_input();
    mailbox.publish(std::move(next));
    assert(mailbox.latest()->generation == 8);
    assert(held->generation == 7);
}

static void test_only_executor_reachable_gain_is_selected() {
    const EC::PreviewReceipt base = receipt(0, 3, 0, 6, 12);
    const std::vector<EC::PreviewReceipt> candidates = {
        // An impossible score attached to no executor-reachable actions must
        // fail closed rather than recreating suffix-only admission.
        receipt(1, 4, 1, 8, 0),
        // Same end count, but one errand is completed earlier in the real
        // executor window. Completion area makes that a causal gain.
        receipt(0, 3, 0, 7, 10),
        // More unweighted actions are not throughput.
        receipt(0, 3, 0, 6, 20),
    };

    assert(EC::select_preview_candidate(base, candidates) == 1);
}

static void test_task_milestone_dominates_lower_order_errands() {
    const EC::PreviewReceipt base = receipt(0, 5, 0, 9, 10);
    const std::vector<EC::PreviewReceipt> candidates = {
        receipt(1, 1, 1, 2, 8),
        receipt(0, 6, 0, 10, 12),
    };

    assert(EC::select_preview_candidate(base, candidates) == 0);
}

static EK::KernelInput two_agent_input() {
    EK::KernelInput input;
    input.cols = 3;
    input.walkable = {true, true, true};
    input.window_steps = 2;
    input.predicted_states = {{0, 0}, {2, 2}};
    input.system_states = input.predicted_states;
    input.visit_order = {{0, {0}}, {2, {1}}};
    input.staged_action_codes = {{}, {}};
    input.plan_action_codes = {{0, 0}, {0, 0}};
    input.frozen_steps = {0, 0};
    return input;
}

static void test_stage_kernel_uses_real_visit_order() {
    const EK::KernelResult result = EK::stage_plan(two_agent_input());

    // Both agents intend to enter cell 1. The executor visit order gives the
    // cell to agent 0 and blocks agent 1; suffix intent is truncated.
    assert(result.predicted_states[0].location == 1);
    assert(result.predicted_states[1].location == 2);
    assert(result.staged_action_codes[0] == std::vector<int>({0}));
    assert(result.staged_action_codes[1].empty());
    assert(result.executed_locations[0] == std::vector<int>({0, 1, 1}));
    assert(result.executed_locations[1] == std::vector<int>({2, 2, 2}));
}

static void test_next_install_boundary_does_not_replay_inflight_queue() {
    EK::KernelInput published;
    published.cols = 4;
    published.walkable = {true, true, true, true};
    published.window_steps = 2;
    published.system_states = {{0, 0}};
    published.predicted_states = {{2, 0}};
    published.visit_order = {{2, {0}}};
    published.staged_action_codes = {{0, 0}};
    published.plan_action_codes = {{}};
    published.frozen_steps = {2};

    // The published queue is the in-flight communication window that produced
    // predicted state 2.  A plan being ranked for the next install must start
    // at that boundary; replaying the old queue would hide every new action.
    EK::KernelInput boundary = EK::next_install_input(
        published, std::vector<EK::AgentState>{{2, 0}});
    boundary.plan_action_codes = {{0}};
    const EK::KernelResult result = EK::stage_plan(std::move(boundary));

    assert(result.valid);
    assert(result.executed_locations[0] == std::vector<int>({2, 3, 3}));
    assert(result.staged_action_codes[0] == std::vector<int>({0}));
}

static void test_milestones_are_scored_after_executor_filtering() {
    EK::KernelInput candidate_input = two_agent_input();
    EK::KernelInput base_input = candidate_input;
    base_input.plan_action_codes = {{3, 3}, {3, 3}};

    const EK::KernelResult base = EK::stage_plan(base_input);
    const EK::KernelResult candidate = EK::stage_plan(candidate_input);
    const std::vector<std::vector<int>> task_chains = {{1}, {1}};
    const EC::PreviewReceipt base_receipt = EC::milestone_receipt(
        base.executed_locations, task_chains,
        /*changed_reachable_actions=*/0);
    const EC::PreviewReceipt candidate_receipt = EC::milestone_receipt(
        candidate.executed_locations, task_chains,
        EC::changed_reachable_actions(
            base.staged_action_codes, candidate.staged_action_codes));

    assert(base_receipt.value.tasks_done == 0);
    assert(candidate_receipt.value.tasks_done == 1);
    assert(candidate_receipt.changed_reachable_actions == 1);
    assert(EC::select_preview_candidate(
               base_receipt, {candidate_receipt}) == 0);
}

static EK::KernelInput deep_preview_input(int window_steps) {
    EK::KernelInput input;
    input.cols = 3;
    input.walkable = {true, true, true};
    input.window_steps = window_steps;
    input.system_states = {{0, 3}};
    input.predicted_states = input.system_states;
    input.visit_order = {{0, {0}}};
    input.staged_action_codes = {{}};
    input.plan_action_codes = {{}};
    input.frozen_steps = {0};
    return input;
}

// A deep suffix is counterfactual evidence only: it cannot justify replacing
// the incumbent unless the executor-filtered actions inside this call's
// committed prefix also change. Once that witness exists, the same deep task
// milestone is admissible.
static void test_deep_milestone_requires_commit_prefix_witness() {
    EK::KernelInput base_prefix_input = deep_preview_input(1);
    base_prefix_input.plan_action_codes = {{EK::kClockwise}};
    const EK::KernelResult base_prefix =
        EK::stage_plan(base_prefix_input);

    EK::KernelInput same_prefix_input = deep_preview_input(1);
    same_prefix_input.plan_action_codes = {{EK::kClockwise}};
    const EK::KernelResult same_prefix =
        EK::stage_plan(same_prefix_input);

    EK::KernelInput changed_prefix_input = deep_preview_input(1);
    changed_prefix_input.plan_action_codes = {{EK::kCounterClockwise}};
    const EK::KernelResult changed_prefix =
        EK::stage_plan(changed_prefix_input);

    EK::KernelInput base_deep_input = deep_preview_input(2);
    base_deep_input.plan_action_codes = {
        {EK::kClockwise, EK::kClockwise}};
    const EK::KernelResult base_deep = EK::stage_plan(base_deep_input);

    EK::KernelInput candidate_deep_input = deep_preview_input(2);
    candidate_deep_input.plan_action_codes = {
        {EK::kClockwise, EK::kForward}};
    const EK::KernelResult candidate_deep =
        EK::stage_plan(candidate_deep_input);
    const std::vector<std::vector<int>> task_chains = {{1}};
    const EC::PreviewReceipt base_receipt = EC::milestone_receipt(
        base_deep.executed_locations, task_chains, 0);

    const EC::PreviewReceipt suffix_only =
        EC::causal_multi_horizon_receipt(
            base_prefix, same_prefix, candidate_deep, task_chains);
    assert(suffix_only.value.tasks_done == 1);
    assert(suffix_only.changed_reachable_actions == 0);
    assert(EC::select_preview_candidate(
               base_receipt, {suffix_only}) == -1);

    const EC::PreviewReceipt witnessed =
        EC::causal_multi_horizon_receipt(
            base_prefix, changed_prefix, candidate_deep, task_chains);
    assert(witnessed.value.tasks_done == 1);
    assert(witnessed.changed_reachable_actions == 1);
    assert(EC::select_preview_candidate(base_receipt, {witnessed}) == 0);
}

static void test_at_most_one_errand_completes_per_executor_tick() {
    const EC::PreviewReceipt receipt = EC::milestone_receipt(
        {{0, 1, 1}}, {{1, 1}}, /*changed_actions=*/1);

    assert(receipt.value.errands_done == 2);
    assert(receipt.value.tasks_done == 1);
    // TaskManager advances idx_next_loc once per tick, so the task is only
    // complete during the second tick, not immediately on first arrival.
    assert(receipt.value.task_area == 1);
    assert(receipt.value.errand_area == 3);
}

static void test_stage_kernel_reports_executor_queue_underrun() {
    EK::KernelInput input;
    input.cols = 2;
    input.walkable = {true, true};
    input.window_steps = 2;
    input.system_states = {{0, 0}};
    input.visit_order = {{0, {0}}};
    input.staged_action_codes = {{}};
    input.plan_action_codes = {{EK::kForward}};
    input.frozen_steps = {0};

    const EK::KernelResult result = EK::stage_plan(input);

    assert(result.valid);
    assert(result.underrun_steps == std::vector<int>({1}));
}

static EK::KernelInput one_agent_input() {
    EK::KernelInput input;
    input.cols = 4;
    input.walkable = {true, true, true, true};
    input.window_steps = 2;
    input.system_states = {{0, 0}};
    input.predicted_states = input.system_states;
    input.visit_order = {{0, {0}}};
    input.staged_action_codes = {{}};
    input.plan_action_codes = {{}};
    input.frozen_steps = {0};
    return input;
}

static void test_stage_kernel_preserves_residual_queue_order() {
    EK::KernelInput input = one_agent_input();
    input.predicted_states = {{1, 0}};
    input.visit_order[1] = {0};
    input.staged_action_codes = {{EK::kForward}};
    input.plan_action_codes = {{EK::kForward}};

    const EK::KernelResult result = EK::stage_plan(input);

    assert(result.executed_locations[0] == std::vector<int>({0, 1, 2}));
    assert(result.staged_action_codes[0] ==
           std::vector<int>({EK::kForward, EK::kForward}));
}

static void test_stage_kernel_honors_frozen_steps() {
    EK::KernelInput input = one_agent_input();
    input.plan_action_codes = {{EK::kForward}};
    input.frozen_steps = {1};

    const EK::KernelResult result = EK::stage_plan(input);

    assert(result.executed_locations[0] == std::vector<int>({0, 0, 1}));
    assert(result.executed_action_codes[0][0] == -1);
    assert(result.executed_action_codes[0][1] == EK::kForward);
}

static void test_stage_kernel_truncates_wall_tail_and_window() {
    EK::KernelInput wall = one_agent_input();
    wall.walkable[1] = false;
    wall.plan_action_codes = {{EK::kForward, EK::kClockwise}};
    const EK::KernelResult wall_result = EK::stage_plan(wall);
    assert(wall_result.plan_broken == std::vector<int>({1}));
    assert(wall_result.staged_action_codes[0].empty());

    EK::KernelInput window = one_agent_input();
    window.plan_action_codes = {{
        EK::kClockwise, EK::kClockwise, EK::kClockwise}};
    const EK::KernelResult window_result = EK::stage_plan(window);
    assert(window_result.staged_action_codes[0].size() == 2);
    assert(window_result.predicted_states[0].orientation == 2);
}

static void test_survival_observation_tracks_executor_receipt() {
    EC::PendingSurvivalPrediction pending;
    pending.valid = true;
    pending.predicted = {1, 3, 0, 0};
    pending.task_progress = {
        {17, 1, 3},
        {23, 0, 2},
    };
    const std::vector<EC::ExecutorSnapshot::TaskProgress> after = {
        // Task 17 advanced by one errand. Disappearance of task 23 means its
        // two remaining errands and task completion reached TaskManager.
        {17, 2, 3},
    };

    const EC::SurvivalTotals totals = EC::with_survival_observation(
        {}, pending, after);

    assert(totals.windows == 1);
    assert(totals.predicted_tasks == 1);
    assert(totals.actual_tasks == 1);
    assert(totals.predicted_errands == 3);
    assert(totals.actual_errands == 3);
    assert(totals.task_abs_error == 0);
    assert(totals.errand_abs_error == 0);
}

static void test_paired_executor_route_reach_opens_bounded_lease() {
    EK::KernelInput counterfactual_input = one_agent_input();
    counterfactual_input.plan_action_codes = {
        {EK::kWait, EK::kWait}};
    const EK::KernelResult counterfactual =
        EK::stage_plan(counterfactual_input);

    EK::KernelInput candidate_input = one_agent_input();
    candidate_input.plan_action_codes = {
        {EK::kForward, EK::kForward}};
    const EK::KernelResult candidate = EK::stage_plan(candidate_input);
    const EC::RoutePotentialReceipt route_gain =
        EC::route_potential_receipt(
            candidate, counterfactual, /*route=*/{0, 1, 2, 3},
            /*selected_portal=*/2, /*changed_agent=*/0,
            /*task_chains=*/{{2}});

    assert(route_gain.valid);
    assert(route_gain.candidate_progress == 2);
    assert(route_gain.counterfactual_progress == 0);
    assert(route_gain.changed_reachable_actions == 2);
    assert(route_gain.candidate_portal_reached);
    assert(route_gain.candidate_portal_reach_step == 2);
    assert(route_gain.candidate_service_completion_step == 2);
    assert(route_gain.counterfactual_service_completion_step == -1);
    assert(EC::paired_service_completion_better(route_gain));

    EC::RoutePotentialReceipt later_service = route_gain;
    later_service.candidate_service_completion_step = 6;
    later_service.counterfactual_service_completion_step = -1;
    later_service.candidate_progress = 100;
    assert(EC::service_completion_receipt_better(
        route_gain, later_service));
    assert(!EC::service_completion_receipt_equal(
        route_gain, later_service));

    const EC::PreviewReceipt base = receipt(0, 2, 0, 3, 0);
    const EC::PreviewReceipt tied = receipt(0, 2, 0, 3, 2);
    // A deep route/service gain cannot open a lease when the installed
    // executor prefix is only tied with the incumbent.
    assert(!EC::deferred_candidate_admissible(
        base, tied, base, route_gain, /*portal_changes=*/1,
        /*door_capacity_dominates=*/true));
    assert(!EC::deferred_candidate_admissible(
        base, tied, base, route_gain, /*portal_changes=*/1,
        /*door_capacity_dominates=*/false));
    const EC::RoutePotentialReceipt turn_reach = {
        /*valid=*/true, /*candidate_progress=*/0,
        /*counterfactual_progress=*/1,
        /*changed_reachable_actions=*/1,
        /*candidate_portal_reached=*/false};
    assert(!EC::deferred_candidate_admissible(
        base, tied, base, turn_reach, /*portal_changes=*/1,
        /*door_capacity_dominates=*/true));
    assert(!EC::deferred_candidate_admissible(
        base, tied, base, route_gain, /*portal_changes=*/2,
        /*door_capacity_dominates=*/true));
    assert(EC::bounded_route_lease_horizon_ticks(
               /*route_steps=*/7, /*ticks_per_step=*/3,
               /*minimum_ticks=*/12, /*maximum_ticks=*/128) == 21);
    assert(EC::bounded_route_lease_horizon_ticks(
               /*route_steps=*/2, /*ticks_per_step=*/3,
               /*minimum_ticks=*/12, /*maximum_ticks=*/128) == 12);
    assert(EC::bounded_route_lease_horizon_ticks(
               /*route_steps=*/100, /*ticks_per_step=*/3,
               /*minimum_ticks=*/12, /*maximum_ticks=*/128) == 128);
    assert(EC::bounded_predicted_service_horizon_ticks(
               /*service_completion_steps=*/7, /*ticks_per_step=*/3,
               /*safety_margin_ticks=*/12,
               /*maximum_ticks=*/128) == 33);
    assert(EC::bounded_predicted_service_horizon_ticks(
               /*service_completion_steps=*/100, /*ticks_per_step=*/3,
               /*safety_margin_ticks=*/12,
               /*maximum_ticks=*/128) == 128);
    assert(EC::service_delay_safety_margin_ticks(
               /*communication_window_ticks=*/12,
               /*maximum_delay_ticks=*/30) == 30);
    assert(EC::service_eval_horizon_cap_ticks(
               /*service_window_steps=*/128, /*ticks_per_step=*/3,
               /*safety_margin_ticks=*/30) == 414);

    const EC::LeaseState idle;
    const EC::LeaseState pending = EC::propose_lease(
        idle, {/*generation=*/7, /*timestep=*/100,
               /*horizon_ticks=*/30, /*task_id=*/11,
               /*task_generation=*/2, /*selected_portal=*/42});
    assert(pending.status == EC::LeaseStatus::kPending);
    assert(EC::lease_is_live(pending));
    assert(idle.status == EC::LeaseStatus::kIdle);

    const EC::LeaseState still_pending = EC::observe_lease(
        pending, {/*generation=*/8, /*timestep=*/104,
                  /*task_id=*/11, /*task_generation=*/2,
                  /*current_cell=*/8, /*staged_route_actions=*/0,
                  /*tasks_completed=*/0, /*errands_completed=*/0,
                  /*executor_non_worse=*/true,
                  /*physical_route_actions=*/0});
    assert(still_pending.status == EC::LeaseStatus::kPending);

    const EC::LeaseState activated = EC::observe_lease(
        still_pending, {/*generation=*/9, /*timestep=*/108,
                        /*task_id=*/11, /*task_generation=*/2,
                        /*current_cell=*/9, /*staged_route_actions=*/2,
                        /*tasks_completed=*/0, /*errands_completed=*/0,
                        /*executor_non_worse=*/true,
                        /*physical_route_actions=*/1});
    assert(activated.status == EC::LeaseStatus::kActivated);
    assert(activated.staged_route_actions == 2);
    assert(activated.physical_route_actions == 1);

    const EC::LeaseState realized = EC::observe_lease(
        activated, {/*generation=*/10, /*timestep=*/112,
                    /*task_id=*/11, /*task_generation=*/3,
                    /*current_cell=*/10, /*staged_route_actions=*/1,
                    /*tasks_completed=*/0, /*errands_completed=*/1,
                    /*executor_non_worse=*/true,
                    /*physical_route_actions=*/0});
    assert(realized.status == EC::LeaseStatus::kRealized);
    assert(realized.errands_completed == 1);
    assert(realized.staged_route_actions == 3);
    assert(!EC::lease_is_live(realized));
}

static void test_executor_lease_fails_closed() {
    const EC::PreviewReceipt base = receipt(0, 2, 0, 4, 0);
    const EC::PreviewReceipt worse = receipt(0, 1, 0, 2, 1);
    const EC::RoutePotentialReceipt route_gain = {
        /*valid=*/true, /*candidate_progress=*/2,
        /*counterfactual_progress=*/0,
        /*changed_reachable_actions=*/1,
        /*candidate_portal_reached=*/true,
        /*candidate_portal_reach_step=*/2,
        /*candidate_service_completion_step=*/5,
        /*counterfactual_service_completion_step=*/7};
    assert(!EC::deferred_candidate_admissible(
        base, worse, base, route_gain, /*portal_changes=*/1,
        /*door_capacity_dominates=*/true));
    assert(!EC::deferred_candidate_admissible(
        base, base, base, {}, /*portal_changes=*/1,
        /*door_capacity_dominates=*/true));

    // A deep replay or p90 improvement cannot open a lease when the paired
    // executor prefix did not change the selected agent's reached action.
    EC::RoutePotentialReceipt suffix_only = route_gain;
    suffix_only.candidate_progress = 0;
    suffix_only.counterfactual_progress = 0;
    suffix_only.changed_reachable_actions = 0;
    suffix_only.candidate_portal_reached = false;
    assert(!EC::deferred_candidate_admissible(
        base, base, base, suffix_only, /*portal_changes=*/1,
        /*door_capacity_dominates=*/true));

    EC::RoutePotentialReceipt portal_only = route_gain;
    portal_only.candidate_service_completion_step = -1;
    portal_only.counterfactual_service_completion_step = -1;
    assert(!EC::deferred_candidate_admissible(
        base, base, base, portal_only, /*portal_changes=*/1,
        /*throughput_proxy_improves=*/true));

    const EC::PreviewReceipt harmful_counterfactual =
        receipt(0, 3, 0, 5, 1);
    assert(!EC::deferred_candidate_admissible(
        base, base, harmful_counterfactual, route_gain,
        /*portal_changes=*/1, /*door_capacity_dominates=*/true));

    const EC::LeaseState pending = EC::propose_lease(
        {}, {/*generation=*/3, /*timestep=*/20,
             /*horizon_ticks=*/8, /*task_id=*/7,
             /*task_generation=*/1, /*selected_portal=*/19});
    const EC::LeaseState duplicate = EC::observe_lease(
        pending, {/*generation=*/3, /*timestep=*/21,
                  /*task_id=*/7, /*task_generation=*/1,
                  /*current_cell=*/4, /*staged_route_actions=*/5,
                  /*tasks_completed=*/0, /*errands_completed=*/0,
                  /*executor_non_worse=*/true,
                  /*physical_route_actions=*/0});
    assert(duplicate.status == EC::LeaseStatus::kPending);
    assert(duplicate.staged_route_actions == 0);

    const EC::LeaseState expired = EC::observe_lease(
        pending, {/*generation=*/4, /*timestep=*/28,
                  /*task_id=*/7, /*task_generation=*/1,
                  /*current_cell=*/4, /*staged_route_actions=*/0,
                  /*tasks_completed=*/0, /*errands_completed=*/0,
                  /*executor_non_worse=*/true,
                  /*physical_route_actions=*/0});
    assert(expired.status == EC::LeaseStatus::kExpired);

    const EC::LeaseState cancelled = EC::observe_lease(
        pending, {/*generation=*/4, /*timestep=*/24,
                  /*task_id=*/8, /*task_generation=*/1,
                  /*current_cell=*/4, /*staged_route_actions=*/1,
                  /*tasks_completed=*/0, /*errands_completed=*/0,
                  /*executor_non_worse=*/true,
                  /*physical_route_actions=*/0});
    assert(cancelled.status == EC::LeaseStatus::kCancelled);

    const EC::LeaseState regressed = EC::observe_lease(
        pending, {/*generation=*/4, /*timestep=*/24,
                  /*task_id=*/7, /*task_generation=*/1,
                  /*current_cell=*/4, /*staged_route_actions=*/1,
                  /*tasks_completed=*/0, /*errands_completed=*/0,
                  /*executor_non_worse=*/false,
                  /*physical_route_actions=*/0});
    assert(regressed.status == EC::LeaseStatus::kCancelled);
}

static void test_route_receipt_counts_only_changed_agent_actions() {
    EK::KernelResult candidate;
    candidate.valid = true;
    candidate.executed_locations = {{0, 1}, {2, 2}};
    candidate.staged_action_codes = {{EK::kForward}, {EK::kClockwise}};
    EK::KernelResult counterfactual = candidate;
    counterfactual.staged_action_codes = {
        {EK::kForward}, {EK::kCounterClockwise}};

    const EC::RoutePotentialReceipt receipt = EC::route_potential_receipt(
        candidate, counterfactual, /*route=*/{0, 1},
        /*selected_portal=*/1, /*changed_agent=*/0,
        /*task_chains=*/{{1}, {}});
    assert(receipt.valid);
    assert(receipt.candidate_progress == 1);
    assert(receipt.changed_reachable_actions == 0);
}

static void test_route_activation_counts_only_executor_forward_progress() {
    const std::vector<int> route = {1, 2, 3, 8};
    assert(EC::staged_route_progress(route, {1, 2, 2, 3}) == 2);
    assert(EC::staged_route_progress(route, {1, 1, 1, 1}) == 0);
    assert(EC::staged_route_progress(route, {1, 5, 6, 7}) == 0);
    assert(EC::staged_route_progress(route, {3, 8, 8}) == 1);
}

static void test_portal_reach_is_not_a_throughput_realization() {
    const EC::LeaseState pending = EC::propose_lease(
        {}, {/*generation=*/1, /*timestep=*/10,
             /*horizon_ticks=*/20, /*task_id=*/4,
             /*task_generation=*/0, /*selected_portal=*/9});
    const EC::LeaseState at_portal = EC::observe_lease(
        pending, {/*generation=*/2, /*timestep=*/14,
                  /*task_id=*/4, /*task_generation=*/0,
                  /*current_cell=*/9, /*staged_route_actions=*/3,
                  /*tasks_completed=*/0, /*errands_completed=*/0,
                  /*executor_non_worse=*/true,
                  /*physical_route_actions=*/1});

    assert(at_portal.status == EC::LeaseStatus::kActivated);
    assert(EC::lease_is_live(at_portal));
    const EC::LeaseState completed = EC::observe_lease(
        at_portal, {/*generation=*/3, /*timestep=*/18,
                    /*task_id=*/4, /*task_generation=*/1,
                    /*current_cell=*/12, /*staged_route_actions=*/1,
                    /*tasks_completed=*/0, /*errands_completed=*/1,
                    /*executor_non_worse=*/true,
                    /*physical_route_actions=*/0});
    assert(completed.status == EC::LeaseStatus::kRealized);
}

static void test_failed_lease_cannot_persist_or_overlap() {
    EC::LeaseState idle;
    EC::LeaseState pending = EC::propose_lease(
        {}, {/*generation=*/1, /*timestep=*/10,
             /*horizon_ticks=*/20, /*task_id=*/4,
             /*task_generation=*/0, /*selected_portal=*/9});
    EC::LeaseState realized = pending;
    realized.status = EC::LeaseStatus::kRealized;
    EC::LeaseState expired = pending;
    expired.status = EC::LeaseStatus::kExpired;
    EC::LeaseState cancelled = pending;
    cancelled.status = EC::LeaseStatus::kCancelled;

    assert(EC::lease_guidance_can_persist(idle));
    assert(EC::lease_guidance_can_persist(realized));
    assert(!EC::lease_guidance_can_persist(expired));
    assert(!EC::lease_guidance_can_persist(cancelled));
    assert(EC::fleet_can_propose_lease({idle, realized}));
    assert(!EC::fleet_can_propose_lease({idle, pending}));
}

static void test_direct_action_writeback_cannot_leak_portal_commitment() {
    assert(!EC::opens_portal_commitment(
        EC::AdoptionKind::kDirectActionWriteback));
    assert(EC::opens_portal_commitment(
        EC::AdoptionKind::kPairedDeferredRoute));
}

static void test_lease_totals_count_terminal_receipts_once() {
    const EC::LeaseState pending = EC::propose_lease(
        {}, {/*generation=*/1, /*timestep=*/10,
             /*horizon_ticks=*/20, /*task_id=*/4,
             /*task_generation=*/0, /*selected_portal=*/9});
    const EC::LeaseState activated = EC::observe_lease(
        pending, {/*generation=*/2, /*timestep=*/14,
                  /*task_id=*/4, /*task_generation=*/0,
                  /*current_cell=*/2, /*staged_route_actions=*/3,
                  /*tasks_completed=*/0, /*errands_completed=*/0,
                  /*executor_non_worse=*/true,
                  /*physical_route_actions=*/1});
    const EC::LeaseState realized = EC::observe_lease(
        activated, {/*generation=*/3, /*timestep=*/18,
                    /*task_id=*/4, /*task_generation=*/1,
                    /*current_cell=*/5, /*staged_route_actions=*/1,
                    /*tasks_completed=*/0, /*errands_completed=*/1,
                    /*executor_non_worse=*/true,
                    /*physical_route_actions=*/0});
    const EC::LeaseState task_realized = EC::observe_lease(
        activated, {/*generation=*/3, /*timestep=*/18,
                    /*task_id=*/4, /*task_generation=*/1,
                    /*current_cell=*/5, /*staged_route_actions=*/1,
                    /*tasks_completed=*/1, /*errands_completed=*/0,
                    /*executor_non_worse=*/true,
                    /*physical_route_actions=*/0});
    assert(task_realized.tasks_completed == 1);

    const EC::LeaseTotals proposed_totals = EC::with_lease_transition(
        {}, {}, pending);
    const EC::LeaseTotals activated_totals = EC::with_lease_transition(
        proposed_totals, pending, activated);
    const EC::LeaseTotals realized_totals = EC::with_lease_transition(
        activated_totals, activated, realized);
    const EC::LeaseTotals unchanged = EC::with_lease_transition(
        realized_totals, realized, realized);

    assert(unchanged.proposed == 1);
    assert(unchanged.activated == 1);
    assert(unchanged.realized == 1);
    assert(unchanged.expired == 0);
    assert(unchanged.cancelled == 0);
    assert(unchanged.staged_route_actions == 4);
    assert(unchanged.physical_route_actions == 1);
    assert(unchanged.errands_completed == 1);
}

static void test_natural_task_progress_cannot_realize_pending_lease() {
    const EC::LeaseState pending = EC::propose_lease(
        {}, {/*generation=*/1, /*timestep=*/10,
             /*horizon_ticks=*/20, /*task_id=*/4,
             /*task_generation=*/0, /*selected_portal=*/9});
    const EC::LeaseState staged_only = EC::observe_lease(
        pending, {/*generation=*/2, /*timestep=*/14,
                  /*task_id=*/4, /*task_generation=*/0,
                  /*current_cell=*/9, /*staged_route_actions=*/3,
                  /*tasks_completed=*/0, /*errands_completed=*/0,
                  /*executor_non_worse=*/true,
                  /*physical_route_actions=*/0});
    assert(staged_only.status == EC::LeaseStatus::kPending);

    const EC::LeaseState natural_progress = EC::observe_lease(
        pending, {/*generation=*/2, /*timestep=*/14,
                  /*task_id=*/4, /*task_generation=*/1,
                  /*current_cell=*/9, /*staged_route_actions=*/3,
                  /*tasks_completed=*/0, /*errands_completed=*/1,
                  /*executor_non_worse=*/true,
                  /*physical_route_actions=*/0});

    assert(natural_progress.status == EC::LeaseStatus::kCancelled);
    assert(natural_progress.status != EC::LeaseStatus::kRealized);
}

static ER::CommandIntent execution_intent(bool command_go) {
    return {/*plan_generation=*/9, /*command_timestep=*/20,
            /*agent=*/3, /*task_id=*/41, /*task_generation=*/2,
            /*action_code=*/EK::kForward, command_go,
            {/*location=*/7, /*orientation=*/0, /*counter=*/2}};
}

static void test_actual_receipt_requires_observed_physical_execution() {
    const ER::ExecutionReceipt stopped = ER::observe_execution(
        execution_intent(false), /*observed_timestep=*/21,
        {/*location=*/8, /*orientation=*/0, /*counter=*/0});
    assert(!ER::executed_forward(stopped));

    const ER::ExecutionReceipt delayed = ER::observe_execution(
        execution_intent(true), /*observed_timestep=*/21,
        {/*location=*/7, /*orientation=*/0, /*counter=*/2});
    assert(!ER::executed_forward(delayed));

    const ER::ExecutionReceipt moved = ER::observe_execution(
        execution_intent(true), /*observed_timestep=*/21,
        {/*location=*/8, /*orientation=*/0, /*counter=*/0});
    assert(ER::executed_forward(moved));
    assert(ER::matches_commitment(
        moved, /*agent=*/3, /*task_id=*/41, /*task_generation=*/2,
        /*minimum_plan_generation=*/9));
    assert(!ER::matches_commitment(
        moved, /*agent=*/3, /*task_id=*/41, /*task_generation=*/2,
        /*minimum_plan_generation=*/10));
}

static void test_execution_receipt_mailbox_is_monotonic_and_immutable() {
    ER::ExecutionReceiptMailbox mailbox;
    mailbox.publish_plan_generation(9);
    mailbox.publish({ER::observe_execution(
        execution_intent(true), /*observed_timestep=*/21,
        {/*location=*/8, /*orientation=*/0, /*counter=*/0})});

    const std::vector<ER::ExecutionReceipt> first = mailbox.after(0);
    assert(first.size() == 1);
    assert(first.front().sequence == 1);
    assert(mailbox.latest_plan_generation() == 9);

    mailbox.publish({ER::observe_execution(
        execution_intent(false), /*observed_timestep=*/22,
        {/*location=*/8, /*orientation=*/0, /*counter=*/0})});
    const std::vector<ER::ExecutionReceipt> second = mailbox.after(1);
    assert(second.size() == 1);
    assert(second.front().sequence == 2);
    assert(first.front().sequence == 1);

    mailbox.discard_through(1);
    const std::vector<ER::ExecutionReceipt> retained = mailbox.after(0);
    assert(retained.size() == 1);
    assert(retained.front().sequence == 2);
}

static void test_task_reassignment_is_not_lease_completion() {
    const EC::ObservedLeaseTaskProgress reassigned =
        EC::observed_lease_task_progress(
            /*lease_task_id=*/41, /*lease_generation=*/2,
            /*current_task_id=*/99, /*current_generation=*/0,
            /*leased_task_present=*/true, /*total_errands=*/4,
            /*leased_task_generation=*/3);
    assert(reassigned.tasks_completed == 0);
    assert(reassigned.errands_completed == 0);

    const EC::ObservedLeaseTaskProgress progressed =
        EC::observed_lease_task_progress(
            /*lease_task_id=*/41, /*lease_generation=*/2,
            /*current_task_id=*/41, /*current_generation=*/3,
            /*leased_task_present=*/true, /*total_errands=*/4,
            /*leased_task_generation=*/3);
    assert(progressed.tasks_completed == 0);
    assert(progressed.errands_completed == 1);

    const EC::ObservedLeaseTaskProgress completed =
        EC::observed_lease_task_progress(
            /*lease_task_id=*/41, /*lease_generation=*/2,
            /*current_task_id=*/99, /*current_generation=*/0,
            /*leased_task_present=*/false, /*total_errands=*/4,
            /*leased_task_generation=*/4);
    assert(completed.tasks_completed == 1);
    assert(completed.errands_completed == 2);
}

int main() {
    test_executor_snapshot_is_immutable_and_monotonic();
    test_only_executor_reachable_gain_is_selected();
    test_task_milestone_dominates_lower_order_errands();
    test_stage_kernel_uses_real_visit_order();
    test_next_install_boundary_does_not_replay_inflight_queue();
    test_milestones_are_scored_after_executor_filtering();
    test_deep_milestone_requires_commit_prefix_witness();
    test_at_most_one_errand_completes_per_executor_tick();
    test_stage_kernel_reports_executor_queue_underrun();
    test_stage_kernel_preserves_residual_queue_order();
    test_stage_kernel_honors_frozen_steps();
    test_stage_kernel_truncates_wall_tail_and_window();
    test_survival_observation_tracks_executor_receipt();
    test_paired_executor_route_reach_opens_bounded_lease();
    test_executor_lease_fails_closed();
    test_route_receipt_counts_only_changed_agent_actions();
    test_route_activation_counts_only_executor_forward_progress();
    test_portal_reach_is_not_a_throughput_realization();
    test_failed_lease_cannot_persist_or_overlap();
    test_direct_action_writeback_cannot_leak_portal_commitment();
    test_lease_totals_count_terminal_receipts_once();
    test_actual_receipt_requires_observed_physical_execution();
    test_execution_receipt_mailbox_is_monotonic_and_immutable();
    test_task_reassignment_is_not_lease_completion();
    test_natural_task_progress_cannot_realize_pending_lease();
    return 0;
}
