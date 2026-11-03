#include "../../src/dp_fork/anneal_prefix_objective.h"
#include "../../src/dp_fork/executor_causal_selection.h"

#include <cassert>
#include <string>
#include <vector>

namespace {

DPFork::AnnealExec::AnytimeValue make_anytime_value(
        DPFork::AnnealExec::TaskChainValue committed,
        DPFork::AnnealExec::TaskChainValue p90,
        DPFork::AnnealExec::TaskChainValue horizon) {
    return {committed, p90, horizon, 0, 0, false, false, {}, 0, 0, false,
            0, 0, 0, 0, 0, 0, 0};
}

}  // namespace

int main() {
    namespace AnnealExec = DPFork::AnnealExec;
    using AnnealExec::AnytimeValue;

    const AnytimeValue incumbent =
        make_anytime_value({1, 2}, {1, 2}, {1, 2});
    const AnytimeValue suffix_only_gain =
        make_anytime_value({1, 2}, {3, 7}, {4, 11});
    const AnytimeValue installed_prefix_gain =
        make_anytime_value({2, 0}, {2, 0}, {2, 0});
    constexpr long long remaining_errands = 20;

    const long long incumbent_score =
        AnnealExec::encode_installed_prefix_value(
            incumbent, remaining_errands);
    assert(AnnealExec::encode_installed_prefix_value(
               suffix_only_gain, remaining_errands) == incumbent_score);
    assert(AnnealExec::encode_installed_prefix_value(
               installed_prefix_gain, remaining_errands) > incumbent_score);

    namespace ExecutorCausal = DPFork::ExecutorCausal;
    constexpr int agents = 4;
    constexpr int window_steps = 4;
    const ExecutorCausal::MilestoneValue earlier_task{1, 0, 4, 0};
    const ExecutorCausal::MilestoneValue later_task{1, 0, 1, 0};
    const ExecutorCausal::MilestoneValue errands_only{0, 3, 0, 12};
    assert(ExecutorCausal::encode_installed_prefix_value(
               earlier_task, agents, remaining_errands, window_steps) >
           ExecutorCausal::encode_installed_prefix_value(
               later_task, agents, remaining_errands, window_steps));
    assert(ExecutorCausal::encode_installed_prefix_value(
               later_task, agents, remaining_errands, window_steps) >
           ExecutorCausal::encode_installed_prefix_value(
               errands_only, agents, remaining_errands, window_steps));

    // A dense tie-break must never outrank service.  This is the central
    // guard against repeating the distance-only OP objective failure.
    const AnnealExec::DensePrefixValue task_completion{
        {1, 0, 0, 0}, 100, 9, 9, 0, 0, 1, true};
    const AnnealExec::DensePrefixValue motion_only{
        {0, 0, 0, 0}, 0, 0, 0, 8, 8, 1, true};
    assert(AnnealExec::dense_prefix_better(
        task_completion, motion_only));
    assert(!AnnealExec::dense_prefix_better(
        motion_only, task_completion));

    // When the exact four-step service receipt is tied, remaining distance to
    // the current errand is the first dense discriminator.  Executor motion
    // and blocked/underrun slots are only later congestion tie-breaks.
    const AnnealExec::DensePrefixValue nearer{
        {0, 0, 0, 0}, 3, 4, 4, 1, 0, 1, true};
    const AnnealExec::DensePrefixValue farther_but_freer{
        {0, 0, 0, 0}, 4, 0, 0, 8, 8, 1, true};
    assert(AnnealExec::dense_prefix_better(nearer, farther_but_freer));

    const AnnealExec::DensePrefixValue blocked{
        {0, 0, 0, 0}, 3, 2, 0, 2, 2, 1, true};
    const AnnealExec::DensePrefixValue flowing{
        {0, 0, 0, 0}, 3, 0, 0, 2, 2, 1, true};
    assert(AnnealExec::dense_prefix_better(flowing, blocked));

    // The value is derived from the production stage-kernel receipt, not from
    // a horizon-wide rollout.  One blocked slot and two true underrun slots
    // remain after one physically executable forward action.
    DPFork::ExecutorStage::KernelResult staged;
    staged.valid = true;
    staged.executed_locations = {{0, 1, 1}, {4, 4, 4}};
    staged.executed_action_codes = {
        {DPFork::ExecutorStage::kForward, -1}, {-1, -1}};
    staged.underrun_steps = {0, 2};
    const AnnealExec::DensePrefixValue staged_value =
        AnnealExec::dense_prefix_value(
            staged, {{2}, {5}}, {1, 1}, /*changed_actions=*/1);
    assert(staged_value.valid);
    assert(staged_value.milestone.tasks_done == 0);
    assert(staged_value.milestone.errands_done == 0);
    assert(staged_value.remaining_goal_distance == 2);
    assert(staged_value.blocked_action_steps == 1);
    assert(staged_value.underrun_steps == 2);
    assert(staged_value.executed_actions == 1);
    assert(staged_value.forward_actions == 1);

    // Progressive down-selection must rank all available ids, not retain the
    // first ids by construction.  Ties remain deterministic by candidate id.
    const std::vector<int> active = {10, 11, 12, 13};
    const std::vector<AnnealExec::DensePrefixValue> rank_values = {
        farther_but_freer, nearer, flowing, flowing};
    assert(AnnealExec::dense_prefix_survivors(active, rank_values, 3) ==
           std::vector<int>({11, 12, 13}));

    // Final admission uses the same ordering but still requires a changed
    // executor-reachable action; an unchanged attractive preview is inert.
    AnnealExec::DensePrefixValue unchanged_nearer = nearer;
    unchanged_nearer.changed_reachable_actions = 0;
    assert(AnnealExec::select_dense_prefix_candidate(
               farther_but_freer,
               {unchanged_nearer, nearer, task_completion}) == 2);

    // The chain-ETA value must keep pricing the remaining errand chain
    // after the front errand is reached.  The historical dense value sees a
    // zero current-goal distance here and would park; the chain value retains
    // the nine-step tail and converts both travel and executor loss to ticks.
    DPFork::ExecutorStage::KernelResult reached_front;
    reached_front.valid = true;
    reached_front.executed_locations = {{0, 1, 1}};
    reached_front.executed_action_codes = {
        {DPFork::ExecutorStage::kForward, -1}};
    reached_front.underrun_steps = {0};
    const AnnealExec::DensePrefixValue parked_at_front =
        AnnealExec::chain_eta_prefix_value(
            reached_front, {{1, 10}}, {9}, /*changed_actions=*/1,
            /*action_ticks=*/5);
    assert(parked_at_front.valid);
    assert(parked_at_front.milestone.errands_done == 1);
    assert(parked_at_front.remaining_errands == 1);
    assert(parked_at_front.remaining_chain_travel_ticks == 45);
    assert(parked_at_front.realized_delay_ticks == 5);
    assert(parked_at_front.expected_delay_ticks == 45);
    assert(parked_at_front.expected_chain_ticks == 90);

    const auto absolute_distance = [](int from, int to) {
        return from >= to ? from - to : to - from;
    };
    assert(AnnealExec::remaining_chain_steps(
               reached_front.executed_locations, {{1, 10, 12}},
               absolute_distance) == std::vector<int>({11}));

    DPFork::ExecutorStage::KernelResult reached_second = reached_front;
    reached_second.executed_locations = {{0, 1, 10}};
    assert(AnnealExec::remaining_chain_steps(
               reached_second.executed_locations, {{1, 10, 12}},
               absolute_distance) == std::vector<int>({2}));

    // Equal service receipts are ordered by expected chain time, including
    // delay that reached the production stage kernel.  This is the dense
    // throughput proxy used only by the explicit chain-ETA admission mode.
    AnnealExec::DensePrefixValue chain_progress = parked_at_front;
    chain_progress.remaining_chain_travel_ticks = 25;
    chain_progress.expected_delay_ticks = 5;
    chain_progress.expected_chain_ticks = 30;
    assert(AnnealExec::dense_prefix_better(
        chain_progress, parked_at_front,
        AnnealExec::AdmissionRankMode::kChainEta));
    assert(!AnnealExec::dense_prefix_better(
        parked_at_front, chain_progress,
        AnnealExec::AdmissionRankMode::kChainEta));

    AnnealExec::DensePrefixValue slower_task_completion = parked_at_front;
    slower_task_completion.milestone.tasks_done = 1;
    slower_task_completion.expected_chain_ticks = 1000;
    assert(AnnealExec::dense_prefix_better(
        slower_task_completion, chain_progress,
        AnnealExec::AdmissionRankMode::kChainEta));
    assert(AnnealExec::encode_chain_eta_prefix_value(
               chain_progress, /*agents=*/1, /*remaining_errands=*/2,
               /*window_steps=*/2) >
           AnnealExec::encode_chain_eta_prefix_value(
               parked_at_front, /*agents=*/1, /*remaining_errands=*/2,
               /*window_steps=*/2));
    assert(AnnealExec::encode_chain_eta_prefix_value(
               slower_task_completion, /*agents=*/1,
               /*remaining_errands=*/2, /*window_steps=*/2) >
           AnnealExec::encode_chain_eta_prefix_value(
               chain_progress, /*agents=*/1, /*remaining_errands=*/2,
               /*window_steps=*/2));

    // A fixed 1e9 ETA radix overflows once room's service digits are near
    // their legal maximum and collapses distinct ETAs to LLONG_MAX.  The
    // boundary-derived radix must retain ordering without saturation.
    AnnealExec::DensePrefixValue room_fast = parked_at_front;
    room_fast.milestone = {150, 225, 600, 900};
    room_fast.expected_chain_ticks = 100;
    AnnealExec::DensePrefixValue room_slow = room_fast;
    room_slow.expected_chain_ticks = 200;
    const long long encoded_room_fast =
        AnnealExec::encode_chain_eta_prefix_value(
            room_fast, /*agents=*/150, /*remaining_errands=*/225,
            /*window_steps=*/4);
    const long long encoded_room_slow =
        AnnealExec::encode_chain_eta_prefix_value(
            room_slow, /*agents=*/150, /*remaining_errands=*/225,
            /*window_steps=*/4);
    assert(encoded_room_fast > encoded_room_slow);
    assert(encoded_room_fast < std::numeric_limits<long long>::max());

    assert(AnnealExec::parse_admission_rank_mode("chain_eta") ==
           AnnealExec::AdmissionRankMode::kChainEta);
    assert(std::string(AnnealExec::admission_rank_mode_name(
               AnnealExec::AdmissionRankMode::kChainEta)) ==
           "chain_eta");
    return 0;
}
