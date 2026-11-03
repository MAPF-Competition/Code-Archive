#include <cassert>
#include <cstdint>
#include <vector>

#include "../../src/dp_fork/a0_oracle_probe.h"

namespace {

using DPFork::A0Oracle::CandidateOutcome;
using DPFork::A0Oracle::ClosedLoopTrialReceipt;
using DPFork::A0Oracle::Config;
using DPFork::A0Oracle::MatchInput;
using DPFork::A0Oracle::Mode;
using DPFork::A0Oracle::TrialContract;

void test_parser_is_strict_and_default_off() {
    const Config disabled = DPFork::A0Oracle::parse_config(nullptr);
    assert(disabled.valid);
    assert(disabled.mode == Mode::kOff);

    const Config record =
        DPFork::A0Oracle::parse_config(
            "a0_record:120:3:9:0123456789abcdef");
    assert(record.valid);
    assert(record.mode == Mode::kRecord);
    assert(record.target_timestep == 120);
    assert(record.evaluation_windows == 3);
    assert(record.trial_id == 9);
    assert(record.future_seed == UINT64_C(0x0123456789abcdef));

    const Config final_horizon = DPFork::A0Oracle::parse_config(
        "a0_record:100:20:9:0123456789abcdef");
    assert(final_horizon.valid);
    assert(final_horizon.evaluation_windows == 20);

    const Config inject = DPFork::A0Oracle::parse_config(
        "a0_inject:120:7:3:9:0123456789abcdef:"
        "0123456789abcdef:fedcba9876543210:"
        "0000:00010123456789abcdef:00010201");
    assert(inject.valid);
    assert(inject.mode == Mode::kInject);
    assert(inject.target_timestep == 120);
    assert(inject.candidate_id == 7);
    assert(inject.evaluation_windows == 3);
    assert(inject.trial_id == 9);
    assert(inject.future_seed == UINT64_C(0x0123456789abcdef));
    assert(inject.expected_snapshot_digest == UINT64_C(0x0123456789abcdef));
    assert(inject.expected_candidate_digest == UINT64_C(0xfedcba9876543210));
    assert(inject.replay_history_encoded == "0000");
    assert(inject.priority_bits_encoded == "00010123456789abcdef");
    assert(inject.candidate_prefix_encoded == "00010201");

    const Config production_prefix = DPFork::A0Oracle::parse_config(
        "a0_inject:120:256:3:9:0123456789abcdef:"
        "0123456789abcdef:fedcba9876543210:"
        "0000:00010123456789abcdef:00010201");
    assert(production_prefix.valid);
    assert(production_prefix.candidate_id ==
           DPFork::A0Oracle::kProductionCandidateId);

    const std::vector<const char*> invalid_values{
        "a0_record:-1:3",
        "a0_record:120:0",
        "a0_record:120:9",
        "a0_record:120:3:trailing",
        "a0_record:120:3:9:bad",
        "a0_record:100:21:9:0123456789abcdef",
        "a0_inject:120:257:3:9:0123456789abcdef:"
        "0123456789abcdef:fedcba9876543210:"
        "0000:00010123456789abcdef:00010201",
        "a0_inject:120:7:3:bad:fedcba9876543210",
        "a0_inject:120:7:3:0123456789abcdef:fedcba9876543210",
        "a0_inject:120:7:3:0123456789abcdef:fedcba9876543210:tail",
    };
    for (const char* raw : invalid_values) {
        const Config parsed = DPFork::A0Oracle::parse_config(raw);
        assert(!parsed.valid);
        assert(parsed.mode == Mode::kOff);
    }
}

void test_a0_probe_enables_executor_receipts_without_profiler() {
    const Config disabled = DPFork::A0Oracle::parse_config(nullptr);
    const Config record = DPFork::A0Oracle::parse_config(
        "a0_record:120:3:9:0123456789abcdef");
    const Config inject = DPFork::A0Oracle::parse_config(
        "a0_inject:120:7:3:9:0123456789abcdef:"
        "0123456789abcdef:fedcba9876543210:"
        "0000:00010123456789abcdef:00010201");

    assert(DPFork::A0Oracle::executor_receipts_enabled(
        /*profiler_enabled=*/true, /*anneal_enabled=*/true, disabled));
    assert(DPFork::A0Oracle::executor_receipts_enabled(
        /*profiler_enabled=*/false, /*anneal_enabled=*/true, record));
    assert(DPFork::A0Oracle::executor_receipts_enabled(
        /*profiler_enabled=*/false, /*anneal_enabled=*/true, inject));
    assert(!DPFork::A0Oracle::executor_receipts_enabled(
        /*profiler_enabled=*/false, /*anneal_enabled=*/true, disabled));
    assert(!DPFork::A0Oracle::executor_receipts_enabled(
        /*profiler_enabled=*/true, /*anneal_enabled=*/false, record));
}

void test_probe_is_room_and_target_boundary_only() {
    const Config record =
        DPFork::A0Oracle::parse_config(
            "a0_record:120:3:9:0123456789abcdef");
    assert(DPFork::A0Oracle::should_record(record, 120, true));
    assert(!DPFork::A0Oracle::should_record(record, 119, true));
    assert(!DPFork::A0Oracle::should_record(record, 120, false));

    const Config inject = DPFork::A0Oracle::parse_config(
        "a0_inject:120:7:3:9:0123456789abcdef:"
        "0123456789abcdef:fedcba9876543210:"
        "0000:00010123456789abcdef:00010201");
    const MatchInput exact{
        120, true, 256, UINT64_C(0x0123456789abcdef),
        UINT64_C(0xfedcba9876543210)};
    assert(DPFork::A0Oracle::can_inject(inject, exact));

    const Config production_prefix = DPFork::A0Oracle::parse_config(
        "a0_inject:120:256:3:9:0123456789abcdef:"
        "0123456789abcdef:fedcba9876543210:"
        "0000:00010123456789abcdef:00010201");
    assert(DPFork::A0Oracle::can_inject(production_prefix, exact));

    const MatchInput snapshot_mismatch{
        120, true, 256, exact.snapshot_digest ^ 1,
        exact.candidate_digest};
    assert(!DPFork::A0Oracle::can_inject(inject, snapshot_mismatch));
    const MatchInput candidate_mismatch{
        120, true, 256, exact.snapshot_digest,
        exact.candidate_digest ^ 1};
    assert(!DPFork::A0Oracle::can_inject(inject, candidate_mismatch));
    const MatchInput incomplete_pool{
        120, true, 7, exact.snapshot_digest, exact.candidate_digest};
    assert(!DPFork::A0Oracle::can_inject(inject, incomplete_pool));
    const MatchInput non_room{
        120, false, 256, exact.snapshot_digest, exact.candidate_digest};
    assert(!DPFork::A0Oracle::can_inject(inject, non_room));
}

void test_prefix_execution_requires_physical_action_from_exact_plan() {
    using DPFork::A0Oracle::ObservedPrefixAction;
    const std::vector<ObservedPrefixAction> staged_or_wrong_generation{
        {/*plan_generation=*/40, /*command_go=*/true,
         /*physical_forward=*/true, /*physical_turn=*/false},
        {/*plan_generation=*/41, /*command_go=*/true,
         /*physical_forward=*/false, /*physical_turn=*/false},
    };
    assert(!DPFork::A0Oracle::prefix_execution_observed(
        41, staged_or_wrong_generation));

    const std::vector<ObservedPrefixAction> executed{
        {/*plan_generation=*/41, /*command_go=*/true,
         /*physical_forward=*/false, /*physical_turn=*/true},
    };
    assert(DPFork::A0Oracle::prefix_execution_observed(41, executed));
}

void test_prefix_receipt_cursor_survives_other_mailbox_consumers() {
    using DPFork::A0Oracle::ObservedPrefixAction;
    using DPFork::A0Oracle::PrefixReceiptState;
    const PrefixReceiptState before{/*expected_plan_generation=*/41,
                                    /*receipt_cursor=*/7,
                                    /*prefix_executed=*/false};
    const std::vector<ObservedPrefixAction> consumed_elsewhere{
        {/*plan_generation=*/40, /*command_go=*/true,
         /*physical_forward=*/true, /*physical_turn=*/false,
         /*sequence=*/8},
        {/*plan_generation=*/41, /*command_go=*/true,
         /*physical_forward=*/false, /*physical_turn=*/true,
         /*sequence=*/9},
    };
    const PrefixReceiptState observed =
        DPFork::A0Oracle::with_prefix_execution_receipts(
            before, consumed_elsewhere);
    assert(observed.receipt_cursor == 9);
    assert(observed.prefix_executed);

    const PrefixReceiptState duplicate =
        DPFork::A0Oracle::with_prefix_execution_receipts(
            observed, consumed_elsewhere);
    assert(duplicate.receipt_cursor == 9);
    assert(duplicate.prefix_executed);
}

void test_prefix_receipt_state_separates_generation_go_and_execution() {
    using DPFork::A0Oracle::ObservedPrefixAction;
    using DPFork::A0Oracle::PrefixReceiptState;
    const PrefixReceiptState before{/*expected_plan_generation=*/41,
                                    /*receipt_cursor=*/7,
                                    /*prefix_executed=*/false};
    const std::vector<ObservedPrefixAction> observations{
        {/*plan_generation=*/40, /*command_go=*/true,
         /*physical_forward=*/true, /*physical_turn=*/false,
         /*sequence=*/8},
        {/*plan_generation=*/41, /*command_go=*/false,
         /*physical_forward=*/false, /*physical_turn=*/false,
         /*sequence=*/9},
        {/*plan_generation=*/41, /*command_go=*/true,
         /*physical_forward=*/false, /*physical_turn=*/false,
         /*sequence=*/10},
        {/*plan_generation=*/41, /*command_go=*/true,
         /*physical_forward=*/true, /*physical_turn=*/false,
         /*sequence=*/11},
    };
    const PrefixReceiptState observed =
        DPFork::A0Oracle::with_prefix_execution_receipts(
            before, observations);

    assert(observed.receipts_seen == 4);
    assert(observed.expected_generation_seen == 3);
    assert(observed.expected_go_seen == 2);
    assert(observed.expected_physical_seen == 1);
    assert(observed.minimum_generation_seen == 40);
    assert(observed.maximum_generation_seen == 41);
    assert(observed.prefix_executed);
}

void test_future_seed_is_scoped_to_closed_loop_evaluation_windows() {
    const Config config = DPFork::A0Oracle::parse_config(
        "a0_record:120:3:9:0123456789abcdef");
    assert(!DPFork::A0Oracle::closed_loop_future_seed_for_window(
        config, 0).has_value());
    const auto first = DPFork::A0Oracle::closed_loop_future_seed_for_window(
        config, 1);
    const auto second = DPFork::A0Oracle::closed_loop_future_seed_for_window(
        config, 2);
    assert(first.has_value());
    assert(second.has_value());
    assert(*first != *second);
    assert(DPFork::A0Oracle::closed_loop_future_seed_for_window(
        config, 3).has_value());
    assert(!DPFork::A0Oracle::closed_loop_future_seed_for_window(
        config, 4).has_value());
    assert(!DPFork::A0Oracle::closed_loop_future_seed_for_window(
        DPFork::A0Oracle::parse_config(nullptr), 1).has_value());
}

void test_deterministic_work_quota_covers_target_and_evaluation() {
    const Config record = DPFork::A0Oracle::parse_config(
        "a0_record:120:3:9:0123456789abcdef");
    const Config inject = DPFork::A0Oracle::parse_config(
        "a0_inject:120:7:3:9:0123456789abcdef:"
        "0123456789abcdef:fedcba9876543210:"
        "0000:00010123456789abcdef:00010201");
    assert(DPFork::A0Oracle::use_deterministic_work_quota(record, true));
    assert(DPFork::A0Oracle::use_deterministic_work_quota(inject, true));
    assert(DPFork::A0Oracle::use_deterministic_candidate_quota(record));
    assert(DPFork::A0Oracle::use_deterministic_candidate_quota(inject));
    assert(!DPFork::A0Oracle::use_deterministic_candidate_quota(
        DPFork::A0Oracle::parse_config(nullptr)));
    assert(!DPFork::A0Oracle::use_deterministic_work_quota(record, false));
    assert(!DPFork::A0Oracle::use_deterministic_work_quota(
        DPFork::A0Oracle::parse_config(nullptr), true));
}

void test_deterministic_id_order_is_sorted_without_mutating_input() {
    const std::vector<int> input{17, 3, 11, 3, 5};
    const auto ordered = DPFork::A0Oracle::deterministic_id_order(input);
    assert(ordered == std::vector<int>({3, 3, 5, 11, 17}));
    assert(input == std::vector<int>({17, 3, 11, 3, 5}));
}

void test_deterministic_twin_uses_bounded_pretarget_work() {
    const Config record = DPFork::A0Oracle::parse_config(
        "a0_record:120:3:9:0123456789abcdef");
    assert(DPFork::A0Oracle::deterministic_candidate_limit(
        record, /*is_target_window=*/false, 256) == 64);
    assert(DPFork::A0Oracle::deterministic_candidate_limit(
        record, /*is_target_window=*/true, 256) == 256);
    assert(DPFork::A0Oracle::deterministic_candidate_limit(
        DPFork::A0Oracle::parse_config(nullptr), false, 256) == 256);
}

void test_scheduler_ledger_digest_is_order_invariant_and_sensitive() {
    const std::vector<std::vector<std::uint64_t>> first{
        {7, 31, 100, 14}, {2, 11, 90, 8}};
    const std::vector<std::vector<std::uint64_t>> reordered{
        {2, 11, 90, 8}, {7, 31, 100, 14}};
    const std::vector<std::vector<std::uint64_t>> changed{
        {2, 11, 90, 8}, {7, 31, 101, 14}};
    assert(DPFork::A0Oracle::digest_sorted_rows(first) ==
           DPFork::A0Oracle::digest_sorted_rows(reordered));
    assert(DPFork::A0Oracle::digest_sorted_rows(first) !=
           DPFork::A0Oracle::digest_sorted_rows(changed));
    assert(first[0] == std::vector<std::uint64_t>({7, 31, 100, 14}));
}

void test_scheduler_quota_snapshots_the_planner_environment() {
    const std::vector<int> concurrently_updated{9, -1, 4};
    const std::vector<int> planner_snapshot{9, 7, 4};
    const auto deterministic = DPFork::A0Oracle::scheduler_input_snapshot(
        concurrently_updated, planner_snapshot, true);
    const auto production = DPFork::A0Oracle::scheduler_input_snapshot(
        concurrently_updated, planner_snapshot, false);
    assert(deterministic == planner_snapshot);
    assert(production == concurrently_updated);
    assert(concurrently_updated == std::vector<int>({9, -1, 4}));
    assert(planner_snapshot == std::vector<int>({9, 7, 4}));
}

void test_a0_rollout_scratch_is_rebuilt_from_the_exact_snapshot() {
    const std::vector<int> starts{1, 5};
    const std::vector<int> decisions{2, 5};
    const std::vector<unsigned char> unfinished{1, 0};
    const auto scratch = DPFork::A0Oracle::canonical_rollout_scratch(
        8, starts, decisions, unfinished);

    assert(scratch.has_value());
    assert(scratch->decision[2] == 0);
    assert(scratch->decision[7] == -1);
    assert(scratch->previous_decision[1] == 0);
    assert(scratch->previous_decision[5] == 1);
    assert(scratch->previous_decision[6] == -1);
    assert(scratch->next_location == std::vector<int>({2, -1}));
    assert(scratch->agent_order == std::vector<int>({0, 1}));
    assert(starts == std::vector<int>({1, 5}));
    assert(decisions == std::vector<int>({2, 5}));
    assert(!DPFork::A0Oracle::canonical_rollout_scratch(
                8, {1, 1}, decisions, unfinished).has_value());
    assert(!DPFork::A0Oracle::canonical_rollout_scratch(
                8, starts, {2}, unfinished).has_value());
}

void test_injected_target_suppresses_shadowed_production_adoption() {
    const Config record = DPFork::A0Oracle::parse_config(
        "a0_record:120:3:9:0123456789abcdef");
    const Config inject = DPFork::A0Oracle::parse_config(
        "a0_inject:120:7:3:9:0123456789abcdef:"
        "0123456789abcdef:fedcba9876543210:"
        "0000:00010123456789abcdef:00010201");
    assert(DPFork::A0Oracle::suppress_production_adoption(inject, true));
    assert(!DPFork::A0Oracle::suppress_production_adoption(inject, false));
    assert(!DPFork::A0Oracle::suppress_production_adoption(record, true));
    assert(!DPFork::A0Oracle::suppress_production_adoption(
        DPFork::A0Oracle::parse_config(nullptr), true));
}

void test_shadow_priority_advance_ignores_deadline_guide_state() {
    const std::vector<double> current{0.25, 1.5, 3.0};
    const std::vector<double> base{0.10, 0.20, 0.30};
    const std::vector<bool> has_goal{true, false, true};
    const std::vector<bool> is_dead_end{false, true, true};
    const auto next = DPFork::A0Oracle::advance_shadow_priorities(
        current, base, has_goal, is_dead_end);
    assert(next.has_value());
    assert(*next == std::vector<double>({1.25, 0.20, 14.0}));
    assert(current == std::vector<double>({0.25, 1.5, 3.0}));

    assert(!DPFork::A0Oracle::advance_shadow_priorities(
        current, {0.10}, has_goal, is_dead_end).has_value());
}

void test_scheduler_quota_is_a0_room_only() {
    const Config record = DPFork::A0Oracle::parse_config(
        "a0_record:120:3:9:0123456789abcdef");
    const Config inject = DPFork::A0Oracle::parse_config(
        "a0_inject:120:7:3:9:0123456789abcdef:"
        "0123456789abcdef:fedcba9876543210:"
        "0000:00010123456789abcdef:00010201");
    assert(DPFork::A0Oracle::use_deterministic_scheduler_quota(record, true));
    assert(DPFork::A0Oracle::use_deterministic_scheduler_quota(inject, true));
    assert(!DPFork::A0Oracle::use_deterministic_scheduler_quota(record, false));
    assert(!DPFork::A0Oracle::use_deterministic_scheduler_quota(
        DPFork::A0Oracle::parse_config(nullptr), true));
}

void test_planner_quota_is_a0_room_only() {
    const Config record = DPFork::A0Oracle::parse_config(
        "a0_record:120:3:9:0123456789abcdef");
    const Config inject = DPFork::A0Oracle::parse_config(
        "a0_inject:120:7:3:9:0123456789abcdef:"
        "0123456789abcdef:fedcba9876543210:"
        "0000:00010123456789abcdef:00010201");
    assert(DPFork::A0Oracle::use_deterministic_planner_quota(record, true));
    assert(DPFork::A0Oracle::use_deterministic_planner_quota(inject, true));
    assert(!DPFork::A0Oracle::use_deterministic_planner_quota(record, false));
    assert(!DPFork::A0Oracle::use_deterministic_planner_quota(
        DPFork::A0Oracle::parse_config(nullptr), true));
}

void test_a0_goals_are_rebuilt_from_schedule_and_task_snapshot() {
    using DPFork::A0Oracle::ScheduledTaskGoal;
    const std::vector<int> schedule{9, -1, 4};
    const std::vector<ScheduledTaskGoal> task_goals{
        {/*task_id=*/4, /*location=*/18, /*revealed=*/3},
        {/*task_id=*/9, /*location=*/27, /*revealed=*/7},
    };
    const auto goals = DPFork::A0Oracle::canonical_goal_locations(
        3, schedule, task_goals);
    const std::vector<std::pair<int, int>> expected_first{{27, 7}};
    const std::vector<std::pair<int, int>> expected_third{{18, 3}};

    assert(goals.has_value());
    assert(goals->at(0) == expected_first);
    assert(goals->at(1).empty());
    assert(goals->at(2) == expected_third);
    assert(schedule == std::vector<int>({9, -1, 4}));
    assert(!DPFork::A0Oracle::canonical_goal_locations(
        2, schedule, task_goals).has_value());
    assert(!DPFork::A0Oracle::canonical_goal_locations(
        3, schedule, {task_goals[0], task_goals[0]}).has_value());
}

void test_a0_goal_activity_is_an_immutable_boundary_snapshot() {
    std::vector<int> remaining{2, 0, 1};
    const auto snapshot = DPFork::A0Oracle::canonical_goal_activity(
        /*agent_count=*/3, remaining);
    assert(snapshot.has_value());
    assert(*snapshot == std::vector<unsigned char>({1, 0, 1}));

    remaining = {0, 2, 0};
    assert(*snapshot == std::vector<unsigned char>({1, 0, 1}));
    assert(!DPFork::A0Oracle::canonical_goal_activity(2, remaining)
                .has_value());
    assert(!DPFork::A0Oracle::canonical_goal_activity(3, {1, -1, 0})
                .has_value());
}

void test_digest_is_deterministic_and_change_sensitive() {
    const std::vector<std::uint64_t> words{1, 2, 3, 4};
    const std::uint64_t digest = DPFork::A0Oracle::digest_words(words);
    assert(digest == DPFork::A0Oracle::digest_words(words));
    assert(digest != DPFork::A0Oracle::digest_words({1, 2, 3, 5}));
    assert(digest != DPFork::A0Oracle::digest_words({4, 3, 2, 1}));

    const std::vector<std::vector<int>> block{{0, 1, 2, 3}, {3, 2, 1, 0}};
    const std::uint64_t block_digest =
        DPFork::A0Oracle::digest_action_block(block);
    const std::vector<std::vector<int>> changed_action{
        {0, 1, 2, 3}, {3, 2, 0, 1}};
    const std::vector<std::vector<int>> changed_shape{
        {0, 1}, {2, 3, 3, 2, 1, 0}};
    assert(block_digest == DPFork::A0Oracle::digest_action_block(block));
    assert(block_digest !=
           DPFork::A0Oracle::digest_action_block(changed_action));
    assert(block_digest !=
           DPFork::A0Oracle::digest_action_block(changed_shape));
}

void test_committed_prefix_history_round_trips_and_fails_closed() {
    using ActionBlock = std::vector<std::vector<int>>;
    const ActionBlock first{{0, 1, 2, 3}, {3, 2, 1, 0}};
    const ActionBlock second{{4, 0, 1, 2}, {2, 1, 0, 4}};
    const std::vector<DPFork::A0Oracle::ReplayEntry<int>> history{
        {0, first},
        {4, second},
    };

    const std::string encoded =
        DPFork::A0Oracle::encode_replay_history(history);
    const auto decoded = DPFork::A0Oracle::decode_replay_history(encoded);
    assert(decoded.has_value());
    assert(decoded->size() == 2);
    assert(decoded->at(0).timestep == 0);
    assert(decoded->at(0).actions == first);
    assert(decoded->at(1).timestep == 4);
    assert(decoded->at(1).actions == second);

    const std::string prefix =
        DPFork::A0Oracle::encode_action_block(second);
    const auto decoded_prefix =
        DPFork::A0Oracle::decode_action_block(prefix);
    assert(decoded_prefix.has_value());
    assert(*decoded_prefix == second);

    const ActionBlock ragged{{0, 1, 2}, {}, {4}};
    const auto decoded_ragged = DPFork::A0Oracle::decode_action_block(
        DPFork::A0Oracle::encode_action_block(ragged));
    assert(decoded_ragged.has_value());
    assert(*decoded_ragged == ragged);

    assert(!DPFork::A0Oracle::decode_replay_history(
        encoded.substr(0, encoded.size() - 1)).has_value());
    std::string invalid_action = prefix;
    invalid_action.back() = 'f';
    assert(!DPFork::A0Oracle::decode_action_block(invalid_action).has_value());

    const std::vector<std::uint64_t> priority_bits{
        UINT64_C(0x0123456789abcdef), UINT64_C(0xfedcba9876543210)};
    const std::string encoded_bits =
        DPFork::A0Oracle::encode_word_vector(priority_bits);
    const auto decoded_bits =
        DPFork::A0Oracle::decode_word_vector(encoded_bits);
    assert(decoded_bits.has_value());
    assert(*decoded_bits == priority_bits);
    assert(!DPFork::A0Oracle::decode_word_vector(
        encoded_bits + "0").has_value());
}

ClosedLoopTrialReceipt trial(std::uint64_t id, std::uint64_t future_seed,
                             int final_tasks, bool exact = true,
                             bool executed = true) {
    return {id, future_seed, final_tasks, exact, executed};
}

TrialContract five_trial_contract() {
    return {/*evaluation_windows=*/7,
            {trial(0, 100, 28), trial(1, 101, 29), trial(2, 102, 28),
             trial(3, 103, 28), trial(4, 104, 28)}};
}

void test_oracle_ranks_closed_loop_final_tasks_not_shape_proxy() {
    const TrialContract contract = five_trial_contract();
    const std::vector<CandidateOutcome> outcomes{
        {7,
         {trial(0, 100, 27), trial(1, 101, 30), trial(2, 102, 27),
          trial(3, 103, 29), trial(4, 104, 27)},
         {/*tasks=*/99, /*errands=*/99, /*task_area=*/999,
          /*errand_area=*/999, /*valid=*/true}},
        {11,
         {trial(0, 100, 29), trial(1, 101, 30), trial(2, 102, 29),
          trial(3, 103, 29), trial(4, 104, 29)},
         {/*tasks=*/0, /*errands=*/0, /*task_area=*/0,
          /*errand_area=*/0, /*valid=*/true}},
    };
    assert(DPFork::A0Oracle::select_oracle_candidate(contract, outcomes) ==
           11);
}

void test_oracle_uses_downside_after_equal_survival_margin() {
    const TrialContract contract = five_trial_contract();
    const std::vector<CandidateOutcome> outcomes{
        {3,
         {trial(0, 100, 29), trial(1, 101, 30), trial(2, 102, 29),
          trial(3, 103, 27), trial(4, 104, 28)},
         {}},
        {5,
         {trial(0, 100, 29), trial(1, 101, 30), trial(2, 102, 28),
          trial(3, 103, 28), trial(4, 104, 28)},
         {}},
    };
    assert(DPFork::A0Oracle::select_oracle_candidate(contract, outcomes) ==
           5);
}

void test_oracle_fails_closed_without_exact_paired_receipts() {
    const TrialContract contract = five_trial_contract();
    const std::vector<CandidateOutcome> malformed{
        {3,
         {trial(0, 100, 29), trial(1, 999, 30), trial(2, 102, 29),
          trial(3, 103, 29), trial(4, 104, 29)},
         {}},
        {5,
         {trial(0, 100, 29), trial(1, 101, 30, false),
          trial(2, 102, 29), trial(3, 103, 29), trial(4, 104, 29)},
         {}},
        {7,
         {trial(0, 100, 29), trial(1, 101, 30),
          trial(2, 102, 29, true, false), trial(3, 103, 29),
          trial(4, 104, 29)},
         {}},
    };
    assert(DPFork::A0Oracle::select_oracle_candidate(contract, malformed) ==
           -1);
}

void test_oracle_keeps_baseline_without_positive_survival_evidence() {
    const TrialContract contract = five_trial_contract();
    const std::vector<CandidateOutcome> outcomes{
        {3,
         {trial(0, 100, 29), trial(1, 101, 28), trial(2, 102, 28),
          trial(3, 103, 28), trial(4, 104, 28)},
         {}},
        {5,
         {trial(0, 100, 29), trial(1, 101, 29), trial(2, 102, 27),
          trial(3, 103, 28), trial(4, 104, 28)},
         {}},
    };
    assert(DPFork::A0Oracle::select_oracle_candidate(contract, outcomes) ==
           -1);
}

}  // namespace

int main() {
    test_parser_is_strict_and_default_off();
    test_a0_probe_enables_executor_receipts_without_profiler();
    test_probe_is_room_and_target_boundary_only();
    test_prefix_execution_requires_physical_action_from_exact_plan();
    test_prefix_receipt_cursor_survives_other_mailbox_consumers();
    test_prefix_receipt_state_separates_generation_go_and_execution();
    test_future_seed_is_scoped_to_closed_loop_evaluation_windows();
    test_deterministic_work_quota_covers_target_and_evaluation();
    test_deterministic_id_order_is_sorted_without_mutating_input();
    test_deterministic_twin_uses_bounded_pretarget_work();
    test_scheduler_ledger_digest_is_order_invariant_and_sensitive();
    test_scheduler_quota_snapshots_the_planner_environment();
    test_a0_rollout_scratch_is_rebuilt_from_the_exact_snapshot();
    test_injected_target_suppresses_shadowed_production_adoption();
    test_shadow_priority_advance_ignores_deadline_guide_state();
    test_scheduler_quota_is_a0_room_only();
    test_planner_quota_is_a0_room_only();
    test_a0_goals_are_rebuilt_from_schedule_and_task_snapshot();
    test_a0_goal_activity_is_an_immutable_boundary_snapshot();
    test_digest_is_deterministic_and_change_sensitive();
    test_committed_prefix_history_round_trips_and_fails_closed();
    test_oracle_ranks_closed_loop_final_tasks_not_shape_proxy();
    test_oracle_uses_downside_after_equal_survival_margin();
    test_oracle_fails_closed_without_exact_paired_receipts();
    test_oracle_keeps_baseline_without_positive_survival_evidence();
    return 0;
}
