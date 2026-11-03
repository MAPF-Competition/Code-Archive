#pragma once

#include <algorithm>
#include <limits>
#include <numeric>
#include <utility>
#include <vector>

#include "anneal_exec.h"
#include "executor_causal_selection.h"

namespace DPFork::AnnealExec {

// Sequential SA may use the arena to construct and inspect a long rollout,
// but an uninstalled suffix must not steer its Metropolis chain. This is the
// bounded fallback used when no executor snapshot can price the exact staged
// prefix; normal production ranking uses the executor receipt instead.
inline long long encode_installed_prefix_value(
        const AnytimeValue& value, long long total_remaining_errands) {
    return encode_task_chain_value(
        value.committed, total_remaining_errands);
}

// A dense executor-prefix value. Service milestones remain lexicographically
// dominant; distance and executor-flow terms only break exact milestone ties.
// This prevents an attractive motion proxy from outranking real throughput
// while avoiding the all-tie behavior of a four-step completion-only receipt.
struct DensePrefixValue {
    ExecutorCausal::MilestoneValue milestone;
    long long remaining_goal_distance = 0;
    int blocked_action_steps = 0;
    int underrun_steps = 0;
    int executed_actions = 0;
    int forward_actions = 0;
    int changed_reachable_actions = 0;
    bool valid = false;
    int remaining_errands = 0;
    long long remaining_chain_travel_ticks = 0;
    long long realized_delay_ticks = 0;
    long long expected_delay_ticks = 0;
    long long expected_chain_ticks = 0;
};

inline bool dense_prefix_better(const DensePrefixValue& candidate,
                                const DensePrefixValue& incumbent,
                                AdmissionRankMode mode) {
    if (candidate.valid != incumbent.valid) return candidate.valid;
    if (!candidate.valid) return false;
    if (ExecutorCausal::milestone_better(
            candidate.milestone, incumbent.milestone)) {
        return true;
    }
    if (ExecutorCausal::milestone_better(
            incumbent.milestone, candidate.milestone)) {
        return false;
    }
    if (mode == AdmissionRankMode::kChainEta) {
        if (candidate.expected_chain_ticks != incumbent.expected_chain_ticks) {
            return candidate.expected_chain_ticks <
                   incumbent.expected_chain_ticks;
        }
        if (candidate.remaining_errands != incumbent.remaining_errands) {
            return candidate.remaining_errands < incumbent.remaining_errands;
        }
        if (candidate.expected_delay_ticks != incumbent.expected_delay_ticks) {
            return candidate.expected_delay_ticks <
                   incumbent.expected_delay_ticks;
        }
    }
    if (candidate.remaining_goal_distance !=
        incumbent.remaining_goal_distance) {
        return candidate.remaining_goal_distance <
               incumbent.remaining_goal_distance;
    }
    if (candidate.blocked_action_steps != incumbent.blocked_action_steps) {
        return candidate.blocked_action_steps < incumbent.blocked_action_steps;
    }
    if (candidate.underrun_steps != incumbent.underrun_steps) {
        return candidate.underrun_steps < incumbent.underrun_steps;
    }
    if (candidate.forward_actions != incumbent.forward_actions) {
        return candidate.forward_actions > incumbent.forward_actions;
    }
    return candidate.executed_actions > incumbent.executed_actions;
}

inline bool dense_prefix_better(const DensePrefixValue& candidate,
                                const DensePrefixValue& incumbent) {
    return dense_prefix_better(
        candidate, incumbent, AdmissionRankMode::kNearCommit);
}

inline bool reached_front_errand(const std::vector<int>& locations,
                                 const std::vector<int>& task_chain) {
    if (task_chain.empty() || locations.size() <= 1) return false;
    return std::find(locations.begin() + 1, locations.end(),
                     task_chain.front()) != locations.end();
}

inline long long bounded_distance_sum(long long current, int distance) {
    constexpr long long kMaximumDistance = 1000000000LL;
    const long long bounded = std::clamp<long long>(
        distance, 0, kMaximumDistance);
    return current > std::numeric_limits<long long>::max() - bounded
        ? std::numeric_limits<long long>::max()
        : current + bounded;
}

inline std::vector<int> completed_errands_by_agent(
        const std::vector<std::vector<int>>& executed_locations,
        const std::vector<std::vector<int>>& task_chains) {
    const std::size_t agents = std::min(
        executed_locations.size(), task_chains.size());
    std::vector<int> completed(task_chains.size(), 0);
    for (std::size_t agent = 0; agent < agents; ++agent) {
        const std::vector<int>& locations = executed_locations[agent];
        const std::vector<int>& chain = task_chains[agent];
        for (std::size_t step = 1;
             step < locations.size() &&
             completed[agent] < static_cast<int>(chain.size()); ++step) {
            if (locations[step] ==
                chain[static_cast<std::size_t>(completed[agent])]) {
                ++completed[agent];
            }
        }
    }
    return completed;
}

template <typename DistanceFn>
inline std::vector<int> remaining_chain_steps(
        const std::vector<std::vector<int>>& executed_locations,
        const std::vector<std::vector<int>>& task_chains,
        DistanceFn distance) {
    if (executed_locations.size() < task_chains.size()) return {};
    const std::vector<int> completed = completed_errands_by_agent(
        executed_locations, task_chains);
    std::vector<int> result(task_chains.size(), 0);
    for (std::size_t agent = 0; agent < task_chains.size(); ++agent) {
        const std::vector<int>& locations = executed_locations[agent];
        const std::vector<int>& chain = task_chains[agent];
        if (chain.empty()) continue;
        if (locations.empty()) return {};
        int from = locations.back();
        long long steps = 0;
        for (std::size_t goal_index = static_cast<std::size_t>(
                 std::max(0, completed[agent]));
             goal_index < chain.size(); ++goal_index) {
            const int leg = distance(from, chain[goal_index]);
            if (leg < 0) return {};
            steps = bounded_distance_sum(steps, leg);
            from = chain[goal_index];
        }
        result[agent] = static_cast<int>(std::min<long long>(
            steps, std::numeric_limits<int>::max()));
    }
    return result;
}

inline int remaining_errand_count(
        const std::vector<std::vector<int>>& executed_locations,
        const std::vector<std::vector<int>>& task_chains) {
    const std::vector<int> completed = completed_errands_by_agent(
        executed_locations, task_chains);
    long long remaining = 0;
    for (std::size_t agent = 0; agent < task_chains.size(); ++agent) {
        remaining += std::max(
            0, static_cast<int>(task_chains[agent].size()) - completed[agent]);
    }
    return static_cast<int>(std::min<long long>(
        remaining, std::numeric_limits<int>::max()));
}

inline DensePrefixValue prefix_execution_value(
        const ExecutorStage::KernelResult& staged,
        const std::vector<std::vector<int>>& task_chains,
        int changed_actions) {
    DensePrefixValue value;
    if (!staged.valid || staged.executed_locations.size() !=
            staged.executed_action_codes.size()) {
        return value;
    }
    value.milestone = ExecutorCausal::milestone_receipt(
        staged.executed_locations, task_chains, changed_actions).value;
    value.changed_reachable_actions = std::max(0, changed_actions);
    value.remaining_errands = remaining_errand_count(
        staged.executed_locations, task_chains);
    for (const auto& actions : staged.executed_action_codes) {
        for (int action : actions) {
            if (action < 0) continue;
            ++value.executed_actions;
            if (action == ExecutorStage::kForward) ++value.forward_actions;
        }
    }
    value.underrun_steps = std::accumulate(
        staged.underrun_steps.begin(), staged.underrun_steps.end(), 0,
        [](int total, int steps) { return total + std::max(0, steps); });
    int total_slots = 0;
    for (const auto& actions : staged.executed_action_codes) {
        total_slots += static_cast<int>(actions.size());
    }
    value.blocked_action_steps = std::max(
        0, total_slots - value.executed_actions - value.underrun_steps);
    value.valid = true;
    return value;
}

inline DensePrefixValue dense_prefix_value(
        const ExecutorStage::KernelResult& staged,
        const std::vector<std::vector<int>>& task_chains,
        const std::vector<int>& terminal_goal_distances,
        int changed_actions) {
    DensePrefixValue value = prefix_execution_value(
        staged, task_chains, changed_actions);
    if (!value.valid) return value;

    const std::size_t agents = staged.executed_locations.size();
    for (std::size_t agent = 0; agent < agents; ++agent) {
        const bool has_goal = agent < task_chains.size() &&
                              !task_chains[agent].empty();
        if (has_goal && !reached_front_errand(
                staged.executed_locations[agent], task_chains[agent])) {
            if (agent >= terminal_goal_distances.size()) return {};
            value.remaining_goal_distance = bounded_distance_sum(
                value.remaining_goal_distance,
                terminal_goal_distances[agent]);
        }
    }
    return value;
}

inline DensePrefixValue chain_eta_prefix_value(
        const ExecutorStage::KernelResult& staged,
        const std::vector<std::vector<int>>& task_chains,
        const std::vector<int>& remaining_chain_steps,
        int changed_actions, int action_ticks) {
    DensePrefixValue value = prefix_execution_value(
        staged, task_chains, changed_actions);
    if (!value.valid || remaining_chain_steps.size() < task_chains.size() ||
        staged.executed_action_codes.size() < task_chains.size()) {
        return {};
    }
    long long travel_steps = 0;
    long long expected_delay_steps = 0;
    for (std::size_t agent = 0; agent < task_chains.size(); ++agent) {
        travel_steps = bounded_distance_sum(
            travel_steps, remaining_chain_steps[agent]);
        const auto& actions = staged.executed_action_codes[agent];
        const long long executed = std::count_if(
            actions.begin(), actions.end(), [](int action) {
                return action >= 0;
            });
        const long long lost = static_cast<long long>(actions.size()) -
                               executed;
        const long long delay_product =
            ExecutorCausal::saturating_nonnegative_product(
                remaining_chain_steps[agent], lost);
        const long long denominator = std::max(1LL, executed);
        const long long agent_delay = delay_product / denominator +
            static_cast<long long>(delay_product % denominator != 0);
        expected_delay_steps = bounded_distance_sum(
            expected_delay_steps,
            static_cast<int>(std::min<long long>(
                agent_delay, std::numeric_limits<int>::max())));
    }
    const long long ticks = std::max(1, action_ticks);
    value.remaining_chain_travel_ticks =
        ExecutorCausal::saturating_nonnegative_product(travel_steps, ticks);
    const long long lost_steps = static_cast<long long>(
        value.blocked_action_steps) + value.underrun_steps;
    value.realized_delay_ticks =
        ExecutorCausal::saturating_nonnegative_product(lost_steps, ticks);
    value.expected_delay_ticks =
        ExecutorCausal::saturating_nonnegative_product(
            expected_delay_steps, ticks);
    value.expected_chain_ticks = value.remaining_chain_travel_ticks >
            std::numeric_limits<long long>::max() - value.expected_delay_ticks
        ? std::numeric_limits<long long>::max()
        : value.remaining_chain_travel_ticks + value.expected_delay_ticks;
    return value;
}

// The online walk still needs a scalar for Metropolis, but its ordering must
// be identical to the service-first chain-ETA comparator.  One real service
// milestone therefore owns the high mixed-radix digits; inverse expected
// chain time is only the final dense digit.  The cap is an overflow guard far
// above any representable competition episode, not a tuning parameter.
constexpr long long kMaximumExpectedChainTicks = 1000000000LL;

inline long long safe_chain_eta_digit_maximum(
        int agents, long long total_remaining_errands, int window_steps) {
    const long long maximum_tasks = std::max(0, agents);
    const long long maximum_errands = std::max<long long>(
        0, total_remaining_errands);
    const long long steps = std::max(0, window_steps);
    const ExecutorCausal::MilestoneValue maximum_value{
        static_cast<int>(std::min<long long>(
            maximum_tasks, std::numeric_limits<int>::max())),
        static_cast<int>(std::min<long long>(
            maximum_errands, std::numeric_limits<int>::max())),
        ExecutorCausal::saturating_nonnegative_product(
            maximum_tasks, steps),
        ExecutorCausal::saturating_nonnegative_product(
            maximum_errands, steps)};
    const long long maximum_service =
        ExecutorCausal::encode_installed_prefix_value(
            maximum_value, agents, maximum_errands, window_steps);
    const long long maximum = std::numeric_limits<long long>::max();
    if (maximum_service >= maximum) return 0;
    const long long safe_radix = maximum / (maximum_service + 1);
    return std::min(
        kMaximumExpectedChainTicks, std::max(0LL, safe_radix - 1));
}

inline long long encode_chain_eta_prefix_value(
        const DensePrefixValue& value, int agents,
        long long total_remaining_errands, int window_steps) {
    if (!value.valid) return 0;
    const long long service = ExecutorCausal::encode_installed_prefix_value(
        value.milestone, agents, total_remaining_errands, window_steps);
    const long long bounded_ticks = std::clamp<long long>(
        value.expected_chain_ticks, 0, kMaximumExpectedChainTicks);
    const long long maximum_digit = safe_chain_eta_digit_maximum(
        agents, total_remaining_errands, window_steps);
    if (maximum_digit == 0) return service;
    const long long inverse_ticks =
        kMaximumExpectedChainTicks - bounded_ticks;
    const long long digit =
        ExecutorCausal::saturating_nonnegative_product(
            inverse_ticks, maximum_digit) /
        kMaximumExpectedChainTicks;
    return ExecutorCausal::append_mixed_radix(
        service, maximum_digit, digit);
}

inline std::vector<int> dense_prefix_survivors(
        const std::vector<int>& active,
        const std::vector<DensePrefixValue>& values,
        int limit,
        AdmissionRankMode mode = AdmissionRankMode::kNearCommit) {
    const std::size_t count = std::min(active.size(), values.size());
    std::vector<std::size_t> ranked;
    ranked.reserve(count);
    for (std::size_t index = 0; index < count; ++index) {
        if (values[index].valid) ranked.push_back(index);
    }
    std::stable_sort(ranked.begin(), ranked.end(), [&](std::size_t left,
                                                       std::size_t right) {
        if (dense_prefix_better(values[left], values[right], mode)) return true;
        if (dense_prefix_better(values[right], values[left], mode)) return false;
        return active[left] < active[right];
    });
    if (limit < static_cast<int>(ranked.size())) {
        ranked.resize(static_cast<std::size_t>(std::max(0, limit)));
    }
    std::vector<int> survivors;
    survivors.reserve(ranked.size());
    for (std::size_t index : ranked) survivors.push_back(active[index]);
    std::sort(survivors.begin(), survivors.end());
    return survivors;
}

inline int select_dense_prefix_candidate(
        const DensePrefixValue& base,
        const std::vector<DensePrefixValue>& candidates,
        AdmissionRankMode mode = AdmissionRankMode::kNearCommit) {
    DensePrefixValue selected_value = base;
    int selected = -1;
    for (std::size_t index = 0; index < candidates.size(); ++index) {
        const DensePrefixValue& candidate = candidates[index];
        if (candidate.changed_reachable_actions <= 0 ||
            !dense_prefix_better(candidate, selected_value, mode)) {
            continue;
        }
        selected = static_cast<int>(index);
        selected_value = candidate;
    }
    return selected;
}

}  // namespace DPFork::AnnealExec
