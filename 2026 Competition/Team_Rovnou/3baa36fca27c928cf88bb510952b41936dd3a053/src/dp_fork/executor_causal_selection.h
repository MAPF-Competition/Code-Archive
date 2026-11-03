#pragma once

#include <algorithm>
#include <cstdint>
#include <limits>
#include <memory>
#include <mutex>
#include <unordered_set>
#include <utility>
#include <vector>

#include "executor_stage_kernel.h"

namespace DPFork::ExecutorCausal {

struct MilestoneValue {
    int tasks_done = 0;
    int errands_done = 0;
    long long task_area = 0;
    long long errand_area = 0;
};

struct PreviewReceipt {
    MilestoneValue value;
    int changed_reachable_actions = 0;
};

inline long long saturating_nonnegative_product(long long lhs,
                                                long long rhs) {
    const long long safe_lhs = std::max<long long>(0, lhs);
    const long long safe_rhs = std::max<long long>(0, rhs);
    if (safe_lhs == 0 || safe_rhs == 0) return 0;
    const long long maximum = std::numeric_limits<long long>::max();
    return safe_lhs > maximum / safe_rhs
        ? maximum : safe_lhs * safe_rhs;
}

inline long long append_mixed_radix(long long prefix, long long maximum_digit,
                                    long long digit) {
    const long long maximum = std::numeric_limits<long long>::max();
    const long long bounded_maximum = std::max<long long>(0, maximum_digit);
    const long long bounded_digit =
        std::clamp<long long>(digit, 0, bounded_maximum);
    const long long radix = bounded_maximum == maximum
        ? maximum : bounded_maximum + 1;
    if (prefix > (maximum - bounded_digit) / radix) return maximum;
    return prefix * radix + bounded_digit;
}

// Encode the exact executor-stage milestone ordering for Metropolis.  The
// radices are snapshot/window bounds, so the scalar preserves the same
// tasks -> earlier task -> errands -> earlier errand lexicographic order as
// milestone_better().
inline long long encode_installed_prefix_value(
        const MilestoneValue& value, int agents,
        long long total_remaining_errands, int window_steps) {
    const long long maximum_tasks = std::max(0, agents);
    const long long maximum_errands =
        std::max<long long>(0, total_remaining_errands);
    const long long safe_steps = std::max(0, window_steps);
    const long long maximum_task_area =
        saturating_nonnegative_product(maximum_tasks, safe_steps);
    const long long maximum_errand_area =
        saturating_nonnegative_product(maximum_errands, safe_steps);
    long long encoded = std::clamp<long long>(
        value.tasks_done, 0, maximum_tasks);
    encoded = append_mixed_radix(
        encoded, maximum_task_area, value.task_area);
    encoded = append_mixed_radix(
        encoded, maximum_errands, value.errands_done);
    return append_mixed_radix(
        encoded, maximum_errand_area, value.errand_area);
}

inline bool milestone_better(const MilestoneValue& candidate,
                             const MilestoneValue& incumbent) {
    if (candidate.tasks_done != incumbent.tasks_done) {
        return candidate.tasks_done > incumbent.tasks_done;
    }
    if (candidate.task_area != incumbent.task_area) {
        return candidate.task_area > incumbent.task_area;
    }
    if (candidate.errands_done != incumbent.errands_done) {
        return candidate.errands_done > incumbent.errands_done;
    }
    return candidate.errand_area > incumbent.errand_area;
}

inline int select_preview_candidate(
        const PreviewReceipt& base,
        const std::vector<PreviewReceipt>& candidates) {
    int selected = -1;
    MilestoneValue selected_value = base.value;
    for (std::size_t index = 0; index < candidates.size(); ++index) {
        const PreviewReceipt& candidate = candidates[index];
        if (candidate.changed_reachable_actions <= 0 ||
            !milestone_better(candidate.value, selected_value)) {
            continue;
        }
        selected = static_cast<int>(index);
        selected_value = candidate.value;
    }
    return selected;
}

inline int changed_reachable_actions(
        const std::vector<std::vector<int>>& base,
        const std::vector<std::vector<int>>& candidate) {
    const std::size_t agents = std::max(base.size(), candidate.size());
    int changed = 0;
    for (std::size_t agent = 0; agent < agents; ++agent) {
        const std::size_t base_size = agent < base.size() ? base[agent].size() : 0;
        const std::size_t candidate_size =
            agent < candidate.size() ? candidate[agent].size() : 0;
        const std::size_t actions = std::max(base_size, candidate_size);
        for (std::size_t step = 0; step < actions; ++step) {
            const bool base_has = step < base_size;
            const bool candidate_has = step < candidate_size;
            if (base_has != candidate_has ||
                (base_has && candidate_has &&
                 base[agent][step] != candidate[agent][step])) {
                ++changed;
            }
        }
    }
    return changed;
}

inline PreviewReceipt milestone_receipt(
        const std::vector<std::vector<int>>& executed_locations,
        const std::vector<std::vector<int>>& task_chains,
        int changed_actions) {
    PreviewReceipt receipt;
    receipt.changed_reachable_actions = changed_actions;
    const std::size_t agents = std::min(
        executed_locations.size(), task_chains.size());
    std::vector<std::size_t> next_goal(agents, 0);
    std::vector<bool> task_complete(agents, false);
    std::size_t steps = 0;
    for (std::size_t agent = 0; agent < agents; ++agent) {
        if (!executed_locations[agent].empty()) {
            steps = std::max(steps, executed_locations[agent].size() - 1);
        }
    }
    for (std::size_t step = 1; step <= steps; ++step) {
        for (std::size_t agent = 0; agent < agents; ++agent) {
            if (step >= executed_locations[agent].size() ||
                task_complete[agent]) {
                continue;
            }
            const auto& chain = task_chains[agent];
            if (next_goal[agent] < chain.size() &&
                executed_locations[agent][step] == chain[next_goal[agent]]) {
                ++next_goal[agent];
                ++receipt.value.errands_done;
            }
            if (!chain.empty() && next_goal[agent] == chain.size()) {
                task_complete[agent] = true;
                ++receipt.value.tasks_done;
            }
        }
        receipt.value.task_area += receipt.value.tasks_done;
        receipt.value.errand_area += receipt.value.errands_done;
    }
    return receipt;
}

// Deep milestone evidence is admissible only when the candidate changes an
// action that survives the real executor's committed-prefix filter. This
// prevents an attractive but uncommitted suffix from selecting an otherwise
// identical current plan.
inline PreviewReceipt causal_multi_horizon_receipt(
        const ExecutorStage::KernelResult& base_prefix,
        const ExecutorStage::KernelResult& candidate_prefix,
        const ExecutorStage::KernelResult& candidate_deep,
        const std::vector<std::vector<int>>& task_chains) {
    if (!base_prefix.valid || !candidate_prefix.valid ||
        !candidate_deep.valid) {
        return {};
    }
    const int changed = changed_reachable_actions(
        base_prefix.staged_action_codes,
        candidate_prefix.staged_action_codes);
    return milestone_receipt(
        candidate_deep.executed_locations, task_chains, changed);
}

struct ExecutorSnapshot {
    struct TaskProgress {
        int task_id = -1;
        int next_index = 0;
        int total_errands = 0;
    };

    std::uint64_t generation = 0;
    int system_timestep = -1;
    ExecutorStage::KernelInput stage_input;
    std::vector<std::vector<int>> task_chains;
    std::vector<TaskProgress> task_progress;
};

struct ObservedSurvivalProgress {
    MilestoneValue value;
    int tracked_tasks = 0;
    int matched_tasks = 0;
};

struct PendingSurvivalPrediction {
    bool valid = false;
    MilestoneValue predicted;
    std::vector<ExecutorSnapshot::TaskProgress> task_progress;
};

struct SurvivalTotals {
    long long windows = 0;
    long long invalid_windows = 0;
    long long predicted_tasks = 0;
    long long actual_tasks = 0;
    long long task_abs_error = 0;
    long long predicted_errands = 0;
    long long actual_errands = 0;
    long long errand_abs_error = 0;
};

inline ObservedSurvivalProgress observe_survival_progress(
        const std::vector<ExecutorSnapshot::TaskProgress>& before,
        const std::vector<ExecutorSnapshot::TaskProgress>& after) {
    ObservedSurvivalProgress observed;
    std::unordered_set<int> seen;
    for (const ExecutorSnapshot::TaskProgress& task : before) {
        const int initial = std::clamp(
            task.next_index, 0, std::max(0, task.total_errands));
        if (task.task_id < 0 || task.total_errands <= 0 ||
            initial >= task.total_errands || !seen.insert(task.task_id).second) {
            continue;
        }
        ++observed.tracked_tasks;
        const auto current = std::find_if(
            after.begin(), after.end(), [&](const auto& item) {
                return item.task_id == task.task_id;
            });
        ++observed.matched_tasks;
        if (current == after.end()) {
            observed.value.errands_done += task.total_errands - initial;
            ++observed.value.tasks_done;
            continue;
        }
        const int reached = std::clamp(
            current->next_index, initial, task.total_errands);
        observed.value.errands_done += reached - initial;
        if (reached == task.total_errands) ++observed.value.tasks_done;
    }
    return observed;
}

inline long long absolute_difference(long long left, long long right) {
    return left >= right ? left - right : right - left;
}

inline SurvivalTotals with_survival_observation(
        const SurvivalTotals& current,
        const PendingSurvivalPrediction& pending,
        const std::vector<ExecutorSnapshot::TaskProgress>& after) {
    SurvivalTotals result = current;
    if (!pending.valid) return result;
    const ObservedSurvivalProgress observed =
        observe_survival_progress(pending.task_progress, after);
    if (observed.tracked_tasks <= 0 ||
        observed.tracked_tasks != observed.matched_tasks) {
        ++result.invalid_windows;
        return result;
    }
    ++result.windows;
    result.predicted_tasks += pending.predicted.tasks_done;
    result.actual_tasks += observed.value.tasks_done;
    result.task_abs_error += absolute_difference(
        pending.predicted.tasks_done, observed.value.tasks_done);
    result.predicted_errands += pending.predicted.errands_done;
    result.actual_errands += observed.value.errands_done;
    result.errand_abs_error += absolute_difference(
        pending.predicted.errands_done, observed.value.errands_done);
    return result;
}

class ExecutorSnapshotMailbox {
public:
    void publish(ExecutorSnapshot snapshot) {
        const auto published =
            std::make_shared<const ExecutorSnapshot>(std::move(snapshot));
        const std::lock_guard<std::mutex> lock(mutex_);
        if (pending_ != nullptr &&
            pending_->generation >= published->generation) {
            return;
        }
        pending_ = published;
    }

    std::shared_ptr<const ExecutorSnapshot> latest() const {
        const std::lock_guard<std::mutex> lock(mutex_);
        return pending_;
    }

private:
    mutable std::mutex mutex_;
    std::shared_ptr<const ExecutorSnapshot> pending_;
};

inline ExecutorSnapshotMailbox& executor_snapshot_mailbox() {
    static ExecutorSnapshotMailbox mailbox;
    return mailbox;
}

}  // namespace DPFork::ExecutorCausal
