#pragma once

// Actual executor receipts.  A staged action or a GO command is an intent;
// only the state observed on the following executor tick proves physical
// execution.  The executor is the single writer.  Planner readers receive
// immutable value copies keyed by plan, agent, task, and task generation.

#include <algorithm>
#include <cstdint>
#include <mutex>
#include <utility>
#include <vector>

#include "executor_stage_kernel.h"

namespace DPFork::ExecutorReceipt {

struct AgentState {
    int location = -1;
    int orientation = 0;
    int counter = 0;
};

struct CommandIntent {
    std::uint64_t plan_generation = 0;
    int command_timestep = -1;
    int agent = -1;
    int task_id = -1;
    int task_generation = -1;
    int action_code = ExecutorStage::kNoAction;
    bool command_go = false;
    AgentState before;
};

struct ExecutionReceipt {
    std::uint64_t sequence = 0;
    std::uint64_t plan_generation = 0;
    int command_timestep = -1;
    int observed_timestep = -1;
    int agent = -1;
    int task_id = -1;
    int task_generation = -1;
    int action_code = ExecutorStage::kNoAction;
    bool command_go = false;
    AgentState before;
    AgentState after;
};

inline ExecutionReceipt observe_execution(
        const CommandIntent& intent, int observed_timestep,
        const AgentState& after) {
    return {/*sequence=*/0,
            intent.plan_generation,
            intent.command_timestep,
            observed_timestep,
            intent.agent,
            intent.task_id,
            intent.task_generation,
            intent.action_code,
            intent.command_go,
            intent.before,
            after};
}

inline bool executed_forward(const ExecutionReceipt& receipt) {
    return receipt.command_go &&
           receipt.action_code == ExecutorStage::kForward &&
           receipt.before.location != receipt.after.location;
}

inline bool executed_turn(const ExecutionReceipt& receipt) {
    const bool turn = receipt.action_code == ExecutorStage::kClockwise ||
                      receipt.action_code ==
                          ExecutorStage::kCounterClockwise;
    return receipt.command_go && turn &&
           receipt.before.orientation != receipt.after.orientation;
}

inline bool matches_commitment(
        const ExecutionReceipt& receipt, int agent, int task_id,
        int task_generation, std::uint64_t minimum_plan_generation) {
    return receipt.plan_generation >= minimum_plan_generation &&
           receipt.agent == agent && receipt.task_id == task_id &&
           receipt.task_generation == task_generation;
}

struct ExecutionTotals {
    long long matching_receipts = 0;
    long long go_ticks = 0;
    long long stop_ticks = 0;
    long long physical_forward_steps = 0;
    long long physical_turns = 0;
    long long physical_route_steps = 0;
    long long identity_mismatches = 0;
};

inline ExecutionTotals with_matching_receipt(
        const ExecutionTotals& current, const ExecutionReceipt& receipt,
        bool physical_route_step) {
    ExecutionTotals result = current;
    ++result.matching_receipts;
    if (receipt.command_go) {
        ++result.go_ticks;
    } else {
        ++result.stop_ticks;
    }
    result.physical_forward_steps += executed_forward(receipt);
    result.physical_turns += executed_turn(receipt);
    result.physical_route_steps += physical_route_step;
    return result;
}

inline ExecutionTotals with_identity_mismatch(
        const ExecutionTotals& current) {
    ExecutionTotals result = current;
    ++result.identity_mismatches;
    return result;
}

class ExecutionReceiptMailbox {
public:
    void reset() {
        const std::lock_guard<std::mutex> lock(mutex_);
        receipts_.clear();
        next_sequence_ = 1;
        latest_plan_generation_ = 0;
    }

    void publish_plan_generation(std::uint64_t generation) {
        const std::lock_guard<std::mutex> lock(mutex_);
        if (generation > latest_plan_generation_) {
            latest_plan_generation_ = generation;
        }
    }

    void publish(std::vector<ExecutionReceipt> receipts) {
        const std::lock_guard<std::mutex> lock(mutex_);
        receipts_.reserve(receipts_.size() + receipts.size());
        for (ExecutionReceipt& receipt : receipts) {
            ExecutionReceipt sequenced = receipt;
            sequenced.sequence = next_sequence_++;
            receipts_.push_back(std::move(sequenced));
        }
    }

    [[nodiscard]] std::vector<ExecutionReceipt> after(
            std::uint64_t sequence) const {
        const std::lock_guard<std::mutex> lock(mutex_);
        const auto first = std::upper_bound(
            receipts_.begin(), receipts_.end(), sequence,
            [](std::uint64_t value, const ExecutionReceipt& receipt) {
                return value < receipt.sequence;
            });
        return {first, receipts_.end()};
    }

    void discard_through(std::uint64_t sequence) {
        const std::lock_guard<std::mutex> lock(mutex_);
        const auto retained = std::upper_bound(
            receipts_.begin(), receipts_.end(), sequence,
            [](std::uint64_t value, const ExecutionReceipt& receipt) {
                return value < receipt.sequence;
            });
        receipts_.erase(receipts_.begin(), retained);
    }

    [[nodiscard]] std::uint64_t latest_plan_generation() const {
        const std::lock_guard<std::mutex> lock(mutex_);
        return latest_plan_generation_;
    }

private:
    mutable std::mutex mutex_;
    std::vector<ExecutionReceipt> receipts_;
    std::uint64_t next_sequence_ = 1;
    std::uint64_t latest_plan_generation_ = 0;
};

inline ExecutionReceiptMailbox& execution_receipt_mailbox() {
    static ExecutionReceiptMailbox mailbox;
    return mailbox;
}

}  // namespace DPFork::ExecutorReceipt
