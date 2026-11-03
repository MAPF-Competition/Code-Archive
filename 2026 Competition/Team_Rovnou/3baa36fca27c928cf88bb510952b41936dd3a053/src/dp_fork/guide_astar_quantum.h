#pragma once

#include <charconv>
#include <cstddef>
#include <cstdlib>
#include <string_view>
#include <system_error>

namespace guide_astar_quantum {

constexpr std::size_t kMaxExpansionQuantum = 1000000;
constexpr char kEnvironmentVariable[] = "LORR_GUIDE_ASTAR_QUANTUM";

enum class AbortReason {
    none,
    global_deadline,
    expansion_quantum,
};

enum class AttemptOutcome {
    completed,
    quantum_aborted,
    deadline_aborted,
    no_path,
};

inline std::size_t parse_quantum(const char* raw_value) {
    if (raw_value == nullptr) return 0;

    const std::string_view value(raw_value);
    if (value.empty() || value == "off") return 0;

    long long parsed_value = 0;
    const auto parse_result =
        std::from_chars(value.data(), value.data() + value.size(), parsed_value);
    if (parse_result.ec != std::errc() ||
        parse_result.ptr != value.data() + value.size() || parsed_value <= 0) {
        return 0;
    }

    const auto quantum = static_cast<unsigned long long>(parsed_value);
    return quantum > kMaxExpansionQuantum
               ? kMaxExpansionQuantum
               : static_cast<std::size_t>(quantum);
}

inline std::size_t read_quantum_from_environment() {
    return parse_quantum(std::getenv(kEnvironmentVariable));
}

class Control {
public:
    explicit constexpr Control(const std::size_t expansion_quantum)
        : expansion_quantum_(expansion_quantum) {}

    [[nodiscard]] constexpr bool enabled() const {
        return expansion_quantum_ > 0;
    }

    [[nodiscard]] constexpr std::size_t expansion_quantum() const {
        return expansion_quantum_;
    }

    [[nodiscard]] constexpr bool reached(const std::size_t expanded) const {
        return enabled() && expanded >= expansion_quantum_;
    }

    [[nodiscard]] constexpr AbortReason abort_reason(
        const bool global_deadline_reached,
        const std::size_t expanded) const {
        if (global_deadline_reached) return AbortReason::global_deadline;
        if (reached(expanded)) return AbortReason::expansion_quantum;
        return AbortReason::none;
    }

private:
    const std::size_t expansion_quantum_;
};

struct AttemptReceipt {
    const AttemptOutcome outcome;
    const std::size_t expanded;
    const std::size_t generated;

    [[nodiscard]] static constexpr AttemptReceipt completed(
        const std::size_t expanded,
        const std::size_t generated) {
        return {AttemptOutcome::completed, expanded, generated};
    }

    [[nodiscard]] static constexpr AttemptReceipt no_path(
        const std::size_t expanded,
        const std::size_t generated) {
        return {AttemptOutcome::no_path, expanded, generated};
    }

    [[nodiscard]] static constexpr AttemptReceipt aborted(
        const AbortReason reason,
        const std::size_t expanded,
        const std::size_t generated) {
        return {
            reason == AbortReason::global_deadline
                ? AttemptOutcome::deadline_aborted
                : AttemptOutcome::quantum_aborted,
            expanded,
            generated};
    }
};

struct Totals {
    std::size_t started = 0;
    std::size_t completed = 0;
    std::size_t quantum_aborted = 0;
    std::size_t deadline_aborted = 0;
    std::size_t no_path = 0;
    std::size_t expanded = 0;
    std::size_t generated = 0;

    [[nodiscard]] constexpr bool has_valid_outcome_partition() const {
        return started ==
               completed + quantum_aborted + deadline_aborted + no_path;
    }
};

[[nodiscard]] inline constexpr Totals add_receipt(
    const Totals& totals,
    const AttemptReceipt& receipt) {
    return {
        totals.started + 1,
        totals.completed + (receipt.outcome == AttemptOutcome::completed),
        totals.quantum_aborted +
            (receipt.outcome == AttemptOutcome::quantum_aborted),
        totals.deadline_aborted +
            (receipt.outcome == AttemptOutcome::deadline_aborted),
        totals.no_path + (receipt.outcome == AttemptOutcome::no_path),
        totals.expanded + receipt.expanded,
        totals.generated + receipt.generated};
}

}  // namespace guide_astar_quantum
