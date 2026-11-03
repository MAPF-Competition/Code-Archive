#pragma once

// A0 is a room-only diagnostic for measuring whether candidate selection has
// any hindsight headroom before investing in another online objective. It does
// not score or select during normal planning. Record mode identifies an exact
// production boundary and the full candidate pool; inject mode accepts one
// candidate only when the independently repeated boundary and candidate
// digests match. Post-injection replans use paired future seeds; selection is
// based on repeated final-task survival and downside, never path-shape or
// horizon-area diagnostics. Configured runs are a deterministic work-quota
// twin, not the production deadline portfolio: they establish oracle headroom
// only. Shipping still requires a separate same-binary real-deadline ABBA.
// Any malformed input or mismatch fails closed.

#include <algorithm>
#include <array>
#include <charconv>
#include <cstdlib>
#include <cstdint>
#include <cstring>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace DPFork::A0Oracle {

constexpr int kCandidateCount = 256;
constexpr int kProductionCandidateId = kCandidateCount;
constexpr int kMaxEvaluationWindows = 20;
constexpr int kMaxReplayEntries = 512;
constexpr int kMaxReplayAgents = 4096;
constexpr int kMaxReplaySteps = 32;
constexpr int kMaxActionCode = 4;
constexpr int kMinimumPairedTrials = 3;
constexpr int kDeterministicTwinCandidateCount = 64;
constexpr double kActivePriorityIncrement = 1.0;
constexpr double kDeadEndPriorityIncrement = 10.0;

enum class Mode {
    kOff,
    kRecord,
    kInject,
};

enum class ProbeConfigError {
    kNone,
    kInvalidProbeValue,
    kLegacyAdmissionPrefix,
};

struct Config {
    Mode mode = Mode::kOff;
    int target_timestep = -1;
    int candidate_id = -1;
    int evaluation_windows = 0;
    int trial_id = -1;
    std::uint64_t future_seed = 0;
    std::uint64_t expected_snapshot_digest = 0;
    std::uint64_t expected_candidate_digest = 0;
    std::string replay_history_encoded;
    std::string priority_bits_encoded;
    std::string candidate_prefix_encoded;
    bool valid = true;
};

struct ProbeConfigResolution {
    Config config;
    ProbeConfigError error = ProbeConfigError::kNone;
};

struct MatchInput {
    int timestep = -1;
    bool is_room = false;
    int candidate_count = 0;
    std::uint64_t snapshot_digest = 0;
    std::uint64_t candidate_digest = 0;
};

struct HorizonDiagnostics {
    int completed_tasks = 0;
    int completed_errands = 0;
    std::int64_t task_area = 0;
    std::int64_t errand_area = 0;
    bool valid = false;
};

struct ClosedLoopTrialReceipt {
    std::uint64_t trial_id = 0;
    std::uint64_t future_seed = 0;
    int final_tasks = 0;
    bool exact_boundary = false;
    bool prefix_executed = false;
};

struct ObservedPrefixAction {
    std::uint64_t plan_generation = 0;
    bool command_go = false;
    bool physical_forward = false;
    bool physical_turn = false;
    std::uint64_t sequence = 0;
};

struct PrefixReceiptState {
    std::uint64_t expected_plan_generation = 0;
    std::uint64_t receipt_cursor = 0;
    bool prefix_executed = false;
    std::uint64_t receipts_seen = 0;
    std::uint64_t expected_generation_seen = 0;
    std::uint64_t expected_go_seen = 0;
    std::uint64_t expected_physical_seen = 0;
    std::uint64_t minimum_generation_seen = 0;
    std::uint64_t maximum_generation_seen = 0;
};

struct TrialContract {
    int evaluation_windows = 0;
    std::vector<ClosedLoopTrialReceipt> baseline;
};

struct CandidateOutcome {
    int candidate_id = -1;
    std::vector<ClosedLoopTrialReceipt> trials;
    HorizonDiagnostics diagnostics;
};

struct SurvivalEvidence {
    int trials = 0;
    int wins = 0;
    int ties = 0;
    int losses = 0;
    std::int64_t delta_sum = 0;
    std::int64_t downside_tasks = 0;
    int worst_delta = 0;
    bool valid = false;
};

struct ScheduledTaskGoal {
    int task_id = -1;
    int location = -1;
    int revealed = -1;
};

template <class ActionType>
struct ReplayEntry {
    int timestep = -1;
    std::vector<std::vector<ActionType>> actions;
};

namespace detail {

template <std::size_t Capacity>
struct Fields {
    std::array<std::string_view, Capacity> values{};
    std::size_t size = 0;
    bool overflow = false;
};

template <std::size_t Capacity>
inline Fields<Capacity> split_fields(std::string_view raw) {
    Fields<Capacity> result;
    std::size_t begin = 0;
    while (begin <= raw.size()) {
        if (result.size == Capacity) {
            result.overflow = true;
            return result;
        }
        const std::size_t end = raw.find(':', begin);
        const std::size_t count = end == std::string_view::npos
            ? raw.size() - begin
            : end - begin;
        result.values[result.size++] = raw.substr(begin, count);
        if (end == std::string_view::npos) return result;
        begin = end + 1;
    }
    return result;
}

inline bool parse_nonnegative_int(std::string_view raw, int& value) {
    if (raw.empty()) return false;
    int parsed = -1;
    const auto converted = std::from_chars(
        raw.data(), raw.data() + raw.size(), parsed, 10);
    if (converted.ec != std::errc{} ||
        converted.ptr != raw.data() + raw.size() || parsed < 0) {
        return false;
    }
    value = parsed;
    return true;
}

inline bool parse_digest(std::string_view raw, std::uint64_t& value) {
    if (raw.size() != 16) return false;
    std::uint64_t parsed = 0;
    const auto converted = std::from_chars(
        raw.data(), raw.data() + raw.size(), parsed, 16);
    if (converted.ec != std::errc{} ||
        converted.ptr != raw.data() + raw.size()) {
        return false;
    }
    value = parsed;
    return true;
}

inline Config invalid_config() {
    Config config;
    config.valid = false;
    return config;
}

inline bool valid_window_count(int windows) {
    return windows > 0 && windows <= kMaxEvaluationWindows;
}

inline Config parse_record(std::string_view raw) {
    const Fields<6> fields = split_fields<6>(raw);
    int timestep = -1;
    int windows = 0;
    int trial_id = -1;
    std::uint64_t future_seed = 0;
    if (fields.overflow || fields.size != 5 ||
        !parse_nonnegative_int(fields.values[1], timestep) ||
        !parse_nonnegative_int(fields.values[2], windows) ||
        !parse_nonnegative_int(fields.values[3], trial_id) ||
        !parse_digest(fields.values[4], future_seed) ||
        !valid_window_count(windows)) {
        return invalid_config();
    }
    Config config;
    config.mode = Mode::kRecord;
    config.target_timestep = timestep;
    config.evaluation_windows = windows;
    config.trial_id = trial_id;
    config.future_seed = future_seed;
    return config;
}

inline Config parse_inject(std::string_view raw) {
    const Fields<12> fields = split_fields<12>(raw);
    int timestep = -1;
    int candidate_id = -1;
    int windows = 0;
    int trial_id = -1;
    std::uint64_t future_seed = 0;
    std::uint64_t snapshot_digest = 0;
    std::uint64_t candidate_digest = 0;
    const bool parsed = !fields.overflow && fields.size == 11 &&
        parse_nonnegative_int(fields.values[1], timestep) &&
        parse_nonnegative_int(fields.values[2], candidate_id) &&
        parse_nonnegative_int(fields.values[3], windows) &&
        parse_nonnegative_int(fields.values[4], trial_id) &&
        parse_digest(fields.values[5], future_seed) &&
        parse_digest(fields.values[6], snapshot_digest) &&
        parse_digest(fields.values[7], candidate_digest) &&
        !fields.values[8].empty() && !fields.values[9].empty() &&
        !fields.values[10].empty();
    if (!parsed || candidate_id > kProductionCandidateId ||
        !valid_window_count(windows)) {
        return invalid_config();
    }
    Config config;
    config.mode = Mode::kInject;
    config.target_timestep = timestep;
    config.candidate_id = candidate_id;
    config.evaluation_windows = windows;
    config.trial_id = trial_id;
    config.future_seed = future_seed;
    config.expected_snapshot_digest = snapshot_digest;
    config.expected_candidate_digest = candidate_digest;
    config.replay_history_encoded = std::string(fields.values[8]);
    config.priority_bits_encoded = std::string(fields.values[9]);
    config.candidate_prefix_encoded = std::string(fields.values[10]);
    return config;
}

inline std::uint64_t mix_word(std::uint64_t state, std::uint64_t word) {
    constexpr std::uint64_t kGoldenRatio = UINT64_C(0x9e3779b97f4a7c15);
    word += kGoldenRatio;
    word = (word ^ (word >> 30U)) * UINT64_C(0xbf58476d1ce4e5b9);
    word = (word ^ (word >> 27U)) * UINT64_C(0x94d049bb133111eb);
    word ^= word >> 31U;
    return state ^ (word + kGoldenRatio + (state << 6U) + (state >> 2U));
}

inline char hex_digit(unsigned int value) {
    return value < 10 ? static_cast<char>('0' + value)
                      : static_cast<char>('a' + value - 10);
}

inline bool append_fixed_hex(std::string& output, std::uint64_t value,
                             int width) {
    if (width <= 0 || width > 16) return false;
    const int value_bits = width * 4;
    if (value_bits < 64 && value >= (UINT64_C(1) << value_bits)) return false;
    for (int offset = width - 1; offset >= 0; --offset) {
        output.push_back(hex_digit(
            static_cast<unsigned int>((value >> (offset * 4)) & 0xfU)));
    }
    return true;
}

inline bool parse_fixed_hex(std::string_view raw, std::size_t& position,
                            int width, std::uint64_t& value) {
    if (width <= 0 || raw.size() - position < static_cast<std::size_t>(width)) {
        return false;
    }
    const std::string_view field = raw.substr(position, width);
    const auto converted = std::from_chars(
        field.data(), field.data() + field.size(), value, 16);
    if (converted.ec != std::errc{} ||
        converted.ptr != field.data() + field.size()) {
        return false;
    }
    position += static_cast<std::size_t>(width);
    return true;
}

template <class ActionType>
inline bool append_action_block(
        std::string& output,
        const std::vector<std::vector<ActionType>>& block) {
    if (block.empty() || block.size() > kMaxReplayAgents) return false;
    if (!append_fixed_hex(output, block.size(), 4)) return false;
    for (const auto& row : block) {
        if (row.size() > kMaxReplaySteps ||
            !append_fixed_hex(output, row.size(), 2)) {
            return false;
        }
        for (const ActionType action : row) {
            const int code = static_cast<int>(action);
            if (code < 0 || code > kMaxActionCode) return false;
            output.push_back(hex_digit(static_cast<unsigned int>(code)));
        }
    }
    return true;
}

inline std::optional<std::vector<std::vector<int>>> decode_action_block_at(
        std::string_view raw, std::size_t& position) {
    std::uint64_t rows = 0;
    if (!parse_fixed_hex(raw, position, 4, rows) || rows == 0 ||
        rows > kMaxReplayAgents) {
        return std::nullopt;
    }
    std::vector<std::vector<int>> block(static_cast<std::size_t>(rows));
    for (auto& row : block) {
        std::uint64_t steps = 0;
        if (!parse_fixed_hex(raw, position, 2, steps) ||
            steps > kMaxReplaySteps ||
            raw.size() - position < static_cast<std::size_t>(steps)) {
            return std::nullopt;
        }
        row.resize(static_cast<std::size_t>(steps));
        for (int& action : row) {
            std::uint64_t code = 0;
            if (!parse_fixed_hex(raw, position, 1, code) ||
                code > kMaxActionCode) {
                return std::nullopt;
            }
            action = static_cast<int>(code);
        }
    }
    return block;
}

}  // namespace detail

inline Config parse_config(const char* raw) {
    if (raw == nullptr) return {};
    const std::string_view value(raw);
    if (value.rfind("a0_record:", 0) == 0) {
        return detail::parse_record(value);
    }
    if (value.rfind("a0_inject:", 0) == 0) {
        return detail::parse_inject(value);
    }
    return {};
}

inline bool executor_receipts_enabled(bool profiler_enabled,
                                      bool anneal_enabled,
                                      const Config& config) {
    const bool a0_probe_active =
        config.valid && config.mode != Mode::kOff;
    return anneal_enabled && (profiler_enabled || a0_probe_active);
}

inline bool has_a0_prefix(const char* raw) {
    if (raw == nullptr) return false;
    const std::string_view value(raw);
    return value.rfind("a0_record:", 0) == 0 ||
           value.rfind("a0_inject:", 0) == 0;
}

inline Config invalid_probe_config() {
    return {Mode::kOff, -1, -1, 0, -1, 0, 0, 0, {}, {}, {}, false};
}

inline ProbeConfigResolution resolve_probe_config(
        const char* probe_raw, const char* admission_raw) {
    if (has_a0_prefix(admission_raw)) {
        return {invalid_probe_config(),
                ProbeConfigError::kLegacyAdmissionPrefix};
    }
    if (probe_raw == nullptr || probe_raw[0] == '\0' ||
        std::strcmp(probe_raw, "off") == 0 ||
        std::strcmp(probe_raw, "0") == 0) {
        return {};
    }
    const Config parsed = parse_config(probe_raw);
    if (!parsed.valid || parsed.mode == Mode::kOff) {
        return {invalid_probe_config(),
                ProbeConfigError::kInvalidProbeValue};
    }
    return {parsed, ProbeConfigError::kNone};
}

inline const ProbeConfigResolution& probe_config_from_env() {
    static const ProbeConfigResolution resolution = resolve_probe_config(
        std::getenv("LORR_A0_PROBE"),
        std::getenv("LORR_ANNEAL_ADMISSION"));
    return resolution;
}

inline const char* probe_banner_state(
        const ProbeConfigResolution& resolution) {
    if (resolution.error != ProbeConfigError::kNone ||
        !resolution.config.valid) {
        return "error";
    }
    if (resolution.config.mode == Mode::kRecord) return "record";
    if (resolution.config.mode == Mode::kInject) return "inject";
    return "off";
}

inline bool use_deterministic_work_quota(const Config& config,
                                         bool evaluation_active) {
    return evaluation_active && config.valid && config.mode != Mode::kOff;
}

inline bool use_deterministic_candidate_quota(const Config& config) {
    return config.valid && config.mode != Mode::kOff;
}

inline int deterministic_candidate_limit(const Config& config,
                                         bool is_target_window,
                                         int requested_count) {
    if (!use_deterministic_candidate_quota(config) || is_target_window) {
        return requested_count;
    }
    return std::min(requested_count, kDeterministicTwinCandidateCount);
}

inline std::vector<int> deterministic_id_order(
        const std::vector<int>& input) {
    std::vector<int> ordered = input;
    std::sort(ordered.begin(), ordered.end());
    return ordered;
}

inline bool use_deterministic_scheduler_quota(const Config& config,
                                              bool is_room) {
    return is_room && config.valid && config.mode != Mode::kOff;
}

inline bool use_deterministic_planner_quota(const Config& config,
                                            bool is_room) {
    return is_room && config.valid && config.mode != Mode::kOff;
}

inline std::optional<std::vector<std::vector<std::pair<int, int>>>>
canonical_goal_locations(
        int agent_count, const std::vector<int>& schedule,
        const std::vector<ScheduledTaskGoal>& input_task_goals) {
    if (agent_count < 0 ||
        schedule.size() != static_cast<std::size_t>(agent_count)) {
        return std::nullopt;
    }
    std::vector<ScheduledTaskGoal> task_goals = input_task_goals;
    std::sort(task_goals.begin(), task_goals.end(),
              [](const ScheduledTaskGoal& left,
                 const ScheduledTaskGoal& right) {
                  return left.task_id < right.task_id;
              });
    for (std::size_t index = 1; index < task_goals.size(); ++index) {
        if (task_goals[index - 1].task_id == task_goals[index].task_id) {
            return std::nullopt;
        }
    }
    std::vector<std::vector<std::pair<int, int>>> goals(
        static_cast<std::size_t>(agent_count));
    for (int agent = 0; agent < agent_count; ++agent) {
        const int task_id = schedule[static_cast<std::size_t>(agent)];
        const auto found = std::lower_bound(
            task_goals.begin(), task_goals.end(), task_id,
            [](const ScheduledTaskGoal& goal, int id) {
                return goal.task_id < id;
            });
        if (task_id < 0 || found == task_goals.end() ||
            found->task_id != task_id || found->location < 0) {
            continue;
        }
        goals[static_cast<std::size_t>(agent)].push_back(
            {found->location, found->revealed});
    }
    return goals;
}

inline std::optional<std::vector<unsigned char>> canonical_goal_activity(
        int agent_count, const std::vector<int>& remaining_errands) {
    if (agent_count < 0 || remaining_errands.size() !=
            static_cast<std::size_t>(agent_count)) {
        return std::nullopt;
    }
    std::vector<unsigned char> activity;
    activity.reserve(remaining_errands.size());
    for (const int remaining : remaining_errands) {
        if (remaining < 0) return std::nullopt;
        activity.push_back(static_cast<unsigned char>(remaining > 0));
    }
    return activity;
}

inline bool suppress_production_adoption(const Config& config,
                                         bool is_target_window) {
    return is_target_window && config.valid && config.mode == Mode::kInject;
}

inline std::optional<std::vector<double>> advance_shadow_priorities(
        const std::vector<double>& current,
        const std::vector<double>& base,
        const std::vector<bool>& has_goal,
        const std::vector<bool>& is_dead_end) {
    const std::size_t count = current.size();
    if (base.size() != count || has_goal.size() != count ||
        is_dead_end.size() != count) {
        return std::nullopt;
    }
    std::vector<double> next(count);
    for (std::size_t index = 0; index < count; ++index) {
        next[index] = has_goal[index]
            ? current[index] + kActivePriorityIncrement
            : base[index];
        if (has_goal[index] && is_dead_end[index]) {
            next[index] += kDeadEndPriorityIncrement;
        }
    }
    return next;
}

inline const char* mode_name(Mode mode) {
    if (mode == Mode::kRecord) return "a0_record";
    if (mode == Mode::kInject) return "a0_inject";
    return "off";
}

inline bool should_record(const Config& config, int timestep, bool is_room) {
    return config.valid && config.mode == Mode::kRecord && is_room &&
           timestep == config.target_timestep;
}

inline bool can_inject(const Config& config, const MatchInput& input) {
    return config.valid && config.mode == Mode::kInject && input.is_room &&
           input.timestep == config.target_timestep &&
           input.candidate_count == kCandidateCount &&
           config.candidate_id >= 0 &&
           config.candidate_id <= kProductionCandidateId &&
           input.snapshot_digest == config.expected_snapshot_digest &&
           input.candidate_digest == config.expected_candidate_digest;
}

inline std::uint64_t digest_words(const std::vector<std::uint64_t>& words) {
    std::uint64_t state = UINT64_C(0x6a09e667f3bcc909);
    state = detail::mix_word(state, words.size());
    for (const std::uint64_t word : words) {
        state = detail::mix_word(state, word);
    }
    return state;
}

inline std::uint64_t digest_sorted_rows(
        const std::vector<std::vector<std::uint64_t>>& input) {
    std::vector<std::vector<std::uint64_t>> rows = input;
    std::sort(rows.begin(), rows.end());
    std::vector<std::uint64_t> words{
        UINT64_C(0x4130534f52545257), rows.size()};
    for (const auto& row : rows) {
        words.push_back(row.size());
        words.insert(words.end(), row.begin(), row.end());
    }
    return digest_words(words);
}

// Stage-receipt digest for a published candidate-id stream. `sequence` is
// order-sensitive and `members` is order-independent, so a pool-regeneration
// mismatch can be bisected into membership vs ordering from logs alone.
struct IdSequenceDigests {
    std::uint64_t sequence = 0;
    std::uint64_t members = 0;
};

inline IdSequenceDigests digest_id_sequence(const std::vector<int>& ids) {
    std::vector<std::uint64_t> words;
    words.reserve(ids.size() + 1);
    words.push_back(UINT64_C(0x4130494453455131));
    for (const int id : ids) {
        words.push_back(static_cast<std::uint64_t>(
            static_cast<std::int64_t>(id)));
    }
    IdSequenceDigests digests;
    digests.sequence = digest_words(words);
    std::sort(words.begin() + 1, words.end());
    words.front() = UINT64_C(0x41304944534d4231);
    digests.members = digest_words(words);
    return digests;
}

inline std::vector<int> scheduler_input_snapshot(
        const std::vector<int>& shared_schedule,
        const std::vector<int>& planner_environment_schedule,
        bool deterministic_quota) {
    return deterministic_quota ? planner_environment_schedule : shared_schedule;
}

struct CanonicalRolloutScratch {
    std::vector<int> decision;
    std::vector<int> previous_decision;
    std::vector<int> next_location;
    std::vector<int> agent_order;
};

inline std::optional<CanonicalRolloutScratch> canonical_rollout_scratch(
        int cell_count, const std::vector<int>& start_locations,
        const std::vector<int>& decided_locations,
        const std::vector<unsigned char>& unfinished) {
    if (cell_count <= 0 || start_locations.size() != decided_locations.size() ||
        start_locations.size() != unfinished.size()) {
        return std::nullopt;
    }
    CanonicalRolloutScratch scratch;
    scratch.decision.assign(static_cast<std::size_t>(cell_count), -1);
    scratch.previous_decision.assign(
        static_cast<std::size_t>(cell_count), -1);
    scratch.next_location.assign(start_locations.size(), -1);
    scratch.agent_order.resize(start_locations.size());
    for (std::size_t agent = 0; agent < start_locations.size(); ++agent) {
        scratch.agent_order[agent] = static_cast<int>(agent);
        const int start = start_locations[agent];
        if (start < 0 || start >= cell_count ||
            scratch.previous_decision[static_cast<std::size_t>(start)] >= 0) {
            return std::nullopt;
        }
        scratch.previous_decision[static_cast<std::size_t>(start)] =
            static_cast<int>(agent);
        if (unfinished[agent] == 0) continue;
        const int decided = decided_locations[agent];
        if (decided < 0 || decided >= cell_count ||
            scratch.decision[static_cast<std::size_t>(decided)] >= 0) {
            return std::nullopt;
        }
        scratch.decision[static_cast<std::size_t>(decided)] =
            static_cast<int>(agent);
        scratch.next_location[agent] = decided;
    }
    return scratch;
}

inline std::optional<std::uint64_t> closed_loop_future_seed_for_window(
        const Config& config, int evaluation_window) {
    if (!config.valid || config.mode == Mode::kOff ||
        config.trial_id < 0 || config.evaluation_windows <= 0) {
        return std::nullopt;
    }
    if (evaluation_window <= 0 ||
        evaluation_window > config.evaluation_windows) {
        return std::nullopt;
    }
    return digest_words({UINT64_C(0x4130434c4f534544),
                         config.future_seed,
                         static_cast<std::uint64_t>(config.trial_id),
                         static_cast<std::uint64_t>(evaluation_window)});
}

inline std::string encode_word_vector(
        const std::vector<std::uint64_t>& words) {
    if (words.size() > kMaxReplayAgents) return {};
    std::string encoded;
    if (!detail::append_fixed_hex(encoded, words.size(), 4)) return {};
    for (std::uint64_t word : words) {
        if (!detail::append_fixed_hex(encoded, word, 16)) return {};
    }
    return encoded;
}

inline std::optional<std::vector<std::uint64_t>> decode_word_vector(
        std::string_view encoded) {
    std::size_t position = 0;
    std::uint64_t count = 0;
    if (!detail::parse_fixed_hex(encoded, position, 4, count) ||
        count > kMaxReplayAgents ||
        encoded.size() - position != static_cast<std::size_t>(count * 16)) {
        return std::nullopt;
    }
    std::vector<std::uint64_t> words(static_cast<std::size_t>(count), 0);
    for (std::uint64_t& word : words) {
        if (!detail::parse_fixed_hex(encoded, position, 16, word)) {
            return std::nullopt;
        }
    }
    return words;
}

template <class ActionType>
inline std::string encode_action_block(
        const std::vector<std::vector<ActionType>>& block) {
    std::string encoded;
    if (!detail::append_action_block(encoded, block)) return {};
    return encoded;
}

inline std::optional<std::vector<std::vector<int>>> decode_action_block(
        std::string_view encoded) {
    std::size_t position = 0;
    auto block = detail::decode_action_block_at(encoded, position);
    if (!block.has_value() || position != encoded.size()) return std::nullopt;
    return block;
}

template <class ActionType>
inline std::string encode_replay_history(
        const std::vector<ReplayEntry<ActionType>>& history) {
    if (history.size() > kMaxReplayEntries) return {};
    std::string encoded;
    if (!detail::append_fixed_hex(encoded, history.size(), 4)) return {};
    int previous_timestep = -1;
    for (const ReplayEntry<ActionType>& entry : history) {
        if (entry.timestep < 0 || entry.timestep <= previous_timestep ||
            !detail::append_fixed_hex(encoded, entry.timestep, 8) ||
            !detail::append_action_block(encoded, entry.actions)) {
            return {};
        }
        previous_timestep = entry.timestep;
    }
    return encoded;
}

inline std::optional<std::vector<ReplayEntry<int>>> decode_replay_history(
        std::string_view encoded) {
    std::size_t position = 0;
    std::uint64_t count = 0;
    if (!detail::parse_fixed_hex(encoded, position, 4, count) ||
        count > kMaxReplayEntries) {
        return std::nullopt;
    }
    std::vector<ReplayEntry<int>> history;
    history.reserve(static_cast<std::size_t>(count));
    int previous_timestep = -1;
    for (std::uint64_t index = 0; index < count; ++index) {
        std::uint64_t timestep = 0;
        if (!detail::parse_fixed_hex(encoded, position, 8, timestep) ||
            timestep > static_cast<std::uint64_t>(INT32_MAX) ||
            static_cast<int>(timestep) <= previous_timestep) {
            return std::nullopt;
        }
        auto block = detail::decode_action_block_at(encoded, position);
        if (!block.has_value()) return std::nullopt;
        history.push_back({static_cast<int>(timestep), std::move(*block)});
        previous_timestep = static_cast<int>(timestep);
    }
    if (position != encoded.size()) return std::nullopt;
    return history;
}

template <class ActionType>
inline std::uint64_t digest_action_block(
        const std::vector<std::vector<ActionType>>& block) {
    std::vector<std::uint64_t> words;
    std::size_t action_count = 0;
    for (const auto& row : block) action_count += row.size();
    words.reserve(1 + block.size() + action_count);
    words.push_back(block.size());
    for (const auto& row : block) {
        words.push_back(row.size());
        for (const ActionType action : row) {
            words.push_back(static_cast<std::uint64_t>(action));
        }
    }
    return digest_words(words);
}

// Order-independent content digest over a set of candidate action blocks.
// Equal iff the multiset of per-candidate block digests is equal, so a
// content divergence is separable from a publication-order divergence.
template <class ActionType>
inline std::uint64_t digest_candidate_rows(
        const std::vector<std::vector<std::vector<ActionType>>>& blocks) {
    std::vector<std::vector<std::uint64_t>> rows;
    rows.reserve(blocks.size());
    for (const auto& block : blocks) {
        rows.push_back({digest_action_block(block)});
    }
    return digest_sorted_rows(rows);
}

inline bool valid_trial_receipt(const ClosedLoopTrialReceipt& receipt) {
    return receipt.final_tasks >= 0 && receipt.exact_boundary &&
           receipt.prefix_executed;
}

inline bool prefix_execution_observed(
        std::uint64_t expected_plan_generation,
        const std::vector<ObservedPrefixAction>& actions) {
    for (const ObservedPrefixAction& action : actions) {
        if (action.plan_generation == expected_plan_generation &&
            action.command_go &&
            (action.physical_forward || action.physical_turn)) {
            return true;
        }
    }
    return false;
}

inline PrefixReceiptState with_prefix_execution_receipts(
        const PrefixReceiptState& current,
        const std::vector<ObservedPrefixAction>& actions) {
    PrefixReceiptState result = current;
    for (const ObservedPrefixAction& action : actions) {
        if (action.sequence <= current.receipt_cursor) continue;
        if (result.receipts_seen == 0) {
            result.minimum_generation_seen = action.plan_generation;
            result.maximum_generation_seen = action.plan_generation;
        } else {
            result.minimum_generation_seen = std::min(
                result.minimum_generation_seen, action.plan_generation);
            result.maximum_generation_seen = std::max(
                result.maximum_generation_seen, action.plan_generation);
        }
        ++result.receipts_seen;
        result.receipt_cursor = std::max(
            result.receipt_cursor, action.sequence);
        if (action.plan_generation != current.expected_plan_generation) {
            continue;
        }
        ++result.expected_generation_seen;
        if (!action.command_go) continue;
        ++result.expected_go_seen;
        if (!action.physical_forward && !action.physical_turn) continue;
        ++result.expected_physical_seen;
        result.prefix_executed = true;
    }
    return result;
}

inline bool valid_trial_contract(const TrialContract& contract) {
    if (!detail::valid_window_count(contract.evaluation_windows) ||
        contract.baseline.size() < kMinimumPairedTrials) {
        return false;
    }
    for (std::size_t index = 0; index < contract.baseline.size(); ++index) {
        const ClosedLoopTrialReceipt& receipt = contract.baseline[index];
        if (!valid_trial_receipt(receipt)) return false;
        for (std::size_t prior = 0; prior < index; ++prior) {
            if (contract.baseline[prior].trial_id == receipt.trial_id ||
                contract.baseline[prior].future_seed == receipt.future_seed) {
                return false;
            }
        }
    }
    return true;
}

inline bool matches_trial_contract(
        const TrialContract& contract, const CandidateOutcome& outcome) {
    if (outcome.candidate_id < 0 ||
        outcome.candidate_id >= kCandidateCount ||
        outcome.trials.size() != contract.baseline.size()) {
        return false;
    }
    for (std::size_t index = 0; index < outcome.trials.size(); ++index) {
        const ClosedLoopTrialReceipt& baseline = contract.baseline[index];
        const ClosedLoopTrialReceipt& candidate = outcome.trials[index];
        if (!valid_trial_receipt(candidate) ||
            candidate.trial_id != baseline.trial_id ||
            candidate.future_seed != baseline.future_seed) {
            return false;
        }
    }
    return true;
}

inline SurvivalEvidence summarize_survival(
        const TrialContract& contract, const CandidateOutcome& outcome) {
    if (!valid_trial_contract(contract) ||
        !matches_trial_contract(contract, outcome)) {
        return {};
    }
    SurvivalEvidence evidence;
    evidence.trials = static_cast<int>(outcome.trials.size());
    evidence.worst_delta = outcome.trials.front().final_tasks -
        contract.baseline.front().final_tasks;
    for (std::size_t index = 0; index < outcome.trials.size(); ++index) {
        const int delta = outcome.trials[index].final_tasks -
            contract.baseline[index].final_tasks;
        evidence.wins += delta > 0;
        evidence.ties += delta == 0;
        evidence.losses += delta < 0;
        evidence.delta_sum += delta;
        evidence.downside_tasks += delta < 0 ? -delta : 0;
        evidence.worst_delta = std::min(evidence.worst_delta, delta);
    }
    evidence.valid = true;
    return evidence;
}

inline bool survival_admissible(const SurvivalEvidence& evidence) {
    return evidence.valid && evidence.wins > evidence.losses &&
           evidence.delta_sum > 0;
}

inline bool survival_better(const SurvivalEvidence& candidate,
                            int candidate_id,
                            const SurvivalEvidence& incumbent,
                            int incumbent_id) {
    const int candidate_margin = candidate.wins - candidate.losses;
    const int incumbent_margin = incumbent.wins - incumbent.losses;
    if (candidate_margin != incumbent_margin) {
        return candidate_margin > incumbent_margin;
    }
    if (candidate.downside_tasks != incumbent.downside_tasks) {
        return candidate.downside_tasks < incumbent.downside_tasks;
    }
    if (candidate.worst_delta != incumbent.worst_delta) {
        return candidate.worst_delta > incumbent.worst_delta;
    }
    if (candidate.delta_sum != incumbent.delta_sum) {
        return candidate.delta_sum > incumbent.delta_sum;
    }
    if (candidate.wins != incumbent.wins) {
        return candidate.wins > incumbent.wins;
    }
    return candidate_id < incumbent_id;
}

inline int select_oracle_candidate(
        const TrialContract& contract,
        const std::vector<CandidateOutcome>& outcomes) {
    if (!valid_trial_contract(contract)) return -1;
    SurvivalEvidence best;
    int best_candidate = -1;
    for (const CandidateOutcome& outcome : outcomes) {
        const SurvivalEvidence evidence = summarize_survival(contract, outcome);
        if (!survival_admissible(evidence)) continue;
        if (best_candidate >= 0 && !survival_better(
                evidence, outcome.candidate_id, best, best_candidate)) {
            continue;
        }
        best = evidence;
        best_candidate = outcome.candidate_id;
    }
    return best_candidate;
}

}  // namespace DPFork::A0Oracle
