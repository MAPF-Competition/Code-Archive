#pragma once

#include <cstdlib>
#include <cstdint>
#include <cstring>

// Uncomment to force TaskScheduler back to the original default planner scheduler path.
// #define ENABLE_DEFAULT_SCHEDULER

namespace CustomScheduler {

enum class SchedulerType {
    GREEDY,
    HUNGARIAN,
};

enum class AblationMode {
    BASELINE,
    COSTING_ONLY,
    COSTING_AND_GUARDRAILS,
    FULL_STACK,
};

static constexpr SchedulerType DEFAULT_CUSTOM_SCHEDULER_TYPE = SchedulerType::GREEDY;
static constexpr AblationMode DEFAULT_ABLATION_MODE = AblationMode::BASELINE;
static constexpr const char* ABLATION_MODE_ENV_VAR = "LORR26_ABLATION_MODE";

inline SchedulerType& get_scheduler_type()
{
    static SchedulerType type = DEFAULT_CUSTOM_SCHEDULER_TYPE;
    return type;
}

inline AblationMode parse_ablation_mode(const char* value)
{
    if (value == nullptr || value[0] == '\0')
    {
        return DEFAULT_ABLATION_MODE;
    }
    if (std::strcmp(value, "baseline") == 0)
    {
        return AblationMode::BASELINE;
    }
    if (std::strcmp(value, "costing_only") == 0)
    {
        return AblationMode::COSTING_ONLY;
    }
    if (std::strcmp(value, "costing_and_guardrails") == 0)
    {
        return AblationMode::COSTING_AND_GUARDRAILS;
    }
    if (std::strcmp(value, "full_stack") == 0)
    {
        return AblationMode::FULL_STACK;
    }
    return DEFAULT_ABLATION_MODE;
}

inline AblationMode get_ablation_mode()
{
    return parse_ablation_mode(std::getenv(ABLATION_MODE_ENV_VAR));
}

inline const char* ablation_mode_name(AblationMode mode)
{
    switch (mode)
    {
    case AblationMode::BASELINE:
        return "baseline";
    case AblationMode::COSTING_ONLY:
        return "costing_only";
    case AblationMode::COSTING_AND_GUARDRAILS:
        return "costing_and_guardrails";
    case AblationMode::FULL_STACK:
        return "full_stack";
    }
    return "full_stack";
}

static constexpr uint32_t THREADS = 32;
static constexpr uint32_t APPROACH_WEIGHT = 5;
static constexpr uint32_t TASK_LENGTH_WEIGHT = 1;
static constexpr int SCHEDULER_TIMELIMIT_TOLERANCE = 10;
static constexpr uint32_t SCHEDULER_REBUILD_DP_TIME = 200;
static constexpr uint32_t SCHEDULER_LAZY_SOLVE_TIME = 500;
static constexpr uint32_t SCHEDULER_LNS_SOLVE_TIME = 0;
static constexpr double SCHEDULER_FAST_RETURN_INSTABILITY_THRESHOLD = 8.0;
static constexpr double SCHEDULER_LAZY_SOLVE_INSTABILITY_THRESHOLD = 3.0;
static constexpr double SCHEDULER_FAST_RETURN_PREFIX_PRESSURE_THRESHOLD = 20.0;
static constexpr double SCHEDULER_LAZY_SOLVE_PREFIX_PRESSURE_THRESHOLD = 8.0;
static constexpr int SCHEDULER_MIN_REMAINING_BUDGET_FOR_REBUILD_MS = 20;
static constexpr int SCHEDULER_MIN_REMAINING_BUDGET_FOR_LAZY_MS = 80;

static constexpr double FEEDBACK_SCORE_MAX = 100.0;
static constexpr double FEEDBACK_STOP_INCREMENT = 1.0;
static constexpr double FEEDBACK_DELAY_INCREMENT = 1.0;
static constexpr double FEEDBACK_STANDARD_DECAY = 0.5;
static constexpr double FEEDBACK_ACCELERATED_DECAY = 0.25;
static constexpr double FEEDBACK_STOP_WEIGHT = 0.45;
static constexpr double FEEDBACK_DELAY_WEIGHT = 0.35;
static constexpr double FEEDBACK_PREFIX_WEIGHT = 0.20;
static constexpr uint32_t FEEDBACK_COOLDOWN_MAX = 8;
static constexpr double FEEDBACK_INSTABILITY_COOLDOWN_WEIGHT = 0.5;

static constexpr double ASSIGNMENT_PREFIX_DEBIAS_WEIGHT = 1.0;
static constexpr double ASSIGNMENT_INSTABILITY_TICK_SCALE = 4.0;
static constexpr uint64_t ASSIGNMENT_INSTABILITY_TICK_CAP = 24;

static constexpr double REASSIGNMENT_START_MARGIN = 6.0;
static constexpr double REASSIGNMENT_INSTABILITY_BONUS_SCALE = 8.0;
static constexpr double REASSIGNMENT_INSTABILITY_BONUS_CAP = 6.0;
static constexpr uint32_t REASSIGNMENT_SHORT_COOLDOWN_TICKS = 4;
static constexpr double REASSIGNMENT_COOLDOWN_PENALTY_SCALE = 2.0;

} // namespace CustomScheduler
