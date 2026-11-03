#pragma once

#include "Plan.h"
#include "SharedEnv.h"
#include "SotaContext.h"

#include <array>

namespace sota {

enum class PlannerSubmissionMode { SafeConservative, AggressiveFlow, LearnedRanker };
enum class PlannerDomainMode { Unknown, MazeRoomCorridor, RandomSimple, WarehouseLaneGuided, CityGameRegionGuided };

const char* planner_submission_mode_name(PlannerSubmissionMode mode);
const char* planner_domain_mode_name(PlannerDomainMode mode);

struct SillmLiteFeatures {
    int agent_id = -1;
    int location = -1;
    int target = -1;
    int target_direction = -1;
    int orientation = -1;
    int counter = 0;
    int staged_queue_depth = 0;
    int local_occupancy = 0;
    int bottleneck_id = -1;
    int dynamic_guidance_direction = -1;
    double dynamic_metering_score = 0.0;
    double target_region_density = 0.0;
    std::array<int,25> local_patch{};
    std::array<unsigned char,4> delay_bits{};
};

struct ActionRankingDebug {
    std::array<Action,4> actions{{Action::FW, Action::CR, Action::CCR, Action::W}};
    std::array<double,4> scores{{0.0, 0.0, 0.0, 0.0}};
    bool learned_prior_used = false;
    bool safety_filtered = false;
};

struct PlannerRunSummary {
    PlannerSubmissionMode submission_mode = PlannerSubmissionMode::AggressiveFlow;
    PlannerDomainMode domain_mode = PlannerDomainMode::Unknown;
    int agents = 0;
    int requested_horizon = 0;
    int planned_horizon = 0;
    int fallback_actions = 0;
    int empty_action_agents = 0;
    bool hit_time_guard = false;
    bool used_context_guidance = false;
    bool used_dynamic_guidance = false;
    bool learned_ranker_requested = false;
    bool learned_ranker_enabled = false;
    bool learned_ranker_used = false;
    int advisory_rankings_used = 0;
    int unsafe_learned_suggestions_rejected = 0;
    bool lns_enabled = false;
    bool lns_attempted = false;
    bool lns_disabled_large_n = false;
    bool lns_time_guard_hit = false;
    int lns_agents_considered = 0;
    int lns_agents_repaired = 0;
};

class SotaPlanner {
public:
    bool initialize(int preprocess_time_limit, SharedEnvironment* env) noexcept;
    bool plan(int time_limit, Plan& plan, SharedEnvironment* env) noexcept;
    void observe_plan(const Plan& plan, SharedEnvironment* env) noexcept;

    const PlannerRunSummary& last_run_summary() const noexcept { return last_run_; }
    ActionRankingDebug rank_actions_for_test(int agent_id, const State& state, int target, SharedEnvironment* env) noexcept;
    SillmLiteFeatures extract_sillm_features_for_test(int agent_id, const State& state, int target, SharedEnvironment* env) noexcept;

private:
    PlannerRunSummary last_run_;
};

} // namespace sota
