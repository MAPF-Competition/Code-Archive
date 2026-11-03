#pragma once

#include "SharedEnv.h"

#include <string>

namespace lorr_candidate {

enum class CandidateKind {
    Baseline,
    SchedulerFastV1,
    TimeBudgetV1,
    Unknown,
};

const char* candidate_kind_name(CandidateKind kind);
bool env_truthy(const char* name, bool default_value = false);
int env_int(const char* name, int default_value, int min_value, int max_value);
double env_double(const char* name, double default_value, double min_value, double max_value);

struct CandidateConfig {
    CandidateKind kind = CandidateKind::Baseline;
    std::string raw_candidate;

    int sched_k = 16;
    int sched_max_ms = 3;
    bool sched_enable_swap = false;
    double sched_min_improvement = 1.0;

    bool domain_guard_enabled = false;
    std::string domain_guard_allow_domains;
    int domain_guard_min_agents = 0;
    int domain_guard_max_agents = 1000000000;

    std::string time_budget_variant;
    int time_budget_scheduler_ms = -1;

    bool scheduler_fast_v1() const { return kind == CandidateKind::SchedulerFastV1; }
    bool time_budget_v1() const { return kind == CandidateKind::TimeBudgetV1; }
};

struct DomainGuardDecision {
    bool candidate_enabled = false;
    std::string reason;
    std::string domain;
    int agents = 0;
    int rows = 0;
    int cols = 0;
    int max_counter = 0;
    int min_communication_time = 0;
    std::string delay_event_distribution;
    std::string delay_time_distribution;
};

CandidateConfig load_candidate_config_from_env();
std::string infer_domain(const SharedEnvironment* env);
DomainGuardDecision domain_guard_v1(const SharedEnvironment* env, const CandidateConfig& config);
int scheduler_time_limit_for_compute(int original_time_limit_ms, const CandidateConfig& config);

} // namespace lorr_candidate
