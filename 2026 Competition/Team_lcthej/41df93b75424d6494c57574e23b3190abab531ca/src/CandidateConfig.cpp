#include "CandidateConfig.h"

#include <algorithm>
#include <cctype>
#include <climits>
#include <cstdlib>
#include <sstream>
#include <string>
#include <vector>

namespace lorr_candidate {
namespace {

std::string lower_copy(std::string value)
{
    std::transform(value.begin(), value.end(), value.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return value;
}

std::string env_string(const char* name, const std::string& default_value = "")
{
    const char* value = std::getenv(name);
    if (!value) return default_value;
    return std::string(value);
}

std::vector<std::string> split_csv(std::string value)
{
    std::vector<std::string> out;
    std::stringstream ss(value);
    std::string item;
    while (std::getline(ss, item, ',')) {
        item.erase(item.begin(), std::find_if(item.begin(), item.end(), [](unsigned char ch) { return !std::isspace(ch); }));
        item.erase(std::find_if(item.rbegin(), item.rend(), [](unsigned char ch) { return !std::isspace(ch); }).base(), item.end());
        if (!item.empty()) out.push_back(lower_copy(item));
    }
    return out;
}

bool domain_allowed(const std::string& domain, const std::string& allow_csv)
{
    if (domain.empty() || domain == "unknown" || allow_csv.empty()) return false;
    for (const std::string& allowed : split_csv(allow_csv)) {
        if (allowed == domain || allowed == "all") return true;
    }
    return false;
}

} // namespace

const char* candidate_kind_name(CandidateKind kind)
{
    switch (kind) {
        case CandidateKind::Baseline: return "baseline";
        case CandidateKind::SchedulerFastV1: return "scheduler_fast_v1";
        case CandidateKind::TimeBudgetV1: return "time_budget_v1";
        case CandidateKind::Unknown: return "unknown";
    }
    return "unknown";
}

bool env_truthy(const char* name, bool default_value)
{
    const char* value = std::getenv(name);
    if (!value) return default_value;
    std::string v = lower_copy(std::string(value));
    if (v == "1" || v == "true" || v == "yes" || v == "on" || v == "y") return true;
    if (v == "0" || v == "false" || v == "no" || v == "off" || v == "n" || v.empty()) return false;
    return default_value;
}

int env_int(const char* name, int default_value, int min_value, int max_value)
{
    const char* raw = std::getenv(name);
    if (!raw) return default_value;
    try {
        long long parsed = std::stoll(raw);
        if (parsed < min_value) parsed = min_value;
        if (parsed > max_value) parsed = max_value;
        return static_cast<int>(parsed);
    } catch (...) {
        return default_value;
    }
}

double env_double(const char* name, double default_value, double min_value, double max_value)
{
    const char* raw = std::getenv(name);
    if (!raw) return default_value;
    try {
        double parsed = std::stod(raw);
        if (parsed < min_value) parsed = min_value;
        if (parsed > max_value) parsed = max_value;
        return parsed;
    } catch (...) {
        return default_value;
    }
}

CandidateConfig load_candidate_config_from_env()
{
    CandidateConfig config;
    config.raw_candidate = lower_copy(env_string("LORR_CANDIDATE", "baseline"));
    if (config.raw_candidate.empty() || config.raw_candidate == "baseline" || config.raw_candidate == "baseline_parity" || config.raw_candidate == "off" || config.raw_candidate == "none") {
        config.kind = CandidateKind::Baseline;
    } else if (config.raw_candidate == "scheduler_fast_v1") {
        config.kind = CandidateKind::SchedulerFastV1;
    } else if (config.raw_candidate == "time_budget_v1") {
        config.kind = CandidateKind::TimeBudgetV1;
    } else {
        config.kind = CandidateKind::Unknown;
    }

    config.sched_k = env_int("LORR_SCHED_K", 16, 1, 256);
    config.sched_max_ms = env_int("LORR_SCHED_MAX_MS", 3, 1, 1000);
    config.sched_enable_swap = env_truthy("LORR_SCHED_ENABLE_SWAP", false);
    config.sched_min_improvement = env_double("LORR_SCHED_MIN_IMPROVEMENT", 1.0, 0.0, 1000000.0);

    config.domain_guard_enabled = env_truthy("LORR_DOMAIN_GUARD_ENABLE", false) || config.raw_candidate == "domain_guard_v1";
    if (env_truthy("LORR_DOMAIN_GUARD_DISABLE", false)) config.domain_guard_enabled = false;
    config.domain_guard_allow_domains = env_string("LORR_DOMAIN_GUARD_ALLOW_DOMAINS", "");
    config.domain_guard_min_agents = env_int("LORR_DOMAIN_GUARD_MIN_AGENTS", 0, 0, INT_MAX / 4);
    config.domain_guard_max_agents = env_int("LORR_DOMAIN_GUARD_MAX_AGENTS", 1000000000, 0, INT_MAX / 4);

    config.time_budget_variant = lower_copy(env_string("LORR_TIME_BUDGET_VARIANT", ""));
    config.time_budget_scheduler_ms = env_int("LORR_TIME_BUDGET_MS", env_int("LORR_TIME_BUDGET_SCHED_MS", -1, -1, 1000000), -1, 1000000);
    if (config.time_budget_scheduler_ms < 0 && config.kind == CandidateKind::TimeBudgetV1) {
        if (config.time_budget_variant == "2ms" || config.time_budget_variant == "2") config.time_budget_scheduler_ms = 2;
        else if (config.time_budget_variant == "5ms" || config.time_budget_variant == "5") config.time_budget_scheduler_ms = 5;
        else if (config.time_budget_variant == "10ms" || config.time_budget_variant == "10") config.time_budget_scheduler_ms = 10;
        else if (config.time_budget_variant == "default_half" || config.time_budget_variant == "default" || config.time_budget_variant.empty()) config.time_budget_scheduler_ms = -1;
    }
    return config;
}

std::string infer_domain(const SharedEnvironment* env)
{
    if (!env) return "unknown";
    const std::string name = lower_copy(env->map_name);
    if (name.find("maze") != std::string::npos) return "maze";
    if (name.find("room") != std::string::npos) return "room";
    if (name.find("random") != std::string::npos) return "random";
    if (name.find("boston") != std::string::npos || name.find("paris") != std::string::npos || name.find("city") != std::string::npos) return "city";
    if (name.find("warehouse") != std::string::npos || name.find("fulfill") != std::string::npos || name.find("sort") != std::string::npos) return "warehouse";
    if (name.find("orz") != std::string::npos || name.find("game") != std::string::npos) return "game";
    if (name.find("iron") != std::string::npos || name.find("harvest") != std::string::npos) return "iron_harvest";
    return "unknown";
}

DomainGuardDecision domain_guard_v1(const SharedEnvironment* env, const CandidateConfig& config)
{
    DomainGuardDecision decision;
    decision.domain = infer_domain(env);
    decision.agents = env ? env->num_of_agents : 0;
    decision.rows = env ? env->rows : 0;
    decision.cols = env ? env->cols : 0;
    decision.max_counter = env ? env->max_counter : 0;
    decision.min_communication_time = env ? env->min_planner_communication_time : 0;
    decision.delay_event_distribution = env ? env->delay_event_distribution : "";
    decision.delay_time_distribution = env ? env->delay_time_distribution : "";

    if (!env) {
        decision.candidate_enabled = false;
        decision.reason = "domain_guard:no_environment";
        return decision;
    }
    if (decision.domain == "unknown") {
        decision.candidate_enabled = false;
        decision.reason = "domain_guard:unknown_domain";
        return decision;
    }
    if (decision.agents <= 0 || decision.rows <= 0 || decision.cols <= 0 || decision.max_counter <= 0 || decision.min_communication_time <= 0) {
        decision.candidate_enabled = false;
        decision.reason = "domain_guard:missing_or_low_evidence_environment_fields";
        return decision;
    }
    if (decision.agents < config.domain_guard_min_agents || decision.agents > config.domain_guard_max_agents) {
        decision.candidate_enabled = false;
        decision.reason = "domain_guard:untested_agent_count";
        return decision;
    }
    if (!domain_allowed(decision.domain, config.domain_guard_allow_domains)) {
        decision.candidate_enabled = false;
        decision.reason = "domain_guard:low_evidence_bucket";
        return decision;
    }
    decision.candidate_enabled = true;
    decision.reason = "domain_guard:enabled:" + decision.domain;
    return decision;
}

int scheduler_time_limit_for_compute(int original_time_limit_ms, const CandidateConfig& config)
{
    if (original_time_limit_ms <= 0) return original_time_limit_ms;
    if (!config.time_budget_v1()) return original_time_limit_ms;
    if (config.time_budget_scheduler_ms < 0) return original_time_limit_ms;
    return std::max(1, std::min(original_time_limit_ms, config.time_budget_scheduler_ms));
}

} // namespace lorr_candidate
