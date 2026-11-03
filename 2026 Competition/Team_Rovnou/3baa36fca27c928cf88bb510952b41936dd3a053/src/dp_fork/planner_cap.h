#pragma once

#include "dyn_fleet.h"
#include "map_config.h"

#include <algorithm>
#include <cstdlib>
#include <cstring>

namespace DPFork::PlannerCap {

inline bool dyn_cap_enabled() {
    const char* p = std::getenv("LORR_DYN_CAP");
    return p != nullptr && (std::strcmp(p, "on") == 0 ||
                            std::strcmp(p, "1") == 0);
}

inline int effective_cap(const SharedEnvironment* env) {
    if (env == nullptr) return 0;
    int cap = effective_cap_agents(identify_map(env), env->num_of_agents);
    if (const char* p = std::getenv("LORR_CAP")) cap = std::atoi(p);
    return std::max(0, cap);
}

inline int static_active_limit(const SharedEnvironment* env) {
    if (env == nullptr || env->num_of_agents <= 0) return 0;
    // Dynamic membership (LORR_DYN_CAP precedent, LORR_DYN_FLEET same
    // choice): the static id-prefix is meaningless, so the flow/pricing
    // consumers treat the whole fleet as active; parking is enforced by
    // the dynamic mask (planner priority band + scheduler), not the limit.
    if (dyn_cap_enabled() || DynFleet::enabled()) return env->num_of_agents;
    const int cap = effective_cap(env);
    if (cap <= 0 || cap >= env->num_of_agents) return env->num_of_agents;
    return cap;
}

inline bool is_static_parked(const SharedEnvironment* env, int agent_id) {
    if (env == nullptr || agent_id < 0 || agent_id >= env->num_of_agents) {
        return false;
    }
    // Dynamic fleet: the ledger/trace attribution follows the episode mask
    // (empty mask pre-first-episode parks nobody = byte-identical OFF).
    if (DynFleet::enabled()) return DynFleet::parked(agent_id);
    return agent_id >= static_active_limit(env);
}

}  // namespace DPFork::PlannerCap
