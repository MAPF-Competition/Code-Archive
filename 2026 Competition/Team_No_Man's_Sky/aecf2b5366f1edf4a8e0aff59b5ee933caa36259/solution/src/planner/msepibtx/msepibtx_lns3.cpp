#include <planner/msepibtx/msepibtx_lns3.hpp>

#include <environment/info.hpp>
#include <planner/epibt/operations.hpp>
#include <utils/assert.hpp>
#include <utils/config.hpp>

#include <algorithm>
#include <cstdlib>
#include <limits>
#include <string>


namespace straple {
namespace {

[[nodiscard]] MSEPIBTX_LNS3::PickPolicy parse_pick_policy_lns3() {
    const char *raw = std::getenv("LORR_LNS3_PICK");
    if (raw == nullptr || raw[0] == '\0') {
        return MSEPIBTX_LNS3::PickPolicy::UNIFORM;
    }
    const std::string value(raw);
    if (value == "worst" || value == "WORST") {
        return MSEPIBTX_LNS3::PickPolicy::WORST;
    }
    return MSEPIBTX_LNS3::PickPolicy::UNIFORM;
}

[[nodiscard]] uint64_t parse_seed_lns3(uint64_t fallback) {
    const char *raw = std::getenv("LORR_LNS3_SEED");
    if (raw == nullptr || raw[0] == '\0') {
        return fallback;
    }
    try {
        return static_cast<uint64_t>(std::stoull(std::string(raw)));
    } catch (...) {
        return fallback;
    }
}

[[nodiscard]] uint32_t parse_neighborhood_size_lns3() {
    const char *raw = std::getenv("LORR_LNS3_K");
    if (raw == nullptr || raw[0] == '\0') {
        return 2;
    }
    try {
        const int64_t value = std::stoll(std::string(raw));
        if (value < 1) {
            return 1;
        }
        if (value > 16) {
            return 16;
        }
        return static_cast<uint32_t>(value);
    } catch (...) {
        return 2;
    }
}

} // namespace

uint32_t MSEPIBTX_LNS3::pick_agent_post() {
    if (pick_policy == PickPolicy::WORST &&
        iters_since_tabu_reset >= tabu_reset_period) {
        std::fill(recently_picked.begin(), recently_picked.end(),
                  static_cast<uint8_t>(0));
        iters_since_tabu_reset = 0;
    }

    if (pick_policy == PickPolicy::WORST) {
        const uint32_t last_step = min_plan_steps - 1;
        uint32_t worst_agent = static_cast<uint32_t>(-1);
        int64_t worst_value = std::numeric_limits<int64_t>::min();
        for (const uint32_t r: active_robot_indices) {
            if (recently_picked[r] || in_current_iteration[r]) {
                continue;
            }
            const uint32_t desired = desired_op[r][last_step];
            if (desired >= smart_dist_dp[r].size()) {
                continue;
            }
            const int64_t dist = smart_dist_dp[r][desired];
            if (dist > worst_value) {
                worst_value = dist;
                worst_agent = r;
            }
        }
        if (worst_agent != static_cast<uint32_t>(-1)) {
            recently_picked[worst_agent] = 1;
            iters_since_tabu_reset++;
            return worst_agent;
        }
        std::fill(recently_picked.begin(), recently_picked.end(),
                  static_cast<uint8_t>(0));
        iters_since_tabu_reset = 0;
    }

    if (active_robot_indices.empty()) {
        return static_cast<uint32_t>(-1);
    }
    const uint32_t pool_size = static_cast<uint32_t>(active_robot_indices.size());
    const uint32_t max_random_attempts = pool_size * 4;
    for (uint32_t attempt = 0; attempt < max_random_attempts; attempt++) {
        const int64_t idx = post_rnd.get(0, static_cast<int64_t>(pool_size) - 1);
        const uint32_t candidate = active_robot_indices[static_cast<size_t>(idx)];
        if (!in_current_iteration[candidate]) {
            return candidate;
        }
    }
    for (const uint32_t r: active_robot_indices) {
        if (!in_current_iteration[r]) {
            return r;
        }
    }
    return static_cast<uint32_t>(-1);
}

bool MSEPIBTX_LNS3::consider_post() const {
    return old_score_post - 1e-6 <= cur_score;
}

MSEPIBTX_LNS3::RetType MSEPIBTX_LNS3::try_build_post(uint32_t r, uint32_t step,
                                                    uint32_t &counter) {
    if (counter % 4 == 0 && planner_deadline_reached(end_time)) {
        return RetType::REJECTED;
    }

    if (visited[r] != visited_counter) {
        visited_num[r] = 0;
    }
    visited_num[r]++;
    visited[r] = visited_counter;
    curr_visited[r] = visited_counter;

    const uint32_t old_desired = desired_op[r][step];
    // CASCADE ОТКЛЮЧЁН в LNS3 post-phase (всегда multi-mode K>=1) — см. analog
    // в msepibtx_lns2.cpp::try_build_lns2: cascade-side-effects на агентов вне
    // destroy_entries не откатываются при rollback всего пакета.
    for (const uint32_t desired: robot_desires[r]) {
        desired_op[r][step] = desired;
        const uint32_t to_r = get_used(r, step);
        if (to_r == static_cast<uint32_t>(-1)) {
            add_path(r, step);
            return RetType::ACCEPTED;
        }
        // Любой конфликт (другой агент или multi-conflict) — пропускаем
        // вариант, без cascade.
    }

    desired_op[r][step] = old_desired;
    curr_visited[r] = 0;
    return RetType::FAILED;
}

bool MSEPIBTX_LNS3::repair_multi_agents_post(uint32_t k) {
    const uint32_t last_step = min_plan_steps - 1;

    destroy_entries.clear();
    destroy_entries.reserve(k);

    const uint32_t max_pick_attempts = k * 4 + 8;
    uint32_t attempts = 0;
    while (destroy_entries.size() < k && attempts < max_pick_attempts) {
        attempts++;
        const uint32_t r = pick_agent_post();
        if (r >= robots.size()) {
            break;
        }
        if (in_current_iteration[r]) {
            continue;
        }
        if (concept_node[r][last_step] == 0) {
            in_current_iteration[r] = 1;
            continue;
        }
        if (agent_active_step[r] != static_cast<int64_t>(last_step)) {
            in_current_iteration[r] = 1;
            continue;
        }
        in_current_iteration[r] = 1;
        destroy_entries.push_back({r, desired_op[r][last_step]});
    }

    auto reset_in_current_iter = [&]() {
        for (uint32_t i = 0; i < robots.size(); i++) {
            in_current_iteration[i] = 0;
        }
    };

    if (destroy_entries.size() < k) {
        reset_in_current_iter();
        return false;
    }

    old_score_post = cur_score;

    for (const auto &entry: destroy_entries) {
        remove_path(entry.robot_id, last_step);
    }

    uint32_t failure_at = static_cast<uint32_t>(destroy_entries.size());
    for (uint32_t i = 0; i < destroy_entries.size(); i++) {
        const uint32_t r = destroy_entries[i].robot_id;
        visited_counter++;
        for (uint32_t j = 0; j < robots.size(); j++) {
            visited[j] = 0;
            curr_visited[j] = 0;
        }
        for (uint32_t j = 0; j < i; j++) {
            curr_visited[destroy_entries[j].robot_id] = visited_counter;
        }
        uint32_t counter = 0;
        const RetType res = try_build_post(r, last_step, counter);
        if (res != RetType::ACCEPTED) {
            failure_at = i;
            break;
        }
    }

    auto rollback_to_old = [&](uint32_t restored_count) {
        // Two-phase rollback: сначала снять ВСЕ новые окна (чтобы старые
        // окна не конфликтовали с new при add_path), затем поставить
        // старые. Подробности — см. comment в msepibtx_lns2.cpp::repair_multi_agents.
        for (uint32_t i = 0; i < restored_count; i++) {
            const uint32_t r = destroy_entries[i].robot_id;
            remove_path(r, last_step);
        }
        for (uint32_t i = 0; i < destroy_entries.size(); i++) {
            const uint32_t r = destroy_entries[i].robot_id;
            desired_op[r][last_step] = destroy_entries[i].old_desired;
        }
        for (uint32_t i = 0; i < destroy_entries.size(); i++) {
            const uint32_t r = destroy_entries[i].robot_id;
            add_path(r, last_step);
        }
    };

    if (failure_at < destroy_entries.size()) {
        rollback_to_old(failure_at);
        reset_in_current_iter();
        return false;
    }

    if (!consider_post()) {
        rollback_to_old(static_cast<uint32_t>(destroy_entries.size()));
        reset_in_current_iter();
        return false;
    }

    reset_in_current_iter();
    return true;
}

MSEPIBTX_LNS3::MSEPIBTX_LNS3(World &new_robots, TimePoint end_time_arg,
                             const std::vector<uint32_t> &operations,
                             uint32_t min_plan_steps_arg)
    : MSEPIBTX_LNS(new_robots, end_time_arg, operations, min_plan_steps_arg) {
    plan_stats_planner_name_ = "MSEPIBTX_LNS3";
    plan_stats_.planner_name = plan_stats_planner_name_;
    pick_policy = parse_pick_policy_lns3();
    neighborhood_size = parse_neighborhood_size_lns3();
}

void MSEPIBTX_LNS3::solve(uint64_t seed) {
    MSEPIBTX_LNS::solve(seed);

    if (robots.size() == 0) {
        return;
    }

    const uint64_t post_seed = parse_seed_lns3(seed);
    post_rnd = Randomizer(post_seed);

    active_robot_indices.clear();
    active_robot_indices.reserve(robots.size());
    for (uint32_t r = 0; r < robots.size(); r++) {
        if (!robots[r].is_disable()) {
            active_robot_indices.push_back(r);
        }
    }
    if (active_robot_indices.empty()) {
        return;
    }

    recently_picked.assign(robots.size(), 0);
    in_current_iteration.assign(robots.size(), 0);
    tabu_reset_period =
            std::max<uint32_t>(5, static_cast<uint32_t>(active_robot_indices.size()) / 5);
    iters_since_tabu_reset = 0;

    const uint32_t effective_k =
            std::min<uint32_t>(neighborhood_size,
                               static_cast<uint32_t>(active_robot_indices.size()));

    constexpr uint32_t kMaxPostIterations = 1000000;

    while (!planner_deadline_reached(end_time) && post_lns_iterations < kMaxPostIterations) {
        bool accepted = false;
        if (effective_k <= 1) {
            // K==1 не имеет смысла в LNS3 (per-step LNS уже это покрыл),
            // но всё равно поддерживаем для completness.
            const uint32_t r = pick_agent_post();
            if (r >= robots.size()) {
                break;
            }
            const uint32_t last_step = min_plan_steps - 1;
            if (concept_node[r][last_step] == 0 ||
                agent_active_step[r] != static_cast<int64_t>(last_step)) {
                post_lns_iterations++;
                continue;
            }
            old_score_post = cur_score;
            visited_counter++;
            for (uint32_t i = 0; i < robots.size(); i++) {
                visited[i] = 0;
                curr_visited[i] = 0;
            }
            const uint32_t old_desired = desired_op[r][last_step];
            remove_path(r, last_step);
            uint32_t counter = 0;
            const RetType res = try_build_post(r, last_step, counter);
            if (res != RetType::ACCEPTED) {
                desired_op[r][last_step] = old_desired;
                add_path(r, last_step);
                accepted = false;
            } else if (!consider_post()) {
                remove_path(r, last_step);
                desired_op[r][last_step] = old_desired;
                add_path(r, last_step);
                accepted = false;
            } else {
                accepted = true;
            }
        } else {
            accepted = repair_multi_agents_post(effective_k);
        }
        post_lns_iterations++;
        plan_stats_.lns_iters_total++;
        if (accepted) {
            post_lns_accepted++;
            plan_stats_.lns_iters_accepted++;
        }
    }

    // Re-emit plan_stats with post-LNS counts for visibility.
    if (plan_stats_enabled()) {
        plan_stats_.tally_action_distribution(agent_horizon, initial_agent_nodes_);
        plan_stats_.tally_stuck_agents(per_agent_accepts_);
        plan_stats_.log_if_enabled();
    }
}

} // namespace straple
