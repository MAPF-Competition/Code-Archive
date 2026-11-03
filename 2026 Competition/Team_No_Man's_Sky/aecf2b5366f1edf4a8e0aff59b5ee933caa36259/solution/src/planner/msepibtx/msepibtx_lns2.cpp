#include <planner/msepibtx/msepibtx_lns2.hpp>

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

[[nodiscard]] MSEPIBTX_LNS2::PickPolicy parse_pick_policy_from_env() {
    const char *raw = std::getenv("LORR_LNS2_PICK");
    if (raw == nullptr || raw[0] == '\0') {
        return MSEPIBTX_LNS2::PickPolicy::UNIFORM;
    }
    const std::string value(raw);
    if (value == "worst" || value == "WORST") {
        return MSEPIBTX_LNS2::PickPolicy::WORST;
    }
    return MSEPIBTX_LNS2::PickPolicy::UNIFORM;
}

[[nodiscard]] uint64_t parse_seed_from_env(uint64_t fallback) {
    const char *raw = std::getenv("LORR_LNS2_SEED");
    if (raw == nullptr || raw[0] == '\0') {
        return fallback;
    }
    try {
        return static_cast<uint64_t>(std::stoull(std::string(raw)));
    } catch (...) {
        return fallback;
    }
}

[[nodiscard]] uint32_t parse_neighborhood_size_from_env() {
    const char *raw = std::getenv("LORR_LNS2_K");
    if (raw == nullptr || raw[0] == '\0') {
        return 1;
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
        return 1;
    }
}

} // namespace

uint32_t MSEPIBTX_LNS2::pick_agent() {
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

    // UNIFORM с per-iteration отбраковкой in_current_iteration. Bounded
    // attempts: до 4*|active| попыток, потом fallback на линейный поиск
    // первого свободного для гарантированной терминации.
    const uint32_t pool_size = static_cast<uint32_t>(active_robot_indices.size());
    const uint32_t max_random_attempts = pool_size * 4;
    for (uint32_t attempt = 0; attempt < max_random_attempts; attempt++) {
        const int64_t idx = rnd.get(0, static_cast<int64_t>(pool_size) - 1);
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

bool MSEPIBTX_LNS2::consider() const {
    return old_score - 1e-6 <= cur_score;
}

MSEPIBTX_LNS2::RetType MSEPIBTX_LNS2::try_build_lns2(uint32_t r, uint32_t step, uint32_t &counter) {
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
    const bool multi_mode = (neighborhood_size > 1);
    for (const uint32_t desired: robot_desires[r]) {
        desired_op[r][step] = desired;
        const uint32_t to_r = get_used(r, step);
        if (to_r == static_cast<uint32_t>(-1)) {
            add_path(r, step);
            // В multi-agent режиме мы НЕ хотим accept на каждом try_build
            // отдельно — consider() будет вызван родителем после repair всех K.
            // В single-agent режиме consider() здесь даёт классический accept.
            if (multi_mode) {
                return RetType::ACCEPTED;
            }
            if (consider()) {
                return RetType::ACCEPTED;
            }
            remove_path(r, step);
            desired_op[r][step] = old_desired;
            return RetType::REJECTED;
        }
        if (to_r == static_cast<uint32_t>(-2)) {
            continue;
        }
        ASSERT(to_r < robots.size(), 470, "MSEPIBTX_LNS2: invalid to_r");

        // В multi-mode CASCADE ОТКЛЮЧЁН: cascade перевязывает агентов вне
        // destroy_entries, чьи изменения мы не откатываем при rollback всего
        // пакета. Это даёт inconsistency после reject. Поэтому в multi-mode
        // try_build_lns2 — flat (только варианты для собственного r). Это
        // уменьшает search space, но atomic destroy K + flat repair K сам по
        // себе расширяет search space недостижимый single-agent.
        if (multi_mode) {
            continue;
        }

        if (curr_visited[to_r] == visited_counter ||
            (visited[to_r] == visited_counter &&
             visited_num[to_r] >= get_config().planner.epibt.revisit)) {
            continue;
        }

        // Cascade-safety на post-solve: пропускаем агентов, чьё активное
        // окно не на step (off-graph и аналогичные out-of-sync случаи).
        if (agent_active_step[to_r] != static_cast<int64_t>(step)) {
            continue;
        }

        remove_path(to_r, step);
        add_path(r, step);

        const RetType res = try_build_lns2(to_r, step, ++counter);
        if (res == RetType::ACCEPTED) {
            return res;
        }
        if (res == RetType::REJECTED) {
            remove_path(r, step);
            add_path(to_r, step);
            desired_op[r][step] = old_desired;
            return res;
        }

        remove_path(r, step);
        add_path(to_r, step);
    }

    desired_op[r][step] = old_desired;
    curr_visited[r] = 0;
    return RetType::FAILED;
}

bool MSEPIBTX_LNS2::repair_agent_single(uint32_t r) {
    const uint32_t last_step = min_plan_steps - 1;

    if (concept_node[r][last_step] == 0) {
        return false;
    }

    if (agent_active_step[r] != static_cast<int64_t>(last_step)) {
        return false;
    }

    old_score = cur_score;

    visited_counter++;
    for (uint32_t i = 0; i < robots.size(); i++) {
        visited[i] = 0;
        curr_visited[i] = 0;
    }

    remove_path(r, last_step);
    uint32_t counter = 0;
    if (try_build_lns2(r, last_step, counter) != RetType::ACCEPTED) {
        add_path(r, last_step);
        return false;
    }
    return true;
}

bool MSEPIBTX_LNS2::repair_multi_agents(uint32_t k) {
    const uint32_t last_step = min_plan_steps - 1;

    // in_current_iteration в конце каждой итерации сбрасывается через
    // reset_in_current_iter, но на всякий случай делаем noop-cleanup
    // здесь — затраты O(N), пренебрежимо.
    destroy_entries.clear();
    destroy_entries.reserve(k);

    // Pick K разных синхронизированных агентов. Bounded attempts чтобы
    // не зависнуть когда мало sync-агентов.
    const uint32_t max_pick_attempts = k * 4 + 8;
    uint32_t attempts = 0;
    while (destroy_entries.size() < k && attempts < max_pick_attempts) {
        attempts++;
        const uint32_t r = pick_agent();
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

    // Cleanup in_current_iteration на ранних выходах ниже — делаем здесь
    // через RAII-подобную лямбду через бессмысленный goto-аналог.
    auto reset_in_current_iter = [&]() {
        for (uint32_t i = 0; i < robots.size(); i++) {
            in_current_iteration[i] = 0;
        }
    };

    if (destroy_entries.size() < k) {
        reset_in_current_iter();
        return false;
    }

    old_score = cur_score;

    // ATOMIC destroy всех K окон.
    for (const auto &entry: destroy_entries) {
        remove_path(entry.robot_id, last_step);
    }

    // Repair sequential: каждый r_i пытается найти альтернативу через
    // try_build_lns2 (который в multi-mode возвращает ACCEPTED при первом
    // успешном перевязывании БЕЗ consider — consider делается родителем
    // после всех K).
    visited_counter++;
    for (uint32_t i = 0; i < robots.size(); i++) {
        visited[i] = 0;
        curr_visited[i] = 0;
    }

    uint32_t failure_at = static_cast<uint32_t>(destroy_entries.size());
    for (uint32_t i = 0; i < destroy_entries.size(); i++) {
        const uint32_t r = destroy_entries[i].robot_id;
        // Сбрасываем visited перед каждым try_build, чтобы все агенты
        // снова были видимы для cascade. visited_counter инкрементируем,
        // чтобы старый visited_num не давал revisit-ограничения.
        visited_counter++;
        for (uint32_t j = 0; j < robots.size(); j++) {
            visited[j] = 0;
            curr_visited[j] = 0;
        }
        // Защищаем уже зафиксированных агентов [0..i-1] от cascade'а:
        // помечаем их curr_visited == visited_counter, тогда try_build_lns2
        // их пропустит (cascade-skip). Это сохраняет инвариант: после
        // try_build_lns2 окна агентов [0..i-1] остаются нетронутыми.
        for (uint32_t j = 0; j < i; j++) {
            curr_visited[destroy_entries[j].robot_id] = visited_counter;
        }
        uint32_t counter = 0;
        const RetType res = try_build_lns2(r, last_step, counter);
        if (res != RetType::ACCEPTED) {
            failure_at = i;
            break;
        }
    }

    auto rollback_to_old = [&](uint32_t restored_count) {
        // restored_count = число агентов, у которых уже стоит НОВОЕ окно.
        // Чтобы избежать pos-conflict при добавлении старых окон (старое
        // j-го может конфликтовать с новым k-го), делаем rollback в две
        // фазы: сначала снимаем ВСЕ новые окна, затем ставим ВСЕ старые.
        for (uint32_t i = 0; i < restored_count; i++) {
            const uint32_t r = destroy_entries[i].robot_id;
            remove_path(r, last_step);
        }
        // Восстанавливаем desired_op в old для всех K (idempotent для
        // [restored_count, K)). Делаем это до add_path, чтобы add_path
        // строил старое окно по старому desired.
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

    // Все K → ACCEPTED. Финальный consider() для accept/reject пакета.
    if (!consider()) {
        rollback_to_old(static_cast<uint32_t>(destroy_entries.size()));
        reset_in_current_iter();
        return false;
    }

    reset_in_current_iter();
    return true;
}

MSEPIBTX_LNS2::MSEPIBTX_LNS2(World &new_robots, TimePoint end_time_arg,
                             const std::vector<uint32_t> &operations,
                             uint32_t min_plan_steps_arg)
    : MSEPIBTX(new_robots, end_time_arg, operations, min_plan_steps_arg) {
    plan_stats_planner_name_ = "MSEPIBTX_LNS2";
    plan_stats_.planner_name = plan_stats_planner_name_;
    pick_policy = parse_pick_policy_from_env();
    neighborhood_size = parse_neighborhood_size_from_env();
}

void MSEPIBTX_LNS2::solve(uint64_t seed) {
    const uint64_t effective_seed = parse_seed_from_env(seed);
    rnd = Randomizer(effective_seed);
    MSEPIBTX::solve();

    if (robots.size() == 0) {
        return;
    }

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

    // C#3: tabu_reset_period = max(5, |active|/5).
    recently_picked.assign(robots.size(), 0);
    in_current_iteration.assign(robots.size(), 0);
    tabu_reset_period =
            std::max<uint32_t>(5, static_cast<uint32_t>(active_robot_indices.size()) / 5);
    iters_since_tabu_reset = 0;

    // Если K больше числа активных агентов — урежем K.
    const uint32_t effective_k =
            std::min<uint32_t>(neighborhood_size,
                               static_cast<uint32_t>(active_robot_indices.size()));

    constexpr uint32_t kMaxLnsIterations = 1000000;

    while (!planner_deadline_reached(end_time) && lns_iterations < kMaxLnsIterations) {
        bool accepted = false;
        if (effective_k <= 1) {
            const uint32_t agent_to_destroy = pick_agent();
            if (agent_to_destroy >= robots.size()) {
                break;
            }
            if (robots[agent_to_destroy].is_disable()) {
                continue;
            }
            accepted = repair_agent_single(agent_to_destroy);
        } else {
            accepted = repair_multi_agents(effective_k);
        }
        lns_iterations++;
        if (accepted) {
            lns_accepted++;
        }
    }
}

} // namespace straple
