#include <planner/msepibtx/msepibtx_lns_allsteps.hpp>

#include <environment/info.hpp>
#include <planner/epibt/operations.hpp>
#include <utils/assert.hpp>
#include <utils/config.hpp>

#include <algorithm>


namespace straple {

void MSEPIBTX_LNS_ALLSTEPS::rewind_to(uint32_t target_step) {
    // Альтернатива anti_tail_phase'у: между tail_phase шагов q и q+1 в
    // оригинальном solve был build_phase(q+1), который через remove_path +
    // add_path для каждого агента необратимо переписал reservation table.
    // Простая инверсия tail_phase не возвращает state в "after build_phase(q)"
    // — build_phase эффекты остаются.
    //
    // Корректный rewind: сбросить window [target_step, target_step+op_len-1]
    // полностью и заново вызвать add_path для всех активных агентов с их
    // current desired_op[r][target_step]. concept_node[r][target_step] уже
    // лежит в массиве (set tail_phase шагов 0..target_step-1).
    if (cursor_step == target_step) {
        return;
    }

    const uint32_t op_len = get_config().planner.epibt.depth;
    const uint32_t reservation_horizon = static_cast<uint32_t>(used_pos[0].size());

    // 1. Сбросить reservation window [target_step, target_step+op_len-1].
    // Не трогаем brons на other step's — они нам безразличны для LNS на target_step
    // (но могут быть важны для replay forward после).
    //
    // Чтобы избежать stale brons на window from current cursor (могут быть на
    // [cursor_step, cursor_step+op_len-1]) и других шагах, лучше сбросить ВСЁ —
    // это O(map_size * reservation_horizon) ≈ 1500 * 23 = 35K операций. Норм.
    for (uint32_t pos = 0; pos < used_pos.size(); pos++) {
        for (uint32_t q = 0; q < reservation_horizon; q++) {
            used_pos[pos][q] = static_cast<uint32_t>(-1);
        }
    }
    for (uint32_t edge_id = 0; edge_id < used_edge.size(); edge_id++) {
        for (uint32_t q = 0; q < reservation_horizon; q++) {
            used_edge[edge_id][q] = static_cast<uint32_t>(-1);
        }
    }
    for (uint32_t r = 0; r < robots.size(); r++) {
        for (uint32_t q = 0; q < reservation_horizon; q++) {
            agent_horizon[r][q] = ActionType::WAIT;
        }
        agent_active_step[r] = -1;
    }

    cur_score = 0;

    // 2. prepare_step(target_step) пересчитывает smart_dist_dp / robot_desires
    // для текущего step (нужно update_score в add_path использовать правильные
    // значения).
    // ВНИМАНИЕ: prepare_step делает visited_counter++ — это OK.
    // Для step == 0 prepare_step ничего не пересчитывает (skip), используются
    // значения из ctor (валидные для step 0).
    prepare_step(target_step);

    // 3. add_path всех активных агентов с current desired_op[r][target_step].
    // ВАЖНО: тут возможны конфликты, если desired_op[r][target_step] для разных
    // агентов резервируют те же позиции. В оригинальном solve build_phase
    // позаботился об этом — не пускал конфликтующие add_path. После полного
    // solve, desired_op[r][step] для каждого step содержит финальную (без
    // конфликтов) конфигурацию. Reset+re-add воспроизводит её.
    //
    // Order имеет значение для cur_score (через update_score), используем
    // существующий `order` (priority-sorted, как в оригинальном build_phase).
    for (const uint32_t r: order) {
        if (is_task_finished_at_step(r, target_step)) {
            continue;
        }
        if (concept_node[r][target_step] == 0) {
            continue;// off-graph
        }
        // desired_op[r][target_step] уже установлен (final value of base solve).
        // Validate primitive_lock на step 0 (на step > 0 не применяется).
        if (target_step == 0 && !primitive_lock_allows(robots[r], desired_op[r][0])) {
            // Меняем на первый из robot_desires (отсортированный по smart_dist).
            if (!robot_desires[r].empty()) {
                desired_op[r][0] = robot_desires[r][0];
            }
        }
        add_path(r, target_step);
    }

    cursor_step = target_step;
}

void MSEPIBTX_LNS_ALLSTEPS::replay_forward_to(uint32_t target_step) {
    // Чтобы продвинуться к target_step >= cursor_step, нужно последовательно
    // вызвать run_tail_phase(cursor_step), run_tail_phase(cursor_step+1), ...,
    // run_tail_phase(target_step-1). Это эквивалент того, что делает базовый
    // solve loop в фазе tail.
    while (cursor_step < target_step) {
        run_tail_phase(cursor_step);
        cursor_step++;
    }
}

uint32_t MSEPIBTX_LNS_ALLSTEPS::pick_random_agent_at_step(uint32_t step) {
    if (active_robot_indices.empty()) {
        return static_cast<uint32_t>(-1);
    }
    const uint32_t pool_size = static_cast<uint32_t>(active_robot_indices.size());
    // Bounded attempts: до 4*N чтобы не зациклиться, если на step мало
    // агентов с активным окном (off-graph / task-done).
    const uint32_t max_attempts = pool_size * 4;
    for (uint32_t attempt = 0; attempt < max_attempts; attempt++) {
        const int64_t idx = rnd.get(0, static_cast<int64_t>(pool_size) - 1);
        const uint32_t candidate = active_robot_indices[static_cast<size_t>(idx)];
        if (agent_active_step[candidate] == static_cast<int64_t>(step)) {
            return candidate;
        }
    }
    // Linear fallback.
    for (const uint32_t r: active_robot_indices) {
        if (agent_active_step[r] == static_cast<int64_t>(step)) {
            return r;
        }
    }
    return static_cast<uint32_t>(-1);
}

bool MSEPIBTX_LNS_ALLSTEPS::consider() const {
    return old_score - 1e-6 <= cur_score;
}

MSEPIBTX_LNS_ALLSTEPS::RetType MSEPIBTX_LNS_ALLSTEPS::try_build_at(
        uint32_t r, uint32_t step, uint32_t &counter, bool multi_mode) {
    if (counter % 4 == 0 && get_now() >= end_time) {
        return RetType::REJECTED;
    }

    if (visited[r] != visited_counter) {
        visited_num[r] = 0;
    }
    visited_num[r]++;
    visited[r] = visited_counter;
    curr_visited[r] = visited_counter;

    const uint32_t old_desired = desired_op[r][step];
    for (const uint32_t desired: robot_desires[r]) {
        desired_op[r][step] = desired;
        const uint32_t to_r = get_used(r, step);
        if (to_r == static_cast<uint32_t>(-1)) {
            add_path(r, step);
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
        ASSERT(to_r < robots.size(), 490, "MSEPIBTX_LNS_ALLSTEPS: invalid to_r");

        // Multi-mode: cascade отключён (его эффекты вне destroy_entries
        // не откатываются при rollback пакета).
        if (multi_mode) {
            continue;
        }

        if (curr_visited[to_r] == visited_counter ||
            (visited[to_r] == visited_counter &&
             visited_num[to_r] >= get_config().planner.epibt.revisit)) {
            continue;
        }

        // Cascade-safety: пропускаем агентов, чьё активное окно не на step.
        if (agent_active_step[to_r] != static_cast<int64_t>(step)) {
            continue;
        }

        remove_path(to_r, step);
        add_path(r, step);

        const RetType res = try_build_at(to_r, step, ++counter, false);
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

bool MSEPIBTX_LNS_ALLSTEPS::repair_single_agent_at(uint32_t r, uint32_t step) {
    if (agent_active_step[r] != static_cast<int64_t>(step)) {
        return false;
    }
    if (concept_node[r][step] == 0) {
        return false;
    }

    old_score = cur_score;

    visited_counter++;
    for (uint32_t i = 0; i < robots.size(); i++) {
        visited[i] = 0;
        curr_visited[i] = 0;
    }

    remove_path(r, step);
    uint32_t counter = 0;
    if (try_build_at(r, step, counter, /*multi_mode=*/false) != RetType::ACCEPTED) {
        add_path(r, step);
        return false;
    }
    return true;
}

bool MSEPIBTX_LNS_ALLSTEPS::repair_multi_agents_at(uint32_t k, uint32_t step) {
    destroy_entries.clear();
    destroy_entries.reserve(k);

    const uint32_t max_pick_attempts = k * 4 + 8;
    uint32_t attempts = 0;
    while (destroy_entries.size() < k && attempts < max_pick_attempts) {
        attempts++;
        const uint32_t r = pick_random_agent_at_step(step);
        if (r >= robots.size()) {
            break;
        }
        if (in_current_iteration[r]) {
            continue;
        }
        if (concept_node[r][step] == 0) {
            in_current_iteration[r] = 1;
            continue;
        }
        if (agent_active_step[r] != static_cast<int64_t>(step)) {
            in_current_iteration[r] = 1;
            continue;
        }
        in_current_iteration[r] = 1;
        destroy_entries.push_back({r, desired_op[r][step]});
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

    old_score = cur_score;

    for (const auto &entry: destroy_entries) {
        remove_path(entry.robot_id, step);
    }

    visited_counter++;
    for (uint32_t i = 0; i < robots.size(); i++) {
        visited[i] = 0;
        curr_visited[i] = 0;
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
        const RetType res = try_build_at(r, step, counter, /*multi_mode=*/true);
        if (res != RetType::ACCEPTED) {
            failure_at = i;
            break;
        }
    }

    auto rollback_to_old = [&](uint32_t restored_count) {
        for (uint32_t i = 0; i < restored_count; i++) {
            const uint32_t r = destroy_entries[i].robot_id;
            remove_path(r, step);
        }
        for (uint32_t i = 0; i < destroy_entries.size(); i++) {
            const uint32_t r = destroy_entries[i].robot_id;
            desired_op[r][step] = destroy_entries[i].old_desired;
        }
        for (uint32_t i = 0; i < destroy_entries.size(); i++) {
            const uint32_t r = destroy_entries[i].robot_id;
            add_path(r, step);
        }
    };

    if (failure_at < destroy_entries.size()) {
        rollback_to_old(failure_at);
        reset_in_current_iter();
        return false;
    }

    if (!consider()) {
        rollback_to_old(static_cast<uint32_t>(destroy_entries.size()));
        reset_in_current_iter();
        return false;
    }

    reset_in_current_iter();
    return true;
}

MSEPIBTX_LNS_ALLSTEPS::MSEPIBTX_LNS_ALLSTEPS(Robots &new_robots, TimePoint end_time_arg,
                                             const std::vector<uint32_t> &operations,
                                             uint32_t min_plan_steps_arg)
    : MSEPIBTX(new_robots, end_time_arg, operations, min_plan_steps_arg) {
}

void MSEPIBTX_LNS_ALLSTEPS::run_post_lns(uint64_t seed) {
    rnd = Randomizer(seed);

    if (robots.size() == 0 || min_plan_steps == 0) {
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

    in_current_iteration.assign(robots.size(), 0);

    const uint32_t last_step = min_plan_steps - 1;
    constexpr uint32_t kMaxIterations = 1000000;

    while (get_now() < end_time && lns_iters < kMaxIterations) {
        // Random step k ∈ [0, min_plan_steps). На каждой iter мы перемещаем
        // cursor к k через rewind или replay forward, затем делаем LNS на k.
        const uint32_t target_k = static_cast<uint32_t>(rnd.get(0, static_cast<int64_t>(min_plan_steps) - 1));

        if (target_k < cursor_step) {
            rewind_to(target_k);
        } else if (target_k > cursor_step) {
            replay_forward_to(target_k);
        }
        if (get_now() >= end_time) {
            break;
        }

        // Random K ∈ {1, 2, 3}.
        const uint32_t k_random = static_cast<uint32_t>(rnd.get(1, 3));
        const uint32_t effective_k = std::min<uint32_t>(
                k_random, static_cast<uint32_t>(active_robot_indices.size()));

        bool accepted = false;
        if (effective_k <= 1) {
            const uint32_t r = pick_random_agent_at_step(cursor_step);
            if (r < robots.size()) {
                accepted = repair_single_agent_at(r, cursor_step);
            }
        } else {
            accepted = repair_multi_agents_at(effective_k, cursor_step);
        }

        lns_iters++;
        if (accepted) {
            lns_accepted++;
        }
    }

    // В конце возвращаем cursor к last_step, чтобы get_action_horizon() и
    // get_desires() работали с финальным state. Replay forward пересчитает
    // все downstream concept_node / desired_op / brons.
    replay_forward_to(last_step);
}

void MSEPIBTX_LNS_ALLSTEPS::solve(uint64_t seed) {
    // Полный base solve без LNS hook'а (MSEPIBTX::on_step_after_build no-op).
    MSEPIBTX::solve();
    cursor_step = min_plan_steps - 1;

    if (get_now() >= end_time) {
        return;
    }

    run_post_lns(seed);
}

} // namespace straple
