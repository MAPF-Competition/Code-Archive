#include <planner/epibtx/epibtx_internal.hpp>

namespace straple {

// Verification-only счётчики follow-rate TrafficFlow (tflow_follow_trace). Static
// (process-wide на ячейку бенча) → накапливаются across ticks независимо от того,
// персистентен ли планер (STEP) или пересоздаётся (SYNC). Не влияют на план/счёт.
static uint64_t g_tflow_trace_calls = 0;
static uint64_t g_tflow_trace_total = 0;
static uint64_t g_tflow_trace_on_guide = 0;
static uint64_t g_tflow_trace_followed = 0;
static double g_tflow_trace_align_sum = 0.0;
// Demo-режим (≤2 агента): последняя залогированная клетка агента r=0 — чтобы
// печатать по одной строке на КАЖДЫЙ его шаг (маршрут vs русло клетка-в-клетку).
// g_tflow_demo_logged — кап на число demo-строк (лог не разрастается).
static uint32_t g_tflow_demo_last_cell = static_cast<uint32_t>(-1);
static uint32_t g_tflow_demo_logged = 0;

void EPIBTX::solve() {
    init_trace_filter();
    update_trace_active(g_epibtx_debug_tick);
    const auto &cfg_epibtx = get_config().planner.epibtx;
    if (!accumulate_run_stats_) {
        op_considered_run_ = 0;
        op_accepted_run_ = 0;
        op_multi_conflict_skip_run_ = 0;
        op_multi_conflict_attempt_run_ = 0;
        op_multi_conflict_resolved_run_ = 0;
        op_multi_conflict_overflow_skip_run_ = 0;
        op_multi_conflict_attempt_limit_skip_run_ = 0;
        LORR_STAT(if (op_accept_histogram_per_op_run_.size() != get_operations().size()) {
            op_accept_histogram_per_op_run_.assign(get_operations().size(), 0);
        } else {
            std::fill(op_accept_histogram_per_op_run_.begin(),
                      op_accept_histogram_per_op_run_.end(), 0);
        });
        max_push_chain_depth_run_ = 0;
        push_chain_depths_sum_run_ = 0;
        push_chain_count_run_ = 0;
        LORR_STAT(push_chain_depth_buckets_run_.fill(0));
        build_total_run_ = 0;
        build_accept_first_try_run_ = 0;
        build_accept_via_chain_run_ = 0;
        build_rejected_run_ = 0;
        build_timeout_run_ = 0;
        phase_solve_loop_us_ = 0;
        visited_num_max_run_ = 0;
        visited_num_total_run_ = 0;
    }
    g_wbuf_round_logs = 0;  // reset W-reasons rate-limit per planning round
    cur_push_chain_depth_ = 0;
    cur_build_max_chain_depth_ = 0;
    build_chain_used_ = false;
    build_timed_out_ = false;
    agents_with_wait_final_ = 0;
    agents_with_movement_final_ = 0;
    agents_skipped_init_final_ = 0;

    visited_counter++;

    if (g_epibtx_debug_trace) {
        uint32_t skipped_count = 0;
        for (uint32_t r = 0; r < robots.size(); r++) {
            if (r < skipped_init_.size() && skipped_init_[r]) skipped_count++;
        }
        {
            std::ostringstream oss;
            oss << "[epibtx t=" << g_epibtx_debug_tick << "] === SOLVE START === n="
                << robots.size() << " skipped_init_count=" << skipped_count;
            LOG(PLAN, DEBUG, oss.str());
        }
        {
            std::ostringstream oss;
            oss << "[epibtx t=" << g_epibtx_debug_tick << "] order (first 20): ";
            for (uint32_t i = 0; i < std::min<size_t>(20, order.size()); i++) {
                oss << order[i] << "(pri=" << robots[order[i]].priority << ",pow=" << robot_power[order[i]] << ") ";
            }
            LOG(PLAN, DEBUG, oss.str());
        }
        // Initial desires after init_seed_desires.
        {
            std::ostringstream oss;
            oss << "[epibtx t=" << g_epibtx_debug_tick << "] initial desires after seed: ";
            for (uint32_t r = 0; r < std::min<size_t>(robots.size(), 50); r++) {
                oss << "r=" << r << " op=" << op_to_string(desires[r]) << "(" << desires[r]
                    << ",sk=" << ((r < skipped_init_.size() && skipped_init_[r]) ? 1 : 0) << ") ";
            }
            LOG(PLAN, DEBUG, oss.str());
        }
    }

    LORR_STAT(Timer solve_loop_timer);

    // Fix A: HIGH_PRI_PREPASS (env: LORR_EPIBTX_HIGH_PRI_PREPASS_TOPK=K, default 0).
    // Перед основным solve loop запустить build() для K агентов с НАИБОЛЬШИМ
    // priority value (= дальше всего от цели, накопили stuck в очереди).
    // Это даёт им шанс самостоятельно ACCEPT side-step op (например CFW из
    // tunnel), пока их не захватил chain push от высокоприоритетных соседей
    // (которые ставят их в `in_curr_chain` и режут все push options).
    {
        const int prepass_topk = static_cast<int>(cfg_epibtx.prepass_topk);
        if (prepass_topk > 0) {
            std::vector<uint32_t> by_pri = order;
            std::stable_sort(by_pri.begin(), by_pri.end(),
                    [&](uint32_t a, uint32_t b) {
                        return robots[a].priority > robots[b].priority;
                    });
            const uint32_t k = std::min<uint32_t>(
                    static_cast<uint32_t>(prepass_topk),
                    static_cast<uint32_t>(by_pri.size()));
            for (uint32_t i = 0; i < k; i++) {
                const uint32_t r = by_pri[i];
                if (planner_deadline_reached(end_time)) break;
                if (r < skipped_init_.size() && skipped_init_[r]) continue;
                if (visited[r] != visited_counter) {
                    build(r);
                }
            }
        }
    }

    // Fix I: Two-phase / N-phase build (env LORR_EPIBTX_TWO_PHASE=1 для legacy,
    // или LORR_EPIBTX_NPHASE=N для прогрессивной depth N=1 даёт TWO_PHASE,
    // N=3 → Phase 0 (no push), Phase 1 (chain depth 1), Phase 2 (depth 2)).
    // После phases — обычный main loop с unlimited depth.
    // Опционально LORR_EPIBTX_TWO_PHASE_REVERSE=1 — Phase 0 обходит order в reverse
    // (tail-of-order = stuck дальние первыми).
    const int n_phases = static_cast<int>(cfg_epibtx.n_phases);
    const bool phase0_reverse = cfg_epibtx.phase0_reverse;
    if (n_phases > 0) {
        for (int phase = 0; phase < n_phases; phase++) {
            if (planner_deadline_reached(end_time)) break;
            g_max_chain_depth = static_cast<uint32_t>(phase);
            const bool rev = (phase == 0) && phase0_reverse;
            if (rev) {
                for (auto it = order.rbegin(); it != order.rend(); ++it) {
                    if (planner_deadline_reached(end_time)) break;
                    const uint32_t r = *it;
                    if (r < skipped_init_.size() && skipped_init_[r]) continue;
                    if (visited[r] != visited_counter) build(r);
                }
            } else {
                for (const uint32_t r: order) {
                    if (planner_deadline_reached(end_time)) break;
                    if (r < skipped_init_.size() && skipped_init_[r]) continue;
                    if (visited[r] != visited_counter) build(r);
                }
            }
            visited_counter++;
        }
        g_max_chain_depth = static_cast<uint32_t>(-1);
    }

    for (const uint32_t r: order) {
        if (planner_deadline_reached(end_time)) {
            break;
        }
        // skipped_init_ agents не имеют path в used_pos/used_edge.
        // build() начинается с remove_path который ассертит на 321
        // ("removing pos not owned by r"). Skip safely — desires
        // остаётся forced F (in-progress lock) или 0 (free fallback).
        if (r < skipped_init_.size() && skipped_init_[r]) {
            continue;
        }
        if (visited[r] != visited_counter) {
            build(r);
        }
    }
    // WAIT_RETRY POST-pass + multi-pass до convergence: для агентов с финальным
    // desires=0 (WAIT) запустить build() ещё раз с fresh visited_counter (обходит
    // lockup curr_visited из main loop). Tail-of-order: дальние от цели чаще
    // stuck'и. Конфиг и env-override — get_config().planner.epibtx.wait_retry_*
    // (config.hpp, readme/planners/epibtx/stuck_resolution.md).
    {
        const int wait_retry_cap = static_cast<int>(cfg_epibtx.wait_retry_cap);
        const int wait_retry_passes = static_cast<int>(cfg_epibtx.wait_retry_passes);
        const int wait_retry_push_mode = static_cast<int>(cfg_epibtx.wait_retry_push_mode);
        const bool wait_retry_stuck_sort = cfg_epibtx.wait_retry_stuck_sort;
        if (wait_retry_cap > 0) {
            const bool saved_force_top = g_force_top_inheritance;
            // Mode 1: eager — все passes с push.
            // Mode 2: escalation — начинаем без push, включаем после stagnation.
            // Mode 0 / др: без push override.
            bool push_active = (wait_retry_push_mode == 1);
            const bool escalate = (wait_retry_push_mode == 2);

            // Один раз: precompute retry order. По дефолту = order.rbegin..end.
            // С STUCK_SORT — сортировка по consec_wait desc.
            std::vector<uint32_t> retry_order(order.rbegin(), order.rend());
            if (wait_retry_stuck_sort) {
                const auto &stuck = epibtx_deadlock_state().consec_wait_per_agent;
                if (stuck.size() == robots.size()) {
                    std::stable_sort(retry_order.begin(), retry_order.end(),
                            [&stuck](uint32_t a, uint32_t b) {
                                return stuck[a] > stuck[b];
                            });
                }
            }

            for (int pass = 0; pass < wait_retry_passes; pass++) {
                if (planner_deadline_reached(end_time)) break;
                visited_counter++;
                g_force_top_inheritance = push_active;
                int retried = 0;
                const double score_before = cur_score;
                bool any_accept = false;
                for (const uint32_t r : retry_order) {
                    if (planner_deadline_reached(end_time)) break;
                    if (r < skipped_init_.size() && skipped_init_[r]) continue;
                    if (desires[r] != 0) continue;
                    if (robot_desires[r].empty()) continue;
                    if (retried++ >= wait_retry_cap) break;
                    build(r);
                    if (desires[r] != 0) any_accept = true;
                }
                const bool score_improved = (cur_score > score_before + 1e-9);
                if (!any_accept) break;
                if (!score_improved) {
                    // Escalation: если push не активен ещё — включаем и продолжаем.
                    if (escalate && !push_active) {
                        push_active = true;
                        continue;
                    }
                    break;
                }
            }
            g_force_top_inheritance = saved_force_top;
        }
    }

    LORR_STAT(phase_solve_loop_us_ += solve_loop_timer.get_ns() / 1000);

    for (uint32_t r = 0; r < robots.size(); r++) {
        if (r < skipped_init_.size() && skipped_init_[r]) {
            agents_skipped_init_final_++;
        }
        if (desires[r] == 0) {
            agents_with_wait_final_++;
        } else {
            agents_with_movement_final_++;
        }
        const uint64_t vn = visited_num[r];
        visited_num_total_run_ += vn;
        if (vn > visited_num_max_run_) {
            visited_num_max_run_ = vn;
        }
    }

    log_opsel_stats_if_enabled(op_considered_run_, op_accepted_run_, op_multi_conflict_skip_run_);

    {
        DiagDumpInput diag_input{};
        diag_input.tick = g_epibtx_debug_tick;
        diag_input.op_accept_histogram = &op_accept_histogram_per_op_run_;
        diag_input.max_push_chain_depth = max_push_chain_depth_run_;
        diag_input.push_chain_depths_sum = push_chain_depths_sum_run_;
        diag_input.push_chain_count = push_chain_count_run_;
        diag_input.push_chain_depth_buckets = &push_chain_depth_buckets_run_;
        diag_input.build_total = build_total_run_;
        diag_input.build_accept_first_try = build_accept_first_try_run_;
        diag_input.build_accept_via_chain = build_accept_via_chain_run_;
        diag_input.build_rejected = build_rejected_run_;
        diag_input.build_timeout = build_timeout_run_;
        diag_input.phase_init_smart_dist_us = phase_init_smart_dist_us_;
        diag_input.phase_init_robot_desires_us = phase_init_robot_desires_us_;
        diag_input.phase_init_seed_desires_us = phase_init_seed_desires_us_;
        diag_input.phase_solve_loop_us = phase_solve_loop_us_;
        diag_input.phase_cleanup_us = phase_cleanup_us_;
        diag_input.agents_with_wait_final = agents_with_wait_final_;
        diag_input.agents_with_movement_final = agents_with_movement_final_;
        diag_input.agents_skipped_init_final = agents_skipped_init_final_;
        diag_input.visited_num_max = visited_num_max_run_;
        diag_input.visited_num_total = visited_num_total_run_;
        log_diag_stats_if_enabled(diag_input);
    }

    if (g_epibtx_debug_trace) {
        std::ostringstream oss;
        oss << "[epibtx t=" << g_epibtx_debug_tick << "] === SOLVE END === final desires: ";
        for (uint32_t r = 0; r < std::min<size_t>(robots.size(), 50); r++) {
            oss << "r=" << r << " op=" << op_to_string(desires[r]) << " ";
        }
        LOG(PLAN, DEBUG, oss.str());
    }

    // Idea 8 (TD): deadlock detection + force-rotate. Override через отдельный
    // канал — НЕ desires (inheritance в EPIBTX_MICRO ломается если меняем
    // desires в обход reservation table).
    {
        forced_first_action_override_.assign(robots.size(), -1);
        std::vector<ActionType> first_actions(robots.size(), ActionType::WAIT);
        for (uint32_t r = 0; r < robots.size(); r++) {
            const auto &op = get_operations()[desires[r]];
            if (!op.empty()) {
                first_actions[r] = op[0];
            }
        }
        // FORCE_ROTATE_PER_AGENT_THR: снизить порог consec_wait для впрыска
        // symmetry-break ROTATE (lib-дефолт 100 = агент ждёт 100 тиков). tight_only
        // → только на MAZE/ROOM/TUNNEL (corridor-deadlock); rand/simple = дефолт 100.
        // cfg=0 → 100 → байт-в-байт флагман.
        const auto &cfg_force_rotate = get_config().planner.epibtx;
        const bool force_rotate_tight =
                get_map_type() == MapType::MAZE || get_map_type() == MapType::ROOM ||
                get_test_type() == TestType::TUNNEL;
        const int64_t force_rotate_thr =
                (cfg_force_rotate.force_rotate_per_agent_thr > 0u &&
                 (!cfg_force_rotate.force_rotate_tight_only || force_rotate_tight))
                        ? static_cast<int64_t>(cfg_force_rotate.force_rotate_per_agent_thr)
                        : 100;
        const auto decision = compute_deadlock_force_rotate(
                robots, first_actions, epibtx_deadlock_state(), 5, force_rotate_thr);
        if (decision.forced_agent != static_cast<uint32_t>(-1)) {
            forced_first_action_override_[decision.forced_agent] =
                    static_cast<int8_t>(decision.chosen_action);
        }
    }

    // ── Oscillation counter (bee-detection, идея юзера) ──────────────────────
    // Агент ДВИГАЛСЯ (planned op != WAIT), но HM до цели не упала → инкремент
    // consec_noprogress_per_agent. Питает OSC_BOOST в recompute_order_and_power
    // (↑power пчелы → выигрывает push-конфликт и вырывается из кружения). У
    // движущихся пчёл consec_wait=0, поэтому нужен отдельный счётчик. Обновляется
    // раз на solve() (как consec_wait). osc_boost_thr=0 (default) → блок пропущен
    // → байт-в-байт flagship.
    if (cfg_epibtx.osc_boost_thr > 0u) {
        auto &osc = epibtx_deadlock_state().consec_noprogress_per_agent;
        if (osc.size() != robots.size()) {
            osc.assign(robots.size(), 0);
        }
        const auto &operations = get_operations();
        for (uint32_t r = 0; r < robots.size(); r++) {
            if (robots[r].is_disable()) {
                continue;
            }
            const uint32_t target = robots[r].target;
            if (target == 0 || robots[r].pos.get_pos() == target) {
                osc[r] = 0;  // нет задачи / на цели — не пчела
                continue;
            }
            const uint32_t desired = desires[r];
            if (desired == 0 || desired >= operations.size()) {
                osc[r] = 0;  // WAIT — стояние (ловит consec_wait), не кружение
                continue;
            }
            const auto &nodes_path = oneshot_nodes_path(robots[r].node, desired);
            if (nodes_path.empty()) {
                continue;
            }
            const uint32_t dist_start = get_hm().get(robots[r].node, target);
            const uint32_t dist_end = get_hm().get(nodes_path.back(), target);
            if (dist_start == HeuristicMatrix::kInvalidDist
                || dist_end == HeuristicMatrix::kInvalidDist) {
                continue;
            }
            if (dist_end >= dist_start) {
                osc[r]++;    // ход не приблизил к цели → холостое движение
            } else {
                osc[r] = 0;  // реальный прогресс → сброс
            }
        }
    }

    // ── Cross-tick congestion-EMA commit (idea 17.3, порт EPIBT15) ──────────
    // Ровно ОДИН commit на реальный тик: stamp-gate по g_epibtx_debug_tick
    // (штампуется per-tick caller'ами — все *_persistent_round и raw get_impl).
    // При double-pass dispatch первый solve() этого тика коммитит, второй видит
    // тот же stamp и пропускает → нет double-count, robots+desires consistent
    // (один тик). При congestion_lambda <= 0 (default) блок пропускается целиком
    // → байт-в-байт flagship (ни decay, ни накопления).
    if (cfg_epibtx.congestion_lambda > 0.0 &&
        g_epibtx_debug_tick != g_epibtx_congestion_last_commit_tick) {
        ensure_epibtx_congestion_sized();
        decay_epibtx_congestion(cfg_epibtx.congestion_decay);
        const auto &operations = get_operations();
        const auto &graph = get_graph();
        for (uint32_t r = 0; r < robots.size(); r++) {
            if (robots[r].is_disable()) {
                continue;
            }
            const uint32_t desired = desires[r];
            // 0 == WWW (WAIT) — не вносит congestion; >= ops.size() — невалид.
            if (desired == 0 || desired >= operations.size()) {
                continue;
            }
            const auto &nodes_path = oneshot_nodes_path(robots[r].node, desired);
            for (const uint32_t node: nodes_path) {
                const uint32_t cell = graph.get_pos(node).get_pos();
                if (cell < g_epibtx_congestion.size()) {
                    g_epibtx_congestion[cell] += 1.0f;
                }
            }
        }
        g_epibtx_congestion_last_commit_tick = g_epibtx_debug_tick;
    }

    // ── Movement-heatmap (stuck/badness) commit (см. environment/movement_heatmap.hpp) ──
    // Online-слой для smart_dist: копит клетки, где агенты БУКСУЮТ (а не где
    // едут, в отличие от congestion). За каждого активного агента НЕ на цели:
    // WWW (desired == 0) → wait-вклад; непродуктивный ход (HM не уменьшилась) →
    // noprogress-вклад. begin_commit делает decay + stamp-gate (один commit на
    // реальный тик). При stuck_lambda <= 0 (default) блок пропускается → flagship
    // байт-в-байт. NB: stamp-gate опирается на g_epibtx_debug_tick — в STEP он не
    // продвигается в async-воркере, поэтому ЭТОТ planner-side путь наполняет поле
    // только в SYNC (известное ограничение, см. movement_heatmap.hpp). Для STEP
    // используется execution-side сбор на main-потоке (stuck_collect_mode==1,
    // Executor::next_command, collect_movement_heatmap_from_execution) — он и
    // default. Здесь работаем ТОЛЬКО при stuck_collect_mode==0, иначе два
    // писателя поля гонялись бы и двойной decay/учёт ломал бы сигнал.
    if (cfg_epibtx.stuck_lambda > 0.0
        && cfg_epibtx.stuck_collect_mode == 0u
        && get_movement_heatmap().begin_commit(
                   g_epibtx_debug_tick, get_map().get_size(),
                   cfg_epibtx.stuck_decay, cfg_epibtx.stuck_decay_mode)) {
        MovementHeatmap &heatmap = get_movement_heatmap();
        const auto &operations = get_operations();
        const float wait_weight = static_cast<float>(cfg_epibtx.stuck_wait_weight);
        const float noprogress_weight = static_cast<float>(cfg_epibtx.stuck_noprogress_weight);
        for (uint32_t r = 0; r < robots.size(); r++) {
            if (robots[r].is_disable()) {
                continue;
            }
            const uint32_t cur_cell = robots[r].pos.get_pos();
            const uint32_t target = robots[r].target;
            if (target == 0 || cur_cell == target) {
                continue;  // нет задачи или уже на цели — не «буксует»
            }
            const uint32_t desired = desires[r];
            if (desired == 0) {
                if (wait_weight > 0.0f) {
                    heatmap.add(cur_cell, wait_weight);  // WWW не на цели → застревание
                }
                continue;
            }
            if (noprogress_weight > 0.0f && desired < operations.size()) {
                const auto &nodes_path = oneshot_nodes_path(robots[r].node, desired);
                if (!nodes_path.empty()) {
                    const uint32_t dist_start = get_hm().get(robots[r].node, target);
                    const uint32_t dist_end = get_hm().get(nodes_path.back(), target);
                    if (dist_end >= dist_start) {
                        heatmap.add(cur_cell, noprogress_weight);  // ход не приблизил к цели
                    }
                }
            }
        }
        // mode 0: commit и apply (get_smart_dist) на одной нити (worker в STEP /
        // main в SYNC) → публикуем здесь же, чтобы apply следующего solve читал
        // published_. launch() для mode 0 НЕ публикует (см. async_step_planner).
        heatmap.publish();
    }

    // ── TrafficFlow follow-rate трейс (verification-only, default-off) ───────
    // Меряет, реально ли ВЫБРАННЫЙ ход агента (desires[r]) идёт по TrafficFlow
    // guide-пути. traced — активный агент на задаче с валидным (не stale) guide;
    // on_guide — его текущая клетка лежит на руслe (в окне lookahead); followed —
    // выбранный ход шагает вперёд по руслу (alignment_score>0). Снимок
    // tflow_follow_snap_ берётся при tflow_follow=1 ДАЖЕ с reward=0 → сравнение
    // reward_lambda=0 (control) vs >0 (treatment) показывает, тянет ли reward
    // агентов на русло. Блок НЕ трогает desires/счёт; при tflow_follow_trace=false
    // пропущен целиком (флагман байт-в-байт).
    if (get_config().planner.epibt.tflow_follow_trace && tflow_follow_snap_) {
        const auto &cfg_epibt = get_config().planner.epibt;
        const TflowSnapshot &snap = *tflow_follow_snap_;
        const auto &operations = get_operations();
        const auto &graph = get_graph();
        const uint32_t lookahead =
                cfg_epibt.tflow_follow_lookahead != 0u
                        ? cfg_epibt.tflow_follow_lookahead
                        : (cfg_epibt.tflow_prefix == 0u ? 50u : cfg_epibt.tflow_prefix);
        if (robots.size() <= 2u) {
            // DEMO (1-2 агента): по строке на КАЖДЫЙ шаг агента (cur сменился) →
            // весь маршрут vs упреждающий сегмент русла. STEP-воркер спинит solve()
            // тысячи раз/тик, поэтому при неизменной клетке выходим ДО scan'ов
            // (дёшево); без aggregate-счётчиков/сводки (иначе stderr-стон). Кап
            // g_tflow_demo_logged держит лог компактным.
            for (uint32_t r = 0; r < robots.size(); r++) {
                if (robots[r].is_disable()) {
                    continue;
                }
                const uint32_t cur_cell = graph.get_pos(robots[r].node).get_pos();
                if (cur_cell == g_tflow_demo_last_cell
                    || g_tflow_demo_logged >= 400u) {
                    continue;
                }
                const uint32_t target = robots[r].target;
                if (target == 0u || r >= snap.last_targets.size()
                    || snap.last_targets[r] != target
                    || r >= snap.paths.size() || snap.paths[r].empty()) {
                    continue;
                }
                const uint32_t desired = desires[r];
                if (desired >= operations.size()) {
                    continue;
                }
                g_tflow_demo_last_cell = cur_cell;
                g_tflow_demo_logged++;
                const auto &guide = snap.paths[r];
                int32_t s_idx = -1;
                for (uint32_t i = 0; i < guide.size() && i < lookahead; i++) {
                    if (guide[i] == cur_cell) {
                        s_idx = static_cast<int32_t>(i);
                        break;
                    }
                }
                const auto &chosen_poses =
                        oneshot_poses_path(robots[r].node, desired);
                const int32_t align =
                        snap.alignment_score(r, cur_cell, chosen_poses, lookahead);
                const uint32_t chosen_next =
                        chosen_poses.empty() ? cur_cell : chosen_poses[0];
                uint32_t guide_ahead[3] = {0u, 0u, 0u};
                for (uint32_t k = 0; k < 3u; k++) {
                    const uint32_t gi = static_cast<uint32_t>(s_idx) + 1u + k;
                    if (s_idx >= 0 && gi < guide.size()) {
                        guide_ahead[k] = guide[gi];
                    }
                }
                LOG(PLAN, INFO, "[tflow-demo] tick=", g_epibtx_debug_tick,
                    " r=", r, " target=", target, " cur=", cur_cell,
                    " on_guide=", (s_idx >= 0 ? 1 : 0),
                    " guide_ahead=[", guide_ahead[0], ",", guide_ahead[1], ",",
                    guide_ahead[2], "]", " chosen_next=", chosen_next,
                    " align=", align);
            }
        } else {
            // AGGREGATE (multi-agent): follow-rate сводка каждые 100 solve-вызовов.
            for (uint32_t r = 0; r < robots.size(); r++) {
                if (robots[r].is_disable()) {
                    continue;
                }
                const uint32_t target = robots[r].target;
                if (target == 0u || r >= snap.last_targets.size()
                    || snap.last_targets[r] != target
                    || r >= snap.paths.size() || snap.paths[r].empty()) {
                    continue;
                }
                const uint32_t desired = desires[r];
                if (desired >= operations.size()) {
                    continue;
                }
                const uint32_t cur_cell = graph.get_pos(robots[r].node).get_pos();
                const auto &guide = snap.paths[r];
                int32_t s_idx = -1;
                for (uint32_t i = 0; i < guide.size() && i < lookahead; i++) {
                    if (guide[i] == cur_cell) {
                        s_idx = static_cast<int32_t>(i);
                        break;
                    }
                }
                const auto &chosen_poses =
                        oneshot_poses_path(robots[r].node, desired);
                const int32_t align =
                        snap.alignment_score(r, cur_cell, chosen_poses, lookahead);
                g_tflow_trace_total++;
                if (s_idx >= 0) {
                    g_tflow_trace_on_guide++;
                }
                if (align > 0) {
                    g_tflow_trace_followed++;
                }
                g_tflow_trace_align_sum += static_cast<double>(align);
            }
            g_tflow_trace_calls++;
            if ((g_tflow_trace_calls % 100u) == 0u && g_tflow_trace_total > 0u) {
                const double on_guide_rate = 100.0
                        * static_cast<double>(g_tflow_trace_on_guide)
                        / static_cast<double>(g_tflow_trace_total);
                const double follow_rate = 100.0
                        * static_cast<double>(g_tflow_trace_followed)
                        / static_cast<double>(g_tflow_trace_total);
                const double avg_align = g_tflow_trace_align_sum
                        / static_cast<double>(g_tflow_trace_total);
                LOG(PLAN, INFO, "[tflow-trace-summary] calls=", g_tflow_trace_calls,
                    " reward_lambda=", cfg_epibt.tflow_reward_lambda,
                    " traced=", g_tflow_trace_total,
                    " on_guide%=", on_guide_rate, " follow%=", follow_rate,
                    " avg_align=", avg_align);
            }
        }
    }

    // Snapshot robots[r].node для будущего cleanup_used_via_prev_paths.
    // Сохраняем именно здесь (а не в clear()) потому что caller обновляет
    // robots[*] перед вызовом clear() на new tick.
    prev_node_for_cleanup_.resize(robots.size());
    for (uint32_t r = 0; r < robots.size(); r++) {
        prev_node_for_cleanup_[r] = robots[r].node;
    }
}

void EPIBTX::solve_multipass() {
    reset_recursion_total();

    const auto &cfg_epibtx = get_config().planner.epibtx;
    const bool op_inherit = cfg_epibtx.op_inherit;

    accumulate_run_stats_ = false;
    reset_candidate_cache();
    EPIBTX::solve();  // pass 1
    accumulate_run_stats_ = true;

    if (op_inherit) {
        recompute_objective_unbiased();
    }
    uint32_t max_passes = cfg_epibtx.solve_passes;
    if (cfg_epibtx.single_pass) {
        max_passes = 1;
    } else if (op_inherit && max_passes < 2) {
        max_passes = 2;
    }
    double prev_score = EPIBTX::get_score();
    for (uint32_t pass = 1; pass < max_passes; pass++) {
        reset_candidate_cache();
        EPIBTX::solve();
        const double cur_score = EPIBTX::get_score();
        if (cur_score <= prev_score + 1e-9) {
            break;
        }
        prev_score = cur_score;
    }
    accumulate_run_stats_ = false;
}


} // namespace straple
