#include <executor/async_step_planner.hpp>

#include <executor/epibtx_series.hpp>
#include <environment/dynamic_graph_guidance.hpp>
#include <environment/dynamic_heuristic_matrix.hpp>
#include <environment/heuristic_matrix.hpp>
#include <environment/info.hpp>
#include <environment/map.hpp>
#include <environment/movement_heatmap.hpp>
#include <environment/partition_dynamic_heuristic_matrix.hpp>
#include <planner/epibtx/epibtx.hpp>
#include <planner/epibtx_lns/epibtx_lns.hpp>
#include <planner/pepibtx/pepibtx_lns2.hpp>
#include <planner/planner_dispatch.hpp>
#include <planner/epibtx_snapshot/epibtx_snapshot.hpp>
#include <planner/epibt/operations.hpp>
#include <planner/traffic_flow/epibtx_tflow_service.hpp>
#include <planner/traffic_flow/guide_path_log.hpp>
#include <planner/traffic_flow/traffic_flow.hpp>
#include <utils/assert.hpp>
#include <utils/config.hpp>
#include <utils/log.hpp>
#ifdef LORR_STATS
#include <utils/plan_op_log.hpp>
#endif
#include <utils/time.hpp>
#include <utils/tools.hpp>

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <string>
#include <utility>
#include <vector>


namespace straple {

namespace {

// Anticipatory congestion penalty (Фаза 1): per-cell штраф из guide-русла
// TrafficFlow для DHM. traffic_at(cell) = #guide-путей через клетку → norm
// (MAXNORM, как реактивный DHM) → round(λ·norm·scale). С radius>0 штраф
// размазывается geodesic-релаксацией (ring-by-ring по свободным клеткам вокруг
// русла: стена не пропускает, per-step затухание, аккумуляция через max — чтобы
// не множить один и тот же будущий трафик повторно). Вызывается на worker-потоке
// ПОСЛЕ TrafficFlow::compute() (traffic_ свеж). O(map_size) + O(radius·map_size).
[[nodiscard]] std::vector<uint32_t> build_anticipatory_penalty(
        double anticipatory_lambda, double anticipatory_scale, uint32_t anticipatory_radius,
        uint32_t anticipatory_source) {
    const Map &map = get_map();
    const uint32_t map_size = map.get_size();
    std::vector<uint32_t> penalty(map_size, 0u);
    if (map_size <= 1u) {
        return penalty;
    }

    // Per-cell raw congestion (double) из выбранного источника. 0 TRAFFIC —
    // best-response guide-русло инлайн-инстанса get_traffic_flow(); 1/2/3 —
    // AgentField(presence)/BadField(bad) из снимка фонового presence-сервиса
    // (get_epibtx_tflow). Дальше единая нормировка MAXNORM + λ·scale + разлёт.
    std::vector<double> raw(map_size, 0.0);
    double max_raw = 0.0;
    if (anticipatory_source == 0u) {
        const TrafficFlow &traffic_flow = get_traffic_flow();
        for (uint32_t cell = 1u; cell < map_size; cell++) {
            const double value = static_cast<double>(traffic_flow.traffic_at(cell));
            raw[cell] = value;
            if (value > max_raw) {
                max_raw = value;
            }
        }
    } else {
        const auto snapshot = get_epibtx_tflow().active();
        if (snapshot == nullptr) {
            return penalty;  // presence-сервис ещё не опубликовал снимок
        }
        // presence и bad нормируются РАЗДЕЛЬНО (каждое по своему max), затем сумма —
        // иначе поле с бо́льшим абсолютом задавит второе.
        const bool use_presence = (anticipatory_source == 1u || anticipatory_source == 3u);
        const bool use_bad = (anticipatory_source == 2u || anticipatory_source == 3u);
        double max_presence = 0.0;
        double max_bad = 0.0;
        for (uint32_t cell = 1u; cell < map_size; cell++) {
            if (use_presence) {
                const double value = static_cast<double>(snapshot->presence_at(cell));
                if (value > max_presence) {
                    max_presence = value;
                }
            }
            if (use_bad) {
                const double value = static_cast<double>(snapshot->bad_at(cell));
                if (value > max_bad) {
                    max_bad = value;
                }
            }
        }
        const double inv_presence = (max_presence > 1e-6) ? (1.0 / max_presence) : 0.0;
        const double inv_bad = (max_bad > 1e-6) ? (1.0 / max_bad) : 0.0;
        for (uint32_t cell = 1u; cell < map_size; cell++) {
            double value = 0.0;
            if (use_presence) {
                value += static_cast<double>(snapshot->presence_at(cell)) * inv_presence;
            }
            if (use_bad) {
                value += static_cast<double>(snapshot->bad_at(cell)) * inv_bad;
            }
            raw[cell] = value;
            if (value > max_raw) {
                max_raw = value;
            }
        }
    }
    if (max_raw <= 1e-9) {
        return penalty;  // источник пуст (cold / disabled) → нулевой anticipatory-сигнал
    }

    const double inv_max = 1.0 / max_raw;
    for (uint32_t cell = 1u; cell < map_size; cell++) {
        if (raw[cell] <= 0.0) {
            continue;
        }
        const double norm = raw[cell] * inv_max;
        penalty[cell] = static_cast<uint32_t>(
                anticipatory_lambda * norm * anticipatory_scale + 0.5);
    }

    if (anticipatory_radius == 0u) {
        return penalty;
    }

    const int32_t rows = static_cast<int32_t>(map.get_rows());
    const int32_t cols = static_cast<int32_t>(map.get_cols());
    if (cols <= 0 || rows <= 0) {
        return penalty;
    }
    constexpr int32_t kNeighborRow[4] = {0, 1, 0, -1};
    constexpr int32_t kNeighborCol[4] = {1, 0, -1, 0};
    // Линейное по глубине затухание, выраженное как per-step множитель: после
    // radius шагов вклад источника ≈ falloff^radius. Параметр-free (выводится из
    // radius): больше radius → мягче падение на шаг.
    const double per_step_falloff = static_cast<double>(anticipatory_radius)
                                    / static_cast<double>(anticipatory_radius + 1u);
    std::vector<uint32_t> spread = penalty;
    std::vector<uint32_t> next(map_size, 0u);
    for (uint32_t step = 0; step < anticipatory_radius; step++) {
        for (uint32_t cell = 1u; cell < map_size; cell++) {
            uint32_t value = spread[cell];
            if (map.is_free(cell)) {
                const int32_t row =
                        static_cast<int32_t>((cell - 1u) / static_cast<uint32_t>(cols));
                const int32_t col =
                        static_cast<int32_t>((cell - 1u) % static_cast<uint32_t>(cols));
                uint32_t best_neighbor = 0u;
                for (uint32_t dir = 0; dir < 4u; dir++) {
                    const int32_t n_row = row + kNeighborRow[dir];
                    const int32_t n_col = col + kNeighborCol[dir];
                    if (n_row < 0 || n_row >= rows || n_col < 0 || n_col >= cols) {
                        continue;
                    }
                    const uint32_t n_cell =
                            static_cast<uint32_t>(n_row) * static_cast<uint32_t>(cols)
                            + static_cast<uint32_t>(n_col) + 1u;
                    if (map.is_free(n_cell) && spread[n_cell] > best_neighbor) {
                        best_neighbor = spread[n_cell];
                    }
                }
                const uint32_t decayed = static_cast<uint32_t>(
                        static_cast<double>(best_neighbor) * per_step_falloff + 0.5);
                if (decayed > value) {
                    value = decayed;
                }
            }
            next[cell] = value;
        }
        std::swap(spread, next);
    }
    return spread;
}

// Static congestion-HM (two-pass), DUMP-сторона: периодически (раз в dump_every
// boundary) перезаписывает файл LORR_HM_CONGESTION_DUMP накопленным movement_heatmap-
// профилем (published_ snapshot). Последняя перезапись к концу прогона = финальный
// профиль для bake в GG на прогоне 2. Зовётся из launch() (main, worker idle,
// published_ свеж). No-op если env не задан.
void maybe_dump_congestion_profile(int tick, uint32_t dump_every) {
    // env value = tag-basename (БЕЗ слэшей — иначе benchmark.py ломает имя лог-файла);
    // реальный путь строим в коде в серверном /tmp (вне репо → переживает push/clean).
    const char *tag = std::getenv("LORR_HM_CONGESTION_DUMP");
    if (tag == nullptr || *tag == '\0') {
        return;
    }
    static uint64_t dump_boundary_counter = 0;
    const uint32_t every = std::max<uint32_t>(1u, dump_every);
    const bool do_dump = (dump_boundary_counter % every) == 0u;
    dump_boundary_counter++;
    if (!do_dump) {
        return;
    }
    const Map &map = get_map();
    const uint32_t map_size = map.get_size();
    const MovementHeatmap &heatmap = get_movement_heatmap();
    const std::string path = std::string("/tmp/hmprof_") + tag + ".hmprof";
    std::ofstream out(path);
    if (!out) {
        return;
    }
    out << "HM_CONGESTION_PROFILE 1\n";
    out << map.get_rows() << ' ' << map.get_cols() << ' ' << map_size << '\n';
    out << "TICK " << tick << '\n';
    out << "MAX " << heatmap.read_max() << '\n';
    for (uint32_t cell = 1u; cell < map_size; cell++) {
        out << heatmap.get(cell) << '\n';
    }
}

} // namespace

AsyncStepPlanner::AsyncStepPlanner() {
    worker_ = std::thread([this]() { worker_loop(); });
}

AsyncStepPlanner::~AsyncStepPlanner() {
    {
        std::lock_guard<std::mutex> lk(mu_);
        stop_ = true;
    }
    // Возможный in-flight solve (последний job без harvest'а на конце прогона)
    // держит поток до safety-cap — force-arm дедлайна выводит его немедленно.
    planner_solve_deadline().arm(get_now());
    cv_worker_.notify_all();
    cv_main_.notify_all();
    if (worker_.joinable()) {
        worker_.join();
    }
    planner_solve_deadline().disarm();
}

void AsyncStepPlanner::launch(World robots_snapshot, TimePoint solve_deadline,
                             TimePoint aux_deadline, int tick, int min_plan_steps) {
    {
        std::unique_lock<std::mutex> lk(mu_);
        // Если worker занят (miss прошлого harvest'а / escaped job) — force-arm
        // planner-дедлайна: просроченный solve выйдет на ближайшей проверке.
        // Любой DONE-result, который ещё не забран main thread'ом, отбрасываем —
        // мы перезаписываем картину на свежий snapshot.
        if (state_ == State::RUNNING) {
            planner_solve_deadline().arm(get_now());
        }
        cv_main_.wait(lk, [this]() {
            return stop_ || state_ != State::RUNNING;
        });
        if (stop_) {
            return;
        }
        // Свежий job не должен видеть просроченный дедлайн прошлого harvest'а/force-arm:
        // worker idle (под локом), expired() никто не читает → disarm безопасен.
        planner_solve_deadline().disarm();
        // Worker idle здесь (state != RUNNING под локом) → безопасно опубликовать
        // MovementHeatmap snapshot: worker прочитает замороженный published_ за
        // время solve, пока main-поток (execution-side collector) копит в
        // badness_ (race-free). Только collect_mode==1: при ==0 badness_ пишет
        // САМ worker в solve()-commit и публикует там же (одна нить), а publish
        // отсюда (main) гонялся бы с worker'ом.
        {
            const auto &epibtx_cfg = get_config().planner.epibtx;
            const bool stuck_publish =
                    epibtx_cfg.stuck_lambda > 0.0 && epibtx_cfg.stuck_collect_mode == 1u;
            const bool dijkstra_publish = epibtx_cfg.dijkstra_lambda > 0.0;
            // Heat-priority читает published_ в recompute_order_and_power на worker'е.
            const bool heat_priority_publish = epibtx_cfg.heat_priority_lambda > 0.0;
            // scheduler-DHM тоже читает published_; в STEP публикация heatmap'а идёт
            // здесь (worker idle) → включаем её и когда активен только scheduler-DHM.
            const auto &sch_cfg = get_config().scheduler;
            const bool sched_dhm_publish =
                    sch_cfg.type == SchedulerType::TOPK_HUNGARIAN_GREEDY
                    && sch_cfg.topk_hungarian_greedy.dhm_lambda > 0.0
                    && get_map_type() != MapType::IRON_HARVEST
                    && (!sch_cfg.topk_hungarian_greedy.dhm_random_only
                        || get_map_type() == MapType::RANDOM);
            // GoalRows-DHM: worker читает published-снапшот в build_pending_goal_rows
            // (penalty строк) — публикуем той же worker-idle дисциплиной.
            const bool goal_rows_dhm_publish =
                    get_config().heuristic_matrix.goal_rows_dhm_lambda > 0.0
                    && get_hm().kind() == HeuristicMatrix::Kind::GoalRows;
            if (stuck_publish || dijkstra_publish || sched_dhm_publish
                || heat_priority_publish || goal_rows_dhm_publish) {
                get_movement_heatmap().publish();
                maybe_dump_congestion_profile(tick, epibtx_cfg.hm_congestion_dump_every);
            }
            // Dynamic GG: направленный flow-аккумулятор публикуется той же
            // дисциплиной (worker idle); worker пересоберёт penalty-таблицу
            // перед solve. Публикуем только реактивные λ — anticipatory-слагаемое
            // executed-поток не использует.
            if (epibtx_cfg.dyn_gg_usage_lambda > 0.0
                || epibtx_cfg.dyn_gg_contra_lambda > 0.0) {
                get_dynamic_gg().publish();
            }
        }
        // AgentBall / GoalRows HM: пересчитываем строки целей ПОКА worker idle
        // (та же дисциплина, что publish выше) — worker затем читает строки
        // lock-free во время solve, без гонки. Пары (agent-cell, target) берём
        // прямо из snapshot'а (env не нужен). Для прочих Kind — no-op.
        const HeuristicMatrix::Kind hm_kind = get_hm().kind();
        if (hm_kind == HeuristicMatrix::Kind::AgentBall
            || hm_kind == HeuristicMatrix::Kind::GoalRows) {
            std::vector<std::pair<uint32_t, uint32_t>> agent_target_pairs;
            agent_target_pairs.reserve(robots_snapshot.size());
            for (uint32_t r = 0; r < robots_snapshot.size(); r++) {
                const Agent &robot = robots_snapshot[r];
                if (robot.is_disable() || robot.target == 0) {
                    continue;
                }
                const uint32_t agent_cell = robot.pos.get_pos();
                if (agent_cell == 0) {
                    continue;
                }
                agent_target_pairs.emplace_back(agent_cell, robot.target);
                // At-goal promotion (get_smart_dist_IMPL, hit_tail_mode≥4): агент,
                // СТОЯЩИЙ на своей цели, скорится сразу ко второму waypoint'у —
                // GoalRows должен иметь строку и для него, иначе ровно в момент
                // смены errand'а планер падал бы в Manhattan-fallback.
                if (hm_kind == HeuristicMatrix::Kind::GoalRows
                    && agent_cell == robot.target && robot.targets.size() >= 2
                    && robot.targets[1] != 0) {
                    agent_target_pairs.emplace_back(agent_cell, robot.targets[1]);
                }
            }
            if (hm_kind == HeuristicMatrix::Kind::AgentBall) {
                get_hm().recompute_agent_balls(agent_target_pairs, aux_deadline);
            } else {
                // ТОЛЬКО evict/free/pending (единицы мс): builds здесь, на
                // boundary-пути main-потока, выталкивали Simulator::move за
                // move_time_limit → dead-тики → overflow chunked_planner_movements
                // на последнем тике (SIGSEGV юзер-GG t≈994x). Builds гонит worker
                // в начале своего solve-окна (worker_loop).
                get_hm().sync_goal_rows_prepare(agent_target_pairs);
            }
        }
        result_horizon_.clear();
        pending_robots_ = std::move(robots_snapshot);
        pending_solve_deadline_ = solve_deadline;
        pending_aux_deadline_ = aux_deadline;
        pending_tick_ = tick;
        pending_min_plan_steps_ = min_plan_steps;
        state_ = State::RUNNING;
    }
    cv_worker_.notify_one();
}

bool AsyncStepPlanner::poll(std::vector<std::vector<ActionType>> &out) {
    std::lock_guard<std::mutex> lk(mu_);
    if (state_ != State::DONE) {
        return false;
    }
    out = std::move(result_horizon_);
    result_horizon_.clear();
    state_ = State::IDLE;
    cv_main_.notify_all();
    return true;
}

bool AsyncStepPlanner::wait_until(std::vector<std::vector<ActionType>> &out,
                                  TimePoint deadline) {
    std::unique_lock<std::mutex> lk(mu_);
    cv_main_.wait_until(lk, deadline, [this]() {
        return stop_ || state_ == State::DONE;
    });
    if (state_ != State::DONE) {
        return false;
    }
    out = std::move(result_horizon_);
    result_horizon_.clear();
    state_ = State::IDLE;
    cv_main_.notify_all();
    return true;
}

bool AsyncStepPlanner::is_running() const {
    std::lock_guard<std::mutex> lk(mu_);
    return state_ == State::RUNNING;
}

long AsyncStepPlanner::last_solve_ms() const {
    std::lock_guard<std::mutex> lk(mu_);
    return last_solve_ms_;
}

void maybe_publish_epibtx_tflow_follow(const World &robots, int tick) {
    const auto &cfg_epibt = get_config().planner.epibt;
    if (!cfg_epibt.tflow_follow) {
        return;  // флагман байт-в-байт: сервис не стартует, снимок не берётся
    }
    const uint32_t robot_count = static_cast<uint32_t>(robots.size());
    std::vector<uint32_t> start_cells(robot_count, 0u);
    std::vector<uint32_t> target_cells(robot_count, 0u);
    for (uint32_t r = 0; r < robot_count; r++) {
        if (robots[r].is_disable()) {
            continue;
        }
        start_cells[r] = robots[r].pos.get_pos();
        target_cells[r] = robots[r].target;
    }
    get_epibtx_tflow().ensure_running();
    get_epibtx_tflow().publish_input(std::move(start_cells),
                                     std::move(target_cells), tick);
    // Локальный дамп guide-путей для scripts/viewer.html: снимок, активный на
    // этом boundary'е (то, что EPIBTX потребляет в solve). Дедуп по тику внутри
    // record(). Dev-default ON (LORR_STATS-сборка); submission (LORR_STATS=OFF)
    // не компилирует лог вовсе → нулевой оверхед и флагман байт-в-байт.
#ifdef LORR_STATS
    if (cfg_epibt.tflow_dump) {
        // Дамп на каждом обновлении снимка (дедуп по тику внутри record()). Поле
        // (trafficFlow) дампится тем же кадром при tflow_dump_field.
        get_guide_path_log().record(tick, get_epibtx_tflow().active(), 10u);
    }
#endif // LORR_STATS
}

void AsyncStepPlanner::worker_loop() {
    // Единый persistent Planner для STEP-воркера. make_planner строит инстанс
    // ОДИН раз, далее worker лишь обновляет robots/deadline и зовёт get():
    // EPIBTX-цепочка переиспользует solver через clear() (без перестройки
    // smart_dist_dp/used_pos/used_edge — иначе heap-фрагментация на warehouse
    // после ~300 boundary'ев: solve начинает занимать >> deadline → worker stuck,
    // агенты W, симулятор frozen) + op_inherit warm-start; PEPIBTX_LNS держит
    // self-contained портфолио (best-of-N) ВНУТРИ solve(); прочие типы — fresh.
    // Reconstruct при смене n (новая симуляция / agents добавились/удалились).
    std::unique_ptr<bridge::detail::Planner> worker_planner;
    PlannerType worker_planner_type = PlannerType::NUM;

    // TrafficFlow guide: счётчик boundary'ев для амортизации compute()
    // (tflow_recompute_every). Worker-локальный, т.к. весь worker_loop —
    // один поток. Между пересчётами solve читает slightly-stale paths_.
    uint64_t tflow_boundary_counter = 0;

    // DynamicHeuristicMatrix (congestion-Дейкстра REPLACE): счётчик boundary'ев
    // для амортизации recompute() (dijkstra_recompute_every). Тот же worker-поток
    // → recompute→get строго последовательны (race-free, как tflow).
    uint64_t dijkstra_boundary_counter = 0;
    // Dynamic GG: счётчик boundary'ев для амортизации rebuild_penalty
    // (dyn_gg_recompute_every). Worker-локальный, как выше.
    uint64_t dyn_gg_boundary_counter = 0;
    // Speed-лог (LORR_EPIBTX_STUCK_DEBUG=1): суммарное время recompute на worker.
    long long dijkstra_dbg_total_us = 0;
    long long dijkstra_dbg_calls = 0;

    while (true) {
        World local_robots;
        TimePoint local_solve_deadline{};
        TimePoint local_aux_deadline{};
        int local_tick = 0;
        int local_min_plan_steps = 1;
        {
            std::unique_lock<std::mutex> lk(mu_);
            cv_worker_.wait(lk, [this]() {
                return stop_ || state_ == State::RUNNING;
            });
            if (stop_) {
                return;
            }
            local_robots = std::move(pending_robots_);
            local_solve_deadline = pending_solve_deadline_;
            local_aux_deadline = pending_aux_deadline_;
            local_tick = pending_tick_;
            local_min_plan_steps = pending_min_plan_steps_;
        }
        if (std::getenv("LORR_PEPIBTX_DEBUG") != nullptr) {
            static int dbg_job = 0;
            if (dbg_job++ < 5) {
                LOG(EXEC, DEBUG, "[pep-dbg] worker JOB received tick=", local_tick,
                    " n=", static_cast<unsigned>(local_robots.size()));
            }
        }

        // Anticipatory congestion: anticipatory-штраф для cell-DHM. Активен
        // НЕЗАВИСИМО от реактивного слоя (dijkstra_lambda) — может гнать DHM в
        // одиночку (изоляция «второго слагаемого», dijkstra_lambda=0) ИЛИ лежать
        // поверх реактивного (penalty суммируется в recompute). Гейт собственный:
        // anticipatory_lambda>0, cell-only (не partition), не iron, свой random_only.
        // Default-off (anticipatory_lambda=0 → false → flagship байт-в-байт).
        // Управляет: гейтом TF compute ниже (нужно наполнить traffic_) и построением
        // anticipatory-penalty в recompute_dijkstra.
        bool anticipatory_dhm_enabled = false;
        {
            const auto &cfg_anticipatory = get_config().planner.epibtx;
            anticipatory_dhm_enabled =
                    cfg_anticipatory.dijkstra_anticipatory_lambda > 0.0
                    && !cfg_anticipatory.dijkstra_partition
                    && get_map_type() != MapType::IRON_HARVEST
                    && (!cfg_anticipatory.dijkstra_anticipatory_random_only
                        || get_map_type() == MapType::RANDOM
                        || (cfg_anticipatory.dijkstra_warehouse
                            && get_map_type() == MapType::WAREHOUSE));
        }

        // Dynamic GG (направленный LTM/contraflow-слой): гейты worker-scope.
        // reactive — executed-поток (executor-коллектор + publish в launch);
        // anticipatory — предсказанный traffic_in_ из TrafficFlow (нужен его
        // compute → расширяет TF-гейт ниже). Оба default-off (λ=0).
        bool dyn_gg_reactive_enabled = false;
        bool dyn_gg_anticipatory_enabled = false;
        {
            const auto &cfg_dyn_gg = get_config().planner.epibtx;
            const bool dyn_gg_map_ok =
                    get_map_type() != MapType::IRON_HARVEST
                    && (!cfg_dyn_gg.dyn_gg_random_only
                        || get_map_type() == MapType::RANDOM
                        || (cfg_dyn_gg.dyn_gg_warehouse
                            && get_map_type() == MapType::WAREHOUSE));
            dyn_gg_reactive_enabled =
                    (cfg_dyn_gg.dyn_gg_usage_lambda > 0.0
                     || cfg_dyn_gg.dyn_gg_contra_lambda > 0.0)
                    && dyn_gg_map_ok;
            dyn_gg_anticipatory_enabled =
                    cfg_dyn_gg.dyn_gg_anticipatory_lambda > 0.0 && dyn_gg_map_ok;
        }

        // TrafficFlow guide (Phase 0): пересчитываем flow-поле ЗДЕСЬ, на
        // worker-потоке, ПЕРЕД EPIBTX::solve. EPIBTX::get_smart_dist_IMPL
        // читает paths_ через get_alignment_score на этом же потоке —
        // compute→read строго последовательны, race-free (предыдущий worker
        // гарантированно завершён: launch() ждёт state != RUNNING). Никакой
        // блокировки main thread'а и кражи move_time_limit boundary-тика.
        //
        // Гейты (любой ложный → compute() не вызывается, поведение == flagship):
        //   1. tflow_guide — env LORR_EPIBTX_TFLOW_GUIDE (default OFF).
        //   2. WAREHOUSE-only (как hook в epibtx.cpp): на остальных картах
        //      параллельных маршрутов нет, prior attempt #21 регрессировал.
        //
        // Budget: compute берёт min(tflow_deadline_ms, max(30ms, 30% бюджета
        // worker'а), оставляя основную часть solve'у. recompute_every
        // амортизирует пересчёт раз в N boundary'ев.
        {
            const auto &cfg_epibt = get_config().planner.epibt;
            // Anticipatory source≥1 (presence/bad) берёт поле из фонового
            // presence-сервиса (get_epibtx_tflow), НЕ из inline best-response
            // traffic_ → inline compute для него не нужен (экономим бюджет solve;
            // presence наполняет отдельный сервис через maybe_publish ниже).
            const bool anticipatory_needs_inline_traffic =
                    anticipatory_dhm_enabled
                    && get_config().planner.epibtx.dijkstra_anticipatory_source == 0u;
            if (cfg_epibt.tflow_guide || anticipatory_needs_inline_traffic
                || dyn_gg_anticipatory_enabled) {
                const uint32_t recompute_every =
                        std::max<uint32_t>(1u, cfg_epibt.tflow_recompute_every);
                const bool recompute =
                        !get_traffic_flow().is_ready()
                        || (tflow_boundary_counter % recompute_every) == 0u;
                tflow_boundary_counter++;

                if (recompute) {
                    const TimePoint now = std::chrono::steady_clock::now();
                    const auto remaining = local_aux_deadline - now;
                    constexpr auto kMinResidualBudget =
                            std::chrono::milliseconds(50);
                    // Budget guard: skip compute если до worker-deadline
                    // осталось <50ms — пусть solve получит остаток. paths_
                    // остаются с прошлого boundary (или пустые, если cold).
                    if (remaining > kMinResidualBudget) {
                        const uint32_t robot_count = local_robots.size();
                        std::vector<uint32_t> start_cells(robot_count, 0u);
                        std::vector<uint32_t> target_cells(robot_count, 0u);
                        for (uint32_t r = 0; r < robot_count; r++) {
                            if (local_robots[r].is_disable()) {
                                continue;  // disabled — нет позиции / цели
                            }
                            start_cells[r] = local_robots[r].pos.get_pos();
                            target_cells[r] = local_robots[r].target;
                        }
                        const auto remaining_ms =
                                std::chrono::duration_cast<std::chrono::milliseconds>(
                                        remaining);
                        // 30% от remaining, capped tflow_deadline_ms (0 → без cap).
                        const auto compute_budget =
                                std::min<std::chrono::milliseconds>(
                                        std::chrono::milliseconds(
                                                cfg_epibt.tflow_deadline_ms == 0u
                                                        ? 1'000'000
                                                        : cfg_epibt.tflow_deadline_ms),
                                        std::max<std::chrono::milliseconds>(
                                                std::chrono::milliseconds(30),
                                                remaining_ms / 3));
                        const TimePoint tflow_deadline = now + compute_budget;
                        try {
                            get_traffic_flow().compute(
                                    start_cells, target_cells,
                                    cfg_epibt.tflow_prefix,
                                    cfg_epibt.tflow_iter_multiplier,
                                    cfg_epibt.tflow_congestion_weight,
                                    cfg_epibt.tflow_edge_congestion_weight,
                                    tflow_deadline);
                        } catch (...) {
                            // compute не должен ронять worker; при сбое solve
                            // идёт по прошлым/пустым paths_ (hook = no-op).
                            get_traffic_flow().reset();
                        }
                    }
                }
            }
        }

        // Dynamic GG: пересборка направленной penalty-таблицы на worker'е ПЕРЕД
        // solve (и ПЕРЕД recompute_dijkstra — DHM при dijkstra_use_dyn_gg читает
        // её в build_row). published_-поток заморожен (publish был в launch, main
        // не пишет пока worker RUNNING); traffic_in_ свеж (TF compute выше на этом
        // же потоке). O(4·map_size) — дёшево, cadence dyn_gg_recompute_every.
        if (dyn_gg_reactive_enabled || dyn_gg_anticipatory_enabled) {
            const auto &cfg_dyn_gg = get_config().planner.epibtx;
            const uint32_t rebuild_every =
                    std::max<uint32_t>(1u, cfg_dyn_gg.dyn_gg_recompute_every);
            const bool rebuild_now =
                    !get_dynamic_gg().ready()
                    || (dyn_gg_boundary_counter % rebuild_every) == 0u;
            dyn_gg_boundary_counter++;
            if (rebuild_now) {
                const std::vector<uint32_t> *anticipated_inflow = nullptr;
                if (dyn_gg_anticipatory_enabled && get_traffic_flow().is_ready()) {
                    anticipated_inflow = &get_traffic_flow().traffic_in_ref();
                }
                get_dynamic_gg().rebuild_penalty(
                        dyn_gg_reactive_enabled ? cfg_dyn_gg.dyn_gg_usage_lambda : 0.0,
                        dyn_gg_reactive_enabled ? cfg_dyn_gg.dyn_gg_contra_lambda : 0.0,
                        cfg_dyn_gg.dyn_gg_anticipatory_lambda,
                        cfg_dyn_gg.dyn_gg_scale,
                        cfg_dyn_gg.dyn_gg_cap,
                        anticipated_inflow);
            }
        }

        // Follow-the-flow guide (ОТДЕЛЬНЫЙ фоновый TrafficFlow-сервис): публикуем
        // снимок позиций/целей агентов; фоновый поток сам пересчитает guide-пути
        // (не крадёт boundary-бюджет solve'а). EPIBTX::get_smart_dist_IMPL читает
        // готовый снимок через get_epibtx_tflow().active(). Default-off: при
        // tflow_follow=false поток не стартует → флагман байт-в-байт.
        maybe_publish_epibtx_tflow_follow(local_robots, local_tick);

        // DynamicHeuristicMatrix (congestion-Дейкстра REPLACE): пересчёт поля на
        // worker-потоке. EPIBTX::get_smart_dist_IMPL читает get_dynamic_hm().get()
        // на этом же потоке → recompute→get последовательны, race-free. Читает
        // movement_heatmap (publish в launch() когда worker idle). Лямбда зовётся
        // ЛИБО перед solve (default), ЛИБО после (dijkstra_recompute_after_solve —
        // post-solve slack, ноль кражи у solve). dijkstra_deadline — крайний срок.
        // IRON_HARVEST вырублен ЖЁСТКО (3.4M клеток → строка ~54MB, OOM; admissible
        // BlockPDB). dijkstra_lambda<=0 → лямбда no-op → flagship байт-в-байт.
        auto recompute_dijkstra = [&](TimePoint dijkstra_deadline,
                                      const MovementHeatmap &heatmap_source) {
            const auto &cfg_epibtx = get_config().planner.epibtx;
            // cell-DHM на iron вырублен (OOM), НО partition-DHM на iron feasible
            // (граф партиций ≪ 4F) → iron-исключение только для cell-режима.
            const bool reactive_on =
                    straple::config::dijkstra_lambda_for_map(cfg_epibtx, get_map_type()) > 0.0
                    && (cfg_epibtx.dijkstra_partition
                        || get_map_type() != MapType::IRON_HARVEST);
            // anticipatory_dhm_enabled (worker-scope) — anticipatory может гнать DHM
            // в одиночку (dijkstra_lambda=0). Пересчёт нужен, если активен любой слой.
            const bool dijkstra_on = reactive_on || anticipatory_dhm_enabled;
            if (!dijkstra_on) {
                return;
            }
            // DHM-COMPARE diagnostic (LORR_DHM_COMPARE=1): один раз на тёплом heatmap
            // сравнить partition-DHM с настоящим cell-DHM (тайминг get/постройки строки
            // + точность). Single-thread worker → обычные static без atomic.
            {
                static int dhm_cmp_calls = 0;
                static bool dhm_cmp_done = false;
                const char *cmp_env = std::getenv("LORR_DHM_COMPARE");
                if (cmp_env != nullptr && cmp_env[0] == '1' && !dhm_cmp_done
                    && ++dhm_cmp_calls >= 300) {
                    dhm_cmp_done = true;
                    run_dhm_comparison(heatmap_source,
                                       cfg_epibtx.dijkstra_lambda, cfg_epibtx.dijkstra_scale,
                                       cfg_epibtx.dijkstra_partition_size, 60u, 6000u);
                }
            }
            const uint32_t recompute_every =
                    std::max<uint32_t>(1u, cfg_epibtx.dijkstra_recompute_every);
            const bool dhm_ready = cfg_epibtx.dijkstra_partition
                    ? get_partition_dynamic_hm().ready()
                    : get_dynamic_hm().ready();
            const bool recompute =
                    !dhm_ready
                    || (dijkstra_boundary_counter % recompute_every) == 0u;
            dijkstra_boundary_counter++;
            if (!recompute) {
                return;
            }
            const TimePoint now = std::chrono::steady_clock::now();
            // Slack-floor: пропускаем, если до dijkstra_deadline осталось меньше
            // floor. ВАЖНО (баг iter12): pre-solve передаёт dijkstra_deadline =
            // now + compute_budget (где compute_budget ≤ budget_ms), поэтому
            // фиксированные 50ms триггерили скип при budget_ms≤50 (ship budget_ms=40
            // → recompute НИКОГДА не запускался → ship был no-op). Когда budget_ms>0
            // — явный маленький cap, и floor должен быть мал (8ms ≈ 6 строк при
            // ~1.3ms/строка), иначе скипаем намеренно-короткий слайс. budget_ms==0
            // (uncapped, post-solve/default-pre) — оставляем 50ms (не лезть в хвост
            // boundary). cfg_epibtx в scope лямбды.
            const auto slack_floor = (cfg_epibtx.dijkstra_budget_ms > 0u)
                    ? std::chrono::milliseconds(8)
                    : std::chrono::milliseconds(50);
            if (dijkstra_deadline - now <= slack_floor) {
                return;
            }
            const uint32_t robot_count = local_robots.size();
            std::vector<uint32_t> target_cells;
            target_cells.reserve(robot_count);
            for (uint32_t r = 0; r < robot_count; r++) {
                if (local_robots[r].is_disable()) {
                    continue;
                }
                target_cells.push_back(local_robots[r].target);
            }
            try {
                if (cfg_epibtx.dijkstra_partition) {
                    get_partition_dynamic_hm().recompute(
                            target_cells, heatmap_source,
                            cfg_epibtx.dijkstra_lambda, cfg_epibtx.dijkstra_scale,
                            cfg_epibtx.dijkstra_partition_size,
                            cfg_epibtx.dijkstra_max_targets, dijkstra_deadline);
                } else {
                    // Anticipatory congestion (Фаза 1): строим per-cell штраф из
                    // guide-русла TrafficFlow (traffic_ свеж — compute() отработал
                    // выше на этом же потоке) и суммируем поверх реактивного штрафа
                    // ВНУТРИ recompute. nullptr (anticipatory off) → реактивный
                    // flagship байт-в-байт. anticipatory_dhm_enabled захвачен из
                    // worker-scope (тот же гейт, что у TF compute выше).
                    std::vector<uint32_t> anticipatory_penalty;
                    const std::vector<uint32_t> *anticipatory_penalty_ptr = nullptr;
                    if (anticipatory_dhm_enabled) {
                        anticipatory_penalty = build_anticipatory_penalty(
                                cfg_epibtx.dijkstra_anticipatory_lambda,
                                cfg_epibtx.dijkstra_anticipatory_scale,
                                cfg_epibtx.dijkstra_anticipatory_radius,
                                cfg_epibtx.dijkstra_anticipatory_source);
                        anticipatory_penalty_ptr = &anticipatory_penalty;
                    }
                    // reactive_on=false (eff λ=0) → reactive-вклад занулён,
                    // поле строится ТОЛЬКО из anticipatory-штрафа (изоляция слагаемого).
                    // Per-map λ (CITY=city_lambda, RANDOM/WAREHOUSE=lambda) — единый
                    // источник dijkstra_lambda_for_map.
                    const double effective_reactive_lambda =
                            reactive_on ? straple::config::dijkstra_lambda_for_map(
                                                  cfg_epibtx, get_map_type())
                                        : 0.0;
                    // Направленный dyn-GG-слой в Дейкстре (dijkstra_use_dyn_gg):
                    // penalty-таблица собрана ВЫШЕ на этом же worker-потоке
                    // (rebuild_penalty перед solve) → чтение здесь race-free.
                    // Scheduler-DHM этот указатель НЕ передаёт (см. recompute doc).
                    const DynamicGraphGuidance *dyn_gg_for_dhm =
                            cfg_epibtx.dijkstra_use_dyn_gg ? &get_dynamic_gg() : nullptr;
                    get_dynamic_hm().recompute(
                            target_cells, heatmap_source,
                            effective_reactive_lambda, cfg_epibtx.dijkstra_scale,
                            cfg_epibtx.dijkstra_max_targets, dijkstra_deadline,
                            cfg_epibtx.dijkstra_threshold, cfg_epibtx.dijkstra_penalty_cap,
                            anticipatory_penalty_ptr, dyn_gg_for_dhm);
                }
            } catch (...) {
                if (cfg_epibtx.dijkstra_partition) {
                    get_partition_dynamic_hm().reset();
                } else {
                    get_dynamic_hm().reset();
                }
            }
            const char *dbg = std::getenv("LORR_EPIBTX_STUCK_DEBUG");
            if (dbg != nullptr && dbg[0] != '\0' && dbg[0] != '0') {
                const long long this_us =
                        std::chrono::duration_cast<std::chrono::microseconds>(
                                std::chrono::steady_clock::now() - now).count();
                dijkstra_dbg_total_us += this_us;
                dijkstra_dbg_calls++;
                // Тайминг пересчёта: this_ms — wall ЭТОГО пересчёта (параллельный,
                // config.threads потоков), rebuilt — строк построено в нём,
                // rows_total — накопленное покрытие. Видно «насколько быстро».
                if ((dijkstra_dbg_calls % 50) == 0) {
                    const uint64_t dbg_rebuilt = cfg_epibtx.dijkstra_partition
                            ? get_partition_dynamic_hm().last_pass_rebuilt()
                            : get_dynamic_hm().last_pass_rebuilt();
                    const std::size_t dbg_rows = cfg_epibtx.dijkstra_partition
                            ? get_partition_dynamic_hm().rows_built()
                            : get_dynamic_hm().rows_built();
                    LOG(EXEC, DEBUG, "[DIJKSTRA", (cfg_epibtx.dijkstra_partition ? "-PART" : ""),
                        "] recomputes=", dijkstra_dbg_calls,
                        " this_ms=", (this_us / 1000.0),
                        " rebuilt=", dbg_rebuilt,
                        " rows_total=", dbg_rows,
                        " threads=", get_config().threads,
                        " avg_ms=", (dijkstra_dbg_total_us / 1000.0 / dijkstra_dbg_calls));
                }
            }
        };

        const bool dijkstra_after_solve =
                get_config().planner.epibtx.dijkstra_recompute_after_solve;
        if (!dijkstra_after_solve) {
            // PRE-solve (default): бюджет = 30% остатка (≥30ms), опц. cap budget_ms.
            const TimePoint now = std::chrono::steady_clock::now();
            const auto remaining_ms =
                    std::chrono::duration_cast<std::chrono::milliseconds>(
                            local_aux_deadline - now);
            std::chrono::milliseconds compute_budget =
                    std::max<std::chrono::milliseconds>(
                            std::chrono::milliseconds(30), remaining_ms / 3);
            const uint32_t budget_ms = get_config().planner.epibtx.dijkstra_budget_ms;
            // На WAREHOUSE (dijkstra_warehouse) budget_ms-cap НЕ применяем —
            // пересчёт многопоточный, ему нужен полный remaining/3 для покрытия
            // тысяч целей (валидированный +24%/+13% шёл с remaining/3, не с cap).
            // random остаётся под budget_ms-cap (как зашито).
            const bool warehouse_uncap =
                    get_config().planner.epibtx.dijkstra_warehouse
                    && get_map_type() == MapType::WAREHOUSE;
            if (budget_ms > 0u && !warehouse_uncap) {
                compute_budget = std::max<std::chrono::milliseconds>(
                        std::chrono::milliseconds(10),
                        std::min<std::chrono::milliseconds>(
                                remaining_ms / 3, std::chrono::milliseconds(budget_ms)));
            }
            // PRE-solve: recompute читает только READ-сторону (get/read_max), а
            // publish() возможен лишь при idle-worker'е (launch ждёт state !=
            // RUNNING) → published_ заморожен на весь solve, читаем singleton
            // напрямую без копии. Main при этом свободно пишет badness_ —
            // WRITE-буфер здесь не читается.
            recompute_dijkstra(now + compute_budget, get_movement_heatmap());
        }

        // GoalRows: build строк из pending (собрал launch::prepare) — на worker'е,
        // в начале solve-окна, чтобы boundary-путь main'а оставался лёгким (иначе
        // dead-тики, см. sync_goal_rows_prepare). Бюджет — 40% остатка окна,
        // сверху cap goal_rows_build_ms (та же дисциплина, что recompute_dijkstra
        // выше); солверу остаётся ≥60%. Публикация строк atomic — конкурентные
        // get()-читатели main'а видят либо nullptr, либо полную строку.
        if (get_hm().kind() == HeuristicMatrix::Kind::GoalRows) {
            const TimePoint build_now = std::chrono::steady_clock::now();
            const auto window_remaining =
                    std::chrono::duration_cast<std::chrono::milliseconds>(
                            local_aux_deadline - build_now);
            // Резерв солверу: worker обязан ЗАКОНЧИТЬ раунд с запасом до конца
            // окна, иначе launch следующего boundary ждёт его хвост на main →
            // dead-тики (одна weighted-строка overshoot'ит deadline-чек на
            // ~50-60 мс, плюс солверу нужен свой минимум).
            constexpr int64_t kSolveReserveMs = 150;
            if (window_remaining.count() > kSolveReserveMs + 20) {
                auto build_budget = std::chrono::milliseconds(
                        std::min<int64_t>(
                                std::max<int64_t>(10, window_remaining.count() * 2 / 5),
                                window_remaining.count() - kSolveReserveMs));
                const uint32_t build_cap_ms =
                        get_config().heuristic_matrix.goal_rows_build_ms;
                if (build_cap_ms > 0u) {
                    build_budget = std::min(
                            build_budget,
                            std::chrono::milliseconds(static_cast<int64_t>(build_cap_ms)));
                }
                get_hm().build_pending_goal_rows(build_now + build_budget);
            }
        }

        const auto t0 = std::chrono::steady_clock::now();

        std::vector<std::vector<ActionType>> horizon;
        // Диагностика солвера за этот boundary: храним весь Result (scalar diag_*
        // поля), horizon выносится отдельно std::move. Под LORR_STATS поля реальны,
        // без флага — 0 (getter'ы солвера дают 0). См. epibtx_series.hpp.
        bridge::detail::Planner::Result diag{};
        try {
            const uint32_t n = local_robots.size();

            // Единый диспатч: ЛЮБОЙ PlannerType исполняется через make_planner
            // (build-once persistent + get()). EPIBTX-цепочка → persistent reuse +
            // op_inherit ВНУТРИ get_impl; PEPIBTX_LNS → self-contained портфолио в
            // solve(); прочие типы → fresh. Воркер только обновляет robots/deadline
            // и зовёт get() — вся подготовка (clear/re-init) внутри планера.
            const PlannerType active_type = get_config().planner.type;
            if (worker_planner == nullptr || worker_planner_type != active_type) {
                worker_planner = bridge::detail::make_planner(active_type);
                worker_planner_type = active_type;
            }
            const std::vector<uint32_t> seed(static_cast<size_t>(n), 0u);
            const bridge::detail::Planner::Request request{
                    local_robots, local_solve_deadline, seed,
                    static_cast<uint32_t>(local_min_plan_steps), local_tick};
            bridge::detail::Planner::Result presult = worker_planner->get(request);
            horizon = std::move(presult.horizon);
#ifdef LORR_STATS
            {
                // Дамп плана STEP-воркера для scripts/viewer.html (зеркало SYNC-хука в
                // executor_dispatch), БЕЗУСЛОВНЫЙ — планер всегда дампит свой план;
                // допадд хвостовыми W до depth — фикс длина операции.
                const uint32_t op_depth = get_config().planner.epibt.depth;
                std::vector<std::vector<ActionType>> padded = horizon;
                for (auto &op : padded) {
                    while (op.size() < op_depth) {
                        op.push_back(ActionType::WAIT);
                    }
                }
                get_plan_op_log().record(local_tick, padded);
            }
#endif // LORR_STATS
            diag = std::move(presult);  // horizon уже вынесён → копия дешёвая, scalar diag_* сохранены
        } catch (const std::exception &e) {
            LOG(EXEC, ERROR, "[async_step] tick=", local_tick,
                " WORKER EXCEPTION: ", e.what());
            horizon.clear();
        } catch (...) {
            LOG(EXEC, ERROR, "[async_step] tick=", local_tick,
                " WORKER EXCEPTION: unknown");
            horizon.clear();
        }

        const auto t1 = std::chrono::steady_clock::now();
        const long ms = std::chrono::duration_cast<std::chrono::milliseconds>(t1 - t0).count();

        // Per-boundary EPIBTX-стата. Под -DLORR_STATS (epibtx_observe — no-op без
        // флага) → агрегат metrics.planner.epibtx.* + per-tick серия
        // metrics.planner.series.* (кривые). horizon ещё валиден. См. epibtx_series.hpp.
        {
            EpibtxInfo stat;
            stat.tick = local_tick;
            stat.n_agents = static_cast<long>(local_robots.size());
            stat.planner_type = static_cast<int>(get_config().planner.type);
            stat.is_lns = planner_type_to_string(get_config().planner.type).find("LNS") != std::string::npos;
            stat.recursion = static_cast<long long>(diag.diag_recursion_total);
            stat.max_chain_depth = static_cast<long>(diag.diag_max_chain_depth);
            stat.lns.sweeps = static_cast<long long>(diag.diag_lns_sweeps);
            stat.lns.sweeps_accepted = static_cast<long long>(diag.diag_lns_sweeps_accepted);
            stat.lns.recursion = static_cast<long long>(diag.diag_lns_recursion);
            stat.lns.solve_time_ms = diag.diag_lns_solve_time_ms;
            stat.build_total = static_cast<long long>(diag.diag_build_total);
            stat.build_accept_first_try = static_cast<long long>(diag.diag_build_accept_first_try);
            stat.build_accept_via_chain = static_cast<long long>(diag.diag_build_accept_via_chain);
            stat.build_rejected = static_cast<long long>(diag.diag_build_rejected);
            stat.build_timeout = static_cast<long long>(diag.diag_build_timeout);
            stat.op_considered = static_cast<long long>(diag.diag_op_considered);
            stat.op_accepted = static_cast<long long>(diag.diag_op_accepted);
            stat.push_chain_count = static_cast<long long>(diag.diag_push_chain_count);
            stat.push_chain_depth_sum = static_cast<long long>(diag.diag_push_chain_depth_sum);
            stat.agents_wait_final = static_cast<long long>(diag.diag_agents_wait_final);
            stat.agents_move_final = static_cast<long long>(diag.diag_agents_move_final);
            stat.agents_skipped_init = static_cast<long long>(diag.diag_agents_skipped_init);
            stat.solve_time_ms = static_cast<double>(diag.diag_phase_solve_loop_us) / 1000.0;
            stat.preprocess_time_ms = static_cast<double>(diag.diag_phase_preprocess_us) / 1000.0;
            stat.cleanup_time_ms = static_cast<double>(diag.diag_phase_cleanup_us) / 1000.0;
            stat.init_smart_dist_time_ms = static_cast<double>(diag.diag_phase_init_smart_dist_us) / 1000.0;
            stat.mt = diag.diag_mt;
            for (const auto &acts: horizon) {
                if (acts.empty() || acts[0] == ActionType::WAIT) {
                    stat.planned_wait++;
                } else if (acts[0] == ActionType::FORWARD) {
                    stat.planned_forward++;
                }
            }
            epibtx_observe(stat);
        }

        // POST-solve mode: приватный снапшот READ-стороны heatmap'а ДО
        // публикации DONE. published_ заморожен, пока state == RUNNING (publish
        // только из launch при idle-worker'е) → копия race-free; badness_ НЕ
        // копируем — его main-коллектор пишет каждый тик параллельно. Пересчёт
        // ниже читает снапшот уже после DONE без гонки с publish следующего
        // boundary (закрывает прежний formal-UB iter12).
        MovementHeatmap post_solve_heatmap;
        const bool post_solve_recompute =
                dijkstra_after_solve
                && (get_config().planner.epibtx.dijkstra_lambda > 0.0
                    || anticipatory_dhm_enabled);
        if (post_solve_recompute) {
            post_solve_heatmap = get_movement_heatmap().clone_published();
        }

        {
            std::lock_guard<std::mutex> lk(mu_);
            result_horizon_ = std::move(horizon);
            last_solve_ms_ = ms;
            state_ = State::DONE;
        }
        cv_main_.notify_all();

        // POST-solve recompute (dijkstra_recompute_after_solve): результат уже
        // отдан main'у → пересчитываем congestion-поле для СЛЕДУЮЩЕГО boundary в
        // post-solve slack [now, boundary-deadline]. Ноль кражи у solve этого
        // boundary (он уже отработал). Поле пишет/читает только этот worker-поток
        // → field race-free. Heatmap читается из приватного снапшота (см. выше) —
        // прежняя формальная гонка с publish() следующего launch закрыта.
        // Пока default-off (pre-solve — рабочий путь, Run F: нейтрально vs pre).
        // Bounded by boundary-deadline.
        if (post_solve_recompute) {
            recompute_dijkstra(local_aux_deadline, post_solve_heatmap);
        }
    }
}

} // namespace straple
