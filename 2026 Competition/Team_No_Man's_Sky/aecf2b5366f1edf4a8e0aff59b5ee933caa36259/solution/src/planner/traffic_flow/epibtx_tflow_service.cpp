#include <planner/traffic_flow/epibtx_tflow_service.hpp>

#include <environment/graph.hpp>
#include <environment/heuristic_matrix.hpp>
#include <environment/position.hpp>
#include <utils/config.hpp>

#include <algorithm>
#include <chrono>


namespace straple {

int32_t TflowSnapshot::alignment_score(uint32_t r,
                                       uint32_t op_start_cell,
                                       const std::vector<uint32_t> &op_cells,
                                       uint32_t lookahead) const {
    if (r >= paths.size() || op_cells.empty()) {
        return 0;
    }
    const auto &p = paths[r];
    if (p.empty()) {
        return 0;
    }
    const uint32_t scan_len =
            std::min<uint32_t>(lookahead, static_cast<uint32_t>(p.size()));

    int32_t s_idx = -1;
    for (uint32_t i = 0; i < scan_len; i++) {
        if (p[i] == op_start_cell) {
            s_idx = static_cast<int32_t>(i);
            break;
        }
    }
    if (s_idx < 0) {
        return 0;  // агент off-path → нет бонуса
    }

    int32_t score = 0;
    uint32_t prev_cell = op_start_cell;
    int32_t cursor = s_idx;
    for (uint32_t d = 0; d < op_cells.size(); d++) {
        if (op_cells[d] == prev_cell) {
            continue;  // rotation / wait — клетка не сменилась
        }
        cursor++;
        if (cursor >= static_cast<int32_t>(scan_len)) {
            break;
        }
        if (p[cursor] == op_cells[d]) {
            score++;
            prev_cell = op_cells[d];
        } else {
            break;  // op отклонился от русла
        }
    }
    return score;
}

uint32_t TflowSnapshot::off_path_penalty(uint32_t r,
                                         uint32_t end_cell,
                                         uint32_t lookahead,
                                         uint32_t cap) const {
    if (r >= paths.size() || cap == 0) {
        return 0;
    }
    const auto &p = paths[r];
    if (p.empty()) {
        return 0;  // нет пути — не штрафуем
    }
    const Graph &g = get_graph();
    const HeuristicMatrix &hm = get_hm();
    const uint32_t end_node = g.get_node(Position(end_cell, 0));
    uint32_t best = cap;
    if (end_node != 0) {
        const uint32_t scan_len =
                std::min<uint32_t>(lookahead, static_cast<uint32_t>(p.size()));
        for (uint32_t i = 0; i < scan_len; i++) {
            const uint32_t d = hm.get(end_node, p[i]);
            if (d == HeuristicMatrix::kInvalidDist) {
                continue;
            }
            if (d < best) {
                best = d;
                if (best == 0) {
                    break;
                }
            }
        }
    }
    return best;
}

EpibtxTrafficFlowService &get_epibtx_tflow() {
    static EpibtxTrafficFlowService instance;
    return instance;
}

EpibtxTrafficFlowService::~EpibtxTrafficFlowService() {
    stop();
}

void EpibtxTrafficFlowService::ensure_running() {
    bool expected = false;
    if (running_.compare_exchange_strong(expected, true)) {
        stop_.store(false, std::memory_order_release);
        worker_ = std::thread([this]() { service_loop(); });
    }
}

void EpibtxTrafficFlowService::stop() {
    if (running_.exchange(false)) {
        stop_.store(true, std::memory_order_release);
        in_cv_.notify_all();
        if (worker_.joinable()) {
            worker_.join();
        }
    }
}

void EpibtxTrafficFlowService::publish_input(std::vector<uint32_t> start_cells,
                                             std::vector<uint32_t> target_cells,
                                             int tick) {
    {
        std::lock_guard<std::mutex> lock(in_mtx_);
        in_starts_ = std::move(start_cells);
        in_targets_ = std::move(target_cells);
        in_tick_ = tick;
        in_version_++;
    }
    in_cv_.notify_one();
}

std::shared_ptr<const TflowSnapshot> EpibtxTrafficFlowService::active() const {
    std::lock_guard<std::mutex> lock(out_mtx_);
    return snapshot_;
}

void EpibtxTrafficFlowService::service_loop() {
    while (!stop_.load(std::memory_order_acquire)) {
        std::vector<uint32_t> starts;
        std::vector<uint32_t> targets;
        int tick = -1;
        {
            std::unique_lock<std::mutex> lock(in_mtx_);
            in_cv_.wait(lock, [this]() {
                return stop_.load(std::memory_order_acquire)
                       || in_version_ != consumed_version_;
            });
            if (stop_.load(std::memory_order_acquire)) {
                return;
            }
            starts = in_starts_;
            targets = in_targets_;
            tick = in_tick_;
            consumed_version_ = in_version_;
        }
        if (starts.empty()) {
            continue;
        }

        const auto &cfg = get_config().planner.epibt;
        const uint32_t deadline_ms =
                cfg.tflow_deadline_ms == 0u ? 5000u : cfg.tflow_deadline_ms;
        const TimePoint deadline = std::chrono::steady_clock::now()
                                   + std::chrono::milliseconds(deadline_ms);
        try {
            engine_.compute(starts, targets, cfg.tflow_prefix,
                            cfg.tflow_iter_multiplier, cfg.tflow_congestion_weight,
                            cfg.tflow_edge_congestion_weight, deadline,
                            cfg.tflow_follow_use_dhm, tick);

            auto snap = std::make_shared<TflowSnapshot>();
            snap->paths = engine_.paths_ref();
            snap->last_targets = engine_.last_targets_ref();
            snap->traffic = engine_.traffic_ref();
            // presence-поле нужно снимку в трёх случаях: (1) congestion-presence
            // канал EPIBTX (штраф по реальной плотности, always-on вне stale-guard —
            // traffic_ в presence-режиме пуст); (2) field-DHM source∈{1,3} (поле как
            // источник congestion-дистанций, ниже); (3) дамп в out.json (только
            // LORR_STATS-сборка). Дамп-ветка под #ifdef → submission не платит копию поля.
            // Field-DHM (dijkstra_anticipatory_source: 1/3 presence, 2/3 bad) читает
            // presence/bad из снимка как источник congestion-ДИСТАНЦИЙ DHM-Дейкстры →
            // публикуем поле, даже если score-penalty (tflow_congestion_penalty_lambda)
            // выключен. Снимок источник-агностичен; потребитель — DHM builder на
            // worker-потоке (async_step_planner build_anticipatory_penalty).
            const auto &cfg_epibtx = get_config().planner.epibtx;
            const bool field_dhm_active = cfg_epibtx.dijkstra_anticipatory_lambda > 0.0;
            const uint32_t field_src = cfg_epibtx.dijkstra_anticipatory_source;
            const bool field_wants_presence =
                    field_dhm_active && (field_src == 1u || field_src == 3u);
            const bool field_wants_bad =
                    field_dhm_active && (field_src == 2u || field_src == 3u);
            const bool need_presence_congestion =
                    cfg.tflow_presence
                    && cfg.tflow_congestion_penalty_lambda > 0.0;
            bool copy_presence = need_presence_congestion || field_wants_presence;
#ifdef LORR_STATS
            copy_presence = copy_presence || (cfg.tflow_dump && cfg.tflow_dump_field);
#endif
            if (copy_presence) {
                snap->presence = engine_.presence_ref();  // весь traffic flow (копия)
            }
            // BadField в снимок, если congestion по нему активен (штраф в epibtx_score
            // ИЛИ источник field-DHM). При выключенном tflow_bad поле пусто → 0 (graceful).
            if ((cfg.tflow_bad && cfg.tflow_bad_penalty_lambda > 0.0) || field_wants_bad) {
                snap->bad = engine_.bad_ref();
            }
            {
                std::lock_guard<std::mutex> lock(out_mtx_);
                snapshot_ = std::move(snap);
            }
        } catch (...) {
            engine_.reset();
        }

        // Рейт-лимит пересчёта: подождать min_period (или раньше — если пришёл
        // новый вход / запрошена остановка).
        const uint32_t period = cfg.tflow_follow_bg_min_period_ms;
        if (period > 0u) {
            std::unique_lock<std::mutex> lock(in_mtx_);
            in_cv_.wait_for(lock, std::chrono::milliseconds(period), [this]() {
                return stop_.load(std::memory_order_acquire);
            });
        }
    }
}

} // namespace straple
