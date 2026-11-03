#pragma once

#include <planner/planner_metrics.hpp>

#include <environment/info.hpp>
#include <environment/robot.hpp>
#include <utils/time.hpp>

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>


namespace straple::bridge::detail {

// Базовый класс рантайм-иерархии планировщиков — ЕДИНАЯ абстракция для всех
// planner mode (DEFAULT / STEP / SYNC_STEP / TICK). get() — timed-обёртка над
// конкретным солвером (get_impl), копит dispatch-метрики.
//
// Два способа получить Planner:
//   get_planner(pt)  — shared-синглтон (persistent_==false): свежее
//                      конструирование на каждый get() (stateless, thread-safe).
//                      Используется DEFAULT-режимом (byte-identical).
//   make_planner(pt) — OWNED-инстанс (для EPIBTX-цепочки persistent_==true):
//                      планер строится ОДИН раз и хранится у вызывающего;
//                      get() переиспользует solver между раундами (clear()-reuse
//                      + op_inherit ВНУТРИ get_impl). Каждый поток/режим держит
//                      свой инстанс → без гонок. Так любой PlannerType вызывается
//                      в любом режиме одним кодом: build-once → get() → horizon.
class Planner {
public:
    // Входы, подготовленные вызывающим (robots заполнены, TFLOW/TrafficCounter
    // прогреты). Planner только прогоняет свой конкретный солвер.
    struct Request {
        Robots &robots;
        TimePoint end_time;
        const std::vector<uint32_t> &seed;
        uint32_t min_plan_steps;
        int tick;
    };

    // Выход get() — либо horizon [agent][depth] (EPIBT-семейство), либо одношаговый
    // вектор действий (PIBT); различаются has_horizon.
    struct Result {
        std::vector<std::vector<ActionType>> horizon;
        std::vector<ActionType> actions;
        bool has_horizon = false;
        // Диагностика солвера за этот get() для метрик алгоритма (под LORR_STATS;
        // без флага getter'ы солвера дают 0). Заполняют EPIBTX-пути
        // (epibtx_persistent_round / raw get_impl); worker async_step_planner
        // переносит в EpibtxCallStat → out.json → CSV planner.epibtx.*.
        uint64_t diag_recursion_total = 0;  // рекурсивных push в build() за окно
        uint32_t diag_max_chain_depth = 0;  // макс. глубина push-chain
        uint64_t diag_lns_sweeps = 0;       // полных LNS-свипов (0 у не-LNS)
        // Расширенная диагностика EPIBTX-солвера за окно (под LORR_STATS → 0 в
        // submission). Заполняются в epibtx_persistent_round из getter'ов солвера;
        // worker переносит в EpibtxCallStat → metrics.planner.epibtx.* / .series.*.
        uint64_t diag_build_total = 0;            // вызовов build() за окно
        uint64_t diag_build_accept_first_try = 0; // accept без push-chain
        uint64_t diag_build_accept_via_chain = 0; // accept через push-chain
        uint64_t diag_build_rejected = 0;         // build вернул REJECTED
        uint64_t diag_build_timeout = 0;          // build прервал deadline
        uint64_t diag_op_considered = 0;          // операций рассмотрено
        uint64_t diag_op_accepted = 0;            // операций принято (free-leaf)
        uint64_t diag_push_chain_count = 0;       // build'ов с непустой chain
        uint64_t diag_push_chain_depth_sum = 0;   // Σ макс-глубин (avg = /count)
        uint64_t diag_agents_wait_final = 0;      // агентов с W первым действием
        uint64_t diag_agents_move_final = 0;      // агентов с движением
        uint64_t diag_agents_skipped_init = 0;    // агентов, брошенных на init (forced-F не зарезервировался)
        uint64_t diag_phase_solve_loop_us = 0;    // мкс фазы solve-loop
        uint64_t diag_phase_cleanup_us = 0;       // мкс фазы cleanup
        uint64_t diag_phase_init_smart_dist_us = 0; // мкс фазы init smart_dist
        // MT (PEPIBTX/PEPIBTX_LNS solve_mt): суммарная работа воркеров. 0 у не-MT.
        uint64_t diag_mt_iterations = 0;          // Σ итераций воркеров
        uint64_t diag_mt_chains_accepted = 0;     // Σ принятых chain'ов
        double diag_mt_committed_delta = 0.0;     // Σ закоммиченного прироста score
    };

    virtual ~Planner() = default;

    Result get(const Request &request) const {
        const TimePoint started = get_now();
        Result result = get_impl(request);
        const double solve_ms =
                std::chrono::duration<double, std::milli>(get_now() - started).count();
        metrics_.calls++;
        metrics_.solve_ms_sum += solve_ms;
        metrics_.solve_ms_max = std::max(metrics_.solve_ms_max, solve_ms);
        uint64_t horizon_cells = 0;
        for (const std::vector<ActionType> &per_agent : result.horizon) {
            horizon_cells += per_agent.size();
        }
        metrics_.horizon_cells_sum += horizon_cells;
        if (result.horizon.empty() && result.actions.empty()) {
            metrics_.empty_runs++;
        }
        return result;
    }

    [[nodiscard]] const PlannerDispatchMetrics &get_metrics() const {
        return metrics_;
    }

    // Включает persistent-режим (вызывается make_planner на owned-инстансе).
    void set_persistent() {
        persistent_ = true;
    }

protected:
    virtual Result get_impl(const Request &request) const = 0;

    bool persistent_ = false;
    mutable PlannerDispatchMetrics metrics_;
};

// Shared-синглтон планера по типу (persistent_==false). Один на процесс,
// thread-safe (stateless). default → FAILED_ASSERT (debug) + DefaultPlanner.
[[nodiscard]] const Planner &get_planner(PlannerType pt);

// OWNED persistent-инстанс планера по типу: «построить один раз и хранить».
// EPIBTX-цепочка → reuse внутри get(); прочие типы → owned-обёртка над
// shared-синглтоном (свежее конструирование). default-тип → FAILED_ASSERT.
[[nodiscard]] std::unique_ptr<Planner> make_planner(PlannerType pt);

// Тонкая обёртка: свежий прогон планера → horizon (для callers, которым не нужен
// persistent-инстанс). Эквивалентно get_planner(pt).get(Request{...}).horizon.
[[nodiscard]] std::vector<std::vector<ActionType>> run_planner_horizon(
        PlannerType planner_type, Robots &robots, TimePoint end_time,
        const std::vector<uint32_t> &seed, uint32_t min_plan_steps, int tick);

} // namespace straple::bridge::detail
