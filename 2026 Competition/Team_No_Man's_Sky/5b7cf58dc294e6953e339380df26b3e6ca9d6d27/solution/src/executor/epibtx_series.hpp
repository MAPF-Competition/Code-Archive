#pragma once

// Per-call (per step-boundary) серия внутренних метрик EPIBTX-солвера для
// диагностики «как работала рекурсия / что насчитал планер по тикам».
//
// Собирается под -DLORR_STATS (по дефолту ВКЛ; submission/compile.sh — OFF →
// весь sink компилируется в no-op, нулевой overhead). Worker
// (async_step_planner.cpp) на каждом boundary пушит запись; driver-hook
// (src/motion_metrics.cpp) в конце сериализует массивы в
// out.json["metrics"]["planner"]["series"], откуда кривые рисует
// scripts/metrics_viewer.html.
//
// Header-only: inline-функции с function-local static дают единый экземпляр
// sink'а во всех TU (C++17), без отдельного .cpp и правок CMake.

#include <cstdint>
#include <cstdlib>
#include <mutex>
#include <vector>

namespace straple {

struct EpibtxCallStat {
    long tick = 0;                 // sim-тик launch'а этого boundary (ось X)
    long long recursion = 0;       // суммарно рекурсивных push'ей в EPIBTX::build за boundary
    long long planned_forward = 0; // агентов с первым действием F в горизонте
    long long planned_wait = 0;    // агентов с первым действием W / пустым горизонтом
    long n_agents = 0;
    long solve_ms = 0;             // wall времени solve этого boundary
    long max_chain_depth = 0;      // макс. глубина push-chain рекурсии за boundary
    long long lns_sweeps = 0;      // полных LNS-свипов за boundary (0 у не-LNS)
    int planner_type = 0;          // static_cast<int>(PlannerType) активного планера —
                                   // задаёт namespace metrics.planner.<lowercase(type)>.*

    // Расширенная диагностика солвера за boundary (под -DLORR_STATS; иначе 0).
    // Build-исходы (видно, как часто планер не справляется под нагрузкой):
    long long build_total = 0;            // вызовов build()
    long long build_accept_first_try = 0; // accept без push-chain
    long long build_accept_via_chain = 0; // accept через push-chain
    long long build_rejected = 0;         // build вернул REJECTED
    long long build_timeout = 0;          // build прервал deadline
    // Эффективность перебора операций (accept-rate = accepted/considered):
    long long op_considered = 0;
    long long op_accepted = 0;
    // Push-chain (avg глубина = depth_sum/count):
    long long push_chain_count = 0;
    long long push_chain_depth_sum = 0;
    // Финальное состояние агентов (wait_final растёт → флот встаёт):
    long long agents_wait_final = 0;
    long long agents_move_final = 0;
    long long agents_skipped_init = 0;    // брошенных на init (forced-F не зарезервировался; gridlock)
    // Фазовые тайминги solve (мкс): локализация пика solve_ms:
    long long phase_solve_loop_us = 0;
    long long phase_cleanup_us = 0;
    long long phase_init_smart_dist_us = 0;
    // MT (PEPIBTX/PEPIBTX_LNS): суммарная работа воркеров за boundary (0 у не-MT):
    long long mt_iterations = 0;
    long long mt_chains_accepted = 0;
    double mt_committed_delta = 0.0;
};

inline std::mutex &epibtx_series_mutex() {
    static std::mutex m;
    return m;
}

inline std::vector<EpibtxCallStat> &epibtx_series_data() {
    static std::vector<EpibtxCallStat> v;
    return v;
}

// Агрегат за весь прогон (под -DLORR_STATS): пара сложений на boundary. Идёт в
// out.json["metrics"]["planner"]["epibtx"] → CSV planner.epibtx.* (внутренности
// EPIBTX-солвера, аналог ps_* для MSEPIBTX).
struct EpibtxAggregate {
    long long calls = 0;
    long long recursion_sum = 0;
    long long recursion_max = 0;
    long long planned_forward_sum = 0;
    long long planned_wait_sum = 0;
    double solve_ms_sum = 0.0;
    long solve_ms_max = 0;
    long long chain_depth_max = 0;   // макс. глубина push-chain за прогон
    long long lns_sweeps_sum = 0;    // Σ LNS-свипов (avg = /calls)
    long long lns_sweeps_max = 0;    // макс. LNS-свипов за один boundary
    int planner_type = 0;            // тип активного планера (один на прогон)

    // Σ расширенной диагностики (motion_metrics выводит avg/share = sum/...).
    long long build_total_sum = 0;
    long long build_accept_first_try_sum = 0;
    long long build_accept_via_chain_sum = 0;
    long long build_rejected_sum = 0;
    long long build_timeout_sum = 0;
    long long op_considered_sum = 0;
    long long op_accepted_sum = 0;
    long long push_chain_count_sum = 0;
    long long push_chain_depth_sum_sum = 0;
    long long agents_wait_final_sum = 0;
    long long agents_move_final_sum = 0;
    long long agents_skipped_init_sum = 0;
    double phase_solve_loop_us_sum = 0.0;
    long long phase_solve_loop_us_max = 0;
    double phase_cleanup_us_sum = 0.0;
    double phase_init_smart_dist_us_sum = 0.0;
    long long mt_iterations_sum = 0;
    long long mt_chains_accepted_sum = 0;
    double mt_committed_delta_sum = 0.0;
};

inline EpibtxAggregate &epibtx_aggregate() {
    static EpibtxAggregate a;
    return a;
}

// Регистрирует один boundary (под -DLORR_STATS): обновляет агрегат + пишет
// per-tick точку в серию (кривые). Без LORR_STATS — no-op (submission).
inline void epibtx_observe(const EpibtxCallStat &s) {
#ifdef LORR_STATS
    std::lock_guard<std::mutex> lk(epibtx_series_mutex());
    EpibtxAggregate &a = epibtx_aggregate();
    a.calls++;
    a.recursion_sum += s.recursion;
    if (s.recursion > a.recursion_max) {
        a.recursion_max = s.recursion;
    }
    a.planned_forward_sum += s.planned_forward;
    a.planned_wait_sum += s.planned_wait;
    a.solve_ms_sum += static_cast<double>(s.solve_ms);
    if (s.solve_ms > a.solve_ms_max) {
        a.solve_ms_max = s.solve_ms;
    }
    if (s.max_chain_depth > a.chain_depth_max) {
        a.chain_depth_max = s.max_chain_depth;
    }
    a.lns_sweeps_sum += s.lns_sweeps;
    if (s.lns_sweeps > a.lns_sweeps_max) {
        a.lns_sweeps_max = s.lns_sweeps;
    }
    a.build_total_sum += s.build_total;
    a.build_accept_first_try_sum += s.build_accept_first_try;
    a.build_accept_via_chain_sum += s.build_accept_via_chain;
    a.build_rejected_sum += s.build_rejected;
    a.build_timeout_sum += s.build_timeout;
    a.op_considered_sum += s.op_considered;
    a.op_accepted_sum += s.op_accepted;
    a.push_chain_count_sum += s.push_chain_count;
    a.push_chain_depth_sum_sum += s.push_chain_depth_sum;
    a.agents_wait_final_sum += s.agents_wait_final;
    a.agents_move_final_sum += s.agents_move_final;
    a.agents_skipped_init_sum += s.agents_skipped_init;
    a.phase_solve_loop_us_sum += static_cast<double>(s.phase_solve_loop_us);
    if (s.phase_solve_loop_us > a.phase_solve_loop_us_max) {
        a.phase_solve_loop_us_max = s.phase_solve_loop_us;
    }
    a.phase_cleanup_us_sum += static_cast<double>(s.phase_cleanup_us);
    a.phase_init_smart_dist_us_sum += static_cast<double>(s.phase_init_smart_dist_us);
    a.mt_iterations_sum += s.mt_iterations;
    a.mt_chains_accepted_sum += s.mt_chains_accepted;
    a.mt_committed_delta_sum += s.mt_committed_delta;
    a.planner_type = s.planner_type;  // один планер на прогон → берём последний
    epibtx_series_data().push_back(s);
#else
    (void) s;
#endif
}

} // namespace straple
