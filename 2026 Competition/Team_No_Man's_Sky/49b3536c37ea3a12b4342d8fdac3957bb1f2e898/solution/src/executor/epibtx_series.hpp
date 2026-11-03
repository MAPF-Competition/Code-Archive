#pragma once

// Per-call (per step-boundary) статистика EPIBTX-солвера для диагностики «как
// работала рекурсия / что насчитал планер по тикам».
//
// Структуры названы по алгоритму + Info:
//   EpibtxInfo          — база (всё, что считает любой EPIBTX-солвер за boundary).
//   EpibtxLnsInfo       — надстройка LNS (EPIBTX_LNS): только при EpibtxInfo::is_lns.
//   EpibtxAggregateInfo / EpibtxLnsAggregateInfo — агрегаты за весь прогон.
//
// Все тайминги — в МИЛЛИСЕКУНДАХ (double) с суффиксом *_time_ms.
// n_agents — скаляр (одно число на прогон), сериализуется в metrics.planner.<type>.*,
// а не как плоская кривая в series.
//
// Собирается под -DLORR_STATS (по дефолту ВКЛ; submission/compile.sh — OFF → весь
// sink компилируется в no-op, нулевой overhead). Worker (async_step_planner.cpp) и
// sync-путь (executor_dispatch.cpp) на каждом boundary заполняют и пушат запись;
// driver-hook (src/motion_metrics.cpp) в конце сериализует массивы в
// out.json["metrics"]["planner"][<type>]["series"], откуда кривые рисует
// scripts/viewer.html.
//
// Header-only: inline-функции с function-local static дают единый экземпляр sink'а
// во всех TU (C++17), без отдельного .cpp и правок CMake.

#include <array>
#include <cstdint>
#include <cstdlib>
#include <mutex>
#include <vector>

namespace straple {

// MT-диагностика PEPIBTX/PEPIBTX_LNS (движок PEPIBTX_LNS2::solve_mt) за boundary:
// суммарная работа воркеров + судьба chain'ов (отброс = потерянная работа) +
// раунды construction-фазы. У не-MT планеров (и при single-thread fallback
// K<=1 / reservation_mode=1) все поля нулевые и в out.json не сериализуются.
struct EpibtxMtInfo {
    long long iterations = 0;        // Σ итераций воркеров (попыток chain)
    long long chains_accepted = 0;   // Σ chain'ов, дошедших до commit-попытки
    long long commits_ok = 0;        // Σ успешных commit'ов
    long long commits_failed = 0;    // Σ commit'ов, отклонённых consistency-чеком
    long long commits_noop = 0;      // Σ пустых commit'ов (re-place в тот же op — работа впустую)
    long long claim_busy = 0;        // Σ отказов CAS-claim агента (конкуренция)
    long long overlay_overflows = 0; // Σ chain'ов, отброшенных переполнением overlay
    long long stale_aborts = 0;      // Σ chain'ов, отброшенных stale-base
    long long cluster_attempts = 0;  // Σ попыток MT-cluster-destroy
    long long cluster_commits = 0;   // Σ кластерных коммитов, изменивших состояние
    long long rounds = 0;            // раундов construction-фазы этого solve_mt
    long long workers = 0;           // число воркеров (0 = MT не запускался)
    double committed_delta = 0.0;    // Σ закоммиченного прироста score
    double construct_time_ms = 0.0;  // wall-время construction-фазы
    double lns_time_ms = 0.0;        // wall-время MT-LNS-фазы

    // ALNS-операторы MT-LNS-фазы (LORR_PEPIBTX_ALNS): куда воркеры потратили
    // попытки и какие операторы реально двигают состояние/score. Индексы:
    // [0]=replace [1]=gap [2]=stuck [3]=hot [4]=cluster. Нули при ALNS off.
    static constexpr uint32_t kAlnsOps = 5;
    std::array<long long, kAlnsOps> alns_attempts{}; // попыток оператора
    std::array<long long, kAlnsOps> alns_wrote{};    // коммитов, изменивших состояние
    std::array<double, kAlnsOps> alns_delta{};       // Σ закоммиченной score-дельты
    std::array<double, kAlnsOps> alns_time_ms{};     // Σ wall-времени оператора
};

// Надстройка LNS поверх базы EpibtxInfo: дополнительная статистика, осмысленная
// только для планеров семейства *_LNS (EpibtxInfo::is_lns). У plain EPIBTX все поля
// нулевые и в out.json не сериализуются.
struct EpibtxLnsInfo {
    long long sweeps = 0;           // полных LNS-свипов за boundary
    long long sweeps_accepted = 0;  // свипов, принявших улучшение (accepted/sweeps = success rate)
    long long recursion = 0;        // рекурсивных push'ей внутри LNS-перестроек
    double    solve_time_ms = 0.0;  // время LNS-фазы за boundary
};

struct EpibtxInfo {
    long tick = 0;                 // sim-тик launch'а этого boundary (ось X)
    int  planner_type = 0;         // static_cast<int>(PlannerType) → namespace metrics.planner.<lowercase(type)>.*
    bool is_lns = false;           // планер семейства *_LNS → сериализовать lns-блок

    long long recursion = 0;       // суммарно рекурсивных push'ей в EPIBTX::build за boundary
    long long planned_forward = 0; // агентов с первым действием F в горизонте
    long long planned_wait = 0;    // агентов с первым действием W / пустым горизонтом
    long max_chain_depth = 0;      // макс. глубина push-chain рекурсии за boundary

    // Build-исходы (видно, как часто планер не справляется под нагрузкой):
    long long build_total = 0;
    long long build_accept_first_try = 0;
    long long build_accept_via_chain = 0;
    long long build_rejected = 0;
    long long build_timeout = 0;
    // Эффективность перебора операций (accept-rate = accepted/considered):
    long long op_considered = 0;
    long long op_accepted = 0;
    // Push-chain (avg глубина = depth_sum/count):
    long long push_chain_count = 0;
    long long push_chain_depth_sum = 0;
    // Финальное состояние агентов (wait_final растёт → флот встаёт):
    long long agents_wait_final = 0;
    long long agents_move_final = 0;
    long long agents_skipped_init = 0;

    // Тайминги solve этого boundary (мс). Источник — фазовые μs-таймеры солвера / 1000.
    double solve_time_ms = 0.0;            // время основного solve-цикла
    double preprocess_time_ms = 0.0;       // вся per-solve preprocess (clear: чистка+построение ДО solve-цикла)
    double cleanup_time_ms = 0.0;
    double init_smart_dist_time_ms = 0.0;

    // MT (PEPIBTX/PEPIBTX_LNS): работа воркеров за boundary (нули у не-MT):
    EpibtxMtInfo mt;

    // Надстройка LNS (заполняется/сериализуется только при is_lns):
    EpibtxLnsInfo lns;

    // Скаляр (НЕ кривая): общее число агентов. Сериализуется как одно число
    // metrics.planner.<type>.n_agents, а не плоской series-колонкой.
    long n_agents = 0;
};

inline std::mutex &epibtx_series_mutex() {
    static std::mutex m;
    return m;
}

inline std::vector<EpibtxInfo> &epibtx_series_data() {
    static std::vector<EpibtxInfo> v;
    return v;
}

// Агрегат MT-диагностики за прогон (avg = sum/calls на стороне сериализатора).
struct EpibtxMtAggregateInfo {
    long long iterations_sum = 0;
    long long chains_accepted_sum = 0;
    long long commits_ok_sum = 0;
    long long commits_failed_sum = 0;
    long long commits_noop_sum = 0;
    long long claim_busy_sum = 0;
    long long overlay_overflows_sum = 0;
    long long stale_aborts_sum = 0;
    long long cluster_attempts_sum = 0;
    long long cluster_commits_sum = 0;
    long long rounds_sum = 0;
    long long rounds_max = 0;
    long long workers_max = 0;
    double committed_delta_sum = 0.0;
    double construct_time_ms_sum = 0.0;
    double lns_time_ms_sum = 0.0;
    std::array<long long, EpibtxMtInfo::kAlnsOps> alns_attempts_sum{};
    std::array<long long, EpibtxMtInfo::kAlnsOps> alns_wrote_sum{};
    std::array<double, EpibtxMtInfo::kAlnsOps> alns_delta_sum{};
    std::array<double, EpibtxMtInfo::kAlnsOps> alns_time_ms_sum{};
};

// Агрегат LNS-надстройки за прогон (avg = sum/calls на стороне сериализатора).
struct EpibtxLnsAggregateInfo {
    long long sweeps_sum = 0;
    long long sweeps_max = 0;
    long long sweeps_accepted_sum = 0;
    long long recursion_sum = 0;
    double    solve_time_ms_sum = 0.0;
};

// Агрегат за весь прогон (под -DLORR_STATS): пара сложений на boundary. Идёт в
// out.json["metrics"]["planner"][<type>] → CSV planner.<type>.* (внутренности
// EPIBTX-солвера).
struct EpibtxAggregateInfo {
    long long calls = 0;
    int planner_type = 0;            // тип активного планера (один на прогон)
    bool is_lns = false;
    long long recursion_sum = 0;
    long long recursion_max = 0;
    long long planned_forward_sum = 0;
    long long planned_wait_sum = 0;
    double solve_time_ms_sum = 0.0;
    double solve_time_ms_max = 0.0;
    long long chain_depth_max = 0;   // макс. глубина push-chain за прогон
    long n_agents_max = 0;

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
    double preprocess_time_ms_sum = 0.0;
    double cleanup_time_ms_sum = 0.0;
    double init_smart_dist_time_ms_sum = 0.0;

    EpibtxMtAggregateInfo mt;
    EpibtxLnsAggregateInfo lns;
};

inline EpibtxAggregateInfo &epibtx_aggregate() {
    static EpibtxAggregateInfo a;
    return a;
}

// Регистрирует один boundary (под -DLORR_STATS): обновляет агрегат + пишет
// per-tick точку в серию (кривые). Без LORR_STATS — no-op (submission).
inline void epibtx_observe(const EpibtxInfo &s) {
#ifdef LORR_STATS
    std::lock_guard<std::mutex> lk(epibtx_series_mutex());
    EpibtxAggregateInfo &a = epibtx_aggregate();
    a.calls++;
    a.recursion_sum += s.recursion;
    if (s.recursion > a.recursion_max) {
        a.recursion_max = s.recursion;
    }
    a.planned_forward_sum += s.planned_forward;
    a.planned_wait_sum += s.planned_wait;
    a.solve_time_ms_sum += s.solve_time_ms;
    if (s.solve_time_ms > a.solve_time_ms_max) {
        a.solve_time_ms_max = s.solve_time_ms;
    }
    if (s.max_chain_depth > a.chain_depth_max) {
        a.chain_depth_max = s.max_chain_depth;
    }
    if (s.n_agents > a.n_agents_max) {
        a.n_agents_max = s.n_agents;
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
    a.preprocess_time_ms_sum += s.preprocess_time_ms;
    a.cleanup_time_ms_sum += s.cleanup_time_ms;
    a.init_smart_dist_time_ms_sum += s.init_smart_dist_time_ms;
    a.mt.iterations_sum += s.mt.iterations;
    a.mt.chains_accepted_sum += s.mt.chains_accepted;
    a.mt.commits_ok_sum += s.mt.commits_ok;
    a.mt.commits_failed_sum += s.mt.commits_failed;
    a.mt.commits_noop_sum += s.mt.commits_noop;
    a.mt.claim_busy_sum += s.mt.claim_busy;
    a.mt.overlay_overflows_sum += s.mt.overlay_overflows;
    a.mt.stale_aborts_sum += s.mt.stale_aborts;
    a.mt.cluster_attempts_sum += s.mt.cluster_attempts;
    a.mt.cluster_commits_sum += s.mt.cluster_commits;
    a.mt.rounds_sum += s.mt.rounds;
    if (s.mt.rounds > a.mt.rounds_max) {
        a.mt.rounds_max = s.mt.rounds;
    }
    if (s.mt.workers > a.mt.workers_max) {
        a.mt.workers_max = s.mt.workers;
    }
    a.mt.committed_delta_sum += s.mt.committed_delta;
    a.mt.construct_time_ms_sum += s.mt.construct_time_ms;
    a.mt.lns_time_ms_sum += s.mt.lns_time_ms;
    for (uint32_t op = 0; op < EpibtxMtInfo::kAlnsOps; op++) {
        a.mt.alns_attempts_sum[op] += s.mt.alns_attempts[op];
        a.mt.alns_wrote_sum[op] += s.mt.alns_wrote[op];
        a.mt.alns_delta_sum[op] += s.mt.alns_delta[op];
        a.mt.alns_time_ms_sum[op] += s.mt.alns_time_ms[op];
    }
    a.planner_type = s.planner_type;  // один планер на прогон → берём последний
    a.is_lns = s.is_lns;
    if (s.is_lns) {
        a.lns.sweeps_sum += s.lns.sweeps;
        if (s.lns.sweeps > a.lns.sweeps_max) {
            a.lns.sweeps_max = s.lns.sweeps;
        }
        a.lns.sweeps_accepted_sum += s.lns.sweeps_accepted;
        a.lns.recursion_sum += s.lns.recursion;
        a.lns.solve_time_ms_sum += s.lns.solve_time_ms;
    }
    epibtx_series_data().push_back(s);
#else
    (void) s;
#endif
}

} // namespace straple
