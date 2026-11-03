#pragma once

// Per-tick серия метрик executor-диспатча для диагностики «сколько агентов
// поехало / встало на каждом sim-тике». Аналог epibtx_series.hpp, но точка
// сбора — Executor::next_command (одна запись на реальный sim-тик, ПОСЛЕ
// финального head-conflict guard'а), а не step-boundary солвера.
//
// Собирается под -DLORR_STATS (по дефолту ВКЛ; submission/compile.sh — OFF →
// весь sink компилируется в no-op, нулевой overhead). next_command на каждом
// тике пушит запись; driver-hook (src/motion_metrics.cpp) в конце сериализует
// массивы в out.json["metrics"]["executor"]["series"], откуда кривые рисует
// scripts/metrics_viewer.html.
//
// Header-only: inline-функции с function-local static дают единый экземпляр
// sink'а во всех TU (C++17), без отдельного .cpp и правок CMake.

#include <cstdint>
#include <cstdlib>
#include <mutex>
#include <vector>

namespace straple {

struct ExecutorInfo {
    long tick = 0;            // sim-тик этого вызова next_command (ось X)
    long long agents_go = 0;  // агентов с командой GO (поехали) на этом тике
    long long agents_stop = 0;// агентов с командой STOP (встали / WAIT) на этом тике
    long n_agents = 0;
    int executor_type = 0;    // static_cast<int>(ExecutorType) — namespace executor.<type>.*

    // Диагностика «где/когда флот деградирует» (под -DLORR_STATS; читаются из
    // уже-имеющихся O(N) циклов, без лишних проходов):
    long headguard_rewrites = 0; // GO→STOP, перебитых head-conflict guard'ом на тике
    long long agents_in_delay = 0; // агентов в симуляторном delay (system_states.delay)
    long long agents_stuck = 0;  // агентов с consecutive_stuck >= порога (soft-deadlock)
};

inline std::mutex &executor_series_mutex() {
    static std::mutex m;
    return m;
}

inline std::vector<ExecutorInfo> &executor_series_data() {
    static std::vector<ExecutorInfo> v;
    return v;
}

// Агрегат за весь прогон (под -DLORR_STATS): пара сложений на тик. Идёт в
// out.json["metrics"]["executor"] → CSV executor.* (поведение диспатча по
// тикам, аналог planner.epibtx.* для EPIBTX-солвера).
struct ExecutorAggregateInfo {
    long long calls = 0;
    int executor_type = 0;          // тип активного executor'а (один на прогон)
    long long agents_go_sum = 0;
    long long agents_go_max = 0;
    long long agents_stop_sum = 0;
    long long agents_stop_max = 0;
    long long n_agents_max = 0;

    long long headguard_rewrites_sum = 0;
    long long headguard_rewrites_max = 0;
    long long agents_in_delay_sum = 0;
    long long agents_in_delay_max = 0;
    long long agents_stuck_sum = 0;
    long long agents_stuck_max = 0;
};

inline ExecutorAggregateInfo &executor_aggregate() {
    static ExecutorAggregateInfo a;
    return a;
}

// Регистрирует один sim-тик (под -DLORR_STATS): обновляет агрегат + пишет
// per-tick точку в серию (кривые). Без LORR_STATS — no-op (submission).
inline void executor_observe(const ExecutorInfo &s) {
#ifdef LORR_STATS
    std::lock_guard<std::mutex> lk(executor_series_mutex());
    ExecutorAggregateInfo &a = executor_aggregate();
    a.calls++;
    a.executor_type = s.executor_type;  // один executor на прогон → берём последний
    a.agents_go_sum += s.agents_go;
    if (s.agents_go > a.agents_go_max) {
        a.agents_go_max = s.agents_go;
    }
    a.agents_stop_sum += s.agents_stop;
    if (s.agents_stop > a.agents_stop_max) {
        a.agents_stop_max = s.agents_stop;
    }
    if (s.n_agents > a.n_agents_max) {
        a.n_agents_max = s.n_agents;
    }
    a.headguard_rewrites_sum += s.headguard_rewrites;
    if (s.headguard_rewrites > a.headguard_rewrites_max) {
        a.headguard_rewrites_max = s.headguard_rewrites;
    }
    a.agents_in_delay_sum += s.agents_in_delay;
    if (s.agents_in_delay > a.agents_in_delay_max) {
        a.agents_in_delay_max = s.agents_in_delay;
    }
    a.agents_stuck_sum += s.agents_stuck;
    if (s.agents_stuck > a.agents_stuck_max) {
        a.agents_stuck_max = s.agents_stuck;
    }
    executor_series_data().push_back(s);
#else
    (void) s;
#endif
}

} // namespace straple
