#pragma once

// Per-tick серия метрик ОКРУЖЕНИЯ для диагностики «что физически творилось на
// карте на каждом sim-тике»: сколько агентов реально в движении, сколько стоят,
// сколько разных клеток занято. Аналог epibtx_series.hpp / executor_series.hpp,
// но снимок берётся со СТОРОНЫ environment (env->system_states — реальное
// физическое состояние агентов), а не с executor-команд GO/STOP и не со
// step-boundary солвера. Точка съёма — Executor::next_command, один снимок на
// реальный sim-тик (см. environment_observe_tick ниже).
//
// Собирается под -DLORR_STATS (по дефолту ВКЛ; submission/compile.sh — OFF →
// весь sink компилируется в no-op, нулевой overhead). На каждом тике пушится
// запись; driver-hook (src/motion_metrics.cpp) в конце сериализует массивы в
// out.json["metrics"]["environment"]["series"], откуда кривые рисует
// scripts/metrics_viewer.html.
//
// Header-only: inline-функции с function-local static дают единый экземпляр
// sink'а во всех TU (C++17), без отдельного .cpp и правок CMake.

#include "SharedEnv.h"
#include "States.h"
#include "common.h"

#include <cstdint>
#include <cstdlib>
#include <mutex>
#include <vector>

namespace straple {

struct environmentCallStat {
    long tick = 0;               // sim-тик этого снимка (system_timestep, ось X)
    long long agents_moving = 0; // агентов с реальным действием (FW/CR/CCR) в current_action
    long long agents_waiting = 0;// агентов без движения (W / NA / нет состояния)
};

inline std::mutex &environment_series_mutex() {
    static std::mutex m;
    return m;
}

inline std::vector<environmentCallStat> &environment_series_data() {
    static std::vector<environmentCallStat> v;
    return v;
}

// Агрегат за весь прогон (под -DLORR_STATS): пара сложений на тик. Идёт в
// out.json["metrics"]["environment"] → CSV environment.* (физическое поведение
// карты по тикам, аналог executor.* для executor-диспатча).
struct environmentAggregate {
    long long calls = 0;
    long long agents_moving_sum = 0;
    long long agents_moving_max = 0;
    long long agents_waiting_sum = 0;
    long long agents_waiting_max = 0;
};

inline environmentAggregate &environment_aggregate() {
    static environmentAggregate a;
    return a;
}

// Регистрирует один sim-тик (под -DLORR_STATS): обновляет агрегат + пишет
// per-tick точку в серию (кривые). Без LORR_STATS — no-op (submission).
inline void environment_observe(const environmentCallStat &s) {
#ifdef LORR_STATS
    std::lock_guard<std::mutex> lk(environment_series_mutex());
    environmentAggregate &a = environment_aggregate();
    a.calls++;
    a.agents_moving_sum += s.agents_moving;
    if (s.agents_moving > a.agents_moving_max) {
        a.agents_moving_max = s.agents_moving;
    }
    a.agents_waiting_sum += s.agents_waiting;
    if (s.agents_waiting > a.agents_waiting_max) {
        a.agents_waiting_max = s.agents_waiting;
    }
    environment_series_data().push_back(s);
#else
    (void) s;
#endif
}

// Снимает один per-tick снимок физического состояния окружения из
// env->system_states и регистрирует его через environment_observe. Отдельная
// функция (а не inline-блок в executor_dispatch.cpp) — чтобы инструментировать
// диспатч ровно одной строкой вызова, не конфликтуя с executor-инструментацией
// в том же файле. Под -DLORR_STATS — O(N) проход по агентам (одно множество для
// distinct-клеток); без флага — no-op (environment_observe сам пустой).
inline void environment_observe_tick(const SharedEnvironment *env) {
#ifdef LORR_STATS
    if (env == nullptr) {
        return;
    }
    environmentCallStat stat;
    stat.tick = static_cast<long>(env->system_timestep);
    const size_t agent_count = env->system_states.size();
    for (size_t i = 0; i < agent_count; i++) {
        const State &s = env->system_states[i];
        const bool moving = s.current_action == Action::FW ||
                            s.current_action == Action::CR ||
                            s.current_action == Action::CCR;
        if (moving) {
            stat.agents_moving++;
        } else {
            stat.agents_waiting++;
        }
    }
    environment_observe(stat);
#else
    (void) env;
#endif
}

} // namespace straple
