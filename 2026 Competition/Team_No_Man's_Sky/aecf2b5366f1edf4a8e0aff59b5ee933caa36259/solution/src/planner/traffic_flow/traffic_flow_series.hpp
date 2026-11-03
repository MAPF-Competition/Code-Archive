#pragma once

// Per-cycle серия TrafficFlow guide-сервиса: время работы compute-цикла (ms),
// сколько guide-путей перестроено из кандидатов, упёрлись ли в deadline,
// отставание guide от текущего тика (релевантность — насколько поле «свежее»),
// доля агентов, стоящих на своём guide-пути (следование). Наполняется раз в
// compute-цикл (boundary) из TrafficFlow::compute_presence.
//
// Собирается под -DLORR_STATS (submission — no-op, ни записи, ни оверхеда).
// Driver-hook (src/motion_metrics.cpp) сериализует массивы в
// out.json["metrics"]["trafficFlow"]["series"], кривые подхватывает
// scripts/viewer.html отдельной плашкой «trafficFlow».
//
// Header-only: function-local static'и дают единый экземпляр во всех TU.

#include <mutex>
#include <vector>


namespace straple {

struct TflowSeriesSample {
    long tick = 0;             // sim-тик цикла (ось X)
    double compute_ms = 0.0;   // время compute_presence, мс
    long rebuilt = 0;          // guide-путей перестроено за цикл
    long candidates = 0;       // enabled-агентов — кандидатов на перестройку
    long timed_out = 0;        // 1 → цикл упёрся в deadline (не всё перестроено)
    double lag_avg = 0.0;      // средний возраст guide (tick − last_rebuilt_tick), тиков
    long lag_max = 0;          // макс возраст guide, тиков (худший «протухший» путь)
    double on_path_frac = 0.0; // доля агентов, чья позиция ∈ своему guide-пути (0..1)
    double path_len_avg = 0.0; // средняя длина guide-пути (клеток)
};

inline std::mutex &tflow_series_mutex() {
    static std::mutex m;
    return m;
}

inline std::vector<TflowSeriesSample> &tflow_series_data() {
    static std::vector<TflowSeriesSample> v;
    return v;
}

// Записать сэмпл цикла TrafficFlow. Под LORR_STATS; submission — no-op.
inline void tflow_series_note(const TflowSeriesSample &sample) {
#ifdef LORR_STATS
    std::lock_guard<std::mutex> lk(tflow_series_mutex());
    tflow_series_data().push_back(sample);
#else
    (void) sample;
#endif
}

inline void tflow_series_reset() {
    std::lock_guard<std::mutex> lk(tflow_series_mutex());
    tflow_series_data().clear();
}

} // namespace straple
