#include "predict_quality_sink.hpp"

#include <utils/log.hpp>

#include <cstdio>
#include <cstdlib>
#include <mutex>
#include <string>


namespace straple {
namespace predict_quality {

namespace {

// Sidecar NDJSON-файл с per-round записями predict-quality. Открывается
// лениво на первом record_round, путь берём так:
//   1. LORR_PREDICT_NDJSON, если задан явно;
//   2. иначе "<LORR_OUT_JSON>.predict.ndjson", если задан LORR_OUT_JSON
//      (его выставляет scripts/benchmark.py, зеркалит CLI -o lifelong'а).
//
// Почему NDJSON, а не модификация out.json напрямую:
//   - src/driver.cpp завершается через `_exit(0)` (не `exit`), поэтому
//     std::atexit-handlers НЕ срабатывают и записать аккумулированное
//     состояние «один раз в конце» неоткуда.
//   - Per-round overwrite полного out.json дорог на iron / fulfill-A
//     (десятки MB JSON на каждом из тысяч round'ов).
//   - Append-only NDJSON — O(1) per round, ~80 bytes, минимальный hot-path
//     overhead. Merge в out.json делает scripts/benchmark.py post-run
//     (вкладывает массивы как predictCompared / predictPosMiss / etc — по
//     аналогии с plannerTimes / executorTimes из CompetitionSystem.cpp).
struct SinkState {
    std::mutex mtx;
    bool resolved = false;
    bool active = false;
    FILE *fp = nullptr;
    std::string path;
};

SinkState &sink_state() {
    static SinkState s;
    return s;
}

void resolve_path_locked(SinkState &s) {
    if (s.resolved) {
        return;
    }
    s.resolved = true;
    const char *explicit_path = std::getenv("LORR_PREDICT_NDJSON");
    if (explicit_path != nullptr && explicit_path[0] != '\0') {
        s.path = explicit_path;
    } else {
        const char *out_json = std::getenv("LORR_OUT_JSON");
        if (out_json == nullptr || out_json[0] == '\0') {
            return;// никуда не писать
        }
        s.path = std::string(out_json) + ".predict.ndjson";
    }
    s.fp = std::fopen(s.path.c_str(), "w");
    if (s.fp == nullptr) {
        LOG(EXEC, WARN, "[predict_quality] WARN: failed to open ", s.path, " for predict-sink");
        return;
    }
    s.active = true;
    LOG(EXEC, DEBUG, "[predict_quality] writing per-round NDJSON to ", s.path);
}

} // namespace


void record_round(int system_timestep,
                  int agents_total,
                  int compared,
                  int pos_miss,
                  int ori_miss,
                  int node_miss,
                  long long manhattan_sum,
                  int manhattan_max,
                  int worst_agent) {
    SinkState &s = sink_state();
    std::lock_guard<std::mutex> guard(s.mtx);
    resolve_path_locked(s);
    if (!s.active || s.fp == nullptr) {
        return;
    }
    const double mh_avg = compared > 0
            ? static_cast<double>(manhattan_sum) / static_cast<double>(compared)
            : 0.0;
    // Минимальный JSON-формат: ровно поля, которые читает benchmark.py для
    // переноса в out.json. Все cheap-int'ы + один double (mh_avg).
    std::fprintf(s.fp,
            "{\"t\":%d,\"N\":%d,\"cmp\":%d,\"pos\":%d,\"ori\":%d,\"node\":%d,"
            "\"mh_avg\":%.6f,\"mh_max\":%d,\"worst\":%d}\n",
            system_timestep, agents_total, compared, pos_miss, ori_miss,
            node_miss, mh_avg, manhattan_max, worst_agent);
    // src/driver.cpp завершается через `_exit(0)` — он не вызывает atexit'ы и
    // не делает stdio cleanup, поэтому буферизованные строки потерялись бы.
    // Fflush каждого round'а — один write() на ~80 байт = ~10us на SSD,
    // незаметно в planning round'е (~250-5000ms бюджет).
    std::fflush(s.fp);
}

} // namespace predict_quality
} // namespace straple
