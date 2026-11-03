#pragma once

#include <string>

// Bench-only пространственный traffic-heatmap. Вызывается из driver.cpp СРАЗУ
// после saveResults() (и только если выставлен env LORR_HEATMAP): пере-читает
// только что записанный out.json, реконструирует траекторию каждого агента из
// start[] + actualPaths по модели ActionModelWithRotate (counter/max_counter,
// как scripts/analyze_run.py::accumulate_traffic_heatmaps) и дописывает в тот же
// файл per-cell счётчики под ключом "heatmap":
//   heatmap = { rows, cols, agents, makespan, max_counter,
//               names:[visit,wait,forward,rotate],
//               walls:[[0/1]], visit:[[..]], wait:[[..]], forward:[[..]],
//               rotate:[[..]] }
// Визуализацию (PNG) делает scripts/benchmark.py из этого поля.
//
// Зачем в C++ (а не python-analyze): heatmap считается за один проход по
// actualPaths без повторной загрузки/парсинга на стороне python, и кладётся
// прямо в out.json — единый источник для benchmark.py.
//
// driver.cpp — unmodifiable-на-eval (затирается), поэтому хук работает только на
// bench-билде; на eval heatmap не пишется (LORR_HEATMAP там не выставляется, да
// и diagnostics там не нужны). Логика — здесь (modifiable-файл), driver.cpp
// только зовёт.
class Grid;

namespace straple {

// Никогда не кидает и не валит прогон (всё в try/catch). Если out.json нет / нет
// actualPaths (outputScreen>2) / grid пуст — тихо выходит.
void append_heatmap(const std::string &out_json_path, const Grid &grid);

// Movement-heatmap (stuck/badness ПО ТИКАМ). Вызывается из driver.cpp после
// saveResults() при выставленном env LORR_EPIBTX_STUCK_DUMP: реконструирует
// траектории агентов из out.json["actualPaths"] (как append_heatmap) и строит
// ПОТИКОВУЮ карту застреваний — на каждом тике клетки, где агент ждёт (action
// W/T), получают +1, поле затухает по decay-EMA (LORR_EPIBTX_STUCK_DUMP_DECAY,
// default 0.9). Snapshot'ы (раз в LORR_EPIBTX_STUCK_DUMP_EVERY тиков, default 1)
// дописываются в тот же out.json под ключом "movementHeatmap":
//   movementHeatmap = { rows, cols, max,
//                       frames: [ {tick, cells:[[cell0, value], ...]}, ... ] }
// cell0 — 0-based row-major (= row*cols+col). Визуализирует scripts/viewer.html.
//
// Считается ОФЛАЙН из реального исполнения (а не из online-структуры
// straple::MovementHeatmap) — та живёт в планировщике и в режиме STEP не
// наполняется (см. movement_heatmap.hpp). actualPaths же отражают фактические
// простои и доступны всегда. Никогда не кидает; нет actualPaths — тихо выходит.
void append_movement_heatmap(const std::string &out_json_path, const Grid &grid);

// Guide-пути TrafficFlow follow-service ПО ТИКАМ для scripts/viewer.html.
// Вызывается из driver.cpp после saveResults() при env LORR_TFLOW_DUMP: читает
// накопленный за прогон straple::get_guide_path_log() (per-boundary снимки
// guide-путей, ≤10 клеток на агента, наполняется на STEP-worker'е при
// tflow_follow+tflow_dump) и дописывает в out.json ключ "guidePaths":
//   guidePaths = { rows, cols, agents,
//                  frames: [ {tick, paths:[[cell0, cell0, ...], ...]}, ... ] }
// cell0 — 0-based row-major (= row*cols+col), как movementHeatmap; paths[a] —
// последовательность клеток guide-пути агента a (пустая, если пути нет). Виджет
// во viewer.html рисует русло выбранного агента поверх его траектории. Никогда
// не кидает; если лог пуст / нет out.json — тихо выходит.
// Под LORR_STATS (как guide_path_log) → в submission (LORR_STATS=OFF) не компилируется.
#ifdef LORR_STATS
void append_guide_paths(const std::string &out_json_path, const Grid &grid);
#endif // LORR_STATS

} // namespace straple
