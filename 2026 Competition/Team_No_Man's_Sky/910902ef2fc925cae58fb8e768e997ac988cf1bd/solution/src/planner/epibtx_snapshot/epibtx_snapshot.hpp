#pragma once

#include <environment/robot.hpp>

#include <cstdint>
#include <string>
#include <utility>
#include <vector>


namespace straple {

// Оффлайн-стенд EPIBTX (EPIBTX / EPIBTX_LNS / PEPIBTX_LNS2). Реальный прогон
// lifelong дампит вход планера на сэмплированных тиках; standalone-бинарь
// epibtx_replay пересобирает то же состояние и гоняет планер, сверяя score.
//
// СХЕМА (per-scenario dir = LORR_EPIBTX_SNAPSHOT_DIR):
//   env.json          — СТАТИКА сценария, пишется ОДИН раз: map / gg / map_type /
//                       guidance / config(LORR_*) / planner_type / num_agents.
//   snap_t<tick>.json — ПЕР-ТИК: только { tick, budget_ms, ref_score, robots[] }.
// Так map+GG (для warehouse GG ~3 МБ) не дублируются в каждый тик, а replay
// строит Graph+HeuristicMatrix ОДИН раз на сценарий (sync union таргетов всех
// тиков) и переиспользует на всех тиках — иначе HM пересобиралась бы 100 раз.
//
// Воспроизводимость: для flagship-конфига smart_dist = чистая статическая HM
// (динамические слои dijkstra/congestion/stuck/tflow/compress по дефолту off),
// поэтому {map, gg, map_type, config, robots} → бит-в-бит score. Конфиг
// воспроизводится через захваченные LORR_* (replay setenv до чтения config).
//
// Dump env-gated (default OFF → flagship байт-в-байт):
//   LORR_EPIBTX_SNAPSHOT_DUMP=1      — включить.
//   LORR_EPIBTX_SNAPSHOT_DIR=<dir>   — каталог (default "agents_snapshots").
//   LORR_EPIBTX_SNAPSHOT_EVERY=N     — один снимок на каждые N тиков (bucket, def 50).
//   LORR_EPIBTX_SNAPSHOT_TICKS=a,b,c — явный список тиков (перекрывает EVERY).
//   LORR_EPIBTX_SNAPSHOT_MAX=N       — максимум снимков за процесс (def 50).

constexpr int kEpibtxSnapshotFormatVersion = 2;

struct SnapshotRobot {
    uint32_t cell = 0;// 1-based pos cell (robots[r].pos.get_pos())
    uint32_t dir = 0;
    uint32_t task_id = static_cast<uint32_t>(-1);
    uint32_t target = 0;
    std::vector<uint32_t> targets;
    bool task_opened = false;
    uint32_t priority = static_cast<uint32_t>(-1);
    int move_phase = 3;// ActionType (WAIT == 3)
    int primitive_progress = 0;
    int primitive_duration = 0;
    bool in_delay = false;
    int delay_prefix_ticks = 0;
};

// Статика сценария (env.json) — одинакова для всех тиков.
struct EpibtxEnv {
    int format_version = kEpibtxSnapshotFormatVersion;
    std::string planner_type;
    std::string map_type;
    int rows = 0;
    int cols = 0;
    std::vector<int> map;// row-major, 0 free / 1 obstacle
    bool guidance_enabled = false;
    std::string gg;// сериализованный GraphGuidance (operator<<)
    int num_agents = 0;
    std::vector<std::pair<std::string, std::string>> env;// захваченные LORR_*
};

// Состояние одного тика (snap_t<tick>.json).
struct EpibtxTick {
    int tick = 0;
    long long budget_ms = 0;
    double ref_score = 0.0;
    std::vector<SnapshotRobot> robots;
};

// ── Dump side (вызывается из executor'а / planner_dispatch) ──
[[nodiscard]] bool epibtx_snapshot_dump_enabled();

// Должен ли тик быть задампен (EVERY bucket / TICKS / MAX). Стейтфул; звать
// только при enabled.
[[nodiscard]] bool epibtx_snapshot_should_dump(int tick);

// Пишет env.json (один раз на каталог) + snap_t<tick>.json.
void epibtx_dump_snapshot(const Robots &robots, int tick, long long budget_ms,
                          double ref_score, const char *planner_type);

// ── Replay side (вызывается из tools/epibtx_replay.cpp) ──
[[nodiscard]] EpibtxEnv epibtx_load_env(const std::string &path);
[[nodiscard]] EpibtxTick epibtx_load_tick(const std::string &path);

// Пересобирает глобалы straple (map_type, map, gg, graph, hm, operations,
// operations_map) из env.json. HM-строки НЕ строит — это делает
// epibtx_sync_targets() один раз для union таргетов всех тиков.
// ВАЖНО: вызывающий обязан setenv() переменные env.env ДО этого вызова.
void epibtx_rebuild_globals(const EpibtxEnv &env);

// Строит/догружает HM-строки для целевых клеток (1-based), дедуплицируя.
// Для Kind::Precomputed — no-op. Зовётся один раз с union всех тиков.
void epibtx_sync_targets(const std::vector<uint32_t> &targets);

// Заполняет Robots (size == tick.robots) из снимка тика.
void epibtx_fill_robots(const EpibtxTick &tick, Robots &robots);

} // namespace straple
