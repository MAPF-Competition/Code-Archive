// Бенчмарк HeuristicMatrix — две секции замеров на каждой карте:
//
// SECTION 1 — build_row median (Dial vs heap-Дейкстра).
//   Для каждой карты × {disable, enable, [grid]} прогоняем N построений
//   одной строки (`HeuristicMatrix::build_row` через `Kind::Lazy + add_target`)
//   и сравниваем с heap-baseline (`std::priority_queue<pair<dist,node>>`,
//   ровно та реализация, что жила в `build_row` до перехода на Dial).
//   Печатаем median µs обеих реализаций и speedup. Disable = веса 1 → BFS-ветка
//   build_row; enable = `GraphGuidance(MapType, Map)` (реальная серверная
//   конфигурация); grid = искусственный `set_grid()` с max_weight≈200 — это
//   стресс-тест Dial-ветки в экстремальном режиме (включается `--include-grid`).
//
// SECTION 2 — Construct + get() стресс.
//   Для каждой карты × {disable, enable}:
//     * MapType инферится по basename (`infer_map_type` — реплика
//       bridge::detail::infer_map_type_from_map_basename).
//     * Kind выбирается по политике init_hm(): GAME/IRON_HARVEST → Lazy,
//       при F > heuristic_matrix.manhattan_fallback_cells → Manhattan,
//       остальное → Precomputed.
//     * `ctor (ms)` — вызов конструктора `HeuristicMatrix(graph, kind)`
//       (Precomputed = вся параллельная пред-постройка матрицы; Lazy/Manhattan
//       ≈ 0).
//     * `get (M/s)` / `ns/op` — стресс-тест N миллионов случайных пар
//       (source_node, target_pos). Lazy сначала прогревает 100 случайных
//       таргетов через sync_targets, чтобы get() возвращал реальные дистанции,
//       а не kLazyNotBuiltDist. Manhattan get() работает на любой паре.
//
// Параллелизм для Section 2 (Precomputed-конструктор + Lazy sync_targets):
// `--parallel N` пробрасывается в Config через env LORR_THREADS до первого
// `get_config()`. На сервере: `--parallel 32`. Section 1 (Dial vs heap)
// однопоточная — она меряет одну строку.
//
// Запуск:
//   ./build/heuristic_matrix_benchmark [options]
//     --parallel N           (default 1; on server use 32)
//     --base-dir PATH        (default cwd)
//     --csv FILE             (CSV с результатами Section 2)
//     --guidance MODE        (disable|enable|both, default both)
//     --include-grid         (добавить искусственный grid-режим в Section 1)
//     --include-iron-harvest (включить iron — F=2.2M, медленно)
//     --skip-build-row       (пропустить Section 1)
//     --skip-full            (пропустить Section 2)
//     --get-calls N          (default 50,000,000)
//     --lazy-targets N       (default 100)
//     --exclude LABEL        (skip a map by label, repeatable)

#include <environment/action_model.hpp>
#include <environment/graph.hpp>
#include <environment/graph_guidance.hpp>
#include <environment/heuristic_matrix.hpp>
#include <environment/info.hpp>
#include <environment/map.hpp>
#include <environment/position.hpp>
#include <utils/config.hpp>

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <queue>
#include <random>
#include <string>
#include <utility>
#include <vector>


namespace {

using namespace straple;
namespace fs = std::filesystem;
using Clock = std::chrono::steady_clock;

constexpr uint32_t kInvalidDist = std::numeric_limits<uint32_t>::max();

// ---------------------------------------------------------------------------
// Карты — единый список из submission.md (без random32 / warehouse_small —
// они удалены).
// ---------------------------------------------------------------------------

struct MapEntry {
    std::string rel_path;
    bool huge = false;
};

const std::vector<MapEntry> kMaps = {
        {"example_problems/simple.domain/maps/simple.map", false},
        {"example_problems/random64.domain/maps/random-64-64-10.map", false},
        {"example_problems/maze.domain/maps/maze-32-32-2.map", false},
        {"example_problems/room.domain/maps/room-64-64-16.map", false},
        {"example_problems/warehouse.domain/maps/warehouse_long_corridor_large.map", false},
        {"example_problems/city.domain/maps/Boston_0_256.map", false},
        {"example_problems/game.domain/maps/orz900d.map", false},
        {"example_problems/iron_harvest.domain/maps/scene_mp_2p_01.map", true},
};

// Basename без расширения .map — для компактного вывода.
std::string short_name(const std::string &basename) {
    const size_t dot = basename.rfind('.');
    return (dot == std::string::npos) ? basename : basename.substr(0, dot);
}

// ---------------------------------------------------------------------------
// MapType inference и Kind selection — реплики из bridge/init_hm.
// ---------------------------------------------------------------------------

MapType infer_map_type(const std::string &basename) {
    std::string s = basename;
    for (char &c : s) {
        c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    }
    if (s.find("scene_mp") != std::string::npos) {
        return MapType::IRON_HARVEST;
    }
    if (s.find("boston") != std::string::npos) {
        return MapType::CITY;
    }
    if (s.find("orz900") != std::string::npos) {
        return MapType::GAME;
    }
    if (s.find("warehouse") != std::string::npos) {
        return MapType::WAREHOUSE;
    }
    if (s.find("simple") != std::string::npos) {
        return MapType::SIMPLE;
    }
    if (s.find("room-") != std::string::npos || s.find("room_") != std::string::npos) {
        return MapType::ROOM;
    }
    if (s.find("maze-") != std::string::npos || s.find("maze_") != std::string::npos) {
        return MapType::MAZE;
    }
    if (s.find("random-") != std::string::npos) {
        return MapType::RANDOM;
    }
    return MapType::RANDOM;
}

HeuristicMatrix::Kind pick_kind(MapType mt, uint64_t F) {
    if (mt == MapType::GAME || mt == MapType::IRON_HARVEST) {
        if (F > get_config().heuristic_matrix.manhattan_fallback_cells) {
            return HeuristicMatrix::Kind::Manhattan;
        }
        return HeuristicMatrix::Kind::Lazy;
    }
    return HeuristicMatrix::Kind::Precomputed;
}

const char *kind_to_str(HeuristicMatrix::Kind k) {
    switch (k) {
        case HeuristicMatrix::Kind::Precomputed: return "Precomputed";
        case HeuristicMatrix::Kind::Lazy:        return "Lazy";
        case HeuristicMatrix::Kind::Manhattan:   return "Manhattan";
    }
    return "?";
}

const char *map_type_str(MapType mt) {
    switch (mt) {
        case MapType::SIMPLE:       return "SIMPLE";
        case MapType::RANDOM:       return "RANDOM";
        case MapType::WAREHOUSE:    return "WAREHOUSE";
        case MapType::CITY:         return "CITY";
        case MapType::GAME:         return "GAME";
        case MapType::IRON_HARVEST: return "IRON";
        case MapType::ROOM:         return "ROOM";
        case MapType::MAZE:         return "MAZE";
        default:                    return "?";
    }
}

uint32_t compute_max_weight(const Graph &graph) {
    uint32_t max_w = 0;
    for (uint32_t node = 1; node < graph.get_nodes_size(); node++) {
        for (uint32_t action = 0; action < ACTIONS_NUM; action++) {
            const uint32_t w = graph.get_weight(node, action);
            if (w > max_w) {
                max_w = w;
            }
        }
    }
    return max_w;
}

enum class GuidanceMode {
    DISABLE, // uniform веса = 1 → max_weight == 1 → BFS-ветка build_row
    ENABLE,  // GraphGuidance(MapType, Map) — реальная серверная конфигурация
    GRID,    // искусственный set_grid() → max_weight ~200 (Dial-стресс)
};

const char *guidance_str(GuidanceMode g) {
    switch (g) {
        case GuidanceMode::DISABLE: return "disable";
        case GuidanceMode::ENABLE:  return "enable";
        case GuidanceMode::GRID:    return "grid";
    }
    return "?";
}

void load_map_into_globals(const fs::path &map_path, MapType mt, GuidanceMode gmode) {
    std::ifstream input(map_path);
    if (!input.is_open()) {
        throw std::runtime_error("cannot open " + map_path.string());
    }
    input >> get_map();
    get_map_type() = mt;
    if (gmode == GuidanceMode::ENABLE) {
        get_gg() = GraphGuidance(mt, get_map());
    } else if (gmode == GuidanceMode::GRID) {
        get_gg() = GraphGuidance(static_cast<uint32_t>(get_map().get_rows()),
                                 static_cast<uint32_t>(get_map().get_cols()));
        get_gg().set_grid();
    } else {
        get_gg() = GraphGuidance(static_cast<uint32_t>(get_map().get_rows()),
                                 static_cast<uint32_t>(get_map().get_cols()));
    }
    get_graph() = Graph(get_map(), get_gg());
}

// ---------------------------------------------------------------------------
// SECTION 1: build_row — Dial vs heap-Дейкстра baseline.
// ---------------------------------------------------------------------------

// Heap-Дейкстра, точно повторяющая логику `build_row` в её предыдущем виде
// (до Dial). Держим её отдельно в бенчмарке, чтобы не зависеть от того, что
// осталось в продовом коде, и чтобы можно было сравнивать «как было» vs
// «как стало».
void dijkstra_heap(uint32_t source_pos, const Graph &graph, std::vector<uint32_t> &dists) {
    dists.assign(graph.get_nodes_size(), kInvalidDist);

    std::priority_queue<std::pair<uint32_t, uint32_t>,
                        std::vector<std::pair<uint32_t, uint32_t>>,
                        std::greater<>>
            heap;
    std::vector<bool> visited(graph.get_nodes_size());

    for (uint32_t dir = 0; dir < DIRECTIONS_NUM; dir++) {
        heap.push({0, graph.get_node(Position(source_pos, dir))});
    }

    while (!heap.empty()) {
        auto [dist, node] = heap.top();
        heap.pop();
        if (visited[node]) {
            continue;
        }
        visited[node] = true;
        dists[node] = dist;

        for (uint32_t action = 0; action < ACTIONS_NUM - 1; action++) {
            uint32_t to = 0;
            if (action == 0) {
                to = graph.get_to_node(node, 1);
                to = graph.get_to_node(to, 1);
                to = graph.get_to_node(to, 0);
                if (to) {
                    to = graph.get_to_node(to, 1);
                    to = graph.get_to_node(to, 1);
                }
            } else if (action == 1) {
                to = graph.get_to_node(node, 2);
            } else if (action == 2) {
                to = graph.get_to_node(node, 1);
            }
            if (!to) {
                continue;
            }
            if (!visited[to]) {
                const uint32_t to_dist = dist + graph.get_weight(to, action);
                if (dists[to] > to_dist) {
                    dists[to] = to_dist;
                    heap.push({to_dist, to});
                }
            }
        }
    }
}

// Тонкий wrapper, чтобы вызвать приватный build_row один раз: Kind::Lazy +
// add_target(pos) → один build_row под капотом, потом remove_target(pos), чтобы
// следующий вызов снова был полным построением (а не no-op).
class DialRunner {
public:
    explicit DialRunner(const Graph &graph) : hm_(graph, HeuristicMatrix::Kind::Lazy) {}
    void run(uint32_t source_pos) {
        hm_.add_target(source_pos);
        hm_.remove_target(source_pos);
    }
    // Sanity: HM правильна, если Dial-дистанции совпадают с эталонной
    // heap-Дейкстрой по всем узлам. Используется один раз на (карту × guidance)
    // для warmup-source — расхождение значит, что недавняя правка HM сломала
    // корректность.
    HeuristicMatrix &hm() { return hm_; }

private:
    HeuristicMatrix hm_;
};

void validate_dial_against_heap(uint32_t source_pos, const Graph &graph,
                                const std::string &context) {
    std::vector<uint32_t> heap_dists;
    dijkstra_heap(source_pos, graph, heap_dists);

    HeuristicMatrix hm(graph, HeuristicMatrix::Kind::Lazy);
    hm.add_target(source_pos);

    const uint32_t nodes_size = graph.get_nodes_size();
    size_t mismatches = 0;
    uint32_t first_node = 0;
    uint32_t first_heap = 0;
    uint32_t first_dial = 0;
    for (uint32_t node = 1; node < nodes_size; node++) {
        const uint32_t d_heap = heap_dists[node];
        const uint32_t d_dial = hm.get(node, source_pos);
        if (d_heap != d_dial) {
            if (mismatches == 0) {
                first_node = node;
                first_heap = d_heap;
                first_dial = d_dial;
            }
            mismatches++;
        }
    }
    if (mismatches > 0) {
        std::cerr << "\n[hm_bench] FATAL: Dial != heap on " << context
                  << " (source_pos=" << source_pos << "), mismatches=" << mismatches
                  << "/" << (nodes_size - 1) << "; first node=" << first_node
                  << " heap=" << first_heap << " dial=" << first_dial << "\n";
        std::abort();
    }
}

uint32_t samples_for(uint32_t F) {
    if (F < 5'000) {
        return 40;
    }
    if (F < 50'000) {
        return 16;
    }
    if (F < 500'000) {
        return 6;
    }
    return 2;
}

double median(std::vector<double> values) {
    std::sort(values.begin(), values.end());
    const size_t n = values.size();
    if (n == 0) {
        return 0.0;
    }
    if (n % 2 == 1) {
        return values[n / 2];
    }
    return 0.5 * (values[n / 2 - 1] + values[n / 2]);
}

std::vector<uint32_t> pick_source_positions(uint32_t count, uint64_t seed) {
    std::vector<uint32_t> free_cells;
    for (uint32_t pos = 1; pos < get_map().get_size(); pos++) {
        if (Position(pos, 0).is_valid()) {
            free_cells.push_back(pos);
        }
    }
    if (free_cells.empty()) {
        return {};
    }
    std::mt19937_64 rng(seed);
    std::vector<uint32_t> picked;
    picked.reserve(count);
    for (uint32_t i = 0; i < count; i++) {
        picked.push_back(free_cells[rng() % free_cells.size()]);
    }
    return picked;
}

struct BuildRowResult {
    std::string map_basename;
    std::string map_type;
    std::string guidance;
    uint32_t F = 0;
    uint32_t max_weight = 0;
    uint32_t samples = 0;
    double dijkstra_median_us = 0.0;
    double dial_median_us = 0.0;
    double speedup = 0.0;
};

BuildRowResult bench_build_row(const std::string &map_basename, MapType mt, GuidanceMode mode) {
    BuildRowResult r;
    r.map_basename = short_name(map_basename);
    r.map_type = map_type_str(mt);
    r.guidance = guidance_str(mode);
    r.F = static_cast<uint32_t>((get_graph().get_nodes_size() - 1) / 4);
    r.max_weight = compute_max_weight(get_graph());
    r.samples = samples_for(r.F);

    const uint64_t seed = std::hash<std::string>{}(map_basename) ^
                          static_cast<uint64_t>(static_cast<int>(mode));
    const std::vector<uint32_t> sources = pick_source_positions(r.samples, seed);
    if (sources.empty()) {
        return r;
    }

    std::vector<uint32_t> scratch_dists;
    DialRunner dial(get_graph());

    // Прогрев — по одному прогону каждой реализации, чтобы malloc / page faults
    // / кэш ушли из first-hit.
    dijkstra_heap(sources[0], get_graph(), scratch_dists);
    dial.run(sources[0]);

    // Sanity: HM-корректность. Сверяем все дистанции от warmup-source с
    // эталонной heap-Дейкстрой. Один раз на (карту × guidance) — не давит на
    // throughput, но ловит регрессии после правок HM (например, изменения в
    // build_row, в matrix_flat_, в Dial-кольце).
    validate_dial_against_heap(sources[0], get_graph(),
                               r.map_basename + "/" + r.guidance);

    std::vector<double> dijkstra_samples;
    std::vector<double> dial_samples;
    dijkstra_samples.reserve(sources.size() * 2);
    dial_samples.reserve(sources.size() * 2);

    for (int pass = 0; pass < 2; pass++) {
        for (uint32_t src : sources) {
            {
                const auto t0 = Clock::now();
                dijkstra_heap(src, get_graph(), scratch_dists);
                const auto t1 = Clock::now();
                dijkstra_samples.push_back(
                        std::chrono::duration<double, std::micro>(t1 - t0).count());
            }
            {
                const auto t0 = Clock::now();
                dial.run(src);
                const auto t1 = Clock::now();
                dial_samples.push_back(
                        std::chrono::duration<double, std::micro>(t1 - t0).count());
            }
        }
    }

    r.dijkstra_median_us = median(std::move(dijkstra_samples));
    r.dial_median_us = median(std::move(dial_samples));
    r.speedup = (r.dial_median_us > 0.0)
                        ? r.dijkstra_median_us / r.dial_median_us
                        : 0.0;
    return r;
}

void print_build_row_header() {
    std::cout << "\n=== Section 1: build_row median (heap-Dijkstra vs Dial) ===\n";
    std::cout << std::left
              << std::setw(32) << "map"
              << std::setw(12) << "type"
              << std::setw(9)  << "guid"
              << std::right
              << std::setw(11) << "F"
              << std::setw(8)  << "max_w"
              << std::setw(8)  << "N"
              << std::setw(14) << "Dijkstra us"
              << std::setw(12) << "Dial us"
              << std::setw(10) << "speedup"
              << "\n";
    std::cout << std::string(32 + 12 + 9 + 11 + 8 + 8 + 14 + 12 + 10, '-') << "\n";
}

void print_build_row(const BuildRowResult &r) {
    if (r.samples == 0) {
        std::cout << std::left << std::setw(32) << r.map_basename
                  << "  SKIP: no free cells\n";
        return;
    }
    std::cout << std::left << std::setw(32) << r.map_basename
              << std::setw(12) << r.map_type
              << std::setw(9)  << r.guidance
              << std::right
              << std::setw(11) << r.F
              << std::setw(8)  << r.max_weight
              << std::setw(8)  << r.samples
              << std::setw(14) << std::fixed << std::setprecision(1) << r.dijkstra_median_us
              << std::setw(12) << std::fixed << std::setprecision(1) << r.dial_median_us
              << std::setw(9)  << std::fixed << std::setprecision(2) << r.speedup << "x"
              << "\n";
    std::cout.flush();
}

// ---------------------------------------------------------------------------
// SECTION 2: Construct + get() стресс-тест.
// ---------------------------------------------------------------------------

struct FullResult {
    std::string map_basename;
    std::string map_type;
    std::string guidance;
    std::string kind;
    uint64_t F = 0;
    uint32_t max_weight = 0;
    double construct_ms = 0.0;
    double sync_ms = 0.0;       // Lazy: время sync_targets(N таргетов). Иначе 0.
    size_t sync_targets = 0;    // Сколько rows реально активировано в sync.
    uint64_t row_bytes = 0;
    uint64_t total_bytes = 0;
    size_t get_calls = 0;
    double get_total_ms = 0.0;
    double get_ns_per_call = 0.0;
    bool ok = true;
    std::string note;
};

FullResult bench_construct_and_get(const std::string &map_basename, GuidanceMode gmode, MapType mt,
                                   size_t get_calls, size_t lazy_target_count) {
    FullResult r;
    r.map_basename = short_name(map_basename);
    r.map_type = map_type_str(mt);
    r.guidance = guidance_str(gmode);
    r.F = (get_graph().get_nodes_size() - 1) / 4;
    r.max_weight = compute_max_weight(get_graph());
    const HeuristicMatrix::Kind kind = pick_kind(mt, r.F);
    r.kind = kind_to_str(kind);
    r.row_bytes = static_cast<uint64_t>(get_graph().get_nodes_size()) * sizeof(uint32_t);

    const auto t0 = Clock::now();
    HeuristicMatrix hm(get_graph(), kind);
    const auto t1 = Clock::now();
    r.construct_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();

    if (kind == HeuristicMatrix::Kind::Precomputed) {
        r.total_bytes = r.F * r.row_bytes;
    } else if (kind == HeuristicMatrix::Kind::Lazy) {
        r.total_bytes = lazy_target_count * r.row_bytes;
    } else {
        r.total_bytes = 0;
    }

    std::vector<uint32_t> free_cells;
    free_cells.reserve(get_map().get_size());
    for (uint32_t pos = 1; pos < get_map().get_size(); pos++) {
        if (Position(pos, 0).is_valid()) {
            free_cells.push_back(pos);
        }
    }
    if (free_cells.empty()) {
        r.ok = false;
        r.note = "no free cells";
        return r;
    }

    std::mt19937_64 rng(0xC0FFEEULL ^ std::hash<std::string>{}(map_basename));
    std::vector<uint32_t> targets;
    if (kind == HeuristicMatrix::Kind::Lazy) {
        const size_t n_targets = std::min(lazy_target_count, free_cells.size());
        std::vector<uint32_t> shuffled = free_cells;
        std::shuffle(shuffled.begin(), shuffled.end(), rng);
        targets.assign(shuffled.begin(), shuffled.begin() + n_targets);
        const auto s0 = Clock::now();
        hm.sync_targets(targets);
        const auto s1 = Clock::now();
        r.sync_ms = std::chrono::duration<double, std::milli>(s1 - s0).count();
        r.sync_targets = n_targets;
    } else {
        targets = free_cells;
        r.sync_ms = 0.0;
        r.sync_targets = 0;
    }

    const uint32_t nodes_size = get_graph().get_nodes_size();
    std::vector<uint32_t> sources(get_calls);
    std::vector<uint32_t> targs(get_calls);
    for (size_t i = 0; i < get_calls; i++) {
        sources[i] = 1 + (rng() % (nodes_size - 1));
        targs[i] = targets[rng() % targets.size()];
    }

    const size_t warmup = std::min<size_t>(10'000, get_calls / 100 + 1);
    uint64_t sink = 0;
    for (size_t i = 0; i < warmup; i++) {
        sink += hm.get(sources[i], targs[i]);
    }

    const auto g0 = Clock::now();
    for (size_t i = 0; i < get_calls; i++) {
        sink += hm.get(sources[i], targs[i]);
    }
    const auto g1 = Clock::now();
    asm volatile("" : : "r"(sink) : "memory");

    r.get_calls = get_calls;
    r.get_total_ms = std::chrono::duration<double, std::milli>(g1 - g0).count();
    r.get_ns_per_call = (r.get_total_ms * 1e6) / static_cast<double>(get_calls);
    return r;
}

void print_full_header() {
    std::cout << "\n=== Section 2: Construct + get() stress ===\n";
    std::cout << std::left
              << std::setw(32) << "map"
              << std::setw(12) << "type"
              << std::setw(9)  << "guid"
              << std::setw(13) << "kind"
              << std::right
              << std::setw(11) << "F"
              << std::setw(8)  << "max_w"
              << std::setw(13) << "ctor (ms)"
              << std::setw(13) << "sync (ms)"
              << std::setw(11) << "row (KiB)"
              << std::setw(13) << "mem (MiB)"
              << std::setw(13) << "get (M/s)"
              << std::setw(11) << "get ns/op"
              << "\n";
    std::cout << std::string(32 + 12 + 9 + 13 + 11 + 8 + 13 + 13 + 11 + 13 + 13 + 11, '-') << "\n";
}

void print_full(const FullResult &r) {
    if (!r.ok) {
        std::cout << std::left << std::setw(32) << r.map_basename
                  << "  SKIP: " << r.note << "\n";
        return;
    }
    const double mops_per_sec = (r.get_ns_per_call > 0.0)
                                        ? 1000.0 / r.get_ns_per_call
                                        : 0.0;
    std::cout << std::left
              << std::setw(32) << r.map_basename
              << std::setw(12) << r.map_type
              << std::setw(9)  << r.guidance
              << std::setw(13) << r.kind
              << std::right
              << std::setw(11) << r.F
              << std::setw(8)  << r.max_weight
              << std::setw(13) << std::fixed << std::setprecision(2) << r.construct_ms
              << std::setw(13) << std::fixed << std::setprecision(2) << r.sync_ms
              << std::setw(11) << std::fixed << std::setprecision(1) << (r.row_bytes / 1024.0)
              << std::setw(13) << std::fixed << std::setprecision(1) << (r.total_bytes / (1024.0 * 1024.0))
              << std::setw(13) << std::fixed << std::setprecision(1) << mops_per_sec
              << std::setw(11) << std::fixed << std::setprecision(2) << r.get_ns_per_call
              << "\n";
    std::cout.flush();
}

void write_csv(const std::string &path, const std::vector<FullResult> &rows) {
    std::ofstream out(path);
    if (!out.is_open()) {
        std::cerr << "[hm_bench] cannot write CSV: " << path << "\n";
        return;
    }
    out << "map_basename,map_type,guidance,kind,F,max_weight,"
           "construct_ms,sync_ms,sync_targets,row_bytes,total_bytes,"
           "get_calls,get_total_ms,get_ns_per_call,ok,note\n";
    for (const FullResult &r : rows) {
        out << r.map_basename << "," << r.map_type << ","
            << r.guidance << "," << r.kind << "," << r.F << "," << r.max_weight << ","
            << r.construct_ms << "," << r.sync_ms << "," << r.sync_targets << ","
            << r.row_bytes << "," << r.total_bytes << ","
            << r.get_calls << "," << r.get_total_ms << "," << r.get_ns_per_call << ","
            << (r.ok ? 1 : 0) << ",\"" << r.note << "\"\n";
    }
}

} // namespace


int main(int argc, char **argv) {
    fs::path base_dir = fs::current_path();
    int parallel = 1;
    GuidanceMode guidance_filter = GuidanceMode::DISABLE; // используется как «единичный» режим
    bool guidance_both = true;                            // default — оба режима
    bool include_grid = false;
    bool include_huge = false;
    bool skip_build_row = false;
    bool skip_full = false;
    size_t get_calls = 50'000'000;
    size_t lazy_targets = 100;
    std::string csv_path;
    std::vector<std::string> exclude_basenames;

    for (int i = 1; i < argc; i++) {
        const std::string a = argv[i];
        if (a == "--parallel" && i + 1 < argc) {
            parallel = std::atoi(argv[++i]);
        } else if (a == "--base-dir" && i + 1 < argc) {
            base_dir = argv[++i];
        } else if (a == "--csv" && i + 1 < argc) {
            csv_path = argv[++i];
        } else if (a == "--guidance" && i + 1 < argc) {
            const std::string m = argv[++i];
            guidance_both = false;
            if (m == "disable") {
                guidance_filter = GuidanceMode::DISABLE;
            } else if (m == "enable") {
                guidance_filter = GuidanceMode::ENABLE;
            } else if (m == "both") {
                guidance_both = true;
            } else {
                std::cerr << "[hm_bench] --guidance: disable|enable|both\n";
                return 2;
            }
        } else if (a == "--include-grid") {
            include_grid = true;
        } else if (a == "--include-iron-harvest") {
            include_huge = true;
        } else if (a == "--skip-build-row") {
            skip_build_row = true;
        } else if (a == "--skip-full") {
            skip_full = true;
        } else if (a == "--get-calls" && i + 1 < argc) {
            get_calls = static_cast<size_t>(std::atoll(argv[++i]));
        } else if (a == "--lazy-targets" && i + 1 < argc) {
            lazy_targets = static_cast<size_t>(std::atoll(argv[++i]));
        } else if (a == "--exclude" && i + 1 < argc) {
            exclude_basenames.push_back(argv[++i]);
        } else if (a == "--help" || a == "-h") {
            std::cout
                    << "Usage: " << argv[0] << " [options]\n"
                    << "  --parallel N           (default 1; on server use 32)\n"
                    << "  --base-dir PATH        (default cwd)\n"
                    << "  --csv FILE             (Section 2 CSV)\n"
                    << "  --guidance MODE        (disable|enable|both, default both)\n"
                    << "  --include-grid         (add synthetic grid mode to Section 1)\n"
                    << "  --include-iron-harvest (include iron — F~2.2M, slow)\n"
                    << "  --skip-build-row       (skip Section 1)\n"
                    << "  --skip-full            (skip Section 2)\n"
                    << "  --get-calls N          (default 50,000,000)\n"
                    << "  --lazy-targets N       (default 100)\n"
                    << "  --exclude BASENAME     (skip by short basename, e.g. 'orz900d', repeatable)\n";
            return 0;
        } else if (a.rfind("--", 0) != 0 && fs::is_directory(a)) {
            base_dir = a;
        } else {
            std::cerr << "[hm_bench] unknown arg: " << a << "\n";
            return 2;
        }
    }

    setenv("LORR_THREADS", std::to_string(parallel).c_str(), 1);

    std::cerr << "[hm_bench] base_dir=" << base_dir
              << " parallel=" << parallel
              << " get_calls=" << get_calls
              << " lazy_targets=" << lazy_targets
              << " guidance=" << (guidance_both ? "both" : guidance_str(guidance_filter))
              << " include_grid=" << (include_grid ? "yes" : "no")
              << " include_iron=" << (include_huge ? "yes" : "no")
              << "\n";

    std::vector<GuidanceMode> guidance_modes;
    if (guidance_both) {
        guidance_modes = {GuidanceMode::DISABLE, GuidanceMode::ENABLE};
    } else {
        guidance_modes = {guidance_filter};
    }

    auto excluded = [&](const std::string &basename) {
        const std::string sn = short_name(basename);
        return std::find(exclude_basenames.begin(), exclude_basenames.end(), sn) !=
               exclude_basenames.end();
    };

    // Section 1: build_row.
    if (!skip_build_row) {
        print_build_row_header();
        for (const MapEntry &entry : kMaps) {
            if (entry.huge && !include_huge) {
                continue;
            }
            const fs::path full = base_dir / entry.rel_path;
            if (!fs::exists(full)) {
                std::cerr << "[hm_bench] missing " << full << ", skipping\n";
                continue;
            }
            const std::string basename = full.filename().string();
            if (excluded(basename)) {
                continue;
            }
            const MapType mt = infer_map_type(basename);
            std::vector<GuidanceMode> modes_for_br = guidance_modes;
            if (include_grid) {
                modes_for_br.push_back(GuidanceMode::GRID);
            }
            for (GuidanceMode gm : modes_for_br) {
                try {
                    load_map_into_globals(full, mt, gm);
                } catch (const std::exception &e) {
                    std::cerr << "[hm_bench] load failed " << full << ": " << e.what() << "\n";
                    continue;
                }
                const BuildRowResult r = bench_build_row(basename, mt, gm);
                print_build_row(r);
            }
        }
    }

    // Section 2: construct + get stress.
    std::vector<FullResult> full_results;
    if (!skip_full) {
        print_full_header();
        for (const MapEntry &entry : kMaps) {
            if (entry.huge && !include_huge) {
                continue;
            }
            const fs::path full = base_dir / entry.rel_path;
            if (!fs::exists(full)) {
                std::cerr << "[hm_bench] missing " << full << ", skipping\n";
                continue;
            }
            const std::string basename = full.filename().string();
            if (excluded(basename)) {
                continue;
            }
            const MapType mt = infer_map_type(basename);
            for (GuidanceMode gm : guidance_modes) {
                try {
                    load_map_into_globals(full, mt, gm);
                } catch (const std::exception &e) {
                    std::cerr << "[hm_bench] load failed " << full << ": " << e.what() << "\n";
                    continue;
                }
                const FullResult r = bench_construct_and_get(basename, gm, mt,
                                                             get_calls, lazy_targets);
                print_full(r);
                full_results.push_back(r);
            }
        }
    }

    if (!csv_path.empty()) {
        write_csv(csv_path, full_results);
        std::cerr << "[hm_bench] CSV: " << csv_path << "\n";
    }

    return 0;
}
