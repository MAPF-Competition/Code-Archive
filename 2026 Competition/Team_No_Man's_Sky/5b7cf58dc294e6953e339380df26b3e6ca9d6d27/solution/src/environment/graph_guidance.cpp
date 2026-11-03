#include <environment/graph_guidance.hpp>

#include <environment/position.hpp>
#include <utils/assert.hpp>

#include <algorithm>
#include <cstdlib>
#include <limits>
#include <queue>
#include <stdexcept>
#include <string>
#include <utility>


namespace straple {

constexpr uint32_t PENALTY_WEIGHT = 200;
constexpr uint32_t OK_WEIGHT = 20;

static uint32_t env_u32(const char *name, uint32_t fallback) {
    const char *raw = std::getenv(name);
    if (raw == nullptr || *raw == '\0') {
        return fallback;
    }
    char *end = nullptr;
    const unsigned long value = std::strtoul(raw, &end, 10);
    if (end == raw || *end != '\0' || value > std::numeric_limits<uint32_t>::max()) {
        return fallback;
    }
    return static_cast<uint32_t>(value);
}

void GraphGuidance::set(int32_t x0, int32_t y0, int32_t x1, int32_t y1, uint32_t dir, uint32_t action, uint32_t value) {
    for (int32_t x = x0; x <= x1; x++) {
        for (int32_t y = y0; y <= y1; y++) {
            int32_t pos = x * static_cast<int32_t>(cols) + y + 1;
            ASSERT(0 < pos && pos < graph.size(), 228, "invalid pos");
            ASSERT(dir < 4, 229, "invalid dir");
            ASSERT(action < 4, 230, "invalid action");
            graph[pos][dir][action] = value;
        }
    }
}

void GraphGuidance::add(int32_t x0, int32_t y0, int32_t x1, int32_t y1, uint32_t dir, uint32_t action, uint32_t value) {
    for (int32_t x = x0; x <= x1; x++) {
        for (int32_t y = y0; y <= y1; y++) {
            int32_t pos = x * static_cast<int32_t>(cols) + y + 1;
            ASSERT(0 < pos && pos < graph.size(), 231, "invalid pos");
            ASSERT(dir < 4, 232, "invalid dir");
            ASSERT(action < 4, 233, "invalid action");
            graph[pos][dir][action] += value;
        }
    }
}

void GraphGuidance::set_default() {
    for (uint32_t pos = 1; pos < graph.size(); pos++) {
        for (uint32_t dir = 0; dir < DIRECTIONS_NUM; dir++) {
            for (uint32_t action = 0; action < ACTIONS_NUM; action++) {
                graph[pos][dir][action] = 1;
            }
        }
    }
}

void GraphGuidance::set_grid(uint32_t penalty_weight, uint32_t ok_weight, uint32_t row_sections, uint32_t col_sections) {
    row_sections = std::max<uint32_t>(1, row_sections);
    col_sections = std::max<uint32_t>(1, col_sections);

    for (uint32_t x = 0; x < rows; x++) {
        const bool flip = ((static_cast<uint64_t>(x) * row_sections / rows) & 1u) != 0;
        const bool x_odd = ((x & 1u) != 0) ^ flip;
        if (x_odd) {
            set(x, 0, x, cols - 1, 0, 0, penalty_weight);
            set(x, 0, x, cols - 1, 2, 0, ok_weight);
        } else {
            set(x, 0, x, cols - 1, 2, 0, penalty_weight);
            set(x, 0, x, cols - 1, 0, 0, ok_weight);
        }
    }
    for (uint32_t y = 0; y < cols; y++) {
        const bool flip = ((static_cast<uint64_t>(y) * col_sections / cols) & 1u) != 0;
        const bool y_odd = ((y & 1u) != 0) ^ flip;
        if (y_odd) {
            set(0, y, rows - 1, y, 1, 0, penalty_weight);
            set(0, y, rows - 1, y, 3, 0, ok_weight);
        } else {
            set(0, y, rows - 1, y, 3, 0, penalty_weight);
            set(0, y, rows - 1, y, 1, 0, ok_weight);
        }
    }
}

void GraphGuidance::set_grid() {
    set_grid(PENALTY_WEIGHT, OK_WEIGHT, 1, 1);
}

void GraphGuidance::set_iron() {
    // iron-harvest 1912×1800 (F≈2.2M). Snake-flow по rows + cols, alternating
    // directions, как у set_grid(). Веса PENALTY=10 / OK=1: на walls-only
    // diameter ~3712 max weighted distance ≈ 37120, помещается в uint16_t
    // (65535) — но если кто-то поднимет PENALTY > 17 или путь длиннее 6500
    // cells, ASSERT 182 в build_row (heuristic_matrix.cpp) loud-fail'ит,
    // сигнализируя что storage надо расширять до uint32_t.
    //
    // На iron HM сейчас BlockPDB (walls-only BFS, не влияет на GG), поэтому
    // GG-penalty/ok действует только через op_weight в MSEPIBTX op_select.
    // Структура snake-flow без BFS-density rotation bumps (это специфично
    // для orz горлышек, на iron не доказано).
    constexpr uint32_t IRON_PENALTY = 10;
    constexpr uint32_t IRON_OK = 1;
    for (uint32_t x = 0; x < rows; x++) {
        if (x & 1) {
            set(x, 0, x, cols - 1, 0, 0, IRON_PENALTY);
            set(x, 0, x, cols - 1, 2, 0, IRON_OK);
        } else {
            set(x, 0, x, cols - 1, 2, 0, IRON_PENALTY);
            set(x, 0, x, cols - 1, 0, 0, IRON_OK);
        }
    }
    for (uint32_t y = 0; y < cols; y++) {
        if (y & 1) {
            set(0, y, rows - 1, y, 1, 0, IRON_PENALTY);
            set(0, y, rows - 1, y, 3, 0, IRON_OK);
        } else {
            set(0, y, rows - 1, y, 3, 0, IRON_PENALTY);
            set(0, y, rows - 1, y, 1, 0, IRON_OK);
        }
    }
}

void GraphGuidance::set_warehouse() {
    uint32_t penalty_default = 90;
    uint32_t ok_default = 20;
    uint32_t row_sections_default = 1;
    uint32_t col_sections_default = 6;

    switch (env_u32("LORR_GG_WAREHOUSE_PROFILE", 0)) {
        case 1:
            col_sections_default = 4;
            break;
        case 2:
            col_sections_default = 8;
            break;
        case 3:
            col_sections_default = 10;
            break;
        case 4:
            col_sections_default = 12;
            break;
        case 5:
            col_sections_default = 2;
            break;
        case 6:
            col_sections_default = 1;
            break;
        case 7:
            row_sections_default = 2;
            break;
        case 8:
            row_sections_default = 4;
            break;
        case 9:
            penalty_default = 70;
            break;
        case 10:
            penalty_default = 110;
            break;
        case 11:
            ok_default = 30;
            break;
        case 12:
            penalty_default = 60;
            col_sections_default = 4;
            break;
        default:
            break;
    }

    const uint32_t penalty = env_u32("LORR_GG_WAREHOUSE_PENALTY", penalty_default);
    const uint32_t ok = env_u32("LORR_GG_WAREHOUSE_OK", ok_default);
    const uint32_t row_sections = env_u32("LORR_GG_WAREHOUSE_ROW_SECTIONS", row_sections_default);
    const uint32_t col_sections = env_u32("LORR_GG_WAREHOUSE_COL_SECTIONS", col_sections_default);
    set_grid(penalty, ok, row_sections, col_sections);
}

void GraphGuidance::set_game() {
    // orz900d (656x1491, ~96k free cells, нерегулярная game-карта с
    // островками и узкими "горлышками"): Precomputed HM хранит distances
    // в uint16, поэтому в set_grid()-стиле PENALTY=200 даёт overflow.
    // Используем мягкие веса <10 — на длинном пути ~3000 шагов
    // max ≈ 24000 < 65535.
    //
    // Snake-flow по rows + cols (8:1) — sweet spot из sweep'a:
    //   v1 (8/1): 3554 ★, v2 empty: 2805, v3 (4/1): 3336, v4 (16/1): 3526.
    // Поверх snake — W-bump в узких клетках (BFS-density < 30% в R=3),
    // чтобы планировщик не ставил wait в bottleneck-проходах
    // (на orz hot-wait сосредоточен в узких "горлышках").
    constexpr uint32_t GAME_PENALTY = 8;
    constexpr uint32_t GAME_OK = 1;
    for (uint32_t x = 0; x < rows; x++) {
        if (x & 1) {
            set(x, 0, x, cols - 1, 0, 0, GAME_PENALTY);
            set(x, 0, x, cols - 1, 2, 0, GAME_OK);
        } else {
            set(x, 0, x, cols - 1, 2, 0, GAME_PENALTY);
            set(x, 0, x, cols - 1, 0, 0, GAME_OK);
        }
    }
    for (uint32_t y = 0; y < cols; y++) {
        if (y & 1) {
            set(0, y, rows - 1, y, 1, 0, GAME_PENALTY);
            set(0, y, rows - 1, y, 3, 0, GAME_OK);
        } else {
            set(0, y, rows - 1, y, 3, 0, GAME_PENALTY);
            set(0, y, rows - 1, y, 1, 0, GAME_OK);
        }
    }

    // BFS-density-based ROTATE penalty: в узких клетках (Chebyshev R=3,
    // free<30%) поворот блокирует проход — клетка занята весь action_cost
    // тиков. Повышаем R/C-вес там, чтобы scheduler/planner предпочитали
    // путь, где агент уже ориентирован правильно (или поворачивается в
    // широких местах перед входом в bottleneck).
    // FW не трогаем — на orz обхода узких часто нет, dijkstra не найдёт
    // alternative и просто получит более дорогую оценку (v6 показал
    // регрессию: 3471 vs v1 baseline 3554).
    constexpr int32_t kDensityK = 3;
    constexpr int32_t kMaxFree = (2 * kDensityK + 1) * (2 * kDensityK + 1);
    constexpr int32_t kNarrowThreshold10 = 3;// 30%
    constexpr uint32_t kNarrowRotBump = 16;
    for (int32_t cx = 0; cx < static_cast<int32_t>(rows); cx++) {
        for (int32_t cy = 0; cy < static_cast<int32_t>(cols); cy++) {
            if (!Position(cx, cy, 0).is_valid()) {
                continue;
            }
            int32_t free_neighbors = 0;
            for (int32_t dx = -kDensityK; dx <= kDensityK; dx++) {
                for (int32_t dy = -kDensityK; dy <= kDensityK; dy++) {
                    const int32_t nx = cx + dx;
                    const int32_t ny = cy + dy;
                    if (nx < 0 || nx >= static_cast<int32_t>(rows) ||
                        ny < 0 || ny >= static_cast<int32_t>(cols)) {
                        continue;
                    }
                    if (Position(nx, ny, 0).is_valid()) {
                        free_neighbors++;
                    }
                }
            }
            if (free_neighbors * 10 < kMaxFree * kNarrowThreshold10) {
                for (uint32_t dir = 0; dir < DIRECTIONS_NUM; dir++) {
                    add(cx, cy, cx, cy, dir, 1, kNarrowRotBump);
                    add(cx, cy, cx, cy, dir, 2, kNarrowRotBump);
                }
            }
        }
    }
}

void GraphGuidance::set_city() {
    set_grid();
}

void GraphGuidance::set_random() {
    const uint32_t profile = env_u32("LORR_GG_RANDOM_PROFILE", 17);
    uint32_t grid_penalty_default = PENALTY_WEIGHT;
    uint32_t grid_ok_default = OK_WEIGHT;
    uint32_t grid_row_sections_default = 1;
    uint32_t grid_col_sections_default = 1;
    uint32_t center_scale_default = 100;
    uint32_t edge_width_default = 0;
    uint32_t edge_peak_default = 0;
    uint32_t edge_peak_rot_default = 0;
    uint32_t edge_peak_wait_default = 0;
    uint32_t edge_parallel_default = 0;
    uint32_t block_parallel_width_default = 0;
    uint32_t edge_inward_width_default = 0;
    uint32_t edge_inward_ok_default = OK_WEIGHT;
    uint32_t edge_inward_penalty_default = PENALTY_WEIGHT;
    uint32_t edge_inward_parallel_default = 0;

    switch (profile) {
        case 1:
            center_scale_default = 80;
            break;
        case 2:
            center_scale_default = 60;
            break;
        case 3:
            center_scale_default = 80;
            edge_width_default = 4;
            edge_peak_default = 8;
            edge_peak_rot_default = 4;
            break;
        case 4:
            center_scale_default = 80;
            edge_width_default = 8;
            edge_peak_default = 12;
            edge_peak_rot_default = 6;
            break;
        case 5:
            edge_width_default = 4;
            edge_parallel_default = 40;
            break;
        case 6:
            center_scale_default = 80;
            edge_width_default = 4;
            edge_parallel_default = 40;
            break;
        case 7:
            center_scale_default = 80;
            edge_width_default = 1;
            block_parallel_width_default = 1;
            break;
        case 8:
            center_scale_default = 80;
            grid_penalty_default = 160;
            break;
        case 9:
            center_scale_default = 80;
            grid_penalty_default = 120;
            break;
        case 10:
            edge_inward_width_default = 1;
            edge_inward_ok_default = 5;
            edge_inward_penalty_default = 260;
            break;
        case 11:
            edge_inward_width_default = 2;
            edge_inward_ok_default = 5;
            edge_inward_penalty_default = 260;
            break;
        case 12:
            edge_inward_width_default = 4;
            edge_inward_ok_default = 10;
            edge_inward_penalty_default = 240;
            break;
        case 13:
            edge_inward_width_default = 2;
            edge_inward_ok_default = 5;
            edge_inward_penalty_default = 260;
            edge_inward_parallel_default = 20;
            break;
        case 14:
            center_scale_default = 80;
            edge_inward_width_default = 2;
            edge_inward_ok_default = 5;
            edge_inward_penalty_default = 260;
            edge_inward_parallel_default = 20;
            break;
        case 15:
            grid_row_sections_default = 2;
            grid_col_sections_default = 2;
            break;
        case 16:
            center_scale_default = 80;
            grid_row_sections_default = 2;
            grid_col_sections_default = 2;
            break;
        case 17:
            center_scale_default = 80;
            grid_row_sections_default = 4;
            grid_col_sections_default = 4;
            break;
        case 18:
            grid_col_sections_default = 6;
            break;
        default:
            break;
    }

    const uint32_t grid_penalty = env_u32("LORR_GG_RANDOM_GRID_PENALTY", grid_penalty_default);
    const uint32_t grid_ok = env_u32("LORR_GG_RANDOM_GRID_OK", grid_ok_default);
    const uint32_t grid_row_sections = env_u32("LORR_GG_RANDOM_GRID_ROW_SECTIONS", grid_row_sections_default);
    const uint32_t grid_col_sections = env_u32("LORR_GG_RANDOM_GRID_COL_SECTIONS", grid_col_sections_default);
    set_grid(grid_penalty, grid_ok, grid_row_sections, grid_col_sections);

    // Радиальный линейный штраф разгружает центр карты на RANDOM:
    // forward, поворот и wait в центре дороже, чем на периферии.
    // Hм-Dijkstra маршрутизирует трафик по краям и снимает заторы
    // в плотных сценариях (1500 агентов на 64x64).
    const int32_t cx = static_cast<int32_t>(rows) / 2;
    const int32_t cy = static_cast<int32_t>(cols) / 2;
    const int32_t max_radius = std::max(cx, cy);
    if (max_radius == 0) {
        return;
    }

    const uint32_t center_scale_pct = env_u32("LORR_GG_RANDOM_CENTER_SCALE_PCT", center_scale_default);
    const uint32_t center_peak = env_u32("LORR_GG_RANDOM_CENTER_PEAK", 28) * center_scale_pct / 100;
    const uint32_t center_peak_rot = env_u32("LORR_GG_RANDOM_CENTER_PEAK_ROT", 20) * center_scale_pct / 100;
    const uint32_t center_peak_wait = env_u32("LORR_GG_RANDOM_CENTER_PEAK_WAIT", 12) * center_scale_pct / 100;

    for (uint32_t x = 0; x < rows; x++) {
        for (uint32_t y = 0; y < cols; y++) {
            const int32_t dx = static_cast<int32_t>(x) - cx;
            const int32_t dy = static_cast<int32_t>(y) - cy;
            const int32_t cheb = std::max(std::abs(dx), std::abs(dy));
            const int32_t closeness = std::max(0, max_radius - cheb);
            const uint32_t bump_fw = static_cast<uint32_t>(
                static_cast<int64_t>(center_peak) * closeness / max_radius);
            const uint32_t bump_rot = static_cast<uint32_t>(
                static_cast<int64_t>(center_peak_rot) * closeness / max_radius);
            const uint32_t bump_wait = static_cast<uint32_t>(
                static_cast<int64_t>(center_peak_wait) * closeness / max_radius);
            for (uint32_t dir = 0; dir < DIRECTIONS_NUM; dir++) {
                if (bump_fw > 0) {
                    add(x, y, x, y, dir, 0, bump_fw);
                }
                if (bump_rot > 0) {
                    add(x, y, x, y, dir, 1, bump_rot);
                    add(x, y, x, y, dir, 2, bump_rot);
                }
                if (bump_wait > 0) {
                    add(x, y, x, y, dir, 3, bump_wait);
                }
            }
        }
    }

    const uint32_t edge_width = env_u32("LORR_GG_RANDOM_EDGE_WIDTH", edge_width_default);
    if (edge_width > 0) {
        const uint32_t edge_peak = env_u32("LORR_GG_RANDOM_EDGE_PEAK", edge_peak_default);
        const uint32_t edge_peak_rot = env_u32("LORR_GG_RANDOM_EDGE_PEAK_ROT", edge_peak_rot_default);
        const uint32_t edge_peak_wait = env_u32("LORR_GG_RANDOM_EDGE_PEAK_WAIT", edge_peak_wait_default);
        const uint32_t edge_parallel = env_u32("LORR_GG_RANDOM_EDGE_PARALLEL", edge_parallel_default);
        const uint32_t block_parallel_width = env_u32(
            "LORR_GG_RANDOM_BLOCK_EDGE_PARALLEL_WIDTH", block_parallel_width_default);
        for (uint32_t x = 0; x < rows; x++) {
            for (uint32_t y = 0; y < cols; y++) {
                const uint32_t top = x;
                const uint32_t bottom = rows - 1 - x;
                const uint32_t left = y;
                const uint32_t right = cols - 1 - y;
                const uint32_t edge_dist = std::min(std::min(top, bottom), std::min(left, right));
                if (edge_dist >= edge_width) {
                    continue;
                }
                const uint32_t closeness = edge_width - edge_dist;
                const uint32_t bump_fw = static_cast<uint32_t>(
                    static_cast<uint64_t>(edge_peak) * closeness / edge_width);
                const uint32_t bump_rot = static_cast<uint32_t>(
                    static_cast<uint64_t>(edge_peak_rot) * closeness / edge_width);
                const uint32_t bump_wait = static_cast<uint32_t>(
                    static_cast<uint64_t>(edge_peak_wait) * closeness / edge_width);
                for (uint32_t dir = 0; dir < DIRECTIONS_NUM; dir++) {
                    if (bump_fw > 0) {
                        add(x, y, x, y, dir, 0, bump_fw);
                    }
                    if (bump_rot > 0) {
                        add(x, y, x, y, dir, 1, bump_rot);
                        add(x, y, x, y, dir, 2, bump_rot);
                    }
                    if (bump_wait > 0) {
                        add(x, y, x, y, dir, 3, bump_wait);
                    }
                }
                if (edge_parallel > 0) {
                    if (top < edge_width || bottom < edge_width) {
                        add(x, y, x, y, 0, 0, edge_parallel);
                        add(x, y, x, y, 2, 0, edge_parallel);
                    }
                    if (left < edge_width || right < edge_width) {
                        add(x, y, x, y, 1, 0, edge_parallel);
                        add(x, y, x, y, 3, 0, edge_parallel);
                    }
                }
                if (edge_dist < block_parallel_width) {
                    if (top < block_parallel_width || bottom < block_parallel_width) {
                        set(x, y, x, y, 0, 0, BLOCKED_WEIGHT);
                        set(x, y, x, y, 2, 0, BLOCKED_WEIGHT);
                    }
                    if (left < block_parallel_width || right < block_parallel_width) {
                        set(x, y, x, y, 1, 0, BLOCKED_WEIGHT);
                        set(x, y, x, y, 3, 0, BLOCKED_WEIGHT);
                    }
                }
            }
        }
    }

    const uint32_t edge_inward_width = env_u32("LORR_GG_RANDOM_EDGE_INWARD_WIDTH", edge_inward_width_default);
    if (edge_inward_width > 0) {
        const uint32_t edge_inward_ok = env_u32("LORR_GG_RANDOM_EDGE_INWARD_OK", edge_inward_ok_default);
        const uint32_t edge_inward_penalty = env_u32("LORR_GG_RANDOM_EDGE_INWARD_PENALTY", edge_inward_penalty_default);
        const uint32_t edge_inward_parallel = env_u32(
            "LORR_GG_RANDOM_EDGE_INWARD_PARALLEL", edge_inward_parallel_default);
        for (uint32_t x = 0; x < rows; x++) {
            for (uint32_t y = 0; y < cols; y++) {
                if (y < edge_inward_width) {
                    set(x, y, x, y, 0, 0, edge_inward_ok);
                    set(x, y, x, y, 2, 0, edge_inward_penalty);
                    if (edge_inward_parallel > 0) {
                        add(x, y, x, y, 1, 0, edge_inward_parallel);
                        add(x, y, x, y, 3, 0, edge_inward_parallel);
                    }
                }
                if (cols - 1 - y < edge_inward_width) {
                    set(x, y, x, y, 2, 0, edge_inward_ok);
                    set(x, y, x, y, 0, 0, edge_inward_penalty);
                    if (edge_inward_parallel > 0) {
                        add(x, y, x, y, 1, 0, edge_inward_parallel);
                        add(x, y, x, y, 3, 0, edge_inward_parallel);
                    }
                }
                if (x < edge_inward_width) {
                    set(x, y, x, y, 1, 0, edge_inward_ok);
                    set(x, y, x, y, 3, 0, edge_inward_penalty);
                    if (edge_inward_parallel > 0) {
                        add(x, y, x, y, 0, 0, edge_inward_parallel);
                        add(x, y, x, y, 2, 0, edge_inward_parallel);
                    }
                }
                if (rows - 1 - x < edge_inward_width) {
                    set(x, y, x, y, 3, 0, edge_inward_ok);
                    set(x, y, x, y, 1, 0, edge_inward_penalty);
                    if (edge_inward_parallel > 0) {
                        add(x, y, x, y, 0, 0, edge_inward_parallel);
                        add(x, y, x, y, 2, 0, edge_inward_parallel);
                    }
                }
            }
        }
    }
}

void GraphGuidance::set_room() {
    bool use_grid = true;
    bool use_doors = true;
    bool use_far = true;
    uint32_t grid_penalty_default = PENALTY_WEIGHT;
    uint32_t grid_ok_default = OK_WEIGHT;
    uint32_t door_weight_default = 15;
    uint32_t far_peak_default = 8;
    uint32_t far_peak_rot_default = 0;
    uint32_t far_peak_wait_default = 4;

    switch (env_u32("LORR_GG_ROOM_PROFILE", 0)) {
        case 1:
            use_doors = false;
            use_far = false;
            break;
        case 2:
            use_far = false;
            break;
        case 3:
            use_doors = false;
            break;
        case 4:
            grid_penalty_default = 90;
            break;
        case 5:
            grid_penalty_default = 90;
            use_far = false;
            break;
        case 6:
            use_grid = false;
            use_far = false;
            break;
        case 7:
            use_grid = false;
            break;
        case 8:
            grid_penalty_default = 90;
            use_doors = false;
            use_far = false;
            break;
        case 9:
            door_weight_default = 5;
            use_far = false;
            break;
        case 10:
            far_peak_default = 0;
            far_peak_wait_default = 0;
            break;
        default:
            break;
    }

    if (use_grid) {
        const uint32_t grid_penalty = env_u32("LORR_GG_ROOM_GRID_PENALTY", grid_penalty_default);
        const uint32_t grid_ok = env_u32("LORR_GG_ROOM_GRID_OK", grid_ok_default);
        set_grid(grid_penalty, grid_ok, 1, 1);
    }

    // ROOM-карта = регулярная сетка комнат, разделённых стенами с
    // 1-клеточными дверьми. Двери — главные узкие места. Назначаем
    // им дешёвый вес для FW в направлении прохода через стену, чтобы
    // Dijkstra строил маршруты через двери, а не упирался в стены.
    const uint32_t door_weight = env_u32("LORR_GG_ROOM_DOOR_WEIGHT", door_weight_default);

    // Определяем "стенные" строки/столбцы по доле блокированных клеток.
    std::vector<bool> is_wall_row(rows, false);
    std::vector<bool> is_wall_col(cols, false);

    for (uint32_t x = 0; x < rows; x++) {
        uint32_t blocked = 0;
        for (uint32_t y = 0; y < cols; y++) {
            if (!Position(x, y, 0).is_valid()) {
                blocked++;
            }
        }
        if (blocked * 2 >= cols) {
            is_wall_row[x] = true;
        }
    }

    for (uint32_t y = 0; y < cols; y++) {
        uint32_t blocked = 0;
        for (uint32_t x = 0; x < rows; x++) {
            if (!Position(x, y, 0).is_valid()) {
                blocked++;
            }
        }
        if (blocked * 2 >= rows) {
            is_wall_col[y] = true;
        }
    }

    // Двери в стенных линиях получают низкий вес для FW в нужном направлении.
    if (use_doors) {
        for (uint32_t x = 0; x < rows; x++) {
            for (uint32_t y = 0; y < cols; y++) {
                if (!Position(x, y, 0).is_valid()) {
                    continue;
                }
                if (is_wall_row[x]) {
                    set(x, y, x, y, 1, 0, door_weight);
                    set(x, y, x, y, 3, 0, door_weight);
                }
                if (is_wall_col[y]) {
                    set(x, y, x, y, 0, 0, door_weight);
                    set(x, y, x, y, 2, 0, door_weight);
                }
            }
        }
    }

    if (!use_far) {
        return;
    }

    // BFS-расстояние от центра карты в клетках (с учётом стен/дверей).
    // Чем дальше клетка от центра — тем больше штраф, чтобы транзитный
    // трафик предпочитал центральные комнаты как hub.
    const int32_t cx_init = static_cast<int32_t>(rows) / 2;
    const int32_t cy_init = static_cast<int32_t>(cols) / 2;
    int32_t start_x = cx_init;
    int32_t start_y = cy_init;
    if (!Position(start_x, start_y, 0).is_valid()) {
        const int32_t max_r = static_cast<int32_t>(std::max(rows, cols));
        bool found = false;
        for (int32_t r = 1; r < max_r && !found; r++) {
            for (int32_t dx = -r; dx <= r && !found; dx++) {
                for (int32_t dy = -r; dy <= r && !found; dy++) {
                    if (std::max(std::abs(dx), std::abs(dy)) != r) {
                        continue;
                    }
                    const int32_t nx = cx_init + dx;
                    const int32_t ny = cy_init + dy;
                    if (nx < 0 || nx >= static_cast<int32_t>(rows) ||
                        ny < 0 || ny >= static_cast<int32_t>(cols)) {
                        continue;
                    }
                    if (Position(nx, ny, 0).is_valid()) {
                        start_x = nx;
                        start_y = ny;
                        found = true;
                    }
                }
            }
        }
    }

    constexpr int32_t kUnreached = -1;
    std::vector<int32_t> dist(rows * cols, kUnreached);
    dist[start_x * cols + start_y] = 0;
    std::queue<std::pair<int32_t, int32_t>> bfs;
    bfs.emplace(start_x, start_y);
    int32_t max_dist = 0;
    constexpr int32_t kDx[4] = {0, 1, 0, -1};
    constexpr int32_t kDy[4] = {1, 0, -1, 0};
    while (!bfs.empty()) {
        const auto [x, y] = bfs.front();
        bfs.pop();
        const int32_t d = dist[x * cols + y];
        if (d > max_dist) {
            max_dist = d;
        }
        for (int32_t i = 0; i < 4; i++) {
            const int32_t nx = x + kDx[i];
            const int32_t ny = y + kDy[i];
            if (nx < 0 || nx >= static_cast<int32_t>(rows) ||
                ny < 0 || ny >= static_cast<int32_t>(cols)) {
                continue;
            }
            const uint32_t idx = nx * cols + ny;
            if (dist[idx] != kUnreached) {
                continue;
            }
            if (!Position(nx, ny, 0).is_valid()) {
                continue;
            }
            dist[idx] = d + 1;
            bfs.emplace(nx, ny);
        }
    }

    const uint32_t far_peak = env_u32("LORR_GG_ROOM_FAR_PEAK", far_peak_default);
    const uint32_t far_peak_rot = env_u32("LORR_GG_ROOM_FAR_PEAK_ROT", far_peak_rot_default);
    const uint32_t far_peak_wait = env_u32("LORR_GG_ROOM_FAR_PEAK_WAIT", far_peak_wait_default);

    if (max_dist > 0) {
        for (uint32_t x = 0; x < rows; x++) {
            for (uint32_t y = 0; y < cols; y++) {
                if (!Position(x, y, 0).is_valid()) {
                    continue;
                }
                if (is_wall_row[x] || is_wall_col[y]) {
                    continue;
                }
                const int32_t d = dist[x * cols + y];
                if (d <= 0) {
                    continue;
                }
                const uint32_t bump_fw = static_cast<uint32_t>(
                    static_cast<int64_t>(far_peak) * d / max_dist);
                const uint32_t bump_rot = static_cast<uint32_t>(
                    static_cast<int64_t>(far_peak_rot) * d / max_dist);
                const uint32_t bump_wait = static_cast<uint32_t>(
                    static_cast<int64_t>(far_peak_wait) * d / max_dist);
                for (uint32_t dir = 0; dir < DIRECTIONS_NUM; dir++) {
                    if (bump_fw > 0) {
                        add(x, y, x, y, dir, 0, bump_fw);
                    }
                    if (bump_rot > 0) {
                        add(x, y, x, y, dir, 1, bump_rot);
                        add(x, y, x, y, dir, 2, bump_rot);
                    }
                    if (bump_wait > 0) {
                        add(x, y, x, y, dir, 3, bump_wait);
                    }
                }
            }
        }
    }
}

void GraphGuidance::set_maze() {
    // Softer grid (PENALTY=80, OK=20 = 4x): жёсткий 10x на лабиринте
    // создаёт огромные обходы при вынужденном движении против полосы.
    constexpr uint32_t SOFT_PENALTY = 80;
    constexpr uint32_t SOFT_OK = 20;
    // v20: flipped grid в обеих половинах rows и cols. Создаёт snake-like
    // flow с сменой направления в середине карты — на лабиринте даёт
    // существенный буст vs неперевёрнутый grid (sum 1399 vs 1356).
    for (uint32_t x = 0; x < rows; x++) {
        const bool flip = (x >= rows / 2);
        const bool x_even = (x & 1) ^ flip;
        if (x_even) {
            set(x, 0, x, cols - 1, 0, 0, SOFT_PENALTY);
            set(x, 0, x, cols - 1, 2, 0, SOFT_OK);
        } else {
            set(x, 0, x, cols - 1, 2, 0, SOFT_PENALTY);
            set(x, 0, x, cols - 1, 0, 0, SOFT_OK);
        }
    }
    for (uint32_t y = 0; y < cols; y++) {
        const bool flip = (y >= cols / 2);
        const bool y_even = (y & 1) ^ flip;
        if (y_even) {
            set(0, y, rows - 1, y, 1, 0, SOFT_PENALTY);
            set(0, y, rows - 1, y, 3, 0, SOFT_OK);
        } else {
            set(0, y, rows - 1, y, 3, 0, SOFT_PENALTY);
            set(0, y, rows - 1, y, 1, 0, SOFT_OK);
        }
    }

    // BFS-distance штраф от центра карты. Дальние коридоры/тупики дороже,
    // транзитный трафик предпочитает центральные коридоры.
    const int32_t cx_init = static_cast<int32_t>(rows) / 2;
    const int32_t cy_init = static_cast<int32_t>(cols) / 2;
    int32_t start_x = cx_init;
    int32_t start_y = cy_init;
    if (!Position(start_x, start_y, 0).is_valid()) {
        const int32_t max_r = static_cast<int32_t>(std::max(rows, cols));
        bool found = false;
        for (int32_t r = 1; r < max_r && !found; r++) {
            for (int32_t dx = -r; dx <= r && !found; dx++) {
                for (int32_t dy = -r; dy <= r && !found; dy++) {
                    if (std::max(std::abs(dx), std::abs(dy)) != r) {
                        continue;
                    }
                    const int32_t nx = cx_init + dx;
                    const int32_t ny = cy_init + dy;
                    if (nx < 0 || nx >= static_cast<int32_t>(rows) ||
                        ny < 0 || ny >= static_cast<int32_t>(cols)) {
                        continue;
                    }
                    if (Position(nx, ny, 0).is_valid()) {
                        start_x = nx;
                        start_y = ny;
                        found = true;
                    }
                }
            }
        }
    }

    constexpr int32_t kUnreached = -1;
    std::vector<int32_t> dist(rows * cols, kUnreached);
    dist[start_x * cols + start_y] = 0;
    std::queue<std::pair<int32_t, int32_t>> bfs;
    bfs.emplace(start_x, start_y);
    int32_t max_dist = 0;
    constexpr int32_t kDx[4] = {0, 1, 0, -1};
    constexpr int32_t kDy[4] = {1, 0, -1, 0};
    while (!bfs.empty()) {
        const auto [x, y] = bfs.front();
        bfs.pop();
        const int32_t d = dist[x * cols + y];
        if (d > max_dist) {
            max_dist = d;
        }
        for (int32_t i = 0; i < 4; i++) {
            const int32_t nx = x + kDx[i];
            const int32_t ny = y + kDy[i];
            if (nx < 0 || nx >= static_cast<int32_t>(rows) ||
                ny < 0 || ny >= static_cast<int32_t>(cols)) {
                continue;
            }
            const uint32_t idx = nx * cols + ny;
            if (dist[idx] != kUnreached) {
                continue;
            }
            if (!Position(nx, ny, 0).is_valid()) {
                continue;
            }
            dist[idx] = d + 1;
            bfs.emplace(nx, ny);
        }
    }

    constexpr uint32_t MAZE_FAR_PEAK = 0;
    constexpr uint32_t MAZE_FAR_PEAK_WAIT = 4;
    if (max_dist > 0) {
        for (uint32_t x = 0; x < rows; x++) {
            for (uint32_t y = 0; y < cols; y++) {
                if (!Position(x, y, 0).is_valid()) {
                    continue;
                }
                const int32_t d = dist[x * cols + y];
                if (d <= 0) {
                    continue;
                }
                const uint32_t bump_fw = static_cast<uint32_t>(
                    static_cast<int64_t>(MAZE_FAR_PEAK) * d / max_dist);
                const uint32_t bump_wait = static_cast<uint32_t>(
                    static_cast<int64_t>(MAZE_FAR_PEAK_WAIT) * d / max_dist);
                for (uint32_t dir = 0; dir < DIRECTIONS_NUM; dir++) {
                    if (bump_fw > 0) {
                        add(x, y, x, y, dir, 0, bump_fw);
                    }
                    if (bump_wait > 0) {
                        add(x, y, x, y, dir, 3, bump_wait);
                    }
                }
            }
        }
    }
}

void GraphGuidance::set_walls() {
    for (uint32_t x = 0; x < rows; x++) {
        for (uint32_t y = 0; y < cols; y++) {
            const uint32_t pos = x * cols + y + 1;
            for (uint32_t dir = 0; dir < 4; dir++) {
                for (uint32_t action = 0; action < 4; action++) {
                    if (!Position(x, y, dir).is_valid()) {
                        graph[pos][dir][action] = 0;
                    }
                }
            }
        }
    }
}

GraphGuidance::GraphGuidance(uint32_t rows, uint32_t cols) : rows(rows), cols(cols), graph(rows * cols + 1) {
    set_default();
}

GraphGuidance::GraphGuidance(MapType type, const Map &map)
    : rows(map.get_rows()), cols(map.get_cols()), graph(map.get_rows() * map.get_cols() + 1) {
    set_default();
    if (type == MapType::WAREHOUSE) {
        set_warehouse();
        set_walls();
    } else if (type == MapType::GAME) {
        set_game();
        set_walls();
    } else if (type == MapType::CITY) {
        set_city();
        set_walls();
    } else if (type == MapType::IRON_HARVEST) {
        set_iron();
        set_walls();
    } else if (type == MapType::RANDOM) {
        set_random();
        set_walls();
    } else if (type == MapType::ROOM) {
        set_room();
        set_walls();
    } else if (type == MapType::MAZE) {
        set_maze();
        set_walls();
    } else {
        // SIMPLE — через GuidanceMap.
        // GuidanceMap::set_<map> либо читает .txt со стрелками (room, maze),
        // либо оставляет 'desired' как все '.' (simple), что в
        // GraphGuidance(GuidanceMap) даёт нейтральные веса w1=2 повсеместно
        // и затем set_walls() обнуляет walls.
        const GuidanceMap gmap(type, map);
        *this = GraphGuidance(gmap);
    }
}

GraphGuidance::GraphGuidance(const GuidanceMap &gmap)
    : rows(gmap.get_rows()), cols(gmap.get_cols()), graph(gmap.get_rows() * gmap.get_cols() + 1) {
    set_default();


    for (uint32_t x = 0; x < rows; x++) {
        for (uint32_t y = 0; y < cols; y++) {
            if (gmap.get(x, y) == '@') {
                continue;
            }
            const uint32_t pos = x * cols + y + 1;

            constexpr uint32_t w1 = 2;
            constexpr uint32_t w2 = 4;
            constexpr uint32_t w3 = 6;

            for (uint32_t dir = 0; dir < 4; dir++) {
                for (uint32_t action = 0; action < ACTIONS_NUM; action++) {
                    graph[pos][dir][action] = w1;
                }
            }

            uint32_t dir = 0;
            if (gmap.get(x, y) == '>') {
                dir = 0;
            } else if (gmap.get(x, y) == 'v') {
                dir = 1;
            } else if (gmap.get(x, y) == '<') {
                dir = 2;
            } else if (gmap.get(x, y) == '^') {
                dir = 3;
            } else {// '.'
                continue;
            }

            // 0:east  >
            // 1:south v
            // 2:west  <
            // 3:north ^

            //FW:  0
            //CR:  1
            //CCR: 2
            //W:   3

            // recommend direction
            // >
            graph[pos][dir][0] = w1;// FW
            graph[pos][dir][1] = w1;// CR
            graph[pos][dir][2] = w1;// CCR
            graph[pos][dir][3] = w1;// W

            dir = (dir + 1) % 4;

            // v
            graph[pos][dir][0] = w3;// FW
            graph[pos][dir][1] = w1;// CR
            graph[pos][dir][2] = w1;// CCR
            graph[pos][dir][3] = w1;// W

            dir = (dir + 1) % 4;

            // <
            graph[pos][dir][0] = w3;// FW
            graph[pos][dir][1] = w1;// CR
            graph[pos][dir][2] = w1;// CCR
            graph[pos][dir][3] = w1;// W

            dir = (dir + 1) % 4;

            // ^
            graph[pos][dir][0] = w3;// FW
            graph[pos][dir][1] = w1;// CR
            graph[pos][dir][2] = w1;// CCR
            graph[pos][dir][3] = w1;// W
        }
    }

    set_walls();
}

uint32_t GraphGuidance::get(const Position &p, uint32_t action) const {
    ASSERT(p.get_pos() < graph.size(), 234, "invalid pos");
    ASSERT(action < ACTIONS_NUM, 235, "invalid action");
    ASSERT(p.get_dir() < DIRECTIONS_NUM, 236, "invalid dir");
    return graph[p.get_pos()][p.get_dir()][action];
}

void GraphGuidance::set(const Position &p, uint32_t action, uint32_t weight) {
    ASSERT(p.get_pos() < graph.size(), 237, "invalid pos");
    ASSERT(action < ACTIONS_NUM, 238, "invalid action");
    ASSERT(p.get_dir() < DIRECTIONS_NUM, 239, "invalid dir");
    graph[p.get_pos()][p.get_dir()][action] = weight;
}

uint32_t GraphGuidance::get_size() const {
    return graph.size();
}

uint32_t GraphGuidance::get_rows() const {
    return rows;
}

uint32_t GraphGuidance::get_cols() const {
    return cols;
}

std::istream &operator>>(std::istream &input, GraphGuidance &gg) {
    uint32_t rows, cols;
    input >> rows >> cols;
    gg = GraphGuidance(rows, cols);
    std::string token;
    for (uint32_t dir = 0; dir < DIRECTIONS_NUM; dir++) {
        for (uint32_t action = 0; action < ACTIONS_NUM; action++) {
            for (uint32_t pos = 1; pos < gg.graph.size(); pos++) {
                input >> token;
                // "x" / "X" — sentinel «действие заблокировано». Любая другая
                // строка трактуется как обычное беззнаковое целое.
                if (token == "x" || token == "X") {
                    gg.graph[pos][dir][action] = BLOCKED_WEIGHT;
                } else {
                    gg.graph[pos][dir][action] = static_cast<uint32_t>(std::stoul(token));
                }
            }
        }
    }
    return input;
}

std::ostream &operator<<(std::ostream &output, const GraphGuidance &gg) {
    output << gg.rows << ' ' << gg.cols << '\n';
    for (uint32_t dir = 0; dir < DIRECTIONS_NUM; dir++) {
        for (uint32_t action = 0; action < ACTIONS_NUM; action++) {
            for (uint32_t pos = 1; pos < gg.graph.size(); pos++) {
                if (pos != 1) {
                    output << ' ';
                }
                if (gg.graph[pos][dir][action] == BLOCKED_WEIGHT) {
                    output << 'x';
                } else {
                    output << gg.graph[pos][dir][action];
                }
            }
            output << '\n';
        }
    }
    return output;
}

GraphGuidance &get_gg() {
    static GraphGuidance gg;
    return gg;
}

} // namespace straple
