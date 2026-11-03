#include <environment/graph_guidance.hpp>

#include <environment/position.hpp>
#include <utils/assert.hpp>
#include <utils/debug_log.hpp>
#include <utils/env.hpp>

#include <algorithm>
#include <queue>
#include <stdexcept>
#include <string>
#include <utility>


namespace straple {

constexpr uint32_t PENALTY_WEIGHT = 200;
constexpr uint32_t OK_WEIGHT = 20;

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
    // Env-свипуемы (LORR_GG_IRON_*), дефолты = текущий baseline (byte-identical).
    // ⚠ PENALTY > 17 рискует uint16-overflow HM (см. ASSERT 182 в build_row).
    const uint32_t IRON_PENALTY = env_u32("LORR_GG_IRON_PENALTY", 10);
    const uint32_t IRON_OK = env_u32("LORR_GG_IRON_OK", 1);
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

// ===== Зональная программная раскраска warehouse (fulfill) =====
//
// Структура warehouse_long_corridor_large (140x500): сверху/снизу полосы доков
// и горизонтальные магистрали, слева/справа вертикальные магистрали с
// карманами у кромки, в центре — полочное поле из 1-клеточных горизонтальных
// коридоров (H-туннели) и сквозных вертикальных проходов каждые ~13 колонок
// (V-туннели) с перекрёстками на пересечениях. Все зоны детектируются по
// профилям стен и локальным признакам, без захардкоженных координат.
// Дефолтные веса — эквивалент ручного GG "v9" на живых рёбрах.

namespace {

enum class WarehouseZone : uint8_t {
    WALL,
    H_TUNNEL,
    V_TUNNEL,
    CROSS,
    HIGHWAY_HORIZONTAL,
    HIGHWAY_VERTICAL,
    BAY,
    POCKET,
    OPEN,
};

enum class FlowDirection : uint8_t {
    NEUTRAL,
    FORWARD, // восток по горизонтали / юг по вертикали
    BACKWARD,// запад по горизонтали / север по вертикали
};

struct WarehouseLayout {
    bool recognized = false;
    std::vector<WarehouseZone> zone;
    std::vector<int32_t> corridor_index_by_row;
    std::vector<int32_t> vtunnel_index_by_col;
};

constexpr double kShelfRowMinWallFraction = 0.6;
constexpr double kHighwayRowMaxWallFraction = 0.1;
constexpr double kHighwayColMaxWallFraction = 0.05;
constexpr double kVTunnelMinFreeFraction = 0.9;
constexpr uint32_t kAgainstBlockedFallback = 100;

WarehouseLayout build_warehouse_layout(const Map &map) {
    WarehouseLayout layout;
    const int32_t rows = static_cast<int32_t>(map.get_rows());
    const int32_t cols = static_cast<int32_t>(map.get_cols());
    if (rows == 0 || cols == 0) {
        return layout;
    }
    const auto is_wall = [&](int32_t x, int32_t y) {
        if (x < 0 || x >= rows || y < 0 || y >= cols) {
            return true;
        }
        return !map.is_free(static_cast<uint32_t>(x * cols + y + 1));
    };

    std::vector<int32_t> wall_count_by_row(rows, 0);
    for (int32_t x = 0; x < rows; x++) {
        for (int32_t y = 0; y < cols; y++) {
            if (is_wall(x, y)) {
                wall_count_by_row[x]++;
            }
        }
    }

    std::vector<bool> is_shelf_row(rows, false);
    int32_t field_top = -1;
    int32_t field_bottom = -1;
    for (int32_t x = 0; x < rows; x++) {
        if (wall_count_by_row[x] > static_cast<double>(cols) * kShelfRowMinWallFraction) {
            is_shelf_row[x] = true;
            if (field_top < 0) {
                field_top = x;
            }
            field_bottom = x;
        }
    }
    if (field_top < 0 || field_top == field_bottom) {
        return layout;
    }

    layout.corridor_index_by_row.assign(rows, -1);
    int32_t corridor_count = 0;
    for (int32_t x = field_top; x <= field_bottom; x++) {
        if (!is_shelf_row[x]) {
            layout.corridor_index_by_row[x] = corridor_count++;
        }
    }
    if (corridor_count == 0) {
        return layout;
    }

    const auto is_highway_row = [&](int32_t x) {
        return wall_count_by_row[x] < static_cast<double>(cols) * kHighwayRowMaxWallFraction;
    };
    int32_t hw_top_first = field_top;
    while (hw_top_first > 0 && is_highway_row(hw_top_first - 1)) {
        hw_top_first--;
    }
    int32_t hw_bottom_last = field_bottom;
    while (hw_bottom_last + 1 < rows && is_highway_row(hw_bottom_last + 1)) {
        hw_bottom_last++;
    }

    const int32_t field_height = field_bottom - field_top + 1;
    std::vector<int32_t> field_wall_count_by_col(cols, 0);
    for (int32_t y = 0; y < cols; y++) {
        for (int32_t x = field_top; x <= field_bottom; x++) {
            if (is_wall(x, y)) {
                field_wall_count_by_col[y]++;
            }
        }
    }
    const auto is_open_col = [&](int32_t y) {
        return field_wall_count_by_col[y] < static_cast<double>(field_height) * kHighwayColMaxWallFraction;
    };
    int32_t hw_left_first = 0;
    while (hw_left_first < cols && !is_open_col(hw_left_first)) {
        hw_left_first++;
    }
    int32_t hw_left_last = hw_left_first;
    while (hw_left_last + 1 < cols && is_open_col(hw_left_last + 1)) {
        hw_left_last++;
    }
    int32_t hw_right_last = cols - 1;
    while (hw_right_last >= 0 && !is_open_col(hw_right_last)) {
        hw_right_last--;
    }
    int32_t hw_right_first = hw_right_last;
    while (hw_right_first - 1 >= 0 && is_open_col(hw_right_first - 1)) {
        hw_right_first--;
    }
    if (hw_left_first >= cols || hw_right_last < 0 || hw_left_last >= hw_right_first) {
        return layout;
    }

    const int32_t shelf_row_count = field_height - corridor_count;
    layout.vtunnel_index_by_col.assign(cols, -1);
    int32_t vtunnel_count = 0;
    for (int32_t y = hw_left_last + 1; y < hw_right_first; y++) {
        int32_t free_in_shelf_rows = 0;
        for (int32_t x = field_top; x <= field_bottom; x++) {
            if (is_shelf_row[x] && !is_wall(x, y)) {
                free_in_shelf_rows++;
            }
        }
        if (free_in_shelf_rows > static_cast<double>(shelf_row_count) * kVTunnelMinFreeFraction) {
            layout.vtunnel_index_by_col[y] = vtunnel_count++;
        }
    }
    if (vtunnel_count == 0) {
        return layout;
    }

    layout.zone.assign(static_cast<size_t>(rows) * cols, WarehouseZone::WALL);
    for (int32_t x = 0; x < rows; x++) {
        for (int32_t y = 0; y < cols; y++) {
            if (is_wall(x, y)) {
                continue;
            }
            WarehouseZone zone = WarehouseZone::OPEN;
            if (x < hw_top_first || x > hw_bottom_last) {
                zone = WarehouseZone::BAY;
            } else if (x < field_top || x > field_bottom) {
                zone = WarehouseZone::HIGHWAY_HORIZONTAL;
            } else if (y < hw_left_first || y > hw_right_last) {
                zone = WarehouseZone::POCKET;
            } else if (y <= hw_left_last || y >= hw_right_first) {
                zone = WarehouseZone::HIGHWAY_VERTICAL;
            } else {
                const bool wall_north = is_wall(x - 1, y);
                const bool wall_south = is_wall(x + 1, y);
                const bool wall_west = is_wall(x, y - 1);
                const bool wall_east = is_wall(x, y + 1);
                const int32_t free_sides = static_cast<int32_t>(!wall_north) + static_cast<int32_t>(!wall_south) +
                                           static_cast<int32_t>(!wall_west) + static_cast<int32_t>(!wall_east);
                const int32_t wall_diagonals =
                        static_cast<int32_t>(is_wall(x - 1, y - 1)) + static_cast<int32_t>(is_wall(x - 1, y + 1)) +
                        static_cast<int32_t>(is_wall(x + 1, y - 1)) + static_cast<int32_t>(is_wall(x + 1, y + 1));
                if (wall_north && wall_south) {
                    zone = WarehouseZone::H_TUNNEL;
                } else if (wall_west && wall_east) {
                    zone = WarehouseZone::V_TUNNEL;
                } else if (free_sides >= 3 && wall_diagonals >= 2) {
                    zone = WarehouseZone::CROSS;
                }
            }
            layout.zone[static_cast<size_t>(x) * cols + y] = zone;
        }
    }

    layout.recognized = true;
    return layout;
}

uint32_t env_against(const char *name, const uint32_t fallback) {
    // 0 в env трактуется как «полный блок» (BLOCKED_WEIGHT): нулевой вес
    // зарезервирован под стены и как валидное значение не имеет смысла.
    const uint32_t value = env_u32(name, fallback);
    if (value == 0) {
        return BLOCKED_WEIGHT;
    }
    return value;
}

} // namespace

WarehouseZoneWeights warehouse_zone_weights_for_test(const TestType test_type) {
    WarehouseZoneWeights weights;
    // Пресет v2 «cheap base + moderate contraflow»: программная схема, обошедшая
    // hand-tuned файловый GG на fulfill-A/C. Дёшево ехать везде (внутри ok=2,
    // снаружи outside_ok=1), умеренный штраф против потока (внутри 100, снаружи 5),
    // дешёвый rotate/wait — без пере-штрафа проезда ПО аислам (в отличие от v1, где
    // v_tunnel_along=100 душил вертикальные аислы). Env LORR_GG_WH_* переопределяют
    // поверх. Дифференциация по тестам — в switch ниже (A/C: v2; B: дефолты-v9).
    const auto apply_v2 = [](WarehouseZoneWeights &w) {
        w.ok = 2;
        w.outside_ok = 1;
        w.h_tunnel_against = 100;
        w.v_tunnel_against = 100;
        w.cross_against = 100;
        w.highway_against = 5;
        w.bay_against = 5;
        w.h_tunnel_rotate_along = 2;
        w.h_tunnel_rotate_across = 2;
        w.v_tunnel_rotate = 2;
        w.cross_rotate = 2;
        w.open_rotate = 2;
        w.tunnel_wait = 2;
        w.cross_wait = 2;
    };
    switch (test_type) {
        case TestType::FULFILL_A:
        case TestType::FULFILL_C:
            // v2 — ОДИНАКОВЫЙ GG для A и C (запрос юзера): на A дал +15% над файловым GG.
            apply_v2(weights);
            break;
        case TestType::FULFILL_B:
            // v9 (дефолты WarehouseZoneWeights): жёсткий contraflow бывшего
            // файлового GG. На B (5000 агентов, ac=3, ниже плотность) v9 держит
            // 70-72k, v2 просаживал до 65k — оставляем дефолты без apply_v2.
            break;
        default:
            break;
    }

    weights.ok = env_u32("LORR_GG_WH_OK", weights.ok);
    weights.h_tunnel_against = env_against("LORR_GG_WH_H_TUNNEL_AGAINST", weights.h_tunnel_against);
    weights.v_tunnel_against = env_against("LORR_GG_WH_V_TUNNEL_AGAINST", weights.v_tunnel_against);
    weights.cross_against = env_against("LORR_GG_WH_CROSS_AGAINST", weights.cross_against);
    weights.highway_against = env_against("LORR_GG_WH_HIGHWAY_AGAINST", weights.highway_against);
    weights.bay_against = env_against("LORR_GG_WH_BAY_AGAINST", weights.bay_against);
    weights.h_tunnel_rotate_along = env_u32("LORR_GG_WH_H_TUNNEL_ROT_ALONG", weights.h_tunnel_rotate_along);
    weights.h_tunnel_rotate_across = env_u32("LORR_GG_WH_H_TUNNEL_ROT_ACROSS", weights.h_tunnel_rotate_across);
    weights.v_tunnel_rotate = env_u32("LORR_GG_WH_V_TUNNEL_ROT", weights.v_tunnel_rotate);
    weights.cross_rotate = env_u32("LORR_GG_WH_CROSS_ROT", weights.cross_rotate);
    weights.open_rotate = env_u32("LORR_GG_WH_OPEN_ROT", weights.open_rotate);
    weights.tunnel_wait = env_u32("LORR_GG_WH_TUNNEL_WAIT", weights.tunnel_wait);
    weights.cross_wait = env_u32("LORR_GG_WH_CROSS_WAIT", weights.cross_wait);
    weights.highway_wait = env_u32("LORR_GG_WH_HIGHWAY_WAIT", weights.highway_wait);
    weights.bay_wait = env_u32("LORR_GG_WH_BAY_WAIT", weights.bay_wait);
    weights.pocket_wait = env_u32("LORR_GG_WH_POCKET_WAIT", weights.pocket_wait);
    weights.corridor_flow_phase = env_u32("LORR_GG_WH_CORRIDOR_PHASE", weights.corridor_flow_phase);
    weights.vtunnel_flow_phase = env_u32("LORR_GG_WH_VTUNNEL_PHASE", weights.vtunnel_flow_phase);
    weights.highway_row_phase = env_u32("LORR_GG_WH_ROW_PHASE", weights.highway_row_phase);
    weights.highway_col_phase = env_u32("LORR_GG_WH_COL_PHASE", weights.highway_col_phase);
    weights.outside_ok = env_u32("LORR_GG_WH_OUTSIDE_OK", weights.outside_ok);
    weights.v_tunnel_along = env_u32("LORR_GG_WH_V_TUNNEL_ALONG", weights.v_tunnel_along);
    weights.h_tunnel_along = env_u32("LORR_GG_WH_H_TUNNEL_ALONG", weights.h_tunnel_along);
    return weights;
}

void GraphGuidance::set_warehouse(const Map &map) {
    // fulfill-C по дефолту строит ТОТ ЖЕ v2-GG, что fulfill-A (запрос юзера). Flowlane
    // (жёсткий one-way) — опциональный эксперимент за LORR_GG_WH_FLOWLANE=1 (единственный
    // замер −56% на SYNC vs v2 → не дефолт). Остальные warehouse-тесты не затрагиваются.
    if (get_test_type() == TestType::FULFILL_C && env_u32("LORR_GG_WH_FLOWLANE", 0u) != 0u) {
        set_warehouse_flowlane(map);
        return;
    }
    set_warehouse(map, warehouse_zone_weights_for_test(get_test_type()));
}

void GraphGuidance::set_warehouse(const Map &map, const WarehouseZoneWeights &weights) {
    const WarehouseLayout layout = build_warehouse_layout(map);
    if (!layout.recognized) {
        DEBUG_LOG("[GG] set_warehouse: структура полочного поля не распознана, фолбэк на set_grid");
        set_grid(90, 20, 1, 6);
        return;
    }

    // Направления потоков: H-коридоры и V-туннели чередуются по индексу
    // (snake), магистрали/доки/карманы — полосы по глобальной чётности
    // ряда/колонки. Вертикальные магистрали и карманы по горизонтали
    // продолжают направление коридора своего ряда.
    const auto corridor_flow = [&](int32_t x) {
        const int32_t index = layout.corridor_index_by_row[x];
        if (index < 0) {
            return FlowDirection::NEUTRAL;
        }
        const bool westbound = ((static_cast<uint32_t>(index) + weights.corridor_flow_phase) & 1u) == 0u;
        return westbound ? FlowDirection::BACKWARD : FlowDirection::FORWARD;
    };
    const auto vtunnel_flow = [&](int32_t y) {
        const int32_t index = layout.vtunnel_index_by_col[y];
        if (index < 0) {
            return FlowDirection::NEUTRAL;
        }
        const bool northbound = ((static_cast<uint32_t>(index) + weights.vtunnel_flow_phase) & 1u) == 0u;
        return northbound ? FlowDirection::BACKWARD : FlowDirection::FORWARD;
    };
    const auto row_lane_flow = [&](uint32_t x) {
        const bool eastbound = ((x + weights.highway_row_phase) & 1u) == 1u;
        return eastbound ? FlowDirection::FORWARD : FlowDirection::BACKWARD;
    };
    const auto col_lane_flow = [&](uint32_t y) {
        const bool southbound = ((y + weights.highway_col_phase) & 1u) == 1u;
        return southbound ? FlowDirection::FORWARD : FlowDirection::BACKWARD;
    };

    const auto apply_weights = [&](const WarehouseZoneWeights &w) {
        for (uint32_t x = 0; x < rows; x++) {
            for (uint32_t y = 0; y < cols; y++) {
                const WarehouseZone zone = layout.zone[static_cast<size_t>(x) * cols + y];
                if (zone == WarehouseZone::WALL) {
                    continue;
                }

                FlowDirection horizontal = FlowDirection::NEUTRAL;
                FlowDirection vertical = FlowDirection::NEUTRAL;
                const uint32_t inside_ok = w.ok;
                const uint32_t out_ok = w.outside_ok != 0u ? w.outside_ok : w.ok;
                uint32_t along = inside_ok;   // база along-FW клетки (0 в *_along/outside_ok = наследовать ok)
                uint32_t against = w.highway_against;
                uint32_t wait = w.highway_wait;
                switch (zone) {
                    case WarehouseZone::H_TUNNEL:
                        horizontal = corridor_flow(static_cast<int32_t>(x));
                        along = w.h_tunnel_along != 0u ? w.h_tunnel_along : inside_ok;
                        against = w.h_tunnel_against;
                        wait = w.tunnel_wait;
                        break;
                    case WarehouseZone::V_TUNNEL:
                        vertical = vtunnel_flow(static_cast<int32_t>(y));
                        along = w.v_tunnel_along != 0u ? w.v_tunnel_along : inside_ok;
                        against = w.v_tunnel_against;
                        wait = w.tunnel_wait;
                        break;
                    case WarehouseZone::CROSS:
                        horizontal = corridor_flow(static_cast<int32_t>(x));
                        vertical = vtunnel_flow(static_cast<int32_t>(y));
                        against = w.cross_against;
                        wait = w.cross_wait;
                        break;
                    case WarehouseZone::OPEN:
                        horizontal = row_lane_flow(x);
                        vertical = col_lane_flow(y);
                        break;
                    case WarehouseZone::HIGHWAY_HORIZONTAL:
                        horizontal = row_lane_flow(x);
                        vertical = col_lane_flow(y);
                        along = out_ok;
                        break;
                    case WarehouseZone::HIGHWAY_VERTICAL:
                        horizontal = corridor_flow(static_cast<int32_t>(x));
                        vertical = col_lane_flow(y);
                        along = out_ok;
                        break;
                    case WarehouseZone::BAY:
                        horizontal = row_lane_flow(x);
                        vertical = col_lane_flow(y);
                        along = out_ok;
                        against = w.bay_against;
                        wait = w.bay_wait;
                        break;
                    case WarehouseZone::POCKET:
                        horizontal = corridor_flow(static_cast<int32_t>(x));
                        vertical = col_lane_flow(y);
                        along = out_ok;
                        wait = w.pocket_wait;
                        break;
                    case WarehouseZone::WALL:
                        break;
                }

                const uint32_t pos = x * cols + y + 1;
                for (uint32_t dir = 0; dir < DIRECTIONS_NUM; dir++) {
                    uint32_t forward_weight = along;
                    if (dir == 0 && horizontal == FlowDirection::BACKWARD) {
                        forward_weight = against;
                    } else if (dir == 2 && horizontal == FlowDirection::FORWARD) {
                        forward_weight = against;
                    } else if (dir == 1 && vertical == FlowDirection::BACKWARD) {
                        forward_weight = against;
                    } else if (dir == 3 && vertical == FlowDirection::FORWARD) {
                        forward_weight = against;
                    }

                    uint32_t rotate = w.open_rotate;
                    if (zone == WarehouseZone::H_TUNNEL) {
                        rotate = (dir == 0 || dir == 2) ? w.h_tunnel_rotate_along : w.h_tunnel_rotate_across;
                    } else if (zone == WarehouseZone::V_TUNNEL) {
                        rotate = w.v_tunnel_rotate;
                    } else if (zone == WarehouseZone::CROSS) {
                        rotate = w.cross_rotate;
                    }

                    graph[pos][dir][0] = forward_weight;
                    graph[pos][dir][1] = rotate;
                    graph[pos][dir][2] = rotate;
                    graph[pos][dir][3] = wait;
                }
            }
        }
    };

    apply_weights(weights);

    const bool uses_blocked =
            weights.h_tunnel_against == BLOCKED_WEIGHT || weights.v_tunnel_against == BLOCKED_WEIGHT ||
            weights.cross_against == BLOCKED_WEIGHT || weights.highway_against == BLOCKED_WEIGHT ||
            weights.bay_against == BLOCKED_WEIGHT;
    if (!uses_blocked) {
        return;
    }

    if (env_u32("LORR_GG_WH_ALLOW_DISCONNECT", 0u) != 0u) {
        // Эксперимент one-way: держать жёсткие BLOCKED-стены «против потока»
        // внутри склада, НЕ смягчая их до penalty, даже если это рвёт сильную
        // связность. Default-off (флаг отсутствует) — флагман байт-в-байт.
        return;
    }

    // Полный блок «против потока» не должен рвать сильную связность
    // направленного FW-графа: иначе агенты получат недостижимые цели.
    const auto strongly_connected = [&]() {
        constexpr int32_t kDeltaX[4] = {0, 1, 0, -1};
        constexpr int32_t kDeltaY[4] = {1, 0, -1, 0};
        uint32_t free_count = 0;
        uint32_t start_cell = 0;
        bool start_found = false;
        for (uint32_t cell = 0; cell < rows * cols; cell++) {
            if (map.is_free(cell + 1)) {
                free_count++;
                if (!start_found) {
                    start_cell = cell;
                    start_found = true;
                }
            }
        }
        if (!start_found) {
            return true;
        }
        const auto reachable_count = [&](const bool forward) {
            std::vector<char> seen(rows * cols, 0);
            std::vector<uint32_t> stack{start_cell};
            seen[start_cell] = 1;
            uint32_t visited = 1;
            while (!stack.empty()) {
                const uint32_t cell = stack.back();
                stack.pop_back();
                const int32_t x = static_cast<int32_t>(cell / cols);
                const int32_t y = static_cast<int32_t>(cell % cols);
                for (uint32_t dir = 0; dir < DIRECTIONS_NUM; dir++) {
                    const int32_t nx = x + kDeltaX[dir];
                    const int32_t ny = y + kDeltaY[dir];
                    if (nx < 0 || nx >= static_cast<int32_t>(rows) || ny < 0 || ny >= static_cast<int32_t>(cols)) {
                        continue;
                    }
                    const uint32_t neighbor = static_cast<uint32_t>(nx) * cols + static_cast<uint32_t>(ny);
                    if (seen[neighbor] || !map.is_free(neighbor + 1)) {
                        continue;
                    }
                    const uint32_t edge_weight = forward ? graph[cell + 1][dir][0]
                                                         : graph[neighbor + 1][(dir + 2) % 4][0];
                    if (edge_weight == BLOCKED_WEIGHT) {
                        continue;
                    }
                    seen[neighbor] = 1;
                    visited++;
                    stack.push_back(neighbor);
                }
            }
            return visited;
        };
        return reachable_count(true) == free_count && reachable_count(false) == free_count;
    };

    if (strongly_connected()) {
        return;
    }

    WarehouseZoneWeights softened = weights;
    for (uint32_t *field : {&softened.h_tunnel_against, &softened.v_tunnel_against, &softened.cross_against,
                            &softened.highway_against, &softened.bay_against}) {
        if (*field == BLOCKED_WEIGHT) {
            *field = kAgainstBlockedFallback;
        }
    }
    DEBUG_LOG("[GG] set_warehouse: BLOCKED-веса рвут сильную связность, деградация блоков до penalty=",
              kAgainstBlockedFallback);
    apply_weights(softened);
}

void GraphGuidance::set_warehouse_flowlane(const Map &map) {
    const WarehouseLayout layout = build_warehouse_layout(map);
    if (!layout.recognized) {
        DEBUG_LOG("[GG] set_warehouse_flowlane: структура не распознана, фолбэк set_grid");
        set_grid(90, 20, 1, 6);
        return;
    }
    constexpr uint32_t kOk = 10;
    constexpr uint32_t kPenalty = 100;
    constexpr uint32_t kRotate = 10;
    constexpr uint32_t kWait = 1;
    constexpr int32_t kDeltaX[4] = {0, 1, 0, -1};
    constexpr int32_t kDeltaY[4] = {1, 0, -1, 0};

    // along-направление (E=0/S=1/W=2/N=3) потока клетки, либо -1 если оси нет.
    const auto corridor_along = [&](int32_t x) -> int32_t {
        const int32_t index = layout.corridor_index_by_row[x];
        if (index < 0) {
            return -1;
        }
        return (index % 2 == 0) ? 2 : 0;  // чётный H-коридор → West, нечётный → East
    };
    const auto vtunnel_along = [&](int32_t y) -> int32_t {
        const int32_t index = layout.vtunnel_index_by_col[y];
        if (index < 0) {
            return -1;
        }
        return (index % 2 == 0) ? 3 : 1;  // чётный V-туннель → North, нечётный → South
    };
    const auto row_lane_along = [&](int32_t x) -> int32_t {
        return (x % 2 == 1) ? 0 : 2;  // периметр: нечётный ряд → East, чётный → West
    };
    const auto col_lane_along = [&](int32_t y) -> int32_t {
        return (y % 2 == 1) ? 1 : 3;  // периметр: нечётная колонка → South, чётная → North
    };
    const auto rotation_distance = [](int32_t a, int32_t b) -> int32_t {
        const int32_t diff = ((a - b) % 4 + 4) % 4;
        return std::min(diff, 4 - diff);
    };
    const auto is_free_cell = [&](int32_t x, int32_t y) -> bool {
        if (x < 0 || x >= static_cast<int32_t>(rows) || y < 0 || y >= static_cast<int32_t>(cols)) {
            return false;
        }
        return map.is_free(static_cast<uint32_t>(x) * cols + static_cast<uint32_t>(y) + 1);
    };

    for (uint32_t x = 0; x < rows; x++) {
        for (uint32_t y = 0; y < cols; y++) {
            const WarehouseZone zone = layout.zone[static_cast<size_t>(x) * cols + y];
            if (zone == WarehouseZone::WALL) {
                continue;
            }
            const bool inner = zone == WarehouseZone::H_TUNNEL || zone == WarehouseZone::V_TUNNEL ||
                               zone == WarehouseZone::CROSS || zone == WarehouseZone::OPEN;
            int32_t hdir = -1;
            int32_t vdir = -1;
            if (zone == WarehouseZone::H_TUNNEL || zone == WarehouseZone::CROSS) {
                hdir = corridor_along(static_cast<int32_t>(x));
            }
            if (zone == WarehouseZone::V_TUNNEL || zone == WarehouseZone::CROSS) {
                vdir = vtunnel_along(static_cast<int32_t>(y));
            }
            if (!inner || zone == WarehouseZone::OPEN) {
                hdir = row_lane_along(static_cast<int32_t>(x));
                vdir = col_lane_along(static_cast<int32_t>(y));
            }
            const uint32_t against = inner ? BLOCKED_WEIGHT : kPenalty;

            int32_t along[2];
            int32_t along_count = 0;
            if (hdir >= 0 && is_free_cell(static_cast<int32_t>(x) + kDeltaX[hdir],
                                          static_cast<int32_t>(y) + kDeltaY[hdir])) {
                along[along_count++] = hdir;
            }
            if (vdir >= 0 && is_free_cell(static_cast<int32_t>(x) + kDeltaX[vdir],
                                          static_cast<int32_t>(y) + kDeltaY[vdir])) {
                along[along_count++] = vdir;
            }

            const uint32_t pos = x * cols + y + 1;
            for (int32_t dir = 0; dir < 4; dir++) {
                bool is_along = false;
                for (int32_t i = 0; i < along_count; i++) {
                    if (along[i] == dir) {
                        is_along = true;
                    }
                }
                const bool neighbour_free = is_free_cell(static_cast<int32_t>(x) + kDeltaX[dir],
                                                         static_cast<int32_t>(y) + kDeltaY[dir]);
                uint32_t forward = kOk;
                if (along_count > 0 && neighbour_free && !is_along) {
                    forward = against;
                }
                uint32_t rotate_cw = kRotate;
                uint32_t rotate_ccw = kRotate;
                if (along_count > 0) {
                    int32_t cur = 2;
                    int32_t cw = 2;
                    int32_t ccw = 2;
                    for (int32_t i = 0; i < along_count; i++) {
                        cur = std::min(cur, rotation_distance(dir, along[i]));
                        cw = std::min(cw, rotation_distance((dir + 1) % 4, along[i]));
                        ccw = std::min(ccw, rotation_distance((dir + 3) % 4, along[i]));
                    }
                    rotate_cw = (cw > cur) ? against : kRotate;
                    rotate_ccw = (ccw > cur) ? against : kRotate;
                }
                const uint32_t d = static_cast<uint32_t>(dir);
                graph[pos][d][0] = forward;
                graph[pos][d][1] = rotate_cw;
                graph[pos][d][2] = rotate_ccw;
                graph[pos][d][3] = kWait;
            }
        }
    }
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
    // Константы env-свипуемы (LORR_GG_GAME_*), дефолты = валидированный v1 —
    // byte-identical без env.
    const uint32_t GAME_PENALTY = env_u32("LORR_GG_GAME_PENALTY", 8);
    const uint32_t GAME_OK = env_u32("LORR_GG_GAME_OK", 1);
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
    const int32_t kDensityK =
            static_cast<int32_t>(env_u32("LORR_GG_GAME_DENSITY_RADIUS", 3));
    const int32_t kMaxFree = (2 * kDensityK + 1) * (2 * kDensityK + 1);
    const int32_t kNarrowThreshold10 =
            static_cast<int32_t>(env_u32("LORR_GG_GAME_NARROW_THRESHOLD10", 3));// 30%
    const uint32_t kNarrowRotBump = env_u32("LORR_GG_GAME_NARROW_ROT_BUMP", 16);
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
    // bos (city): по ablation 2026-06-30 GG здесь нейтрален/слегка вреден
    // (−1.8%) — голый snake 200/20 на плотной уличной сетке пере-штрафует
    // эквивалентные маршруты. Профили под sweep (GG-25):
    //   0 (default) — текущее поведение set_grid(200/20, 1×1), byte-identical;
    //   1 — lighter (PENALTY=100): мягче асимметрия;
    //   2 — extra-light (PENALTY=60);
    //   3 — no-snake (PENALTY=OK=20): равномерные веса ≈ DISABLE-поведение,
    //       но GG-инфраструктура (dump/passes) остаётся активной.
    uint32_t penalty_default = PENALTY_WEIGHT;
    uint32_t ok_default = OK_WEIGHT;
    uint32_t row_sections_default = 1;
    uint32_t col_sections_default = 1;
    switch (env_u32("LORR_GG_CITY_PROFILE", 0)) {
        case 1:
            penalty_default = 100;
            break;
        case 2:
            penalty_default = 60;
            break;
        case 3:
            penalty_default = OK_WEIGHT;
            break;
        default:
            break;
    }
    const uint32_t penalty = env_u32("LORR_GG_CITY_PENALTY", penalty_default);
    const uint32_t ok = env_u32("LORR_GG_CITY_OK", ok_default);
    const uint32_t row_sections = env_u32("LORR_GG_CITY_ROW_SECTIONS", row_sections_default);
    const uint32_t col_sections = env_u32("LORR_GG_CITY_COL_SECTIONS", col_sections_default);
    set_grid(penalty, ok, row_sections, col_sections);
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
            for (uint32_t dir = 0; dir < DIRECTIONS_NUM; dir++) {
                const Position here(x, y, dir);
                if (!here.is_valid()) {
                    // Клетка-стена: все действия обнуляются.
                    for (uint32_t action = 0; action < ACTIONS_NUM; action++) {
                        graph[pos][dir][action] = 0;
                    }
                    continue;
                }
                // FORWARD ведёт в стену/за край карты → полный блок ("x" в дампе).
                // Graph::Graph и так не строит ребро в стену, но явный BLOCKED
                // убирает мусорный вес невыполнимого F из дампа/эвристик.
                if (!here.move_forward().is_valid()) {
                    graph[pos][dir][static_cast<uint32_t>(ActionType::FORWARD)] = BLOCKED_WEIGHT;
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
        set_warehouse(map);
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
