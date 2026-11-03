#include <environment/priority_field.hpp>

#include <environment/map.hpp>
#include <utils/assert.hpp>
#include <utils/log.hpp>

#include <algorithm>
#include <cstdlib>
#include <deque>
#include <utility>

namespace straple {

namespace {

[[nodiscard]] double env_double(const char *name, double fallback) {
    const char *raw = std::getenv(name);
    if (raw == nullptr || *raw == '\0') {
        return fallback;
    }
    char *end = nullptr;
    const double value = std::strtod(raw, &end);
    if (end == raw || *end != '\0' || !(value >= 0.0)) {
        return fallback;
    }
    return value;
}

} // namespace

PriorityField::PriorityField(const MapType map_type, const Map &map) {
    // ТОЛЬКО WAREHOUSE (fulfill) — на прочих картах поле остаётся пустым
    // (эквивалент DISABLE): iron/maze — правило не находит ни одной клетки
    // (широкие коридоры / нет width-1 крестов), room — 1 клетка, GAME-ветка
    // «горлышек» не бенчена → удалена (planning-34; git history вернёт).
    // Структурные классы узких коридоров:
    //   перекрёсток (4 ортогональных соседа свободны, >=3 диагональных — стены)
    //     × LORR_PRIORITY_FIELD_INTERSECTION_MULT (default 100; свип 1→1000 на
    //     fulfill: плато 30-300, B пик на 100);
    //   T-junction (ровно 3 свободных, >=2 диагональных — стены; выход туннеля
    //     на магистраль) × LORR_PRIORITY_FIELD_TEE_MULT (default 100 с
    //     2026-07-10, решение пользователя) — ТОЛЬКО внутри стеллажной зоны
    //     (bbox перекрёстков, fulfill: 317 из 1975 кандидатов; вне зоны =
    //     периметр открытых коридоров, вредит). Данные: whole-map planning-34
    //     ×10/×100 = нейтрал; зонный ×100 2026-07-10 два прогона = шум
    //     (A r1 +0.6%/r2 −0.7%, B avg −0.5%) — держим по решению пользователя,
    //     финальную проверку даст eval (readme/planners/results.md);
    //   вертикальная полоса (deg-2, свободны верх/низ — сквозной проход в
    //     стеллажном ряду) × LORR_PRIORITY_FIELD_VSTRIP_MULT (default 1 = off),
    //     ТОЛЬКО внутри стеллажной зоны (bbox перекрёстков); мерено 2026-07-10:
    //     СИЛЬНЫЙ НЕГАТИВ (A −10.2%/B −4.5%), подтверждает LINK planning-34 —
    //     протяжённое покрытие разбавляет контраст, не включать;
    //   перемычка (deg-2, оба свободных соседа — перекрёстки; на warehouse —
    //     вертикальные проходы сквозь стеллажные ряды, непрерывность приоритета
    //     при вертикальном пересечении) × LORR_PRIORITY_FIELD_LINK_MULT
    //     (default 1 = off);
    //   туннель (ровно 2 свободных — внутренность коридора ширины 1, вкл.
    //     изгибы) × LORR_PRIORITY_FIELD_TUNNEL_MULT (default 1 = off);
    //   подход (BFS-дистанция <= LORR_PRIORITY_FIELD_NEAR_RADIUS (default 2) от
    //     перекрёстка, поверх туннельного класса, junction'ы не трогает)
    //     × LORR_PRIORITY_FIELD_NEAR_MULT (default 1 = off).
    // PROGRAM/ENABLE-only.
    if (map_type != MapType::WAREHOUSE) {
        return;
    }
    rows = map.get_rows();
    cols = map.get_cols();
    multiplier.assign(static_cast<size_t>(rows) * cols + 1, 1.0);
    const double intersection_multiplier =
            env_double("LORR_PRIORITY_FIELD_INTERSECTION_MULT", 100.0);
    const auto is_free = [&](const int32_t x, const int32_t y) -> bool {
        if (x < 0 || x >= static_cast<int32_t>(rows) ||
            y < 0 || y >= static_cast<int32_t>(cols)) {
            return false;
        }
        return map.is_free(static_cast<uint32_t>(x) * cols + static_cast<uint32_t>(y) + 1);
    };
    uint32_t marked = 0;
    {
        const double tee_multiplier = env_double("LORR_PRIORITY_FIELD_TEE_MULT", 100.0);
        const double vstrip_multiplier = env_double("LORR_PRIORITY_FIELD_VSTRIP_MULT", 1.0);
        const double link_multiplier = env_double("LORR_PRIORITY_FIELD_LINK_MULT", 1.0);
        const double tunnel_multiplier = env_double("LORR_PRIORITY_FIELD_TUNNEL_MULT", 1.0);
        const double near_multiplier = env_double("LORR_PRIORITY_FIELD_NEAR_MULT", 1.0);
        const int32_t near_radius = static_cast<int32_t>(
                env_double("LORR_PRIORITY_FIELD_NEAR_RADIUS", 2.0));
        enum class CellClass : uint8_t { NONE, INTERSECTION, TEE, VSTRIP, LINK, TUNNEL };
        std::vector<CellClass> cell_class(multiplier.size(), CellClass::NONE);
        std::vector<std::pair<int32_t, int32_t>> intersection_cells;
        std::vector<std::pair<int32_t, int32_t>> tee_candidate_cells;
        std::vector<std::pair<int32_t, int32_t>> vertical_strip_candidate_cells;
        std::vector<std::pair<int32_t, int32_t>> corridor_cells;
        uint32_t marked_intersections = 0;
        uint32_t marked_tees = 0;
        uint32_t marked_tunnels = 0;
        for (int32_t x = 0; x < static_cast<int32_t>(rows); x++) {
            for (int32_t y = 0; y < static_cast<int32_t>(cols); y++) {
                if (!is_free(x, y)) {
                    continue;
                }
                const uint32_t free_orthogonal =
                        static_cast<uint32_t>(is_free(x - 1, y)) +
                        static_cast<uint32_t>(is_free(x + 1, y)) +
                        static_cast<uint32_t>(is_free(x, y - 1)) +
                        static_cast<uint32_t>(is_free(x, y + 1));
                uint32_t diagonal_walls = 0;
                for (const int32_t dx: {-1, 1}) {
                    for (const int32_t dy: {-1, 1}) {
                        if (!is_free(x + dx, y + dy)) {
                            diagonal_walls++;
                        }
                    }
                }
                const size_t cell = static_cast<size_t>(x) * cols + static_cast<size_t>(y) + 1;
                if (free_orthogonal == 4 && diagonal_walls >= 3) {
                    cell_class[cell] = CellClass::INTERSECTION;
                    multiplier[cell] = intersection_multiplier;
                    intersection_cells.push_back({x, y});
                    marked_intersections++;
                } else if (free_orthogonal == 3 && diagonal_walls >= 2 &&
                           tee_multiplier != 1.0) {
                    tee_candidate_cells.push_back({x, y});
                } else if (free_orthogonal == 2) {
                    corridor_cells.push_back({x, y});
                    if (vstrip_multiplier != 1.0 && is_free(x - 1, y) && is_free(x + 1, y)) {
                        vertical_strip_candidate_cells.push_back({x, y});
                    }
                    if (tunnel_multiplier != 1.0) {
                        cell_class[cell] = CellClass::TUNNEL;
                        multiplier[cell] = tunnel_multiplier;
                        marked_tunnels++;
                    }
                }
            }
        }
        uint32_t marked_vertical_strips = 0;
        if (!intersection_cells.empty() &&
            (!tee_candidate_cells.empty() || !vertical_strip_candidate_cells.empty())) {
            int32_t zone_min_x = intersection_cells.front().first;
            int32_t zone_max_x = zone_min_x;
            int32_t zone_min_y = intersection_cells.front().second;
            int32_t zone_max_y = zone_min_y;
            for (const auto &[x, y]: intersection_cells) {
                zone_min_x = std::min(zone_min_x, x);
                zone_max_x = std::max(zone_max_x, x);
                zone_min_y = std::min(zone_min_y, y);
                zone_max_y = std::max(zone_max_y, y);
            }
            const auto inside_zone = [&](const int32_t x, const int32_t y) -> bool {
                return x >= zone_min_x && x <= zone_max_x && y >= zone_min_y && y <= zone_max_y;
            };
            for (const auto &[x, y]: tee_candidate_cells) {
                if (!inside_zone(x, y)) {
                    continue;
                }
                const size_t cell = static_cast<size_t>(x) * cols + static_cast<size_t>(y) + 1;
                cell_class[cell] = CellClass::TEE;
                multiplier[cell] = tee_multiplier;
                marked_tees++;
            }
            for (const auto &[x, y]: vertical_strip_candidate_cells) {
                if (!inside_zone(x, y)) {
                    continue;
                }
                const size_t cell = static_cast<size_t>(x) * cols + static_cast<size_t>(y) + 1;
                cell_class[cell] = CellClass::VSTRIP;
                multiplier[cell] = vstrip_multiplier;
                marked_vertical_strips++;
            }
        }
        uint32_t marked_links = 0;
        if (link_multiplier != 1.0) {
            for (const auto &[x, y]: corridor_cells) {
                uint32_t intersection_neighbors = 0;
                for (const auto &[dx, dy]:
                     {std::pair{-1, 0}, std::pair{1, 0}, std::pair{0, -1}, std::pair{0, 1}}) {
                    const int32_t nx = x + dx;
                    const int32_t ny = y + dy;
                    if (!is_free(nx, ny)) {
                        continue;
                    }
                    const size_t neighbor =
                            static_cast<size_t>(nx) * cols + static_cast<size_t>(ny) + 1;
                    if (cell_class[neighbor] == CellClass::INTERSECTION) {
                        intersection_neighbors++;
                    }
                }
                if (intersection_neighbors == 2) {
                    const size_t cell = static_cast<size_t>(x) * cols + static_cast<size_t>(y) + 1;
                    cell_class[cell] = CellClass::LINK;
                    multiplier[cell] = link_multiplier;
                    marked_links++;
                }
            }
        }
        uint32_t marked_near = 0;
        if (near_multiplier != 1.0 && near_radius > 0) {
            std::vector<int32_t> visited_depth(multiplier.size(), -1);
            std::deque<std::pair<int32_t, int32_t>> frontier;
            for (const auto &[x, y]: intersection_cells) {
                visited_depth[static_cast<size_t>(x) * cols + static_cast<size_t>(y) + 1] = 0;
                frontier.push_back({x, y});
            }
            while (!frontier.empty()) {
                const auto [x, y] = frontier.front();
                frontier.pop_front();
                const int32_t depth =
                        visited_depth[static_cast<size_t>(x) * cols + static_cast<size_t>(y) + 1];
                if (depth >= near_radius) {
                    continue;
                }
                for (const auto &[dx, dy]:
                     {std::pair{-1, 0}, std::pair{1, 0}, std::pair{0, -1}, std::pair{0, 1}}) {
                    const int32_t nx = x + dx;
                    const int32_t ny = y + dy;
                    if (!is_free(nx, ny)) {
                        continue;
                    }
                    const size_t neighbor =
                            static_cast<size_t>(nx) * cols + static_cast<size_t>(ny) + 1;
                    if (visited_depth[neighbor] >= 0) {
                        continue;
                    }
                    visited_depth[neighbor] = depth + 1;
                    frontier.push_back({nx, ny});
                    if (cell_class[neighbor] == CellClass::NONE ||
                        cell_class[neighbor] == CellClass::TUNNEL) {
                        multiplier[neighbor] = near_multiplier;
                        marked_near++;
                    }
                }
            }
        }
        marked = marked_intersections + marked_tees + marked_vertical_strips + marked_links +
                 marked_tunnels + marked_near;
        LOG(GENERAL, DEBUG, "[priority_field] classes: intersections=", marked_intersections,
            " x", intersection_multiplier, " tees=", marked_tees, " x", tee_multiplier,
            " vstrips=", marked_vertical_strips, " x", vstrip_multiplier,
            " links=", marked_links, " x", link_multiplier,
            " tunnels=", marked_tunnels, " x", tunnel_multiplier, " near=", marked_near,
            " x", near_multiplier, " (radius ", near_radius, ")");
    }
    LOG(GENERAL, DEBUG, "[priority_field] programmatic build: map_type=",
        static_cast<int>(map_type), " marked=", marked, " x", intersection_multiplier,
        " (", rows, "x", cols, ")");
}

std::istream &operator>>(std::istream &input, PriorityField &field) {
    input >> field.rows >> field.cols;
    ASSERT(field.rows > 0 && field.cols > 0, 930, "invalid priority field dimensions");
    field.multiplier.assign(static_cast<size_t>(field.rows) * field.cols + 1, 1.0);
    for (uint32_t x = 0; x < field.rows; x++) {
        for (uint32_t y = 0; y < field.cols; y++) {
            double value = 1.0;
            input >> value;
            ASSERT(value >= 0.0, 931, "negative priority multiplier");
            field.multiplier[static_cast<size_t>(x) * field.cols + y + 1] = value;
        }
    }
    return input;
}

PriorityField &get_priority_field() {
    static PriorityField field;
    return field;
}

} // namespace straple
