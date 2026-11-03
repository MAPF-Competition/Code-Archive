#pragma once

#include <environment/info.hpp>

#include <cstdint>
#include <istream>
#include <vector>

namespace straple {

class Map;

// Поле per-cell множителей приоритета агентов. Рисуется в GG-редакторе
// (scripts/visualize_gg.py, слой "agent priority") и сохраняется PRIORITY-блоком
// в тот же solution/guidance_graphs/<map>.txt, что и GG-веса:
//
//   PRIORITY
//   <rows> <cols>
//   <rows строк по cols double-значений, 1.0 = нейтрально>
//
// Агент, СТОЯЩИЙ в клетке, получает robot_power × multiplier
// (EPIBTX::recompute_order_and_power): в ключевых клетках (перекрёстки
// туннелей и т.п.) агент строится раньше «паровозика» и его желаемый ход
// (например поворот) выигрывает захват ресурсов. Пустое поле = все 1.0.
// Загрузка гейтится config.priority_field.type (LORR_PRIORITY_FIELD,
// DISABLE default / ENABLE / FILE / PROGRAM — зеркало GraphGuidanceType) —
// см. shared_env_bridge.cpp.
class PriorityField {
    uint32_t rows = 0;
    uint32_t cols = 0;
    std::vector<double> multiplier;

public:
    PriorityField() = default;

    // Программный построитель (PriorityFieldType::PROGRAM / ENABLE-fallback).
    // ТОЛЬКО WAREHOUSE: структурные классы узких коридоров — перекрёстки
    // (env LORR_PRIORITY_FIELD_INTERSECTION_MULT, default 100), T-junction'ы
    // (LORR_PRIORITY_FIELD_TEE_MULT), перемычки (LORR_PRIORITY_FIELD_LINK_MULT),
    // внутренность туннелей (LORR_PRIORITY_FIELD_TUNNEL_MULT), BFS-подходы к
    // перекрёсткам (LORR_PRIORITY_FIELD_NEAR_MULT / _NEAR_RADIUS); default всех
    // доп. множителей 1.0 = класс выключен. Детали правил — priority_field.cpp.
    // Остальные map_type — поле остаётся пустым (эквивалент DISABLE).
    PriorityField(MapType map_type, const Map &map);

    [[nodiscard]] bool empty() const {
        return multiplier.empty();
    }

    [[nodiscard]] uint32_t get_rows() const {
        return rows;
    }

    [[nodiscard]] uint32_t get_cols() const {
        return cols;
    }

    // pos — та же 1-based индексация (row*cols+col+1), что у GraphGuidance /
    // Position::get_pos(). Вне диапазона / пустое поле → 1.0.
    [[nodiscard]] double get(uint32_t pos) const {
        if (pos >= multiplier.size()) {
            return 1.0;
        }
        return multiplier[pos];
    }

    friend std::istream &operator>>(std::istream &input, PriorityField &field);
};

PriorityField &get_priority_field();

} // namespace straple
