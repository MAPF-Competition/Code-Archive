#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <istream>
#include <vector>

namespace straple {

// Поле ручной разметки клеток в компоненты + граф компонент. Рисуется в
// GG-редакторе (scripts/visualize_gg.py, слой "components") и сохраняется
// COMPONENT-блоком в solution/guidance_graphs/<map>_component.txt (приоритетный
// путь) либо <map>.txt:
//
//   COMPONENT
//   <rows> <cols>
//   <rows строк по cols int: id >= 0 — компонента, -1 = стена/не назначено>
//
// После загрузки строится граф компонент: узел = компонента (число клеток),
// ребро = смежность (пара 4-соседних свободных клеток из РАЗНЫХ компонент),
// capacity ребра = число таких пар (ширина контакта — прокси пропускной
// способности перехода). Плюс all-pairs next-hop (BFS по хопам) для быстрого
// восстановления пути компонента→компонента: на maze-подобной разметке граф
// почти дерево, и хоп-путь совпадает с фактическим маршрутом агента.
//
// Потребитель — ComponentTopkScheduler (штраф назначений через загруженные
// рёбра → load-balancing). Загрузка — shared_env_bridge (гейт
// scheduler.type == COMPONENT_TOPK_HUNGARIAN или явный
// LORR_LOAD_COMPONENT_FIELD=<path>). Пустое поле = фича выключена.
class ComponentField {
    uint32_t rows = 0;
    uint32_t cols = 0;
    std::vector<int32_t> cell_component;    // 1-based (row*cols+col+1) → dense id / -1
    uint32_t components = 0;
    std::vector<uint32_t> component_cells;  // [dense id] → число клеток компоненты
    uint32_t edges = 0;
    std::vector<int32_t> edge_index;        // [a*components+b] → id ребра / -1
    std::vector<uint32_t> edge_capacity;    // [ребро] → ширина контакта (пар клеток)
    std::vector<int32_t> path_next;         // [from*components+to] → следующий узел к to / -1

    // Для weighted-путей (не-дерево, напр. room с обходами): портал-клетка
    // ребра (средняя контактная пара), представитель компоненты (ближайшая к
    // центроиду клетка), инцидентные компоненты ребра.
    std::vector<uint32_t> edge_portal;      // [ребро] → 1-based клетка контакта
    std::vector<uint32_t> component_rep;    // [комп] → 1-based репрезентативная клетка
    std::vector<int32_t> edge_comp_a;       // [ребро] → инцидентная компонента a
    std::vector<int32_t> edge_comp_b;       // [ребро] → инцидентная компонента b
    bool weighted_built = false;

    void build_graph();

public:
    ComponentField() = default;

    [[nodiscard]] bool empty() const {
        return components == 0;
    }

    [[nodiscard]] uint32_t get_rows() const {
        return rows;
    }

    [[nodiscard]] uint32_t get_cols() const {
        return cols;
    }

    [[nodiscard]] uint32_t component_count() const {
        return components;
    }

    [[nodiscard]] uint32_t edge_count() const {
        return edges;
    }

    // pos — 1-based клетка (row*cols+col+1, как Position::get_pos()).
    // Вне диапазона / не назначено → -1.
    [[nodiscard]] int32_t component_of(const uint32_t pos) const {
        if (pos >= cell_component.size()) {
            return -1;
        }
        return cell_component[pos];
    }

    [[nodiscard]] uint32_t cells_of(const uint32_t component_id) const {
        return component_cells[component_id];
    }

    // id ребра между смежными компонентами a и b (dense id), -1 = не смежны.
    [[nodiscard]] int32_t edge_between(const uint32_t a, const uint32_t b) const {
        return edge_index[static_cast<size_t>(a) * components + b];
    }

    [[nodiscard]] uint32_t capacity_of(const uint32_t edge_id) const {
        return edge_capacity[edge_id];
    }

    // Следующий узел на кратчайшем пути from→to; -1 = недостижимо либо
    // from == to. После ensure_weighted_paths() пути взвешены реальными
    // дистанциями (граф дверей), до — BFS по хопам.
    [[nodiscard]] int32_t next_hop(const uint32_t from, const uint32_t to) const {
        return path_next[static_cast<size_t>(from) * components + to];
    }

    // Перестраивает path_next по РЕАЛЬНЫМ дистанциям (walls-aware, напр. HM):
    // граф дверей — узлы = рёбра компонент (портал-клетки), внутрикомпонентные
    // дуги весом distance(portal_i, portal_j); маршрут a→b = Дейкстра от
    // представителя a через двери к представителю b, path_next[a][b] = первая
    // пересечённая компонента. Нужен на НЕ-деревьях (room: обходные пути —
    // планер выбирает по дистанциям, BFS-хопы врут); на дереве путь единственный
    // и совпадает с BFS. Идемпотентно (второй вызов no-op), потокобезопасно.
    // distance(cell_from, cell_to) — 1-based клетки.
    void ensure_weighted_paths(const std::function<uint32_t(uint32_t, uint32_t)> &distance);

    friend std::istream &operator>>(std::istream &input, ComponentField &field);
};

ComponentField &get_component_field();

} // namespace straple
