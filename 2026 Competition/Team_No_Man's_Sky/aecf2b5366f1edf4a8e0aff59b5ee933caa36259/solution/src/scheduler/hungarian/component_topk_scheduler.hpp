#pragma once

#include <scheduler/hungarian/topk_hungarian_greedy_scheduler.hpp>

#include <cstdint>
#include <vector>

namespace straple {

// Component-aware наследник флагманского TOPK_HUNGARIAN_GREEDY: балансирует
// нагрузку по нарисованному графу компонент (ComponentField, слой "components"
// GG-редактора). Для каждой закоммиченной пары агент+задача известен маршрут
// полного выполнения (позиция → pickup → все waypoint'ы) — он проецируется в
// последовательность компонент/рёбер графа, и на рёбрах поддерживаются
// счётчики нагрузки. Кандидатная пара (r, t) штрафуется в get_dist на
// component_lambda · Σ load(e)/capacity(e) по рёбрам её предсказанного пути →
// матчер избегает задач через перегруженные переходы и распределяет флот.
//
// Путь между компонентами — next-hop по хопам на графе компонент (BFS,
// precomputed в ComponentField): на maze-разметке граф почти дерево, путь
// уникален и совпадает с фактическим маршрутом агента. Всё тяжёлое считается
// один раз за solve (update-хук), get_dist добавляет O(1) table-lookup —
// rebuild_dp остаётся дешёвым и thread-safe (таблицы read-only во время
// параллельной пересборки dp).
//
// Активен только при выбранном типе (LORR_SCHEDULER=COMPONENT_TOPK_HUNGARIAN)
// И загруженном поле И component_lambda > 0 (LORR_SCHEDULER_COMPONENT_LAMBDA,
// default 0) — иначе поведение байт-в-байт TOPK_HUNGARIAN_GREEDY.
class ComponentTopkScheduler : public TopkHungarianGreedyScheduler {
public:
    explicit ComponentTopkScheduler(uint32_t threads) : TopkHungarianGreedyScheduler(threads) {}

protected:
    [[nodiscard]] SchedulerType scheduler_type() const override {
        return SchedulerType::COMPONENT_TOPK_HUNGARIAN;
    }

    [[nodiscard]] uint32_t get_dist(uint32_t r, uint32_t t) const override;
    void update(uint32_t timestep) override;

private:
    // Ограничение временной оси: хоп-бакеты дальше кэпа сливаются в последний
    // (дальнее будущее прогнозируется всё равно плохо).
    static constexpr uint32_t kMaxTimeBuckets = 64;

    double component_lambda = 0.0;
    // Анти-head-on (LORR_SCHEDULER_COMPONENT_HEADON_LAMBDA, default 0):
    // нагрузка считается по НАПРАВЛЕННЫМ рёбрам; кандидат, проходящий ребро
    // ПРОТИВ закоммиченного потока, получает headon_lambda·load_opp/cap вместо
    // component_lambda (на single-lane контактах дерева maze встречка =
    // гарантированные лобовые). 0 → оба направления по component_lambda =
    // байт-в-байт прежней ненаправленной сумме.
    double headon_lambda = 0.0;
    // Временные ETA-бакеты (LORR_SCHEDULER_COMPONENT_TIME_HOPS, default 0 =
    // off): нагрузка биннится по хопам пути от текущей позиции агента
    // (бакет = hop/H) — кандидат платит только за нагрузку СВОЕГО бакета
    // («затор будет там и тогда»), а не за всю накопленную. Хоп ≈ пересечение
    // одной компоненты — грубая, но согласованная для всех агентов шкала.
    uint32_t time_hops = 0;
    bool component_active_ = false;

    // Снимок robots[r].task_id ДО базового update() (base сбрасывает привязку
    // не-taken задач под reassign) — закоммиченные маршруты для счётчиков.
    std::vector<uint32_t> committed_task_;

    // Нагрузка направленных рёбер графа компонент от закоммиченных маршрутов,
    // [ (edge*2 + dirbit) * buckets + bucket ]; dirbit по порядку dense id.
    std::vector<uint32_t> comp_edge_load_;
    uint32_t load_buckets_ = 1;
    // [from*K+to] → готовый штраф пути from→to (уже умножен на lambda, в
    // единицах dist). Диагональ и недостижимые пары = 0.
    std::vector<uint32_t> comp_pair_penalty_;
    // [task] → штраф внутреннего маршрута задачи (pickup → ... → delivery).
    std::vector<uint32_t> task_route_penalty_;

    void refresh_component_state();
    void add_route_load(uint32_t from, uint32_t to, uint32_t &hop_index);
    [[nodiscard]] uint32_t bucket_of(uint32_t hop_index) const;
    [[nodiscard]] size_t load_slot(int32_t edge, uint32_t from, uint32_t to, uint32_t hop_index) const;
    [[nodiscard]] uint32_t pair_penalty(uint32_t from, uint32_t to) const;
};

} // namespace straple
