#pragma once

#include <environment/action_model.hpp>
#include <environment/position.hpp>

#include <istream>
#include <vector>


namespace straple {

struct Robot {
    uint32_t node = 0;
    Position pos;
    uint32_t task_id = -1;
    uint32_t target = 0;
    // Полная последовательность оставшихся waypoint'ов задачи в формате (cell+1).
    // targets.front() == target (если непусто). Используется планировщиками
    // семейства MSEPIBTX для переключения цели в процессе скользящего окна:
    // когда агент достигает текущего waypoint'а, MSEPIBTX берёт следующий
    // элемент из targets как новую цель и продолжает планировать к нему.
    // Пустой вектор означает "нет задачи" (disabled-агент или robot без taska).
    std::vector<uint32_t> targets;
    // Задача «открыта» (idx_next_loc > 0 — первый waypoint пройден, шедулер
    // переназначить её не может). targets.size() это НЕ кодирует: у задач с
    // 3+ waypoint'ами после открытия остаётся >= 2 целей. Потребитель —
    // planner-throttle (EPIBTX recompute_order_and_power): открытые не паркуются.
    bool task_opened = false;
    uint32_t priority = -1;// -1 if disabled agent

    // Tип текущего «незаконченного» примитива:
    //   ActionType::WAIT             — робот свободен (FREE)
    //   ActionType::FORWARD          — в середине FW
    //   ActionType::ROTATE           — в середине CW-поворота (R)
    //   ActionType::COUNTER_ROTATE   — в середине CCW-поворота (C)
    // Длительность примитива — primitive_duration (= st.counter.maxCount,
    // обычно 3..10 тиков), прогресс — primitive_progress (0..duration).
    ActionType move_phase = ActionType::WAIT;
    int16_t primitive_progress = 0;
    int16_t primitive_duration = 0;
    bool in_delay = false;
    int16_t delay_prefix_ticks = 0;

    [[nodiscard]] bool is_disable() const;

    [[nodiscard]] bool in_forward_primitive() const;

    [[nodiscard]] bool in_rotation_primitive() const;

    [[nodiscard]] bool in_clockwise_rotation_primitive() const;

    [[nodiscard]] bool in_counter_rotation_primitive() const;
};

class Robots {
    std::vector<Robot> robots;

public:
    Robots() = default;

    explicit Robots(uint32_t robots_num);

    Robot &operator[](uint32_t index);

    const Robot &operator[](uint32_t index) const;

    [[nodiscard]] uint32_t size() const;

    friend std::istream &operator>>(std::istream &input, Robots &robots);
};

} // namespace straple
