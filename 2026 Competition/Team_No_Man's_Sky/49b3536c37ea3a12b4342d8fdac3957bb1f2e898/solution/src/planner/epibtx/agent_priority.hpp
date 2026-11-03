#pragma once

// AgentPriority — структура, НАЗНАЧАЮЩАЯ приоритет агентам поверх статического
// PriorityField (клетка → множитель). Владеет per-agent величиной q(r) и сама
// применяет её к robot_power (apply()); EPIBTX family не трогает q напрямую.
//
// Динамика q (cfg_epibtx.priority_field_decay / priority_field_boost_ema):
//   decay = 0 (default): q = field[pos(r)] — мгновенный множитель клетки,
//     без состояния (точный исторический путь, байт-в-байт flagship);
//   PEAK (decay > 0, ema=false): q = max(field[pos], decay^dt · q) —
//     мгновенный пик на размеченной клетке + экспоненциальный хвост
//     ~1/(1−decay) тиков после прохода;
//   EMA (decay > 0, ema=true): q = a·q + (1−a)·field[pos], a = decay^dt —
//     аккумуляция: приоритет ∝ времени, проведённому в размеченных клетках
//     (застрявший на перекрёстке набирает вес и продавливается), тот же
//     хвост после схода.
// Смысл: агент в ключевой клетке (перекрёсток туннелей) строится раньше
// «паровозика» и его ход выигрывает захват ресурсов; с decay-хвостом он и
// после прохода успевает освободить зону, а не встаёт обратно в хвост.
//
// Persistent через solve'ы: function-local static (паттерн AgentWeightModel).
// Пересчёт состояния — раз на РЕАЛЬНЫЙ тик (stamp-gate по g_epibtx_debug_tick),
// т.к. recompute_order_and_power зовётся несколько раз за тик (solve-passes).

#include <environment/priority_field.hpp>
#include <environment/robot.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

namespace straple {

struct AgentPriority {
    std::vector<double> boost;
    int last_observe_tick = -2;

    // turners: опциональная маска (nullptr = все агенты, байт-в-байт). Если задана,
    // boost применяется ТОЛЬКО агентам с turners[r] != 0 (нужен поворот); прямопроходящие
    // не трогаются. Decay-состояние boost всё равно обновляется для всех (observe).
    void apply(const Robots &robots, const PriorityField &field, int tick, double decay,
               bool ema_mode, std::vector<double> &robot_power,
               const std::vector<uint8_t> *turners = nullptr) {
        if (decay > 0.0) {
            observe(robots, field, tick, decay, ema_mode);
            for (uint32_t r = 0; r < robots.size(); r++) {
                if (robots[r].is_disable()) {
                    continue;
                }
                if (turners != nullptr && !(*turners)[r]) {
                    continue;
                }
                robot_power[r] *= boost[r];
            }
        } else {
            for (uint32_t r = 0; r < robots.size(); r++) {
                if (robots[r].is_disable()) {
                    continue;
                }
                if (turners != nullptr && !(*turners)[r]) {
                    continue;
                }
                robot_power[r] *= field.get(robots[r].pos.get_pos());
            }
        }
    }

private:
    void observe(const Robots &robots, const PriorityField &field, int tick, double decay,
                 bool ema_mode) {
        const uint32_t agent_count = static_cast<uint32_t>(robots.size());
        if (tick == last_observe_tick && boost.size() == agent_count) {
            return;
        }
        const int prev_tick = last_observe_tick;
        last_observe_tick = tick;
        if (boost.size() != agent_count) {
            boost.assign(agent_count, 1.0);
        }
        const int dt = (prev_tick >= 0 && tick > prev_tick) ? (tick - prev_tick) : 1;
        const double retained = (dt == 1) ? decay : std::pow(decay, dt);
        if (ema_mode) {
            const double absorbed = 1.0 - retained;
            for (uint32_t r = 0; r < agent_count; r++) {
                const double cell_multiplier = field.get(robots[r].pos.get_pos());
                boost[r] = retained * boost[r] + absorbed * cell_multiplier;
            }
        } else {
            for (uint32_t r = 0; r < agent_count; r++) {
                const double cell_multiplier = field.get(robots[r].pos.get_pos());
                boost[r] = std::max(cell_multiplier, retained * boost[r]);
            }
        }
    }
};

inline AgentPriority &agent_priority() {
    static AgentPriority instance;
    return instance;
}

} // namespace straple
