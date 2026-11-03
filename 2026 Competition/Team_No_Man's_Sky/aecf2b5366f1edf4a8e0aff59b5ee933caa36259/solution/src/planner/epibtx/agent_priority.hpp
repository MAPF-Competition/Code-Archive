#pragma once

// AgentPriority — ЕДИНСТВЕННЫЙ источник per-agent приоритета для EPIBT build-order
// (заполняет robot_power в recompute_order_and_power; заменил прежний rank-градиент +
// robot_power_exponent + AgentWeightModel + history-boost). Раздаёт приоритет всем
// агентам:
//   priority(r) = dist_lambda · dist_score(r) + stuck_boost(r)
//
//   dist_score — на основе HM-расстояния до цели (TARGET) либо до полного выполнения
//     задачи (FULL_TASK: HM(node,target) + Σ HM по оставшимся waypoint'ам). Нормируется
//     по максимуму среди активных агентов на этом тике (робастно к масштабу карты):
//       near_high=true  → 1 − d/dmax  (ближе к завершению = выше приоритет);
//       near_high=false → d/dmax      (дальше = выше).
//   stuck_boost — застрявший (consec_wait подряд WAIT >= stuck_thr) получает
//     += stuck_lambda·min(1, (consec_wait − stuck_thr)/stuck_scale). Порог делает буст
//     РАЗРЕЖЕННЫМ (только реально застрявшие, не вся пробка). «Застрял → приоритет растёт».
//     Сигнал consec_wait приходит снаружи (epibtx_deadlock_state), как у stuck_flatten.
//
// apply() (spatial PriorityField boost, слой "agent priority" GG-редактора) сохранён
// как отдельный ортогональный множитель robot_power — вызывается в recompute ПОСЛЕ
// compute() при непустом PriorityField.

#include <environment/heuristic_matrix.hpp>
#include <environment/priority_field.hpp>
#include <bridge/world.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

namespace straple {

struct AgentPriorityParams {
    double   dist_lambda = 1.0;
    bool     near_high = true;    // true: ближе к цели = выше; false: дальше = выше
    bool     full_task = false;   // true: расстояние до полного выполнения задачи
    // Stuck-boost: агент, застрявший (consec_wait подряд WAIT >= stuck_thr), получает
    // += stuck_lambda·min(1, (consec_wait − stuck_thr)/stuck_scale). Порог делает буст
    // РАЗРЕЖЕННЫМ (только реально застрявшие, не вся пробка) → адресный анлок, не
    // уплощение distance-порядка. stuck_lambda большой (> dist_lambda) → застрявший
    // строится раньше near-goal-агентов. stuck_lambda=0 → off (чистый distance).
    double   stuck_lambda = 0.0;
    uint32_t stuck_thr = 5;       // подряд WAIT до включения буста
    double   stuck_scale = 10.0;  // тиков сверх порога до насыщения
};

struct AgentPriority {
    // Spatial PriorityField boost (сохранённый ортогональный слой).
    std::vector<double> boost;
    int last_boost_tick = -2;

    // Кэш приоритетов: считается ОДИН РАЗ за план (stamp-gate last_compute_tick),
    // robot_power копирует его на каждом solve-pass. Также источник для дампа в out.json.
    std::vector<double> last_priority;
    int last_compute_tick = -2;

    // ---- Основной приоритет: distance + stuck. Считается ОДИН РАЗ за план ----
    // (stamp-gate по tick); robot_power (out) копирует кэш last_priority на каждом
    // solve-pass. consec_wait — подряд WAIT per-agent (epibtx_deadlock_state), сигнал
    // реального застревания для stuck-буста (см. AgentPriorityParams).
    void compute(const World &robots, int tick, const AgentPriorityParams &params,
                 const std::vector<int64_t> &consec_wait, std::vector<double> &out) {
        const uint32_t agent_count = static_cast<uint32_t>(robots.size());
        if (tick == last_compute_tick && last_priority.size() == agent_count) {
            out = last_priority;
            return;
        }
        last_compute_tick = tick;
        last_priority.assign(agent_count, 0.0);
        const bool stuck_active =
                params.stuck_lambda > 0.0 && consec_wait.size() == agent_count;

        double dist_max = 1.0;
        for (uint32_t r = 0; r < agent_count; r++) {
            if (robots[r].is_disable() || robots[r].target == 0) {
                continue;
            }
            const double d = task_distance(robots, r, params.full_task);
            if (d > dist_max) {
                dist_max = d;
            }
        }
        const double inv_dist_max = 1.0 / dist_max;

        for (uint32_t r = 0; r < agent_count; r++) {
            if (robots[r].is_disable()) {
                continue;
            }
            double dist_score = 0.0;
            if (robots[r].target != 0) {
                const double d = task_distance(robots, r, params.full_task) * inv_dist_max;
                dist_score = params.near_high ? (1.0 - d) : d;
            }
            double stuck_boost = 0.0;
            if (stuck_active && consec_wait[r] >= static_cast<int64_t>(params.stuck_thr)
                && params.stuck_scale > 0.0) {
                const double over =
                        static_cast<double>(consec_wait[r] - static_cast<int64_t>(params.stuck_thr));
                stuck_boost = params.stuck_lambda * std::min(1.0, over / params.stuck_scale);
            }
            last_priority[r] = params.dist_lambda * dist_score + stuck_boost;
        }
        out = last_priority;
    }

    // ---- PriorityField как аддитивная КОМПОНЕНТА формулы порядка (task 60):
    // robot_power += lambda·(multiplier − 1) вместо множителя apply(). Аддитивная
    // форма не обнуляется у агентов с малым rank-весом. Режимы decay/EMA/turners
    // идентичны apply(). Вызывается ВМЕСТО apply() (одно место, без двойного счёта).
    void apply_additive(const World &robots, const PriorityField &field, int tick,
                        double decay, bool ema_mode, double lambda,
                        std::vector<double> &robot_power,
                        const std::vector<uint8_t> *turners = nullptr) {
        if (decay > 0.0) {
            observe_boost(robots, field, tick, decay, ema_mode);
        }
        for (uint32_t r = 0; r < robots.size(); r++) {
            if (robots[r].is_disable()) {
                continue;
            }
            if (turners != nullptr && !(*turners)[r]) {
                continue;
            }
            const double cell_multiplier =
                    decay > 0.0 ? boost[r] : field.get(robots[r].pos.get_pos());
            robot_power[r] += lambda * (cell_multiplier - 1.0);
        }
    }

    // ---- Spatial PriorityField boost (сохранённый слой; см. recompute). ----
    void apply(const World &robots, const PriorityField &field, int tick, double decay,
               bool ema_mode, std::vector<double> &robot_power,
               const std::vector<uint8_t> *turners = nullptr) {
        if (decay > 0.0) {
            observe_boost(robots, field, tick, decay, ema_mode);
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
    // HM-расстояние до цели (TARGET) либо до полного выполнения (FULL_TASK: + оставшиеся
    // waypoint-ноги target_i → target_{i+1}).
    [[nodiscard]] double task_distance(const World &robots, uint32_t r, bool full_task) const {
        const uint32_t node = robots[r].node;
        const uint32_t target = robots[r].target;
        double dist = static_cast<double>(get_hm().get(node, target));
        if (full_task) {
            const auto &targets = robots[r].targets;
            for (size_t i = 0; i + 1 < targets.size(); i++) {
                dist += static_cast<double>(get_hm().get(targets[i], targets[i + 1]));
            }
        }
        return dist;
    }

    void observe_boost(const World &robots, const PriorityField &field, int tick, double decay,
                       bool ema_mode) {
        const uint32_t agent_count = static_cast<uint32_t>(robots.size());
        if (tick == last_boost_tick && boost.size() == agent_count) {
            return;
        }
        const int prev_tick = last_boost_tick;
        last_boost_tick = tick;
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
