#pragma once

// AgentWeightModel (задача 24): выделенная persistent-структура весов агентов.
// Наблюдает КАЧЕСТВО движения каждого агента — EMA нормированного прогресса HM-dist
// к цели за окно между наблюдениями — и выдаёт множитель robot_power в ОДНОЙ точке
// (recompute_order_and_power, рядом с PriorityField). Единая замена россыпи точечных
// power-хаков: базовый rank НЕ видит, как агент реально ходит; AWM видит.
//
// Формула веса: g(r) = clamp(base^(gamma·(0.5 − ema_progress)), cap_lo, cap_hi).
//   ema_progress ∈ [0,1]: доля «идеальной» скорости (1 клетка/тик) к цели.
//   - хорошо идущий (ema→1): показатель < 0.5 → g < 1 при gamma>0 (не мешает потоку);
//   - застрявший   (ema→0): показатель > 0.5 → g > 1 при gamma>0 («вытащить»).
//   ЗНАК gamma — ось эксперимента: >0 «вытащить застрявшего», <0 «уступи потоку».
// gamma=0 (default) → observe/factor не зовутся, вектора пусты → байт-в-байт flagship.
//
// Persistent через solve'ы (паттерн epibtx_deadlock_state): function-local static.
// observe() — раз на РЕАЛЬНЫЙ тик (stamp-gate по g_epibtx_debug_tick, как
// congestion-EMA), т.к. recompute зовётся несколько раз за тик (solve-passes).

#include <environment/heuristic_matrix.hpp>
#include <environment/robot.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

namespace straple {

struct AgentWeightModel {
    std::vector<double>   progress_ema;   // EMA нормированного прогресса ∈ [0,1]
    std::vector<uint32_t> prev_node;      // node на прошлом наблюдении
    std::vector<uint32_t> prev_target;    // цель на прошлом (смена → скип дельты)
    std::vector<uint32_t> prev_hm_dist;   // HM-dist(node,target) на прошлом
    // AgentPriority-история (delay-based, литература AD-DRESS / LET-priority):
    //   delay_accum      — накопленное отставание = Σ(dt − net_progress) по ТЕКУЩЕЙ
    //                      задаче, floored 0 (проксирует del(p)=len−shortest); ресет
    //                      при смене задачи.
    //   elapsed_no_prog  — LET (Longer Elapsed Time): тиков подряд без уменьшения
    //                      HM-dist к цели; ресет 0 при прогрессе/смене задачи. Anti-
    //                      starvation aging: «давно не двигался к цели → выше приоритет».
    std::vector<double>   delay_accum;
    std::vector<uint32_t> elapsed_no_prog;
    int last_observe_tick = -2;           // stamp-gate: одно наблюдение на тик

    // Раз на реальный тик обновляет per-agent EMA прогресса + delay/LET-историю.
    // dt = тиков с прошлого наблюдения; прогресс = (prev_dist − cur_dist) / dt,
    // нормированный к [0,1] (1 клетка/тик = идеал). Смена цели / первое наблюдение /
    // телепорт (скачок dist вверх) → дельту прогресса пропускаем, delay/LET ресетим.
    void observe(const Robots &robots, int tick, double alpha) {
        const uint32_t n = static_cast<uint32_t>(robots.size());
        if (tick == last_observe_tick) {
            return;
        }
        const int prev_tick = last_observe_tick;
        last_observe_tick = tick;
        if (progress_ema.size() != n) {
            progress_ema.assign(n, 0.5);
            prev_node.assign(n, 0);
            prev_target.assign(n, 0);
            prev_hm_dist.assign(n, 0);
            delay_accum.assign(n, 0.0);
            elapsed_no_prog.assign(n, 0);
        }
        const int dt = (prev_tick >= 0 && tick > prev_tick) ? (tick - prev_tick) : 1;
        const double inv_dt = 1.0 / static_cast<double>(std::max(1, dt));
        for (uint32_t r = 0; r < n; r++) {
            const uint32_t node = robots[r].node;
            const uint32_t target = robots[r].target;
            if (robots[r].is_disable() || target == 0) {
                prev_node[r] = node;
                prev_target[r] = target;
                prev_hm_dist[r] = 0;
                delay_accum[r] = 0.0;
                elapsed_no_prog[r] = 0;
                continue;
            }
            const uint32_t cur_dist = get_hm().get(node, target);
            const bool same_task = (prev_target[r] == target) && (prev_target[r] != 0);
            if (same_task) {
                // net_progress (клеток к цели за окно) — знаковый: <0 = отброшен назад.
                const double net_progress =
                        static_cast<double>(prev_hm_dist[r]) - static_cast<double>(cur_dist);
                // delay = elapsed − net_progress, floored 0 (проксирует len−shortest).
                delay_accum[r] = std::max(0.0,
                        delay_accum[r] + static_cast<double>(dt) - net_progress);
                // LET: приблизился → ресет, иначе накапливаем окно.
                if (cur_dist < prev_hm_dist[r]) {
                    elapsed_no_prog[r] = 0;
                } else {
                    elapsed_no_prog[r] += static_cast<uint32_t>(dt);
                }
                const double clamped = std::min(1.0, std::max(0.0, net_progress * inv_dt));
                progress_ema[r] = alpha * clamped + (1.0 - alpha) * progress_ema[r];
            } else {
                // смена цели → новая задача: EMA не трогаем, delay/LET ресет.
                delay_accum[r] = 0.0;
                elapsed_no_prog[r] = 0;
            }
            prev_node[r] = node;
            prev_target[r] = target;
            prev_hm_dist[r] = cur_dist;
        }
    }

    // Множитель веса для агента r. Пустая модель (gamma=0 путь) → 1.0.
    [[nodiscard]] double factor(uint32_t r, double gamma, double base,
                                double cap_lo, double cap_hi) const {
        if (r >= progress_ema.size()) {
            return 1.0;
        }
        const double exponent = gamma * (0.5 - progress_ema[r]);
        const double value = std::pow(base, exponent);
        return std::min(cap_hi, std::max(cap_lo, value));
    }

    // AgentPriority-boost: множитель robot_power из накопленной истории агента.
    //   boost = 1 + Σ λ_i · min(1, signal_i / scale_i)
    // Сигналы: delay_accum (отставание), elapsed_no_prog (LET aging), stuck_signal
    // (consec_wait из DeadlockForceState, передаётся снаружи). Каждый λ=0 → член off.
    // Все λ=0 → boost=1.0 (байт-в-байт). Выше boost = хуже ходил = раньше в order +
    // весомее в LNS-objective (Σ progress·robot_power).
    [[nodiscard]] double history_boost(uint32_t r, int64_t stuck_signal,
                                       double delay_lambda, double delay_scale,
                                       double let_lambda, double let_scale,
                                       double stuck_lambda, double stuck_scale) const {
        if (r >= delay_accum.size()) {
            return 1.0;
        }
        double boost = 1.0;
        if (delay_lambda != 0.0 && delay_scale > 0.0) {
            boost += delay_lambda * std::min(1.0, delay_accum[r] / delay_scale);
        }
        if (let_lambda != 0.0 && let_scale > 0.0) {
            boost += let_lambda
                    * std::min(1.0, static_cast<double>(elapsed_no_prog[r]) / let_scale);
        }
        if (stuck_lambda != 0.0 && stuck_scale > 0.0) {
            boost += stuck_lambda
                    * std::min(1.0, static_cast<double>(stuck_signal) / stuck_scale);
        }
        return boost;
    }
};

inline AgentWeightModel &agent_weight_model() {
    static AgentWeightModel model;
    return model;
}

} // namespace straple
