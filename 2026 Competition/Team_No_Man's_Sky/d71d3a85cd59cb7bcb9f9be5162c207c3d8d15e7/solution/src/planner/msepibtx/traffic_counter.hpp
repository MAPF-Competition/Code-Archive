#pragma once

#include <array>
#include <cstdint>
#include <vector>


namespace straple {

// TrafficCounter — singleton-аккумулятор «как часто (pos, dir) посещается»
// с экспоненциальным decay по тикам. Используется MSEPIBTX-семейством для
// traffic-based congestion penalty в get_smart_dist_IMPL (см. EpibtConfig:
// traffic_lambda / traffic_decay / traffic_mode).
//
// Хранение: cells_[pos * 4 + dir] = {value, last_tick}. Lazy decay:
//  effective = stored.value × decay^(now − stored.last_tick).
//  on_move: применить lazy decay → инкремент → запомнить now.
//  read:    применить lazy decay в read-only режиме (для smart_dist).
//
// Lifecycle:
//  - bridge::plan_paths_epibt_family вызывает ensure_init() + set_decay()
//    при первом plan-call'е, далее set_now(env.timestep) и on_move() для
//    каждого агента ДО создания планера.
//  - MSEPIBTX::get_smart_dist_IMPL читает через read() (single-threaded
//    write phase уже завершилась).
//
// Thread-safety:
//  - Запись (on_move/set_now/set_decay) — ТОЛЬКО из bridge перед
//    созданием планера. Single-threaded по контракту.
//  - Чтение (read) — много thread'ов портфолио (PMSEPIBTX_LNS) могут
//    читать параллельно. Read read-only по cells_[idx].value/.last_tick.
//
// Memory: warehouse 70k cells × 4 dir × 16 byte = 4.5 MB. OK.
class TrafficCounter {
public:
    [[nodiscard]] static TrafficCounter &instance();

    // Должен быть вызван ОДИН раз для всей жизни процесса (либо при reset
    // через scenario rerun). num_pos ожидается == map.get_size().
    // Идемпотентен: повторные вызовы с тем же num_pos — no-op.
    // При смене num_pos очищает state.
    void ensure_init(uint32_t num_pos);

    void set_decay(double decay);

    void set_now(uint32_t now);
    [[nodiscard]] uint32_t now() const { return now_; }

    // Обновить traffic при actual move агента (записать в cell pos+dir).
    // Использует now_ из set_now().
    void on_move(uint32_t pos, uint32_t dir);

    // Прочитать traffic с lazy decay. Read-only. Использует now_.
    [[nodiscard]] double read(uint32_t pos, uint32_t dir) const;

    // Сбросить state (новый сценарий). Сохраняет num_pos и decay.
    void reset_state();

    [[nodiscard]] bool initialized() const { return initialized_; }

    [[nodiscard]] double decay() const { return decay_; }

private:
    TrafficCounter() = default;

    struct Cell {
        double value     = 0.0;
        uint32_t last_tick = 0;
    };

    std::vector<Cell> cells_;
    uint32_t num_pos_ = 0;
    double decay_     = 0.99;
    uint32_t now_     = 0;
    static constexpr uint32_t kDecayTableSize = 1024;
    std::array<double, kDecayTableSize> decay_table_{};
    bool initialized_ = false;

    void rebuild_decay_table();
    [[nodiscard]] double decay_pow(uint32_t k) const;
};

} // namespace straple
