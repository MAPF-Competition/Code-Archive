#pragma once

#include <environment/action_model.hpp>

#include <array>
#include <atomic>
#include <cstdint>
#include <vector>


namespace straple {

// Dynamic Graph Guidance — НАПРАВЛЕННЫЙ живой слой guidance-весов (LTM-style,
// arXiv:2603.07891 + contraflow-принцип TFOG/CMPP). В отличие от скалярных
// movement_heatmap (плохость клетки) и DHM (congestion-дистанция) хранит поток
// per (клетка, направление) и превращает его в штраф ЗА НАПРАВЛЕНИЕ FORWARD-хода:
// ехать против устоявшегося русла дороже, чем по нему.
//
// Три слагаемых penalty[cell][dir] (все нормированы в [0,1], λ из config):
//   usage   — норм. executed-поток ПО этому же ребру (LTM: растаскивать трафик
//             с занятых рёбер на альтернативы);
//   contra  — норм. executed-поток ВСТРЕЧНОГО направления того же ребра
//             (TFOG f_uv·f_vu-мотив: не ехать в лоб руслу);
//   ant     — ПРЕДСКАЗАННЫЙ встречный поток из guide-русел TrafficFlow
//             (anticipatory: штраф ДО материализации затора). Источник-агностично:
//             rebuild_penalty получает готовый вектор traffic_in-формата
//             [cell·4+dir] = #входов в cell в направлении dir (нет зависимости
//             environment → planner).
//
// ПОТОКИ (та же дисциплина, что MovementHeatmap):
//   - flow_ (WRITE) копит main-поток (executor-коллектор): begin_commit (EMA-decay,
//     stamp-gate на тик) + add_flow (executed FORWARD: from-cell, направление).
//   - publish() (flow_ → published_) зовётся ТОЛЬКО когда STEP-worker idle
//     (AsyncStepPlanner::launch под локом; в не-STEP режимах — из коллектора).
//   - rebuild_penalty() зовётся на worker-потоке ПЕРЕД solve: читает замороженный
//     published_, строит penalty_. Во время solve penalty_ иммутабелен —
//     get_smart_dist_IMPL-читатели (init_smart_dist_dp-потоки, PEPIBTX-портфолио)
//     видят его через happens-before порождения потоков.
//
// Default-off: при всех λ = 0 ни один метод не зовётся → векторы не аллоцируются,
// флагман байт-в-байт.
class DynamicGraphGuidance {
public:
    DynamicGraphGuidance() = default;

    // Открыть commit для тика tick: ресайз flow_ под map_size (rows·cols+1,
    // включая sentinel 0), MULT-затухание v *= decay. false, если тик уже
    // закоммичен (повторный вызов next_command в том же тике).
    [[nodiscard]] bool begin_commit(int tick, uint32_t map_size, double decay);

    // Executed FORWARD: агент выехал из клетки from_cell (1-based) в направлении
    // dir (0=EAST,1=SOUTH,2=WEST,3=NORTH). Накапливает flow_[from_cell][dir].
    void add_flow(uint32_t from_cell, uint32_t dir, float weight);

    // Опубликовать WRITE→READ (flow_ → published_) + пересчитать published_max_.
    // Звать ТОЛЬКО когда worker idle (см. шапку).
    void publish();

    // Пересобрать penalty-таблицу из published_-потока (+ опционального
    // предсказанного directed-inflow в traffic_in-формате [cell·4+dir]; nullptr
    // или размер != map_size·4 → anticipatory-слагаемое = 0).
    //   penalty[c][d] = min(cap, round(scale · (λ_u·usage + λ_c·contra + λ_a·ant)))
    // usage = norm(published_[c][d]); contra = norm(published_[nb(c,d)][opp(d)]);
    // ant = norm(inflow[c·4+opp(d)]). Зовётся на worker-потоке, когда main не
    // публикует (перед solve). O(4·map_size).
    void rebuild_penalty(double usage_lambda,
                         double contra_lambda,
                         double anticipatory_lambda,
                         double scale,
                         uint32_t cap,
                         const std::vector<uint32_t> *anticipated_inflow);

    // Штраф FORWARD-хода из клетки cell (1-based) в направлении dir.
    // 0, если таблица не построена / вне диапазона.
    [[nodiscard]] uint32_t penalty(uint32_t cell, uint32_t dir) const {
        if (cell >= penalty_.size() || dir >= DIRECTIONS_NUM) {
            return 0u;
        }
        return penalty_[cell][dir];
    }

    // Максимальный per-(cell,dir) штраф последнего rebuild — верхняя граница для
    // Dial's bucket-ring в DHM (dijkstra_use_dyn_gg).
    [[nodiscard]] uint32_t max_penalty() const {
        return max_penalty_;
    }

    // true после первого rebuild с хотя бы одним ненулевым штрафом — читатели
    // (score / DHM) гейтятся на это, чтобы не сканировать нулевую таблицу.
    [[nodiscard]] bool ready() const {
        return ready_.load(std::memory_order_acquire);
    }

    void reset();

private:
    std::vector<std::array<float, DIRECTIONS_NUM>> flow_;       // WRITE (main)
    std::vector<std::array<float, DIRECTIONS_NUM>> published_;  // READ (frozen)
    float published_max_ = 0.0f;
    std::vector<std::array<uint32_t, DIRECTIONS_NUM>> penalty_; // worker-owned
    uint32_t max_penalty_ = 0u;
    std::atomic<bool> ready_{false};
    // Stamp последнего commit'а: -2 = cold (первый commit всегда проходит).
    int last_commit_tick_ = -2;
};

// Глобальный singleton (per-process), как get_movement_heatmap() / get_dynamic_hm().
[[nodiscard]] DynamicGraphGuidance &get_dynamic_gg();

} // namespace straple
