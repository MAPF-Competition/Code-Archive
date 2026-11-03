#pragma once

#include <cstdint>
#include <vector>


namespace straple {

// Movement-heatmap: per-cell аккумулятор «насколько плохо в клетке» (online-слой
// для EPIBTX::get_smart_dist_IMPL — штраф за вход в hot-клетку, чтобы уводить
// агентов в обход). ЧТО именно копится задаёт коллектор (см. executor
// collect_movement_heatmap_from_execution): WAIT-застревания, плотность
// присутствия (traffic) или плотность потока — config stuck_signal_mode.
//
// Наполнение — execution-side на main-потоке из реального состояния каждый тик
// (рабочий путь для STEP; legacy planner-side collect_mode==0 в STEP не работает).
//
// DOUBLE-BUFFER (race-free): main-поток копит в WRITE-буфере badness_
// (begin_commit decay + accumulate). Apply-сторона (get_smart_dist) на
// async-воркере (STEP) читает READ-буфер published_ через get(). publish()
// копирует badness_→published_ ТОЛЬКО когда воркер idle (STEP: из
// AsyncStepPlanner::launch под локом; иначе: из коллектора, всё на main) — так
// читатель видит замороженный снапшот, а писатель свободно копит. Без гонки.
//
// Default-off: при stuck_lambda <= 0 ни один метод не зовётся → векторы не
// аллоцируются, EPIBTX байт-в-байт совпадает с flagship.
class MovementHeatmap {
public:
    MovementHeatmap() = default;

    // Ленивый resize WRITE-буфера под карту (zero-fill при смене размера).
    // map_size = get_map().get_size() (rows*cols+1, включает sentinel cell 0).
    void ensure_sized(uint32_t map_size);

    // Открыть commit для тика tick. Возвращает false, если для этого тика
    // commit уже был (stamp-gate, защита от double-count при double-pass).
    // При новом тике: ресайзит badness_ под map_size, применяет затухание,
    // запоминает stamp. Затухание (decay_mode):
    //   0 MULT (default): v *= decay. decay<=0 → reset; decay>=1 → без затухания.
    //   1 LINEAR:         v -= (1 − decay), floored 0. decay=0.99 → −0.01/тик.
    [[nodiscard]] bool begin_commit(int tick, uint32_t map_size, double decay,
                                    uint32_t decay_mode);

    // Простой SUM-вклад weight в клетку cell (1-based). Legacy planner-side путь.
    void add(uint32_t cell, float weight);

    // Накопить вклад weight в клетку cell (1-based) по правилу add_mode:
    //   0 SUM (default): badness_[cell] += weight.
    //   1 MAX:           badness_[cell] = max(badness_[cell], weight).
    // cap > 0 → после накопления зажать badness_[cell] до cap (насыщение).
    void accumulate(uint32_t cell, float weight, uint32_t add_mode, float cap);

    // Опубликовать WRITE→READ (badness_→published_) + пересчитать published_max_.
    // Звать ТОЛЬКО когда apply-воркер idle (см. шапку).
    void publish();

    // «Плохость» клетки cell из READ-буфера. Out-of-range/не опубликовано → 0.
    [[nodiscard]] float get(uint32_t cell) const {
        return cell < published_.size() ? published_[cell] : 0.0f;
    }

    // Максимум READ-буфера на момент последнего publish() (для нормализации в
    // apply, stuck_norm_mode==2). 0 если пусто.
    [[nodiscard]] float read_max() const {
        return published_max_;
    }

    // Пик WRITE-буфера (диагностика наполнения). O(n), звать редко.
    [[nodiscard]] float peak() const;

    // Снимок ТОЛЬКО READ-стороны (published_/published_max_) в новый объект —
    // для post-solve DHM-recompute: main конкурентно пишет badness_ каждый тик,
    // поэтому копировать весь объект нельзя (data race на WRITE-буфере), а
    // published_ заморожен, пока worker RUNNING (publish только при idle).
    // Возвращённый объект отвечает на get()/read_max(); его WRITE-буфер пуст.
    [[nodiscard]] MovementHeatmap clone_published() const {
        MovementHeatmap snapshot;
        snapshot.published_ = published_;
        snapshot.published_max_ = published_max_;
        return snapshot;
    }

    void reset();

private:
    std::vector<float> badness_;     // write-буфер (main: begin_commit/accumulate)
    std::vector<float> published_;   // read-буфер (apply-воркер: get); publish() копирует
    float published_max_ = 0.0f;     // max(published_) на момент publish()
    // Stamp последнего commit'а. -2 отличает cold от unknown-tick (-1) и любого
    // валидного tick >= 0 → первый commit всегда проходит.
    int last_commit_tick_ = -2;
};

// Глобальный singleton (per-process), как get_hm() / get_traffic_flow().
[[nodiscard]] MovementHeatmap &get_movement_heatmap();

} // namespace straple
