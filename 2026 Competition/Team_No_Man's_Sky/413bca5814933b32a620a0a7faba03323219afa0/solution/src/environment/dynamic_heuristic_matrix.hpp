#pragma once

#include <utils/time.hpp>

#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <unordered_map>
#include <vector>


namespace straple {

class DynamicGraphGuidance;
class MovementHeatmap;

// DynamicHeuristicMatrix — congestion-weighted distance field («полное
// перестроение матрицы расстояний», в отличие от аддитивного штрафа за клетку
// в movement_heatmap apply). Для каждой УНИКАЛЬНОЙ активной цели строит
// backward-Дейкстру по rotation-aware графу с edge-cost'ом, поднятым там, где
// агенты исторически буксуют (movement_heatmap):
//
//   cost(forward into cell c) = graph_weight + round(λ · norm(heatmap[c]) · scale)
//   cost(rotate / counter)    = graph_weight                    (клетку не меняет)
//
// dyn(source_node, target_pos) = кратчайший congestion-взвешенный путь от
// source_node к target_pos. Эвристика САМА уводит агента по глобально-дешёвому
// (менее забитому) маршруту на ВСЮ дорогу — а не штрафует одну клетку приземления
// (как аддитивный movement_heatmap). «Guidance graph / highway heuristic».
//
// СВЯЗЬ С HeuristicMatrix: тот же reverse-expansion что HM::build_row
// (FORWARD/ROTATE/COUNTER_ROTATE rev-рёбра, GG-aware через get_to_node), но
// (а) edge-cost поднят congestion-штрафом, (б) пересчитывается в рантайме
// (амортизированно), (в) отдельное хранилище (HM::get НЕ трогаем — там
// admissible ALT/BlockPDB lower-bound для iron/orz). При λ=0 поле совпадает с
// HM ровно (штраф 0, веса все 1 при GG DISABLE) — внутренняя валидация.
//
// АМОРТИЗАЦИЯ: целей на random ~= агентов (1500) → full-rebuild дорог. recompute
// строит round-robin не более max_targets_per_pass целей за вызов, deadline-bounded;
// непостроенные цели → get() отдаёт kInvalidDist → caller fallback на HM (graceful).
// heatmap плавный (decay-EMA) → slightly-stale поле приемлемо.
//
// КОНКУРЕНТНОСТЬ: чтение (get / get_row / ready) потокобезопасно — строки
// хранятся per-row copy-on-write (shared_ptr<const Row>), структура map
// защищена rows_mtx_ (короткий лок только на find/insert/erase). recompute()
// строит новые строки во ВРЕМЕННЫЕ Row, публикует их под локом атомарной
// заменой shared_ptr; читатель, держащий старый shared_ptr, дочитывает
// прежнюю (slightly-stale) строку без гонки. Это позволяет фоновому
// TrafficFlow-потоку читать DHM, пока STEP-worker его пересчитывает
// (устаревание строки на десятки тиков приемлемо — heatmap плавный).
//
// Default-off: при dijkstra_lambda <= 0 ни один метод не зовётся → ничего не
// аллоцируется, EPIBTX байт-в-байт совпадает с flagship.
class DynamicHeuristicMatrix {
public:
    DynamicHeuristicMatrix() = default;

    // Пересчитать строки для active_targets (1-based cell pos агентов, С ДУБЛЯМИ —
    // дубли кодируют ВАЖНОСТЬ цели = число агентов, идущих туда; EPIBTX берёт
    // дистанцию именно до текущей цели агента). heatmap — источник congestion.
    //   lambda                — множитель штрафа (penalty = round(λ·norm·scale)).
    //   scale                 — разрешение штрафа (penalty resolution).
    //   max_targets_per_pass  — потолок (re)build целей за вызов (0 = без лимита).
    //   deadline              — крайний момент; обход целей прерывается при достижении.
    //   anticipatory_penalty  — опц. per-cell anticipatory-штраф (предсказанный
    //     будущий трафик из guide-русла), суммируется к реактивному movement_heatmap-
    //     штрафу до Дейкстры. nullptr (default) или размер != map_size → только
    //     реактивный слой (flagship байт-в-байт). Источник-агностично: DHM получает
    //     готовый вектор, не зная про TrafficFlow (нет зависимости environment→planner).
    //   dyn_gg — опц. направленный слой (dijkstra_use_dyn_gg): penalty(cell,dir)
    //     добавляется к FORWARD-rev рёбрам ВНУТРИ Дейкстры → congestion-поле
    //     становится direction-aware (обход встречного русла, а не только горячих
    //     клеток). Работает только ПОВЕРХ активного DHM (recompute вообще не
    //     зовётся без dijkstra_lambda>0 / anticipatory — сам по себе флаг no-op).
    //     Передаёт ТОЛЬКО STEP-worker (его rebuild_penalty строго до recompute
    //     на том же потоке); scheduler-DHM обязан передавать nullptr — иначе
    //     гонка чтения penalty-таблицы с worker-rebuild'ом. nullptr (default) →
    //     байт-в-байт.
    // Строки (re)build приоритетно по importance(=число агентов) × staleness(=как
    // давно строка обновлялась): новые/самые устаревшие/самые «людные» — первыми.
    // Staleness в десятки тиков некритична (heatmap плавный). Эвиктит строки
    // целей, которых больше нет в active_targets (память).
    void recompute(const std::vector<uint32_t> &active_targets,
                   const MovementHeatmap &heatmap,
                   double lambda,
                   double scale,
                   uint32_t max_targets_per_pass,
                   TimePoint deadline,
                   double threshold = 0.0,
                   uint32_t penalty_cap = 0u,
                   const std::vector<uint32_t> *anticipatory_penalty = nullptr,
                   const DynamicGraphGuidance *dyn_gg = nullptr);

    // Строка дистанций цели + метка последнего пересчёта (staleness-приоритет).
    // Публичный immutable-снимок: get_row() отдаёт shared_ptr<const Row>,
    // читатель индексирует dists напрямую (lock-free, refcount держит строку
    // живой, пока recompute не свопнул её на новую).
    struct Row {
        std::vector<uint32_t> dists;   // dists[node], kUnreachable если недостижимо
        uint64_t built_pass = 0;       // pass_, на котором строка построена
    };

    // Congestion-взвешенная дистанция source_node → target_pos. kInvalidDist,
    // если строка для target_pos не построена ИЛИ source_node недостижим.
    // Потокобезопасно (берёт rows_mtx_ на время find). Для горячих циклов
    // (один target, много source_node) предпочесть get_row() — один лок на строку.
    [[nodiscard]] uint32_t get(uint32_t source_node, uint32_t target_pos) const;

    // Handle на строку цели (или nullptr, если не построена). Берётся ОДИН раз
    // на target, дальше row_dist(*handle, node) читает дистанции без лока.
    [[nodiscard]] std::shared_ptr<const Row> get_row(uint32_t target_pos) const;

    // Прочитать дистанцию из строки с маппингом внутренних sentinel'ов в
    // HeuristicMatrix::kInvalidDist (как get()). Lock-free (row immutable).
    [[nodiscard]] static uint32_t row_dist(const Row &row, uint32_t source_node);

    [[nodiscard]] bool ready() const {
        return ready_.load(std::memory_order_acquire);
    }

    // Диагностика: число построенных строк / последний пройденный pass.
    [[nodiscard]] std::size_t rows_built() const {
        std::lock_guard<std::mutex> lock(rows_mtx_);
        return rows_.size();
    }
    [[nodiscard]] uint64_t last_pass_rebuilt() const {
        return last_pass_rebuilt_;
    }

    void reset();

private:
    // Backward-Дейкстра от target_pos (все 4 ориентации, dist 0) по reverse-графу.
    // Пишет дистанции в dists (длина nodes_count). penalty_by_cell[cell] —
    // предрассчитанный congestion-штраф (round(λ·norm·scale)), добавляется к
    // FORWARD-rev ребру (вход в клетку node). dyn_gg (опц.) добавляет к тому же
    // ребру направленный штраф penalty(from_cell, dir). max_edge_weight —
    // верхняя граница веса любого ребра (graph_max_weight + max_penalty +
    // dyn_gg->max_penalty()) для Dial's bucket-ring.
    void build_row(uint32_t target_pos,
                   const std::vector<uint32_t> &penalty_by_cell,
                   uint32_t max_edge_weight,
                   std::vector<uint32_t> &dists,
                   const DynamicGraphGuidance *dyn_gg) const;

    // target_pos -> immutable строка (copy-on-write). Структуру map (find/
    // insert/erase) защищает rows_mtx_; содержимое Row не мутируется после
    // публикации — recompute() свопает shared_ptr на новый Row.
    std::unordered_map<uint32_t, std::shared_ptr<const Row>> rows_;
    mutable std::mutex rows_mtx_;
    uint64_t pass_ = 0;                        // счётчик вызовов recompute (для staleness)
    std::atomic<bool> ready_{false};
    uint64_t last_pass_rebuilt_ = 0;
    // Кэш max graph edge-weight (фикс на процесс; -1 = не посчитан). Нужен для
    // Dial's bucket-ring bound (с congestion-штрафом): max_edge = this + max_penalty.
    int64_t graph_max_weight_ = -1;
};

// Глобальный singleton (per-process), как get_hm() / get_movement_heatmap().
// Читается ТОЛЬКО EPIBTX-воркером (STEP): recompute ставит цели = текущие цели
// агентов, get() читается в get_smart_dist_IMPL.
[[nodiscard]] DynamicHeuristicMatrix &get_dynamic_hm();

// ОТДЕЛЬНЫЙ singleton для scheduler'а (TOPK_HUNGARIAN_GREEDY congestion-cost). НЕ
// переиспользуем get_dynamic_hm(): (а) recompute эвиктит цели, которых нет в его
// active_targets — EPIBTX-цели (текущие цели агентов) и scheduler-цели (waypoint'ы
// задач) взаимно затирали бы строки; (б) EPIBTX-воркер и scheduler-поток
// (BACKGROUND-worker / planner-поток) трогали бы один rows_ конкурентно. Здесь
// набор целей = ВСЕ waypoint-клетки кандидат-задач (pickup→dropoff→…), и congestion-
// дистанция считается по цепочке сегментов (robot→wp0→wp1→…), а не только до первой
// точки. Владелец-поток ровно один (congestion_owner, см. scheduler).
[[nodiscard]] DynamicHeuristicMatrix &get_scheduler_dynamic_hm();

} // namespace straple
