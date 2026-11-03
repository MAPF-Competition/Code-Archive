#pragma once

#include <utils/time.hpp>

#include <cstdint>
#include <unordered_map>
#include <vector>


namespace straple {

class MovementHeatmap;

// PartitionDynamicHeuristicMatrix — congestion-поле на ГРАФЕ ПАРТИЦИЙ, а не на
// полном cell-графе (как DynamicHeuristicMatrix). Свободные клетки бьются на
// BFS-выращенные партиции (≤ partition_size клеток, как ClusterPDB). Узлы графа =
// партиции (P ≈ F/size ≪ 4F), рёбра — между смежными партициями с base-весом =
// manhattan между их rep-клетками. congestion (movement_heatmap) агрегируется на
// партицию; на каждом пересчёте — Дейкстра по графу партиций от партиции цели.
//
// ЗАЧЕМ: cell-DHM (DynamicHeuristicMatrix) хранит строку 4F×4B (на iron ~54MB) и
// делает per-target Дейкстру по 4F узлам → на iron OOM, выключен. Partition-версия:
// строка P×4B (на iron ~0.9MB), Дейкстра по P узлам, цели дедуплицируются по
// ПАРТИЦИИ (много целей → одна партиция) → дёшево по времени И памяти → DHM
// становится feasible на больших картах.
//
// ПРИМЕНЕНИЕ: get() возвращает congestion-EXCESS маршрута (cong − base ≥ 0) от
// партиции source к партиции target — «лишняя» стоимость из-за пробок на пути.
// Планер (get_smart_dist_IMPL) добавляет её к ТОЧНОЙ HM-дистанции: base += excess.
// Так точный fine-градиент даёт HM, а грубую congestion-маршрутизацию — это поле.
// base (congestion-free) кешируется на партицию-цель (статичен); cong — каждый
// пересчёт. Default-off (dijkstra_partition=false || dijkstra_lambda<=0).
class PartitionDynamicHeuristicMatrix {
public:
    PartitionDynamicHeuristicMatrix() = default;

    // Пересчитать congestion-поля для уникальных партиций active_targets (1-based
    // cell pos целей агентов, с дублями). Партиции строятся лениво при первом
    // вызове (partition_size). penalty(partition) = round(λ·norm(mean heat)·scale).
    //   max_targets_per_pass — потолок (re)build партиций-целей за вызов (0 = все).
    //   deadline             — крайний момент; обход прерывается при достижении.
    void recompute(const std::vector<uint32_t> &active_targets,
                   const MovementHeatmap &heatmap,
                   double lambda,
                   double scale,
                   uint32_t partition_size,
                   uint32_t max_targets_per_pass,
                   TimePoint deadline);

    // Congestion-excess маршрута partition(source) → partition(target_pos).
    // kInvalidDist если поле для target-партиции не построено / src недостижим.
    [[nodiscard]] uint32_t get(uint32_t source_node, uint32_t target_pos) const;

    [[nodiscard]] bool ready() const {
        return ready_;
    }
    [[nodiscard]] std::size_t rows_built() const {
        return rows_.size();
    }
    [[nodiscard]] uint64_t last_pass_rebuilt() const {
        return last_pass_rebuilt_;
    }

    void reset();

private:
    // Однократно: BFS-выращенные партиции (cell_partition_), rep-клетки (центроиды),
    // граф смежности (CSR adj_head_/adj_to_/adj_base_w_) с base-весом = manhattan reps.
    void build_partitions(uint32_t partition_size);

    // Дейкстра по графу партиций от src_part. penalty_by_partition добавляется при
    // ВХОДЕ в партицию (0 для base-поля). Пишет dist (длина num_partitions_).
    void build_row(uint32_t src_part,
                   const std::vector<uint32_t> &penalty_by_partition,
                   std::vector<uint32_t> &dist) const;

    struct Row {
        std::vector<uint32_t> cong;     // cong[part] — congestion-взвешенная дистанция
        std::vector<uint32_t> base;     // base[part] — congestion-free (статична)
        uint64_t built_pass = 0;
        bool base_built = false;
    };
    std::unordered_map<uint32_t, Row> rows_;   // target_partition -> Row

    std::vector<uint32_t> cell_partition_;       // [1-based cell] -> partition id (kNoPart=стена)
    std::vector<uint32_t> partition_rep_cell_;   // [partition] -> rep cell (ближняя к центроиду)
    std::vector<uint32_t> partition_cell_count_; // [partition] -> число клеток (для mean heat)
    // CSR adjacency графа партиций: соседи p в [adj_head_[p], adj_head_[p+1]).
    std::vector<uint32_t> adj_head_;
    std::vector<uint32_t> adj_to_;
    std::vector<uint32_t> adj_base_w_;

    uint32_t num_partitions_ = 0;
    uint32_t map_size_ = 0;
    uint32_t built_partition_size_ = 0;  // size, с которым построены партиции
    bool initialized_ = false;
    bool ready_ = false;
    uint64_t pass_ = 0;
    uint64_t last_pass_rebuilt_ = 0;
};

// Глобальный singleton (per-process), как get_dynamic_hm(). Читается ТОЛЬКО
// EPIBTX-воркером (STEP): recompute ставит цели = текущие цели агентов, get()
// читается в get_smart_dist_IMPL. recompute→get последовательны → race-free.
[[nodiscard]] PartitionDynamicHeuristicMatrix &get_partition_dynamic_hm();

// Диагностика (LORR_DHM_COMPARE=1): на тёплом heatmap сравнить partition-DHM с
// настоящим cell-DHM (DynamicHeuristicMatrix) — тайминг get()/постройки одной строки
// + точность (partition_excess vs cell_excess = cell_cong − HM): mean|err|, corr,
// % exact/over/under. Строит ЛОКАЛЬНЫЕ инстансы обоих (singleton планировщика не
// трогает), печатает [DHM-CMP] в stderr. Зовётся один раз из async_step_planner.
void run_dhm_comparison(const MovementHeatmap &heatmap,
                        double lambda,
                        double scale,
                        uint32_t partition_size,
                        uint32_t num_targets,
                        uint32_t num_pairs);

} // namespace straple
