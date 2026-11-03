#include <environment/dynamic_heuristic_matrix.hpp>

#include <environment/dynamic_graph_guidance.hpp>
#include <environment/graph.hpp>
#include <environment/heuristic_matrix.hpp>
#include <environment/map.hpp>
#include <environment/movement_heatmap.hpp>
#include <environment/position.hpp>
#include <utils/config.hpp>
#include <utils/tools.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <limits>
#include <memory>
#include <mutex>
#include <unordered_map>
#include <utility>
#include <vector>


namespace straple {

namespace {

// Внутренний sentinel «недостижимо» для uint32-хранилища. get() мапит его в
// HeuristicMatrix::kInvalidDist (u16) для совместимости с callers.
constexpr uint32_t kUnreachable = std::numeric_limits<uint32_t>::max();

} // namespace

DynamicHeuristicMatrix &get_dynamic_hm() {
    static DynamicHeuristicMatrix instance;
    return instance;
}

DynamicHeuristicMatrix &get_scheduler_dynamic_hm() {
    static DynamicHeuristicMatrix instance;
    return instance;
}

void DynamicHeuristicMatrix::reset() {
    std::lock_guard<std::mutex> lock(rows_mtx_);
    rows_.clear();
    pass_ = 0;
    ready_.store(false, std::memory_order_release);
    last_pass_rebuilt_ = 0;
    graph_max_weight_ = -1;
}

void DynamicHeuristicMatrix::build_row(uint32_t target_pos,
                                       const std::vector<uint32_t> &penalty_by_cell,
                                       uint32_t max_edge_weight,
                                       std::vector<uint32_t> &dists,
                                       const DynamicGraphGuidance *dyn_gg) const {
    const Graph &graph = get_graph();
    const uint32_t nodes_count = graph.get_nodes_size();
    dists.assign(nodes_count, kUnreachable);

    const int32_t rows = static_cast<int32_t>(get_map().get_rows());
    const int32_t cols = static_cast<int32_t>(get_map().get_cols());

    // Dial's bucket-ring Дейкстра (как HM::build_row). Backward-обход по
    // reverse-графу: для узла `node` находим предшественников `v` с forward-ребром
    // v→node и релаксируем. Congestion-штраф клетки node добавляется к FORWARD-rev
    // ребру (forward-ход v→node ВХОДИТ в node.cell; ROTATE/COUNTER_ROTATE клетку не
    // меняют → без штрафа). Ring size = max_edge_weight+1: любой релаксируемый
    // узел лежит в [cur_dist, cur_dist+max_edge_weight] → его слот отличён от
    // stale-узла; stale-копии (от decrease-key) фильтруются dists[node]!=cur_dist.
    // thread_local buckets переиспользуются между вызовами (single-thread worker).
    const uint32_t bucket_count = max_edge_weight + 1u;
    thread_local std::vector<std::vector<uint32_t>> buckets;
    if (buckets.size() < bucket_count) {
        buckets.resize(bucket_count);
    }
    for (uint32_t i = 0; i < bucket_count; i++) {
        buckets[i].clear();
    }

    uint32_t alive = 0;
    for (uint32_t dir = 0; dir < DIRECTIONS_NUM; dir++) {
        const uint32_t start_node = graph.get_node(Position(target_pos, dir));
        if (start_node == 0u || start_node >= nodes_count) {
            continue;
        }
        if (dists[start_node] != 0u) {
            dists[start_node] = 0u;
            buckets[0].push_back(start_node);
            alive++;
        }
    }

    uint32_t cur_dist = 0;
    while (alive > 0) {
        uint32_t idx = cur_dist % bucket_count;
        while (buckets[idx].empty()) {
            cur_dist++;
            idx = cur_dist % bucket_count;
        }
        const uint32_t node = buckets[idx].back();
        buckets[idx].pop_back();
        if (dists[node] != cur_dist) {
            continue;  // stale copy (decrease-key)
        }
        alive--;

        const Position p = graph.get_pos(node);
        const int32_t u_row = static_cast<int32_t>(p.get_row());
        const int32_t u_col = static_cast<int32_t>(p.get_col());
        const uint32_t u_dir = p.get_dir();
        const uint32_t cur_penalty = penalty_by_cell[p.get_pos()];

        auto relax = [&](int32_t v_row, int32_t v_col, uint32_t v_dir,
                         uint32_t action, uint32_t extra) {
            if (v_row < 0 || v_row >= rows || v_col < 0 || v_col >= cols) {
                return;
            }
            const uint32_t v_pos = static_cast<uint32_t>(v_row) * static_cast<uint32_t>(cols)
                                   + static_cast<uint32_t>(v_col) + 1u;
            if (!get_map().is_free(v_pos)) {
                return;
            }
            const uint32_t v_node = graph.get_node(v_pos, v_dir);
            if (v_node == 0u || v_node >= nodes_count) {
                return;
            }
            // forward-ребро v→node через action существует ⟺ to_node[v][action]==node.
            if (graph.get_to_node(v_node, action) != node) {
                return;
            }
            const uint32_t weight = graph.get_weight(v_node, action);
            if (weight == 0u) {
                return;  // граф пометил как заблокированное (стена / GG-no-edge)
            }
            uint32_t edge_extra = extra;
            if (dyn_gg != nullptr && action == 0u) {
                // Направленный dyn-GG-штраф FORWARD-хода v→node: from-cell = v,
                // направление хода = v_dir (для FORWARD совпадает с u_dir).
                edge_extra += dyn_gg->penalty(v_pos, v_dir);
            }
            const uint32_t new_dist = cur_dist + weight + edge_extra;
            if (new_dist < dists[v_node]) {
                const bool was_first = (dists[v_node] == kUnreachable);
                dists[v_node] = new_dist;
                buckets[new_dist % bucket_count].push_back(v_node);
                if (was_first) {
                    alive++;
                }
            }
        };

        // FORWARD rev (action=0): v.dir = u.dir, v.cell — сосед u.cell в
        // направлении (u_dir+2)&3 (т.е. forward(v, FORWARD) = node). Вход в
        // node.cell → добавляем congestion-штраф cur_penalty.
        {
            int32_t v_row = u_row, v_col = u_col;
            switch (u_dir) {
                case 0: v_col = u_col - 1; break;  // EAST: predecessor at WEST
                case 1: v_row = u_row - 1; break;  // SOUTH: predecessor at NORTH
                case 2: v_col = u_col + 1; break;  // WEST: predecessor at EAST
                case 3: v_row = u_row + 1; break;  // NORTH: predecessor at SOUTH
                default: break;
            }
            relax(v_row, v_col, u_dir, 0u, cur_penalty);
        }
        // ROTATE rev (action=1): forward(v, ROTATE) = node → v.dir = (u_dir-1)&3.
        relax(u_row, u_col, (u_dir + 3u) & 3u, 1u, 0u);
        // COUNTER_ROTATE rev (action=2): forward(v, CR) = node → v.dir = (u_dir+1)&3.
        relax(u_row, u_col, (u_dir + 1u) & 3u, 2u, 0u);
    }
}

void DynamicHeuristicMatrix::recompute(const std::vector<uint32_t> &active_targets,
                                       const MovementHeatmap &heatmap,
                                       double lambda,
                                       double scale,
                                       uint32_t max_targets_per_pass,
                                       TimePoint deadline,
                                       double threshold,
                                       uint32_t penalty_cap,
                                       const std::vector<uint32_t> *anticipatory_penalty,
                                       const DynamicGraphGuidance *dyn_gg) {
    const uint32_t map_size = get_map().get_size();
    const bool has_anticipatory =
            anticipatory_penalty != nullptr
            && anticipatory_penalty->size() == static_cast<std::size_t>(map_size);
    // Anticipatory-слой может работать БЕЗ реактивного (lambda=0): поле строится
    // только из anticipatory-штрафа (изоляция «второго слагаемого»). Выходим, лишь
    // если выключены ОБА слоя.
    if (lambda <= 0.0 && !has_anticipatory) {
        return;
    }

    // Importance = число агентов, идущих в эту цель (дубли в active_targets).
    // EPIBTX читает дистанцию именно до текущей цели агента → цель, общая для
    // многих агентов, обслуживает больше запросов. 0 = disabled — отбрасываем.
    std::unordered_map<uint32_t, uint32_t> counts;
    counts.reserve(active_targets.size());
    for (const uint32_t t : active_targets) {
        if (t != 0u) {
            counts[t]++;
        }
    }

    // Эвикт строк целей, которых больше нет (память). Под локом — структура map
    // конкурентна с фоновым читателем (get_row); сам shared_ptr строки переживёт
    // erase, если читатель держит его копию.
    bool rows_empty;
    {
        std::lock_guard<std::mutex> lock(rows_mtx_);
        for (auto it = rows_.begin(); it != rows_.end();) {
            if (counts.find(it->first) == counts.end()) {
                it = rows_.erase(it);
            } else {
                ++it;
            }
        }
        rows_empty = rows_.empty();
    }

    if (counts.empty()) {
        ready_.store(!rows_empty, std::memory_order_release);
        last_pass_rebuilt_ = 0;
        return;
    }
    pass_++;

    // max graph edge-weight (фикс на процесс) — кэшируем при первом вызове.
    // Нужен как часть Dial's bucket-ring bound (+ max congestion-штраф ниже).
    if (graph_max_weight_ < 0) {
        const Graph &graph = get_graph();
        const uint32_t nodes_count = graph.get_nodes_size();
        uint32_t mw = 1u;  // ≥1: на реальных картах есть ребро веса ≥1
        for (uint32_t node = 1u; node < nodes_count; node++) {
            for (uint32_t action = 0u; action < 3u; action++) {  // FW/ROTATE/CR
                const uint32_t w = graph.get_weight(node, action);
                if (w > mw) {
                    mw = w;
                }
            }
        }
        graph_max_weight_ = static_cast<int64_t>(mw);
    }

    // Предрасчёт congestion-штрафа по клеткам: penalty(cell) =
    // round(λ · norm(heatmap[cell]) · scale), norm = MAXNORM (h/field_max ∈ [0,1]).
    // Anticipatory-слой (если передан anticipatory_penalty размера map_size)
    // СУММИРУЕТСЯ поверх реактивного штрафа — предсказанный будущий трафик
    // (guide-русла), источник агностичен (готовый per-cell вектор). max_penalty
    // трекаем по СУММАРНОМУ штрафу: иначе Dial's bucket-ring (число корзин =
    // max_edge_weight+1) переполнится на anticipatory-вкладе → OOB/UB.
    const double field_max = static_cast<double>(heatmap.read_max());
    std::vector<uint32_t> penalty_by_cell(map_size, 0u);
    uint32_t max_penalty = 0u;
    if (field_max > 1e-6 || has_anticipatory) {
        const double inv_max = (field_max > 1e-6) ? (1.0 / field_max) : 0.0;
        for (uint32_t cell = 1u; cell < map_size; cell++) {
            uint32_t pen_i = 0u;
            if (inv_max > 0.0) {
                double norm = static_cast<double>(heatmap.get(cell)) * inv_max;
                if (threshold > 0.0) {
                    norm -= threshold;
                }
                if (norm > 0.0) {
                    const double pen = lambda * norm * scale;
                    pen_i = static_cast<uint32_t>(pen + 0.5);
                    if (penalty_cap > 0u && pen_i > penalty_cap) {
                        pen_i = penalty_cap;
                    }
                }
            }
            if (has_anticipatory) {
                pen_i += (*anticipatory_penalty)[cell];
            }
            if (pen_i > 0u) {
                penalty_by_cell[cell] = pen_i;
                if (pen_i > max_penalty) {
                    max_penalty = pen_i;
                }
            }
        }
    }
    // Направленный dyn-GG-слой (dijkstra_use_dyn_gg): пустой/не-ready источник
    // приравниваем к отсутствию, чтобы не раздувать Dial-ring зря.
    if (dyn_gg != nullptr && (!dyn_gg->ready() || dyn_gg->max_penalty() == 0u)) {
        dyn_gg = nullptr;
    }
    const uint32_t max_edge_weight =
            static_cast<uint32_t>(graph_max_weight_) + max_penalty
            + (dyn_gg != nullptr ? dyn_gg->max_penalty() : 0u);

    // Приоритет (re)build = importance(число агентов) × staleness(давность строки).
    // Новая цель (нет строки) → built_pass=0 → staleness=pass_ (макс) → строится
    // первой (быстрый рост покрытия). Свежепостроенные → staleness≈0 → ждут.
    // Самые людные И самые устаревшие — первыми; голодания нет (staleness растёт).
    std::vector<std::pair<double, uint32_t>> priority;
    priority.reserve(counts.size());
    for (const auto &kv : counts) {
        const uint32_t t = kv.first;
        const uint32_t importance = kv.second;
        // Чтение map на STEP-worker'е (единственный писатель); конкурентно только
        // с фоновыми get_row-читателями (тоже чтение) — без локального лока.
        const auto it = rows_.find(t);
        const uint64_t built = (it == rows_.end()) ? 0u : it->second->built_pass;
        const uint64_t staleness = pass_ - built;
        const double score = static_cast<double>(importance)
                             * static_cast<double>(staleness);
        priority.emplace_back(score, t);
    }
    std::sort(priority.begin(), priority.end(),
              [](const std::pair<double, uint32_t> &a,
                 const std::pair<double, uint32_t> &b) {
                  return a.first > b.first;  // по убыванию приоритета
              });

    const uint32_t cap = (max_targets_per_pass == 0u)
                                 ? static_cast<uint32_t>(priority.size())
                                 : std::min<uint32_t>(max_targets_per_pass,
                                                      static_cast<uint32_t>(priority.size()));

    // Пакет целей этого пересчёта (в порядке приоритета). Строки строятся во
    // ВРЕМЕННЫЕ Row (вне map) и публикуются под локом атомарной заменой shared_ptr
    // — фоновый читатель, держащий старый shared_ptr, дочитывает прежнюю строку
    // без гонки. Строки независимы (каждая = своя Дейкстра, thread_local Dial-
    // scratch) → параллельная фаза пишет в РАЗНЫЕ Row-объекты → race-free.
    std::vector<uint32_t> batch;
    batch.reserve(cap);
    for (uint32_t i = 0; i < cap; i++) {
        batch.push_back(priority[i].second);
    }
    std::vector<std::shared_ptr<Row>> new_rows(batch.size());

    // Параллельная сборка строк (как HM::sync_targets): stride-партиция по
    // config.threads потокам, deadline-checked — строим сколько успеем; непокрытые
    // цели → new_rows[i]==nullptr → прежняя строка в rows_ сохраняется (покрытие
    // догонит за следующие boundary'и). На --threads 16 → ~16× строк/пересчёт.
    const uint32_t thread_count = std::max<uint32_t>(1u, get_config().threads);
    std::atomic<uint32_t> built_count{0};
    launch_threads(thread_count, [&](uint32_t thr) {
        for (uint32_t i = thr; i < batch.size(); i += thread_count) {
            if (std::chrono::steady_clock::now() >= deadline) {
                return;
            }
            auto row = std::make_shared<Row>();
            build_row(batch[i], penalty_by_cell, max_edge_weight, row->dists, dyn_gg);
            row->built_pass = pass_;
            new_rows[i] = std::move(row);
            built_count.fetch_add(1u, std::memory_order_relaxed);
        }
    });

    // Публикация: атомарная замена shared_ptr под локом структуры map.
    {
        std::lock_guard<std::mutex> lock(rows_mtx_);
        for (uint32_t i = 0; i < batch.size(); i++) {
            if (new_rows[i]) {
                rows_[batch[i]] = std::move(new_rows[i]);
            }
        }
        last_pass_rebuilt_ = built_count.load(std::memory_order_relaxed);
        ready_.store(!rows_.empty(), std::memory_order_release);
    }
}

std::shared_ptr<const DynamicHeuristicMatrix::Row>
DynamicHeuristicMatrix::get_row(uint32_t target_pos) const {
    std::lock_guard<std::mutex> lock(rows_mtx_);
    const auto it = rows_.find(target_pos);
    if (it == rows_.end()) {
        return nullptr;
    }
    return it->second;  // копия shared_ptr — строка переживёт чтение вне лока
}

uint32_t DynamicHeuristicMatrix::row_dist(const Row &row, uint32_t source_node) {
    if (source_node >= row.dists.size()) {
        return HeuristicMatrix::kInvalidDist;
    }
    const uint32_t d = row.dists[source_node];
    if (d == kUnreachable) {
        return HeuristicMatrix::kInvalidDist;
    }
    // Не сталкиваемся с u16-sentinel'ом caller'а (астрономически редко при
    // congestion-инфляции, но дёшево защититься).
    if (d >= HeuristicMatrix::kInvalidDist) {
        return HeuristicMatrix::kInvalidDist - 1u;
    }
    return d;
}

uint32_t DynamicHeuristicMatrix::get(uint32_t source_node, uint32_t target_pos) const {
    // Чтение единичной дистанции под локом (O(1) индексация) — без копии
    // shared_ptr/refcount на каждый вызов. Для горячих циклов (много source_node
    // на один target) есть get_row() с амортизацией лока на всю строку.
    std::lock_guard<std::mutex> lock(rows_mtx_);
    const auto it = rows_.find(target_pos);
    if (it == rows_.end()) {
        return HeuristicMatrix::kInvalidDist;
    }
    return row_dist(*it->second, source_node);
}

} // namespace straple
