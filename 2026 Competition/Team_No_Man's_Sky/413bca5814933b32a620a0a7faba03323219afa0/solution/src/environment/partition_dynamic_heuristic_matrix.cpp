#include <environment/partition_dynamic_heuristic_matrix.hpp>

#include <environment/dynamic_heuristic_matrix.hpp>
#include <environment/graph.hpp>
#include <environment/heuristic_matrix.hpp>
#include <environment/map.hpp>
#include <environment/movement_heatmap.hpp>
#include <environment/position.hpp>
#include <utils/debug_log.hpp>
#include <utils/tools.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <queue>
#include <random>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>


namespace straple {

namespace {

constexpr uint32_t kNoPart = std::numeric_limits<uint32_t>::max();
constexpr uint32_t kUnreach = std::numeric_limits<uint32_t>::max();

} // namespace

PartitionDynamicHeuristicMatrix &get_partition_dynamic_hm() {
    static PartitionDynamicHeuristicMatrix instance;
    return instance;
}

void PartitionDynamicHeuristicMatrix::reset() {
    // Динамику сбрасываем; статичные партиции/граф — нет (дорого пересобирать).
    rows_.clear();
    pass_ = 0;
    ready_ = false;
    last_pass_rebuilt_ = 0;
}

void PartitionDynamicHeuristicMatrix::build_partitions(uint32_t partition_size) {
    const Map &map = get_map();
    const uint32_t rows = map.get_rows();
    const uint32_t cols = map.get_cols();
    map_size_ = map.get_size();
    const uint32_t size = std::max<uint32_t>(2u, partition_size);

    num_partitions_ = 0;
    partition_cell_count_.clear();
    cell_partition_.assign(map_size_, kNoPart);
    static constexpr int32_t kDr[4] = {0, 1, 0, -1};
    static constexpr int32_t kDc[4] = {1, 0, -1, 0};

    // BFS-выращенные партиции (наивный raster-seed grow, как ClusterPDB).
    std::vector<int64_t> sum_row;
    std::vector<int64_t> sum_col;
    std::queue<uint32_t> grow_q;
    for (uint32_t seed = 1; seed < map_size_; seed++) {
        if (!map.is_free(seed) || cell_partition_[seed] != kNoPart) {
            continue;
        }
        const uint32_t pid = num_partitions_++;
        cell_partition_[seed] = pid;
        sum_row.push_back(static_cast<int64_t>((seed - 1) / cols));
        sum_col.push_back(static_cast<int64_t>((seed - 1) % cols));
        partition_cell_count_.push_back(1u);
        uint32_t claimed = 1u;
        grow_q.push(seed);
        while (!grow_q.empty() && claimed < size) {
            const uint32_t pos = grow_q.front();
            grow_q.pop();
            const int32_t r = static_cast<int32_t>((pos - 1) / cols);
            const int32_t c = static_cast<int32_t>((pos - 1) % cols);
            for (uint32_t d = 0; d < 4 && claimed < size; d++) {
                const int32_t nr = r + kDr[d];
                const int32_t nc = c + kDc[d];
                if (nr < 0 || nr >= static_cast<int32_t>(rows)
                    || nc < 0 || nc >= static_cast<int32_t>(cols)) {
                    continue;
                }
                const uint32_t npos = static_cast<uint32_t>(nr) * cols
                                      + static_cast<uint32_t>(nc) + 1u;
                if (map.is_free(npos) && cell_partition_[npos] == kNoPart) {
                    cell_partition_[npos] = pid;
                    sum_row[pid] += nr;
                    sum_col[pid] += nc;
                    partition_cell_count_[pid] += 1u;
                    claimed++;
                    grow_q.push(npos);
                }
            }
        }
        while (!grow_q.empty()) {
            grow_q.pop();
        }
    }

    // rep-клетка партиции = ближайшая к её центроиду (manhattan).
    partition_rep_cell_.assign(num_partitions_, 0u);
    std::vector<uint32_t> best_rep_dist(num_partitions_, kUnreach);
    for (uint32_t cell = 1; cell < map_size_; cell++) {
        const uint32_t p = cell_partition_[cell];
        if (p == kNoPart) {
            continue;
        }
        const int64_t cr = static_cast<int64_t>((cell - 1) / cols);
        const int64_t cc = static_cast<int64_t>((cell - 1) % cols);
        const int64_t cnt = static_cast<int64_t>(partition_cell_count_[p]);
        const int64_t centroid_r = sum_row[p] / cnt;
        const int64_t centroid_c = sum_col[p] / cnt;
        const int64_t dr = (cr > centroid_r) ? (cr - centroid_r) : (centroid_r - cr);
        const int64_t dc = (cc > centroid_c) ? (cc - centroid_c) : (centroid_c - cc);
        const uint32_t md = static_cast<uint32_t>(dr + dc);
        if (md < best_rep_dist[p]) {
            best_rep_dist[p] = md;
            partition_rep_cell_[p] = cell;
        }
    }

    // Граф смежности: пара партиций смежна, если их клетки — 4-соседи.
    std::vector<std::unordered_set<uint32_t>> neighbors(num_partitions_);
    for (uint32_t cell = 1; cell < map_size_; cell++) {
        const uint32_t p = cell_partition_[cell];
        if (p == kNoPart) {
            continue;
        }
        const int32_t r = static_cast<int32_t>((cell - 1) / cols);
        const int32_t c = static_cast<int32_t>((cell - 1) % cols);
        for (uint32_t d = 0; d < 4; d++) {
            const int32_t nr = r + kDr[d];
            const int32_t nc = c + kDc[d];
            if (nr < 0 || nr >= static_cast<int32_t>(rows)
                || nc < 0 || nc >= static_cast<int32_t>(cols)) {
                continue;
            }
            const uint32_t npos = static_cast<uint32_t>(nr) * cols
                                  + static_cast<uint32_t>(nc) + 1u;
            const uint32_t pn = cell_partition_[npos];
            if (pn != kNoPart && pn != p) {
                neighbors[p].insert(pn);
            }
        }
    }

    // CSR с base-весом ребра = manhattan(rep_p, rep_n), минимум 1.
    adj_head_.assign(num_partitions_ + 1u, 0u);
    for (uint32_t p = 0; p < num_partitions_; p++) {
        adj_head_[p + 1u] = adj_head_[p] + static_cast<uint32_t>(neighbors[p].size());
    }
    adj_to_.assign(adj_head_[num_partitions_], 0u);
    adj_base_w_.assign(adj_head_[num_partitions_], 0u);
    for (uint32_t p = 0; p < num_partitions_; p++) {
        uint32_t off = adj_head_[p];
        const uint32_t rep_p = partition_rep_cell_[p];
        const int64_t pr = static_cast<int64_t>((rep_p - 1) / cols);
        const int64_t pc = static_cast<int64_t>((rep_p - 1) % cols);
        for (const uint32_t pn : neighbors[p]) {
            const uint32_t rep_n = partition_rep_cell_[pn];
            const int64_t nr = static_cast<int64_t>((rep_n - 1) / cols);
            const int64_t ncc = static_cast<int64_t>((rep_n - 1) % cols);
            const int64_t dr = (pr > nr) ? (pr - nr) : (nr - pr);
            const int64_t dc = (pc > ncc) ? (pc - ncc) : (ncc - pc);
            uint32_t w = static_cast<uint32_t>(dr + dc);
            if (w < 1u) {
                w = 1u;
            }
            adj_to_[off] = pn;
            adj_base_w_[off] = w;
            off++;
        }
    }

    built_partition_size_ = size;
    initialized_ = true;
}

void PartitionDynamicHeuristicMatrix::build_row(
        uint32_t src_part,
        const std::vector<uint32_t> &penalty_by_partition,
        std::vector<uint32_t> &dist) const {
    dist.assign(num_partitions_, kUnreach);
    using QEntry = std::pair<uint32_t, uint32_t>;  // (dist, partition)
    std::priority_queue<QEntry, std::vector<QEntry>, std::greater<QEntry>> pq;
    dist[src_part] = 0u;
    pq.emplace(0u, src_part);
    while (!pq.empty()) {
        const uint32_t d = pq.top().first;
        const uint32_t p = pq.top().second;
        pq.pop();
        if (d != dist[p]) {
            continue;  // stale (decrease-key копия)
        }
        const uint32_t begin = adj_head_[p];
        const uint32_t end = adj_head_[p + 1u];
        for (uint32_t e = begin; e < end; e++) {
            const uint32_t to = adj_to_[e];
            // Congestion-вклад масштабируется длиной ребра: base_w клеток пройдено →
            // + base_w × per-cell-penalty(to). Совпадает с per-cell моделью cell-DHM
            // (там каждая клетка пути добавляет penalty). base-поле (penalty=0) = чистое
            // base_w → excess = cong − base = Σ base_w·penalty по маршруту.
            const uint32_t bw = adj_base_w_[e];
            const uint32_t nd = d + bw + bw * penalty_by_partition[to];
            if (nd < dist[to]) {
                dist[to] = nd;
                pq.emplace(nd, to);
            }
        }
    }
}

void PartitionDynamicHeuristicMatrix::recompute(
        const std::vector<uint32_t> &active_targets,
        const MovementHeatmap &heatmap,
        double lambda,
        double scale,
        uint32_t partition_size,
        uint32_t max_targets_per_pass,
        TimePoint deadline) {
    if (lambda <= 0.0) {
        return;  // выключено
    }
    const uint32_t want_size = std::max<uint32_t>(2u, partition_size);
    if (!initialized_ || built_partition_size_ != want_size) {
        rows_.clear();
        build_partitions(partition_size);
    }
    if (num_partitions_ == 0u) {
        return;
    }

    // Уникальные партиции-цели + importance (число агентов с целью в этой партиции).
    std::unordered_map<uint32_t, uint32_t> part_counts;
    part_counts.reserve(active_targets.size());
    for (const uint32_t t : active_targets) {
        if (t == 0u || t >= map_size_) {
            continue;
        }
        const uint32_t p = cell_partition_[t];
        if (p != kNoPart) {
            part_counts[p]++;
        }
    }

    // Эвикт строк партиций, которых больше нет среди целей.
    for (auto it = rows_.begin(); it != rows_.end();) {
        if (part_counts.find(it->first) == part_counts.end()) {
            it = rows_.erase(it);
        } else {
            ++it;
        }
    }
    if (part_counts.empty()) {
        ready_ = !rows_.empty();
        last_pass_rebuilt_ = 0;
        return;
    }
    pass_++;

    // congestion на партицию = mean heat по её клеткам, нормированный по МАКС CELL-heat
    // (heatmap.read_max() — как cell-DHM: penalty=round(λ·norm·scale), norm=heat/field_max).
    // → penalty(p) ≈ средний per-cell penalty внутри партиции, масштаб совпадает с cell-DHM.
    std::vector<double> sum_heat(num_partitions_, 0.0);
    for (uint32_t cell = 1; cell < map_size_; cell++) {
        const uint32_t p = cell_partition_[cell];
        if (p != kNoPart) {
            sum_heat[p] += static_cast<double>(heatmap.get(cell));
        }
    }
    const double field_max = static_cast<double>(heatmap.read_max());
    std::vector<uint32_t> penalty_by_partition(num_partitions_, 0u);
    if (field_max > 1e-9) {
        const double inv = 1.0 / field_max;
        for (uint32_t p = 0; p < num_partitions_; p++) {
            const uint32_t cnt = partition_cell_count_[p];
            const double mean = (cnt > 0u) ? (sum_heat[p] / static_cast<double>(cnt)) : 0.0;
            const double norm = mean * inv;
            if (norm > 0.0) {
                penalty_by_partition[p] =
                        static_cast<uint32_t>(lambda * norm * scale + 0.5);
            }
        }
    }

    // Приоритет (re)build = importance × staleness (новые/устаревшие/людные первыми).
    std::vector<std::pair<double, uint32_t>> priority;
    priority.reserve(part_counts.size());
    for (const auto &kv : part_counts) {
        const auto it = rows_.find(kv.first);
        const uint64_t built = (it == rows_.end()) ? 0u : it->second.built_pass;
        const uint64_t staleness = pass_ - built;
        priority.emplace_back(
                static_cast<double>(kv.second) * static_cast<double>(staleness),
                kv.first);
    }
    std::sort(priority.begin(), priority.end(),
              [](const std::pair<double, uint32_t> &a,
                 const std::pair<double, uint32_t> &b) {
                  return a.first > b.first;
              });
    const uint32_t cap = (max_targets_per_pass == 0u)
                                 ? static_cast<uint32_t>(priority.size())
                                 : std::min<uint32_t>(max_targets_per_pass,
                                                      static_cast<uint32_t>(priority.size()));

    const std::vector<uint32_t> zero_penalty(num_partitions_, 0u);
    uint32_t rebuilt = 0;
    for (uint32_t i = 0; i < cap; i++) {
        if (std::chrono::steady_clock::now() >= deadline) {
            break;
        }
        const uint32_t p = priority[i].second;
        Row &row = rows_[p];
        if (!row.base_built) {
            build_row(p, zero_penalty, row.base);
            row.base_built = true;
        }
        build_row(p, penalty_by_partition, row.cong);
        row.built_pass = pass_;
        rebuilt++;
    }
    last_pass_rebuilt_ = rebuilt;
    ready_ = !rows_.empty();
}

uint32_t PartitionDynamicHeuristicMatrix::get(uint32_t source_node,
                                              uint32_t target_pos) const {
    if (!ready_ || target_pos == 0u || target_pos >= map_size_) {
        return HeuristicMatrix::kInvalidDist;
    }
    const uint32_t tgt_part = cell_partition_[target_pos];
    if (tgt_part >= num_partitions_) {
        return HeuristicMatrix::kInvalidDist;
    }
    const auto it = rows_.find(tgt_part);
    if (it == rows_.end()) {
        return HeuristicMatrix::kInvalidDist;
    }
    const uint32_t src_cell = get_graph().get_pos(source_node).get_pos();
    if (src_cell == 0u || src_cell >= map_size_) {
        return HeuristicMatrix::kInvalidDist;
    }
    const uint32_t src_part = cell_partition_[src_cell];
    if (src_part >= num_partitions_) {
        return HeuristicMatrix::kInvalidDist;
    }
    const Row &row = it->second;
    if (src_part >= row.cong.size() || src_part >= row.base.size()) {
        return HeuristicMatrix::kInvalidDist;
    }
    const uint32_t cong = row.cong[src_part];
    const uint32_t base = row.base[src_part];
    if (cong == kUnreach || base == kUnreach || cong < base) {
        return HeuristicMatrix::kInvalidDist;
    }
    const uint32_t excess = cong - base;
    if (excess >= HeuristicMatrix::kInvalidDist) {
        return HeuristicMatrix::kInvalidDist - 1u;
    }
    return excess;
}

void run_dhm_comparison(const MovementHeatmap &heatmap,
                        double lambda,
                        double scale,
                        uint32_t partition_size,
                        uint32_t num_targets,
                        uint32_t num_pairs) {
    const Map &map = get_map();
    const Graph &graph = get_graph();
    const uint32_t map_size = map.get_size();
    const uint32_t nodes = graph.get_nodes_size();

    std::vector<uint32_t> free_cells;
    for (uint32_t c = 1; c < map_size; c++) {
        if (map.is_free(c)) {
            free_cells.push_back(c);
        }
    }
    if (free_cells.empty() || nodes < 2u) {
        DEBUG_LOG("[DHM-CMP] no free cells / empty graph");
        return;
    }

    std::mt19937 rng(0xD4D4C0DEu);
    std::uniform_int_distribution<uint32_t> pick_cell(
            0u, static_cast<uint32_t>(free_cells.size() - 1u));
    std::vector<uint32_t> targets;
    targets.reserve(num_targets);
    for (uint32_t i = 0; i < num_targets; i++) {
        targets.push_back(free_cells[pick_cell(rng)]);
    }

    using Clock = std::chrono::steady_clock;
    const TimePoint far = Clock::now() + std::chrono::hours(1);
    const auto to_ms = [](Clock::duration d) {
        return std::chrono::duration<double, std::milli>(d).count();
    };

    // Настоящий cell-DHM (локальный инстанс — не трогаем singleton планировщика).
    DynamicHeuristicMatrix cell;
    cell.recompute(targets, heatmap, lambda, scale, 0u, far);  // warmup
    const auto c0 = Clock::now();
    cell.recompute(targets, heatmap, lambda, scale, 0u, far);  // timed (полный rebuild)
    const double cell_build_ms = to_ms(Clock::now() - c0);
    const uint32_t cell_rows = static_cast<uint32_t>(cell.rows_built());

    // Partition-DHM (локальный). warmup строит партиции+base+cong; timed — только cong
    // (base закеширован) → честная стоимость ОБНОВЛЕНИЯ строки.
    PartitionDynamicHeuristicMatrix part;
    part.recompute(targets, heatmap, lambda, scale, partition_size, 0u, far);  // warmup
    const auto p0 = Clock::now();
    part.recompute(targets, heatmap, lambda, scale, partition_size, 0u, far);  // timed
    const double part_build_ms = to_ms(Clock::now() - p0);
    const uint32_t part_rows = static_cast<uint32_t>(part.rows_built());

    // HM как статический эталон (Lazy → достроить строки целей; Precomputed → no-op).
    get_hm().sync_targets(targets);

    // Точность: partition_excess vs cell_excess (= cell_cong − HM static), оба = «лишняя
    // дистанция из-за пробок» на маршруте src→target. Корреляция = насколько partition
    // повторяет ранжирование настоящего DHM.
    uint64_t n = 0;
    double sum_abs = 0.0, sum_cell = 0.0, sum_part = 0.0;
    double sx = 0, sy = 0, sxx = 0, syy = 0, sxy = 0;
    uint32_t exact = 0, over = 0, under = 0, both_zero = 0;
    int64_t max_abs = 0;
    std::uniform_int_distribution<uint32_t> pick_node(1u, nodes - 1u);
    std::vector<std::pair<uint32_t, uint32_t>> valid_pairs;
    const uint32_t per_tgt =
            std::max<uint32_t>(1u, num_pairs / std::max<uint32_t>(1u, num_targets));
    for (uint32_t ti = 0; ti < targets.size() && n < num_pairs; ti++) {
        const uint32_t tgt = targets[ti];
        uint32_t got = 0, tries = 0;
        while (got < per_tgt && tries < per_tgt * 20u && n < num_pairs) {
            tries++;
            const uint32_t snode = pick_node(rng);
            const uint32_t scell = graph.get_pos(snode).get_pos();
            if (scell == 0u || scell >= map_size || !map.is_free(scell)) {
                continue;
            }
            const uint32_t hmd = get_hm().get(snode, tgt);
            const uint32_t cong = cell.get(snode, tgt);
            const uint32_t pexc = part.get(snode, tgt);
            if (hmd == HeuristicMatrix::kInvalidDist
                || cong == HeuristicMatrix::kInvalidDist
                || pexc == HeuristicMatrix::kInvalidDist) {
                continue;
            }
            if (cong < hmd) {
                continue;
            }
            const int64_t cell_excess =
                    static_cast<int64_t>(cong) - static_cast<int64_t>(hmd);
            const int64_t part_excess = static_cast<int64_t>(pexc);
            const int64_t err = part_excess - cell_excess;
            const int64_t aerr = (err < 0) ? -err : err;
            sum_abs += static_cast<double>(aerr);
            if (aerr > max_abs) {
                max_abs = aerr;
            }
            sum_cell += static_cast<double>(cell_excess);
            sum_part += static_cast<double>(part_excess);
            const double x = static_cast<double>(cell_excess);
            const double y = static_cast<double>(part_excess);
            sx += x;
            sy += y;
            sxx += x * x;
            syy += y * y;
            sxy += x * y;
            if (cell_excess == 0 && part_excess == 0) {
                both_zero++;
            }
            if (err == 0) {
                exact++;
            } else if (err > 0) {
                over++;
            } else {
                under++;
            }
            valid_pairs.emplace_back(snode, tgt);
            got++;
            n++;
        }
    }

    // get()-тайминг: M вызовов по valid_pairs, аккумулятор против dead-code-elim.
    double cell_get_ns = 0.0, part_get_ns = 0.0;
    uint64_t acc = 0;
    if (!valid_pairs.empty()) {
        const uint32_t kCalls = 200000u;
        const auto g0 = Clock::now();
        for (uint32_t i = 0; i < kCalls; i++) {
            const auto &pr = valid_pairs[i % valid_pairs.size()];
            acc += cell.get(pr.first, pr.second);
        }
        const auto g1 = Clock::now();
        for (uint32_t i = 0; i < kCalls; i++) {
            const auto &pr = valid_pairs[i % valid_pairs.size()];
            acc += part.get(pr.first, pr.second);
        }
        const auto g2 = Clock::now();
        cell_get_ns = std::chrono::duration<double, std::nano>(g1 - g0).count() / kCalls;
        part_get_ns = std::chrono::duration<double, std::nano>(g2 - g1).count() / kCalls;
    }

    const double mean_cell = n ? sum_cell / static_cast<double>(n) : 0.0;
    const double mean_part = n ? sum_part / static_cast<double>(n) : 0.0;
    const double mean_abs = n ? sum_abs / static_cast<double>(n) : 0.0;
    double corr = 0.0;
    if (n > 1) {
        const double nn = static_cast<double>(n);
        const double cov = sxy - sx * sy / nn;
        const double vx = sxx - sx * sx / nn;
        const double vy = syy - sy * sy / nn;
        if (vx > 1e-9 && vy > 1e-9) {
            corr = cov / std::sqrt(vx * vy);
        }
    }

    DEBUG_LOG("[DHM-CMP] size=", partition_size, " targets=", targets.size(),
              " cell_rows=", cell_rows, " part_rows=", part_rows,
              " (acc=", acc, ")");
    DEBUG_LOG("  build 1 row: cell ",
              (cell_rows ? cell_build_ms / cell_rows : 0.0), "ms | partition ",
              (part_rows ? part_build_ms / part_rows : 0.0), "ms",
              "  (totals: cell ", cell_build_ms, "ms/", cell_rows,
              ", part ", part_build_ms, "ms/", part_rows, ")");
    DEBUG_LOG("  get(): cell ", cell_get_ns, "ns | partition ", part_get_ns,
              "ns");
    DEBUG_LOG("  accuracy(", n, " pairs): mean cell_excess=", mean_cell,
              " part_excess=", mean_part, " | mean|err|=", mean_abs,
              " max|err|=", max_abs, " | corr=", corr, " | exact=",
              (n ? 100.0 * exact / static_cast<double>(n) : 0.0), "% over=",
              (n ? 100.0 * over / static_cast<double>(n) : 0.0), "% under=",
              (n ? 100.0 * under / static_cast<double>(n) : 0.0), "% bothzero=",
              (n ? 100.0 * both_zero / static_cast<double>(n) : 0.0), "%");
}

} // namespace straple
