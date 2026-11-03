#pragma once

#include <environment/graph.hpp>
#include <environment/map.hpp>
#include <utils/assert.hpp>
#include <utils/time.hpp>

#include <cstdint>
#include <limits>
#include <unordered_set>
#include <vector>

// SharedEnvironment живёт в глобальном namespace (inc/SharedEnv.h). Forward
// declaration позволяет нам не тянуть тяжёлый Grid.h/States.h/Tasks.h в .hpp.
class SharedEnvironment;


namespace straple {

// Distance heuristic: matrix[target (map pos)][source (graph node)] = dist.
//
//  * source_node — graph node (1-based; 0 reserved as NONE).
//  * target_pos  — map cell (1-based map position).
//
// Four operating modes, selected at construction:
//
//  * Kind::Precomputed — builds a distance row for every valid map cell at
//    construction (eager). Row count = |free cells|. Useful memory
//    ~ F * (1 + 4F) * 2 bytes (was 4 bytes до перехода на uint16_t).
//    Used on small/medium maps.
//
//  * Kind::Lazy — holds rows only for currently-active task-target cells.
//    Rows are (re)built in parallel via sync_targets() whenever the set of
//    active targets changes. Useful memory ~ |active| * (1 + 4F) * 2 bytes.
//    Используется как backup для GAME, если Precomputed не помещается.
//
//  * Kind::ALT — A* with Landmarks + Triangle inequality. Хранит K строк
//    `dist_from_landmark[node]`, где landmark — фиксированная клетка-маяк.
//    `get(source_node, target_pos)` возвращает `max_l |dist(src,l) − dist(tgt,l)|`
//    — строгий нижний bound (никогда не переоценивает). Память: K × 4F × 2B.
//    Учитывает стены (в отличие от Manhattan), но даёт *приближённую*, а не
//    точную дистанцию. Используется для IRON_HARVEST, где Precomputed/Lazy
//    не помещаются.
//
//  * Kind::Manhattan — fallback для карт, где даже Lazy/ALT не подходит.
//    Матрицу **не хранит**, `get(source_node, target_pos)` считает
//    `|dr| + |dc|` по координатам клеток. Игнорирует стены и ориентацию.
//    Сейчас не используется (вытеснен ALT'ом для IRON_HARVEST), но оставлен
//    как option для force-fallback через config.
//
// Все три режима живут в одном невиртуальном классе — hot-path `get()`
// инлайнится в одну косвенную загрузку (Precomputed/Lazy) или пару
// арифметических операций (Manhattan), без vtable-lookup. Режим-
// специфичные sync_targets / add_target / remove_target зовутся O(1)
// раз за такт планировщика и там virtual-штраф бы был незаметен, но для
// единообразия тоже невиртуальные.
//
// See init_hm() below for the auto-selection policy based on map size.
class HeuristicMatrix {
public:
    enum class Kind : uint8_t {
        Precomputed,
        Lazy,
        Manhattan,
        ALT,
        BlockPDB,
    };

    // BlockPDB block size (cells per side). Karta бьётся на блоки kBlockSize × kBlockSize.
    // Iron 1800×1912 → 113×120 = 13560 blocks. Матрица 13560² × 2B = 368 MB.
    // kBlockSize — DEFAULT; фактический размер берётся из configured_block_size()
    // (env LORR_HM_BLOCK_SIZE). Меньше блок → точнее локальный градиент эвристики
    // (within-block = Manhattan = wall-blind), но матрица растёт как 1/block².
    //   16 → 368 MB; 8 → 5.5 GB; 6 → 18 GB; 5 → 38 GB; 4 → 92 GB. Затрагивает
    //   ТОЛЬКО iron (BlockPDB iron-only). Eval RAM = 128 GB.
    // 2026-06-02: дефолт 16→6 по iron-свипу: bs16=3216, bs8=6810, bs6=10183 @15k.
    // 2026-06-13: дефолт 6→4. block_dist стал ТРЕУГОЛЬНЫМ (симметрия) → вдвое
    // меньше памяти, bs4 влез в 46GB (вместо 92GB). iron 10k (EPIBTX/TOPK_HUNGARIAN/
    // DISABLE, threads16): bs6=13146, bs5=15818 (+20%), bs4=17834 (+36%, zero_task
    // 18.8→7%). bs3 (146GB триангл) не влезает → bs4 — пол для блоков. Меньший блок
    // = тоньше moves-граница = лучше навигация (rotation-надстройки вредят, отвергнуты).
    // 2026-06-13: ДЕФОЛТ iron теперь ClusterPDB cluster_size=10 (cluster_pdb=true), НЕ
    // block bs4. Свип показал: уважающие стены кластеры тоньше блоков при равной памяти →
    // cluster10=18571 (+4.2% над bs4 17822, ~81GB пик) > cluster8=19160 (+7.5%, но 115GB —
    // нешипабельно). bs4 остаётся блочным fallback (cluster_pdb=false). См. loop_ideas/iter1_results.md.
    static constexpr uint32_t kBlockSize = 4;

    // Читает LORR_HM_BLOCK_SIZE один раз (clamp [2,64]), default kBlockSize.
    static uint32_t configured_block_size();

    // Sentinel for "unreachable". Stored distances are uint16_t, so
    // kInvalidDist == 0xFFFF (uint16_t max). API get() возвращает uint32_t —
    // callers сравнивают с этой uint32_t-константой как обычно.
    //
    // 2026-05-04: переход с uint32_t на uint16_t storage сэкономил 50% RAM и
    // позволил Precomputed на orz900d (96603 cells × 386413 stride × 2B = 69.5
    // GiB вместо 139 GiB). max_dist на наших картах:
    //   - GG=DISABLE (S-track): max_dist ≤ map_diameter ≤ 3712 (iron).
    //     Помещается в u16 (65535) с большим запасом.
    //   - GG=ENABLE (MSEPIBTX-семейство): max_weight = PENALTY_WEIGHT=200,
    //     теоретический max_dist может превысить u16 (на orz: 200×2147=429K).
    //     В build_row стоит ASSERT(new_dist < kInvalidDist) — fail loud при
    //     overflow. На S-track (наш текущий формат) overflow не случается.
    static constexpr uint32_t kInvalidDist = std::numeric_limits<uint16_t>::max();

    // Раньше — штрафной sentinel 1e9, возвращаемый Lazy get() для row, который
    // ещё не построен (sync_targets вылетел по таймеру). Удалён 2026-04-28:
    // теперь возвращаем `manhattan(source, target) * max_weight_` —
    // реалистичная оценка сверху расстояния (на open картах — строгий upper
    // bound, при стенах может занижать, но на порядки информативнее штрафа
    // и не выкидывает таргет из решения scheduler/planner). См. реализацию
    // ниже в Lazy-ветке get(). Константа сохранена как историческая ссылка,
    // ничего больше на неё не завязано.
    static constexpr uint32_t kLazyNotBuiltDist = 1'000'000'000u;

    HeuristicMatrix() = default;
    // landmark_hint (1-based map cell, 0 = ignore): подсказка для ALT —
    // первый landmark стартует с этой клетки, дальше farthest-point
    // sampling. Используется на multi-component картах (iron) чтобы
    // landmark'и попали в ту же физическую компоненту, где живут агенты.
    // Для Precomputed/Manhattan игнорируется.
    HeuristicMatrix(const Graph &graph, Kind kind, uint32_t landmark_hint = 0);

    [[nodiscard]] Kind kind() const {
        return kind_;
    }

    // source_node is a graph node; target_pos is a 1-based map cell.
    // Returns the shortest-path distance stored in the row for target_pos
    // (Precomputed/Lazy) или Manhattan-дистанцию по координатам
    // (Kind::Manhattan). Unreachable source в Precomputed/Lazy — kInvalidDist.
    //
    // Hot path — kept inline in the header so the compiler can fold the
    // ASSERTs away in release builds and emit a single indexed load (или
    // пару вычитаний + abs + сумма для Manhattan).
    [[nodiscard]] uint32_t get(uint32_t source_node, uint32_t target_pos) const {
        if (kind_ == Kind::BlockPDB) {
            // Block-PDB: precomputed distances между блоками (block_size² cells).
            // block_dist_[A][B] = min over (a∈A free, b∈B free) walls-only BFS
            // dist(a, b) — wall-aware admissible нижняя граница ХОДОВ. Lookup O(1).
            // Два режима (block_rotation_aware_), ОБА на одном grid block_dist:
            //  • grid (default): get() = max(manhattan, block_dist). ИГНОРИТ повороты.
            //  • rotation-aware: get() = max(manhattan, block_dist) + L-поворот
            //    (смена оси) — admissible добавка min-поворотов сверху. Tighter, но
            //    НЕ переоценивает (admissible → не ломает scheduler). Быстро: +чистая
            //    арифметика, без лишних lookups/деления. rep-to-rep build отвергнут
            //    (iron −66%).
            // Внутри одного блока block_dist бесполезен → геометрика manhattan
            // [+ L + старт в rot-aware].
            ASSERT(graph_ != nullptr, 195, "block_pdb: graph not set");
            ASSERT(target_pos && target_pos < matrix_size_, 196, "block_pdb: invalid target");
            ASSERT(source_node && source_node < stride_, 197, "block_pdb: invalid source");
            const Position src_position = graph_->get_pos(source_node);
            const uint32_t source_pos = src_position.get_pos();
            const uint32_t cols = get_map().get_cols();
            const int32_t r1 = static_cast<int32_t>((source_pos - 1) / cols);
            const int32_t c1 = static_cast<int32_t>((source_pos - 1) % cols);
            const int32_t r2 = static_cast<int32_t>((target_pos - 1) / cols);
            const int32_t c2 = static_cast<int32_t>((target_pos - 1) % cols);
            const uint32_t manhattan = static_cast<uint32_t>(
                    (r1 < r2 ? r2 - r1 : r1 - r2) + (c1 < c2 ? c2 - c1 : c1 - c2));
            // Часть (block или cluster) источника и цели. cluster_mode_ → lookup
            // cell_cluster_; иначе геометрический блок из row/col.
            uint32_t b_src;
            uint32_t b_tgt;
            if (cluster_mode_) {
                b_src = cell_cluster_[source_pos];
                b_tgt = cell_cluster_[target_pos];
                // Defensive: на корректном iron source/target всегда свободные клетки
                // → имеют кластер. Но если asserts стрипнуты в submission-сборке, а pos
                // окажется стеной (kNoCluster = UINT32_MAX ≥ num_blocks_) — manhattan
                // fallback вместо OOB-индексации block_dist_ (block-путь так не падает,
                // т.к. row/col индекс насыщается в диапазон; cluster-путь — нет).
                if (b_src >= num_blocks_ || b_tgt >= num_blocks_) {
                    return manhattan;
                }
            } else {
                const uint32_t br1 = static_cast<uint32_t>(r1) / block_size_;
                const uint32_t bc1 = static_cast<uint32_t>(c1) / block_size_;
                const uint32_t br2 = static_cast<uint32_t>(r2) / block_size_;
                const uint32_t bc2 = static_cast<uint32_t>(c2) / block_size_;
                b_src = br1 * num_block_cols_ + bc1;
                b_tgt = br2 * num_block_cols_ + bc2;
            }
            if (!block_rotation_aware_) {
                // ── Прежний grid-BFS BlockPDB (только ходы, без поворотов) ──
                if (b_src == b_tgt) {
                    return manhattan;
                }
                const uint16_t bd = block_dist_[block_dist_index(b_src, b_tgt)];
                if (bd == kInvalidDist) {
                    // Cross-component pair (агентов/задач там быть не должно по
                    // verify_agents_connected / verify_new_tasks_connected). На
                    // всякий случай — Manhattan как fallback (не блокируем планировщик).
                    return manhattan;
                }
                return manhattan > static_cast<uint32_t>(bd) ? manhattan : static_cast<uint32_t>(bd);
            }
            // ── Rotation-aware: grid block_dist (wall-aware admissible нижняя
            // граница ХОДОВ) + ТОЛЬКО ОРИЕНТАЦИОННО-НЕЗАВИСИМЫЙ L-поворот (смена оси,
            // зависит от dr,dc клеток, НЕ от ориентации агента).
            //
            // ⚠ Ориентационно-зависимая initial-rotation добавка УБРАНА: она зависит
            // от ориентации агента, а EPIBTX (PIBT) ранжирует ходы жадно по h без учёта
            // g → разворот к цели снижает h без движения → планер крутится на месте
            // (iron rot_ovh 0.18→0.38, 70% агентов завершают 0 задач, −72%).
            // Ориентационно-зависимая h несовместима с жадным PIBT-ранкером. L-поворот
            // безопасен (для одной клетки одинаков при любой ориентации → разворот h не
            // снижает).
            const int32_t dr = r2 - r1;
            const int32_t dc = c2 - c1;
            const uint32_t l_turn = (dr != 0 && dc != 0) ? 1u : 0u;
            uint32_t moves = manhattan;
            if (b_src != b_tgt) {
                const uint16_t bd = block_dist_[block_dist_index(b_src, b_tgt)];
                if (bd != kInvalidDist && static_cast<uint32_t>(bd) > moves) {
                    moves = static_cast<uint32_t>(bd);
                }
            }
            return moves + l_turn;
        }
        if (kind_ == Kind::Manhattan) {
            ASSERT(graph_ != nullptr, 125, "manhattan: graph not set");
            ASSERT(source_node && source_node < graph_->get_nodes_size(), 126, "manhattan: invalid source_node");
            ASSERT(target_pos && target_pos < get_map().get_size(), 127, "manhattan: invalid target_pos");
            const uint32_t source_pos = graph_->get_pos(source_node).get_pos();
            const uint32_t cols = get_map().get_cols();
            const int32_t r1 = static_cast<int32_t>((source_pos - 1) / cols);
            const int32_t c1 = static_cast<int32_t>((source_pos - 1) % cols);
            const int32_t r2 = static_cast<int32_t>((target_pos - 1) / cols);
            const int32_t c2 = static_cast<int32_t>((target_pos - 1) % cols);
            const int32_t dr = r1 - r2;
            const int32_t dc = c1 - c2;
            return static_cast<uint32_t>((dr < 0 ? -dr : dr) + (dc < 0 ? -dc : dc));
        }
        if (kind_ == Kind::ALT) {
            // ALT: max_l |dist(src_node → l) − dist(tgt_node_repr → l)|.
            // landmark_dists_[l] — uint16_t row длины stride_ (= 4F+1):
            // расстояния от каждого узла графа до landmark-клетки l (BFS из
            // всех 4 ориентаций landmark'а). Triangle inequality на
            // direction-aware графе остаётся валидной (это lower bound).
            // landmark_target_min_dist_[l] — компактный uint16_t row длины
            // F+1, индексирован через pos_to_row_[target_pos].
            ASSERT(graph_ != nullptr, 183, "alt: graph not set");
            ASSERT(source_node && source_node < stride_, 184, "alt: invalid source_node");
            ASSERT(target_pos && target_pos < matrix_size_, 185, "alt: invalid target_pos");
            const uint32_t row = pos_to_row_[target_pos];
            ASSERT(row != 0, 191, "alt: target_pos is not a free cell");
            // Берём dist(target_pos → l) = min по 4 ориентациям target'а
            // (соответствует семантике обычной Precomputed/Lazy: get(src, tgt_pos)
            // = min по orientation таргета). Кэшируем в landmark_target_min_dist_.
            uint32_t best = 0;
            for (uint32_t li = 0; li < landmarks_.size(); li++) {
                const uint32_t d_src = static_cast<uint32_t>(landmark_dists_[li][source_node]);
                const uint32_t d_tgt = static_cast<uint32_t>(landmark_target_min_dist_[li][row]);
                if (d_src == kInvalidDist || d_tgt == kInvalidDist) {
                    continue;  // landmark недоступен от одного из концов — этот landmark не даёт bound
                }
                const uint32_t diff = (d_src > d_tgt) ? (d_src - d_tgt) : (d_tgt - d_src);
                if (diff > best) {
                    best = diff;
                }
            }
            return best;
        }
        if (kind_ == Kind::Precomputed) {
            // Плоский storage: одна индексация вместо двух (vs vector<vector>>).
            // Ветвление по kind_ предсказуемо (kind не меняется в течение прогона).
            // u16 → u32: zero-extension, callers получают uint32_t как раньше.
            // pos_to_row_[target_pos] ∈ [1, F] компактирует matrix_flat_ до F
            // строк (без расхода на стены). Для невалидных целей row==0 — в
            // release-сборке вернётся «фиктивная» нулевая строка, в Debug
            // ASSERT падает.
            ASSERT(target_pos && target_pos < matrix_size_, 179, "invalid target");
            ASSERT(source_node && source_node < stride_, 180, "invalid source");
            const uint32_t row = pos_to_row_[target_pos];
            ASSERT(row != 0, 188, "Precomputed: target_pos is not a free cell");
            return static_cast<uint32_t>(
                    matrix_flat_[static_cast<size_t>(row) * stride_ + source_node]);
        }
        // Kind::Lazy
        ASSERT(target_pos && target_pos < matrix_size_, 179, "invalid target");
        const uint32_t row = pos_to_row_[target_pos];
        ASSERT(row != 0, 192, "lazy: target_pos is not a free cell");
        ASSERT(row < matrix_.size(), 178, "lazy: row out of matrix_");
        // Row may be empty: либо sync_targets не успел построить строку (вышли
        // по дедлайну), либо таргет недостижим. Раньше отдавали штрафной
        // sentinel kLazyNotBuiltDist=1e9 — это «выкидывало» таргет из решения
        // scheduler/planner. Сейчас возвращаем `manhattan × max_weight_` —
        // реалистичная оценка сверху: на open картах — строгая upper bound
        // (число клеток в shortest path = manhattan, каждая с весом ≤ max_w),
        // при стенах может занижать, но на порядки информативнее штрафа.
        if (matrix_[row].empty()) {
            ASSERT(graph_ != nullptr, 181, "lazy fallback: graph not set");
            const uint32_t source_pos = graph_->get_pos(source_node).get_pos();
            const uint32_t cols = get_map().get_cols();
            const int32_t r1 = static_cast<int32_t>((source_pos - 1) / cols);
            const int32_t c1 = static_cast<int32_t>((source_pos - 1) % cols);
            const int32_t r2 = static_cast<int32_t>((target_pos - 1) / cols);
            const int32_t c2 = static_cast<int32_t>((target_pos - 1) % cols);
            const uint32_t manhattan = static_cast<uint32_t>(
                    (r1 < r2 ? r2 - r1 : r1 - r2) + (c1 < c2 ? c2 - c1 : c1 - c2));
            return manhattan * max_weight_;
        }
        ASSERT(source_node && source_node < matrix_[row].size(), 180, "invalid source");
        return static_cast<uint32_t>(matrix_[row][source_node]);
    }

    // Reconcile the internal row set with the currently-active task targets.
    //  * Kind::Precomputed: no-op (all rows are already built).
    //  * Kind::Lazy: builds any missing rows in parallel (launch_threads)
    //    and evicts rows that are no longer needed.
    //
    // `deadline` (необяз.) — крайний срок для построения новых rows. Если он
    // наступит во время параллельного прохода, оставшиеся rows остаются пустыми
    // (get() отдаст manhattan-оценку manhattan × max_weight_, см. Lazy-ветку
    // get()); в built_targets_ кладутся только реально посчитанные. По
    // умолчанию без ограничения (TimePoint::max()).
    void sync_targets(const std::vector<uint32_t> &active,
                      TimePoint deadline = TimePoint::max());

    // Incremental hooks for task lifecycle events. Single-threaded builds.
    // Precomputed ignores these; Lazy ensures / frees a single row. For
    // bulk updates prefer sync_targets() — it parallelizes the Dijkstra
    // expansions.
    void add_target(uint32_t target_pos);
    void remove_target(uint32_t target_pos);

private:
    // One-time pass over all graph edges to determine the largest non-zero
    // weight. Zero weights encode walls / invalid transitions and are
    // ignored.
    [[nodiscard]] static uint32_t compute_max_weight(const Graph &graph);

    // Bucket (Dial's) Dijkstra expansion, rooted at all four orientations of
    // `source_pos`. `max_weight` is an upper bound on any edge weight and
    // sets the bucket ring size to `max_weight + 1`. Special-cases:
    // `max_weight == 1` → plain BFS; `max_weight == 0` → empty graph.
    //
    // `dists` — caller-owned buffer длиной graph.get_nodes_size(). build_row
    // сам инициализирует его kInvalidDist. Записывает uint16_t; ASSERT'ит
    // overflow (`new_dist < kInvalidDist`) при relax — на наших картах с
    // GG=DISABLE max_dist ≤ map_diameter << 65535.
    static void build_row(uint32_t source_pos,
                          const Graph &graph,
                          uint32_t max_weight,
                          uint16_t *dists);

    Kind kind_ = Kind::Precomputed;
    const Graph *graph_ = nullptr;
    uint32_t max_weight_ = 0;
    uint32_t stride_ = 0;            // = graph_->get_nodes_size(); ширина одной row.
    uint32_t matrix_size_ = 0;       // = get_map().get_size(); ёмкость pos-индекса.
    uint32_t free_cells_count_ = 0;  // = F; число валидных (свободных) клеток.
    // Общий компактный индекс для всех matrix-режимов (Precomputed/Lazy/ALT).
    // pos_to_row_[pos] = row ∈ [1, F] для валидных (свободных) клеток,
    // 0 для стен/невалидных. Нулевая строка в matrix_flat_ / matrix_ /
    // landmark_target_min_dist_ — sentinel «нет данных»; get() с row==0
    // ловит ASSERT в Debug. Manhattan не использует — у него матрицы нет.
    // Размер таблицы matrix_size_ × 4B пренебрежим (orz: 3.7 MiB, iron: 13 MiB).
    std::vector<uint32_t> pos_to_row_;
    // Precomputed-only: плоский [(F+1) × stride_] uint16_t. Одна аллокация
    // вместо F, одна индексация в hot-path get() vs две у vector<vector>>.
    // Тип u16 (was u32) уменьшает память вдвое; компактирование по F (was
    // matrix_size_) устраняет ×(matrix_size_/F) overhead на разреженных
    // картах. Для orz900d (F=96K, matrix_size_=978K, stride_=386K):
    // 978K × 386K × 2B = 704 GiB → (96K+1) × 386K × 2B ≈ 74 GiB.
    std::vector<uint16_t> matrix_flat_;
    // Lazy-only: matrix_[row] либо пустой (row не построен), либо vector
    // длины stride_. Размер matrix_ = F+1 (компактен, без расхода на стены).
    // Освобождение per-row через std::vector<>().swap(matrix_[row]).
    std::vector<std::vector<uint16_t>> matrix_;
    // Lazy-only: ids of the currently-built target rows (for O(|active|)
    // diffing in sync_targets). Stays empty for Precomputed.
    std::vector<uint32_t> built_targets_;
    // Lazy-only scratch buffer reused across sync_targets() calls to avoid
    // reallocating the diff hashtable every tick.
    std::unordered_set<uint32_t> desired_scratch_;

    // ALT-only: K landmark cells (1-based map positions). Выбираются жадным
    // farthest-point sampling в `pick_landmarks()` при init.
    std::vector<uint32_t> landmarks_;
    // ALT-only: для каждого landmark — row uint16_t размером stride_ (= 4F+1).
    // landmark_dists_[li][source_node] = dist от source_node до landmark-cell
    // (min по 4 ориентациям landmark'а). Считается через build_row.
    std::vector<std::vector<uint16_t>> landmark_dists_;
    // ALT-only: компактная row-versioned — landmark_target_min_dist_[li][row] =
    // min по 4 ориентациям dist(node(cell, dir) → landmark), где
    // row = pos_to_row_[cell] ∈ [1, F]. Длина строки F+1 (вместо matrix_size_),
    // на iron 88 MiB вместо 137 MiB. Используется в get(), где target — клетка.
    std::vector<std::vector<uint16_t>> landmark_target_min_dist_;

    // BlockPDB-only: сетка blocks по карте, размер block_size_ × block_size_.
    uint32_t block_size_ = kBlockSize;  // = configured_block_size(), задаётся в init()
    uint32_t num_block_rows_ = 0;
    uint32_t num_block_cols_ = 0;
    uint32_t num_blocks_ = 0;
    // BlockPDB-only: если true, block_dist_ построен по rotation-aware графу
    // (ходы+повороты), и get() докидывает L-поворот (смену оси). = config
    // blockpdb_rotation_aware, читается в конструкторе BlockPDB.
    bool block_rotation_aware_ = false;
    // ClusterPDB-only: если true, разбиение не геометрическое (block_size×block_size),
    // а кластерное (BFS-выращенные регионы). num_blocks_ = число кластеров,
    // cell_cluster_[pos] = id кластера клетки. get() берёт b_src/b_tgt из
    // cell_cluster_ вместо row/col. = config cluster_pdb.
    bool cluster_mode_ = false;
    // ClusterPDB-only: cell_cluster_[1-based pos] = id кластера (или undefined для
    // стен). Размер matrix_size_ (на iron 3.4M × 4B = 14 MiB). Пусто в block-режиме.
    std::vector<uint32_t> cell_cluster_;
    // block_dist[A][B] = min walls-only BFS dist между любой парой cells
    // (a ∈ A, b ∈ B) — wall-aware admissible нижняя граница ХОДОВ. Дистанция
    // СИММЕТРИЧНА (walls-only undirected) → храним только ВЕРХНИЙ ТРЕУГОЛЬНИК
    // (с диагональю) → вдвое меньше памяти, что позволяет меньший block_size
    // (bs4=46ГБ вместо 92ГБ). Индекс — block_dist_index(A,B). u16; kInvalidDist =
    // cross-component. rotation-aware режим build НЕ меняет (повороты в get()).
    std::vector<uint16_t> block_dist_;

    // Индекс в треугольном block_dist_ для неупорядоченной пары блоков {a,b}.
    // Верхний треугольник row-major: для lo≤hi idx = lo*N − lo*(lo+1)/2 + hi.
    // size_t-арифметика — на bs4 N=215100, произведения ~4.6e10 (за uint32).
    [[nodiscard]] std::size_t block_dist_index(uint32_t a, uint32_t b) const {
        const uint32_t lo = (a < b) ? a : b;
        const uint32_t hi = (a < b) ? b : a;
        return static_cast<std::size_t>(lo) * num_blocks_
               - static_cast<std::size_t>(lo) * (lo + 1u) / 2u
               + hi;
    }

    // ALT-only: жадный farthest-point sampling K landmark'ов из всех valid cells.
    // Возвращает 1-based cell ids. Использует BFS-расширения как для build_row.
    // hint_cell != 0: первый landmark = hint_cell. Иначе — первая raster-valid.
    [[nodiscard]] static std::vector<uint32_t> pick_landmarks(
            const Graph &graph,
            uint32_t map_size,
            uint32_t cols,
            uint32_t k,
            uint32_t max_weight,
            uint32_t hint_cell);

    // BlockPDB diagnostic: random N pairs, считает точный walls-only BFS dist
    // (правда), сравнивает с get() оценкой; печатает статистику качества и
    // timing. Вызывается один раз в конце construction.
    void run_block_pdb_diagnostics(
            const std::vector<std::vector<uint32_t>> &block_cells);

    // BlockPDB diagnostic для iron (где Precomputed недоступен): на N случайных
    // пар (со случайной ориентацией источника) считает direction-aware exact
    // (BFS по графу узлов, forward+поворот=1 — настоящий HM, который видит
    // планировщик), grid-BFS (walls-only ходы) и get() оценку. Печатает
    // покомпонентный разрыв (rotation = diraware−grid, total = diraware−get).
    // Работает на любой BlockPDB-карте (iron) без Precomputed. Вызывается в
    // конце construction рядом с run_block_pdb_diagnostics.
    void run_blockpdb_diraware_diagnostics(
            const std::vector<std::vector<uint32_t>> &block_cells);

public:
    // BlockPDB validation (задача 1, env LORR_HM_BLOCKPDB_VALIDATE=1): сравнить
    // оценку *этого* BlockPDB-инстанса с ТОЧНЫМ direction-aware HM (`exact`,
    // Kind::Precomputed) на random-карте, где Precomputed помещается. Два теста:
    //   A) внутри одного блока — все упорядоченные пары клеток;
    //   B) между двумя случайными блоками — все кросс-пары.
    // На каждую пару три эталона: exact_cell (min по 4 ориентациям источника —
    // настоящий cost-to-go, который видит планировщик), grid_bfs (walls-only
    // 4-связный — семантика самого BlockPDB), pdb (get()). Покомпонентный разрыв:
    //   rotation_gap = exact − grid (повороты + ориентация),
    //   aggregation_gap = grid − pdb (коллапс блоков, min-over-pairs),
    //   total_gap = exact − pdb (полный разрыв, который видит EPIBTX).
    // const: ничего не мутирует, только читает обе матрицы. this = BlockPDB.
    void validate_blockpdb_against_exact(const HeuristicMatrix &exact) const;
};

// Initialise the global heuristic matrix and pick Precomputed vs Lazy
// automatically based on the estimated precomputed memory footprint vs the
// threshold straple::get_config().heuristic_matrix.threshold_gib (see solution/src/utils/config.hpp;
// default 2 GiB).
//
// landmark_hint: 1-based map cell, передаётся в HeuristicMatrix (только
// ALT использует). 0 — ignore (старое поведение). На multi-component
// картах (iron) — позиция первого агента, чтобы landmark'и попали в ту
// же phys-component, где живут агенты и tasks.
void init_hm(const Graph &graph, uint32_t landmark_hint = 0);

// Returns the global heuristic matrix. Requires init_hm() to have been called.
HeuristicMatrix &get_hm();

// Sanity check: все агенты и все task locations должны лежать в одной
// физической компоненте (walls-only 4-связная BFS от первого агента).
// На многокомпонентных картах (iron: 47 связных компонент) сценарий должен
// быть корректным — иначе планировщик в принципе не сможет довести агента
// в одной компоненте до задачи в другой. Loud-fail при нарушении (ASSERT
// 200 для агента в чужой компоненте, 201 для task location).
//
// Маска наибольшей компоненты считается один раз (зависит только от стен).
// verify_agents_connected — все агенты лежат в ней; вызывать один раз на
// первом plan-call (в preprocess env->curr_states ещё пуст). На связных
// физически картах (warehouse/room/maze/random/simple/city/orz) проходит.
void verify_agents_connected(const SharedEnvironment &env);

// verify_new_tasks_connected — ни одна локация только что появившейся задачи
// (env->new_tasks текущего тика) не лежит вне наибольшей компоненты; вызывать
// на КАЖДОМ plan-call, т.к. задачи раскрываются по ходу (numTasksReveal).
void verify_new_tasks_connected(const SharedEnvironment &env);

} // namespace straple
