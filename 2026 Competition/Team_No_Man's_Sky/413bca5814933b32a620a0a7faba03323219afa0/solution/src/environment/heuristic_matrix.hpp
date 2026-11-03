#pragma once

#include <environment/graph.hpp>
#include <environment/map.hpp>
#include <utils/assert.hpp>
#include <utils/time.hpp>
#include <utils/tools.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <limits>
#include <memory>
#include <mutex>
#include <thread>
#include <unordered_map>
#include <unordered_set>
#include <utility>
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
// AgentBall concurrency: пометка потока планировщика-BG. Kind::AgentBall хранит
// per-target atomic-строки (BallRow), которые recompute exchange'ит/освобождает. Гонки
// нет, только если строки читает ЕДИНСТВЕННЫЙ поток — planner-worker (он idle во время
// recompute в AsyncStepPlanner::launch). Но scheduler-BG-поток тоже дёргает get()
// КОНКУРЕНТНО → latent heap-corruption (SEGV на iron, как TargetAStar §0b). Решение:
// scheduler-BG помечает свой поток (set_hm_scheduler_thread) → get() отдаёт дешёвый
// Manhattan/BlockPDB, НЕ трогая agent_ball_rows_. Флаг + accessors живут в utils/tools.hpp,
// чтобы launch_threads пробрасывал их в свои воркеры (вложенная параллельность scheduler'а,
// напр. rebuild_dp, иначе стартовала бы со свежим thread_local=false и читала строки без
// guard'а — именно это роняло iron даже с guard'ом на одном dispatch-потоке).

// See init_hm() below for the auto-selection policy based on map size.
class HeuristicMatrix {
public:
    enum class Kind : uint8_t {
        Precomputed,
        Lazy,
        Manhattan,
        ALT,
        BlockPDB,
        // TargetAStar — направленный ТОЧНЫЙ heuristic только для ОКРЕСТНОСТЕЙ
        // агентов. Для каждой активной цели (goal агента) backward-A* из цели
        // К агенту по направленному графу (уважает GG one-way, как build_row),
        // хранит ТОЛЬКО пройденные узлы в unordered_map (не полную строку — на
        // iron 10k агентов × 2.2M клеток не влезает). get(): узел в карте → точная
        // dist; промах (клетка вне окрестности агента, напр. кандидат шедулера)
        // → Manhattan × max_weight. Так planner у прохода видит точную объездную
        // дистанцию (не залипает у one-way), а scheduler — дешёвый Manhattan.
        // Строится через sync_targets_astar (bridge собирает пары agent_pos→target).
        TargetAStar,
        // AgentBall — эволюция TargetAStar, чинящая его дизайн-тупик (см.
        // readme/heuristics/results.md §0b: узкий A*-коридор не покрывал op-end
        // планировщика → смесь точное/Manhattan → неконсистентный градиент → −96%).
        // Отличия: (1) backward-DIJKSTRA от цели (h = max(0, Manhattan−R) вместо
        // Manhattan) покрывает полный ШАР радиуса R вокруг агента — все op-end
        // глубины depth попадают в точную зону, градиент консистентен; (2) пересчёт
        // в препроцессинге планировщика (main-поток, async-worker idle), не в bridge;
        // (3) строка цели ПЕРЕсобирается, когда агент вышел за покрытый шар (движущийся
        // агент), старая карта уходит в never-free retired. Хранилище — flat
        // open-addressing hash (BallRow, см. ниже): scheduler бьёт get() миллионы раз
        // почти всегда мимо шара → нужен дешёвый промах. Промах → Manhattan × max_weight.
        // Env LORR_HM_AGENT_BALL.
        AgentBall,
        // GoalRows — точный НАПРАВЛЕННЫЙ per-goal HM (iron, задача 40). На каждую
        // активную цель агентов — ПОЛНАЯ per-CELL строка (F+1 × u16 ≈ 4.4 МБ на
        // iron): backward-BFS от цели по FW-рёбрам Graph, которые уже уважают GG
        // one-way (BLOCKED_WEIGHT дропает ребро). Ориентация отброшена — planer на
        // iron хочет чистые move-дистанции (повороты в HM вредят, iron_hm.md).
        // Дизайн против трёх стен прошлых попыток (results.md §0/§0a/§0b):
        //  * строка ключуется ЦЕЛЬЮ (статична), не агентом → строится ОДИН раз,
        //    без пересборки каждый boundary (budget-стена AgentBall);
        //  * строка покрывает всю карту → нет mixing точное/rough внутри цели
        //    (консистентность-стена TargetAStar);
        //  * scheduler-поток строки не трогает (hm_scheduler_thread → Manhattan,
        //    директива: scheduler'у хватает грубой метрики), мутации только в
        //    sync_goal_rows из planner-контекста (async-worker idle) с retire-
        //    отсрочкой free → нет гонок (SEGV-стена AgentBall).
        // Активных целей ≤ числа агентов (iron 10k) → ≤ 44 ГБ строк; cap
        // goal_rows_max. Строки нет (ramp-up / поздний waypoint) → Manhattan.
        // Half-решётка (goal_rows_half, iron eval-RAM 64 ГБ): строка держит
        // дистанции только клеток с чётным (r+c) — 4-связная сетка двудольна,
        // у нечётной клетки все FW-соседи чётные, поэтому её дистанция
        // восстанавливается ТОЧНО по Беллману min(cost(u→v) + dist(v)) за ≤4
        // загрузки. Память строк ×2 меньше (iron 44 → 22 ГБ) без потери
        // точности; цена — до 4 загрузок вместо 1 на нечётных клетках.
        // Env LORR_HM_GOAL_ROWS (+_MAX, _BUILD_MS, _FORCE, _HALF).
        GoalRows,
    };

    // AgentBall-only: open-addressing hash node→dist покрытых шаром узлов. Заменяет
    // unordered_map (node-chase, дорогой промах — scheduler делал ×11.5 solve на rand-A):
    // node=0 sentinel (граф-узлы 1-based) → промах = линейное пробирование до пустого
    // слота, 1-2 кэш-линии. Build-once read-only: заполняется в recompute_agent_balls,
    // дальше только читается (lock-free atomic-load указателя, never-free).
    // Persistent ТОЧНОЕ поле dist(node→цель), растущее APPEND-ONLY. Цель статична →
    // dist не меняется → клетку считаем ОДИН раз и кэшируем; recompute только ДОЛИВАЕТ
    // новые клетки (движущийся агент), НИКОГДА не пересобирает/не освобождает в рантайме
    // → нет reclaim → нет SEGV (rebuild-версия и TargetAStar роняли std::list в
    // Simulator::move именно из-за UAF/rehash-move конкурентного читателя, results.md §0b).
    // Fixed-capacity open-addressing БЕЗ rehash + write-once atomic-слоты → get() безопасен
    // by construction. Слот u64 = (node<<16)|dist, 0=пусто (node≥1 → packed>0). Промах
    // (клетка ещё не посчитана / вне достижимости) → rough fallback в get().
    struct BallRow {
        std::vector<std::atomic<uint64_t>> slots;
        uint32_t mask = 0;
        std::atomic<uint32_t> filled{0};

        explicit BallRow(uint32_t capacity_pow2)
                : slots(capacity_pow2), mask(capacity_pow2 - 1u) {
            for (auto &slot : slots) {
                slot.store(0, std::memory_order_relaxed);
            }
        }

        // Долить клетку (idempotent: повтор того же node — no-op, dist статична). false =
        // таблица полна. CAS — безопасно при параллельном доливе разными потоками.
        bool insert(uint32_t node, uint16_t dist) {
            const uint64_t packed =
                    (static_cast<uint64_t>(node) << 16) | static_cast<uint64_t>(dist);
            uint32_t slot = mix(node) & mask;
            for (uint32_t probe = 0; probe <= mask; probe++) {
                uint64_t cur = slots[slot].load(std::memory_order_acquire);
                if (cur == 0) {
                    uint64_t expected = 0;
                    if (slots[slot].compare_exchange_strong(expected, packed,
                            std::memory_order_release, std::memory_order_acquire)) {
                        filled.fetch_add(1, std::memory_order_relaxed);
                        return true;
                    }
                    cur = expected;
                }
                if ((cur >> 16) == static_cast<uint64_t>(node)) {
                    return true;
                }
                slot = (slot + 1u) & mask;
            }
            return false;
        }

        // true + dist_out если node в поле; false (промах) иначе. Пробирование bounded
        // (append-only может заполнить таблицу плотнее 0.5 → цикл по всей ёмкости, но
        // терминирует). Атомарный load → read-safe во время конкурентного insert.
        [[nodiscard]] bool find(uint32_t node, uint16_t &dist_out) const {
            uint32_t slot = mix(node) & mask;
            for (uint32_t probe = 0; probe <= mask; probe++) {
                const uint64_t cur = slots[slot].load(std::memory_order_acquire);
                if (cur == 0) {
                    return false;
                }
                if ((cur >> 16) == static_cast<uint64_t>(node)) {
                    dist_out = static_cast<uint16_t>(cur & 0xFFFFu);
                    return true;
                }
                slot = (slot + 1u) & mask;
            }
            return false;
        }

        [[nodiscard]] static uint32_t mix(uint32_t x) {
            x ^= x >> 16;
            x *= 0x7feb352dU;
            x ^= x >> 15;
            x *= 0x846ca68bU;
            x ^= x >> 16;
            return x;
        }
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

    // Освобождает owning-указатели astar_rows_ + ещё не реклэйменные retired
    // (Kind::TargetAStar). Для прочих Kind — no-op (векторы пусты).
    ~HeuristicMatrix();

    HeuristicMatrix(const HeuristicMatrix &) = delete;
    HeuristicMatrix &operator=(const HeuristicMatrix &) = delete;

    [[nodiscard]] Kind kind() const {
        return kind_;
    }

    // BlockPDB/ClusterPDB оценка (walls-only admissible нижняя граница ХОДОВ между
    // блоками/кластерами). Вынесена из get(), чтобы её переиспользовал AgentBall-fallback
    // (agent_ball_block_fallback_): вне покрытого шара — wall-aware block_dist вместо
    // wall-blind Manhattan. Требует построенного block_dist_ (cluster_mode_/cell_cluster_/
    // num_blocks_/block_size_/num_block_cols_) — строится в конструкторе (общий build для
    // BlockPDB и AgentBall+PDB).
    [[nodiscard]] uint32_t block_pdb_estimate(uint32_t source_node, uint32_t target_pos) const {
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
            const uint16_t bd = block_dist_lookup(b_src, b_tgt);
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
            const uint16_t bd = block_dist_lookup(b_src, b_tgt);
            if (bd != kInvalidDist && static_cast<uint32_t>(bd) > moves) {
                moves = static_cast<uint32_t>(bd);
            }
        }
        return moves + l_turn;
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
        if (kind_ == Kind::GoalRows) {
            ASSERT(graph_ != nullptr, 230, "goal_rows: graph not set");
            ASSERT(source_node && source_node < stride_, 231, "goal_rows: invalid source");
            ASSERT(target_pos && target_pos < matrix_size_, 232, "goal_rows: invalid target");
            const uint32_t source_pos = graph_->get_pos(source_node).get_pos();
            // scheduler-поток работает на дешёвом Manhattan: точность у прохода ему
            // не нужна (директива задачи 40), а главное — он не читает goal_rows_
            // конкурентно с их пересборкой (класс гонки, ронявший AgentBall на iron).
            if (!hm_scheduler_thread()) {
                const uint32_t row = pos_to_row_[target_pos];
                if (row != 0 && row < goal_rows_.size()) {
                    const uint16_t *dists = goal_rows_[row].load(std::memory_order_acquire);
                    if (dists != nullptr) {
                        // kInvalidDist = направленно недостижимо (one-way отрезал) —
                        // отдаём как есть, планер трактует как «туда нельзя».
                        // directed: строка per-node (build_row) → индекс source_node;
                        // per-cell (default iron): move-строка → pos_to_row_[source];
                        // half-решётка: чётные (r+c) клетки — прямой lookup, нечётные —
                        // точный Беллман-min по FW-соседям (все чётные, хранятся).
                        if (goal_rows_directed_) {
                            return static_cast<uint32_t>(dists[source_node]);
                        }
                        if (!goal_rows_half_) {
                            return static_cast<uint32_t>(dists[pos_to_row_[source_pos]]);
                        }
                        const uint32_t half_row = pos_to_half_row_[source_pos];
                        if (half_row != 0) {
                            return static_cast<uint32_t>(dists[half_row]);
                        }
                        if (source_pos == target_pos) {
                            return 0;
                        }
                        return goal_rows_half_neighbor_min(dists, source_pos);
                    }
                }
            }
            const uint32_t cols = get_map().get_cols();
            const int32_t r1 = static_cast<int32_t>((source_pos - 1) / cols);
            const int32_t c1 = static_cast<int32_t>((source_pos - 1) % cols);
            const int32_t r2 = static_cast<int32_t>((target_pos - 1) / cols);
            const int32_t c2 = static_cast<int32_t>((target_pos - 1) % cols);
            return static_cast<uint32_t>(
                    (r1 < r2 ? r2 - r1 : r1 - r2) + (c1 < c2 ? c2 - c1 : c1 - c2));
        }
        if (kind_ == Kind::BlockPDB) {
            return block_pdb_estimate(source_node, target_pos);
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
            if (!precomputed_half_) {
                return static_cast<uint32_t>(
                        matrix_flat_[static_cast<size_t>(row) * stride_ + source_node]);
            }
            // Half-nodes (GAME): строка хранит только узлы чётных (r+c) клеток;
            // нечётный узел восстанавливается ТОЧНО (повороты в 4-цикле клетки +
            // FORWARD к чётному соседу — статика предвычислена в step-таблицах).
            const uint16_t *row_dists = &matrix_flat_[
                    static_cast<size_t>(row) * precomputed_half_stride_];
            const uint32_t half_index = node_to_half_row_[source_node];
            if (half_index != 0) {
                return static_cast<uint32_t>(row_dists[half_index]);
            }
            if (graph_->get_pos(source_node).get_pos() == target_pos) {
                return 0;
            }
            return precomputed_half_reconstruct(row_dists, source_node);
        }
        if (kind_ == Kind::TargetAStar || kind_ == Kind::AgentBall) {
            // Точная dist из backward-Dijkstra/A* строки цели, если узел попал в
            // покрытую окрестность агента (уважает GG one-way); иначе —
            // Manhattan × max_weight (scheduler / клетка вне зоны). Строка публикуется
            // ОДНОКРАТНО/атомарно и не освобождается в рантайме (never-free) → read =
            // простой atomic-load, UAF невозможен by construction. Хранилища разные:
            // TargetAStar — unordered_map (A*-коридор), AgentBall — flat BallRow
            // (Dijkstra-шар; дешёвый промах для scheduler'а).
            ASSERT(target_pos && target_pos < matrix_size_, 179, "astar: invalid target");
            ASSERT(source_node && source_node < stride_, 180, "astar: invalid source");
            const uint32_t row = pos_to_row_[target_pos];
            if (kind_ == Kind::AgentBall) {
                // scheduler-BG-поток НЕ читает agent_ball_rows_ (иначе гонка с recompute
                // → SEGV) — сразу Manhattan-fallback ниже. Строки читает только
                // planner-worker (idle во время recompute).
                if (!hm_scheduler_thread() && row != 0 && row < agent_ball_rows_.size()) {
                    const BallRow *covered = agent_ball_rows_[row].load(std::memory_order_acquire);
                    uint16_t dist = 0;
                    if (covered != nullptr && covered->find(source_node, dist)) {
                        return static_cast<uint32_t>(dist);
                    }
                }
            } else {
                if (row != 0 && row < astar_rows_.size()) {
                    const AstarRow *covered = astar_rows_[row].load(std::memory_order_acquire);
                    if (covered != nullptr) {
                        const auto it = covered->find(source_node);
                        if (it != covered->end()) {
                            return static_cast<uint32_t>(it->second);
                        }
                    }
                }
            }
            // AgentBall+PDB (agent_ball_block_fallback_): вне покрытого шара (или из
            // scheduler-BG, где guard пропустил чтение шара) — wall-aware BlockPDB-пришивка
            // вместо wall-blind Manhattan. block_dist_ построен в конструкторе. Флаг true
            // только у AgentBall → TargetAStar сохраняет Manhattan-fallback ниже.
            if (agent_ball_block_fallback_) {
                return block_pdb_estimate(source_node, target_pos);
            }
            ASSERT(graph_ != nullptr, 181, "astar fallback: graph not set");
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

    // Kind::TargetAStar: пересобрать A*-строки под текущие пары (agent_pos, target).
    // Для каждой уникальной цели — backward-A* из цели К её агентам (bounded:
    // стоп, когда все агенты цели сняты с очереди + margin на соседей), пройденные
    // узлы кладутся в astar_rows_[row]. Параллельно (launch_threads), deadline как
    // у sync_targets. Для прочих Kind — no-op. agent_pos/target — 1-based map cells.
    void sync_targets_astar(const std::vector<std::pair<uint32_t, uint32_t>> &agent_target_pairs,
                            TimePoint deadline = TimePoint::max());

    // Kind::AgentBall: пересчитать backward-Dijkstra шары под текущие пары
    // (agent_cell, target). Для каждой уникальной цели — Dijkstra из цели,
    // покрывающий шар радиуса agent_ball_radius_ (ходов) вокруг КАЖДОГО её агента
    // (h = max(0, Manhattan−R), стоп f > g_max_agent + R). Строка (пере)собирается
    // только если хотя бы один агент цели вышел за уже покрытую зону; старая карта
    // уходит в never-free retired (конкурентный get() из scheduler-BG держит валидный
    // указатель). Параллельно (launch_threads по целям), deadline как у sync_targets.
    // Вызывается из препроцессинга планировщика (async-worker idle). Для прочих Kind —
    // no-op. agent_cell/target — 1-based map cells. Kicks ASSERT в debug, если после
    // построения агент не покрыт (в release — тихий Manhattan-fallback, без падения).
    void recompute_agent_balls(const std::vector<std::pair<uint32_t, uint32_t>> &agent_target_pairs,
                               TimePoint deadline = TimePoint::max());

    // Kind::GoalRows: привести набор строк к текущим целям агентов. Из pairs
    // используются только target'ы (дедуп внутри). Строки неактивных целей
    // вытесняются (free ОТЛОЖЕН до следующего sync — retire-страховка от
    // отставших читателей), недостающие строятся параллельно (launch_threads,
    // work-stealing) до min(deadline, старт + goal_rows_build_ms). Не успевшие
    // цели остаются без строки (get() → Manhattan, консистентно per-target) и
    // достраиваются следующим sync. Вызывать ТОЛЬКО из planner-контекста
    // (bridge при idle worker, не-STEP режимы) — строки читает planner,
    // а scheduler-поток выведен в Manhattan guard'ом. Для прочих Kind — no-op.
    //
    // ⚠ В STEP этот метод НЕ ЗВАТЬ с boundary-пути: builds (18 мс/строка, до
    // сотен строк) на main-потоке выталкивают Simulator::move за move_time_limit
    // (~100 мс/тик) → dead-тики → на последнем тике переполнение
    // chunked_planner_movements (assert в Release вырезан) → SIGSEGV. Ровно так
    // упали 3 прогона юзер-GG (t≈994x) и, ретроспективно, AgentBall §0a. В STEP —
    // пара prepare (launch) + build_pending (worker), см. ниже.
    void sync_goal_rows(const std::vector<std::pair<uint32_t, uint32_t>> &agent_target_pairs,
                        TimePoint deadline = TimePoint::max());

    // Kind::GoalRows, STEP-путь, шаг 1 (AsyncStepPlanner::launch, main, worker
    // idle): канарейка-скан, отложенный free retired-строк, evict неактивных
    // целей, пересчёт goal_rows_pending_build_ (дифф desired − built, cap).
    // БЕЗ builds — укладывается в единицы мс, dead-тиков не рождает.
    void sync_goal_rows_prepare(
            const std::vector<std::pair<uint32_t, uint32_t>> &agent_target_pairs);

    // Kind::GoalRows, STEP-путь, шаг 2 (worker, начало solve-окна): построить
    // строки из goal_rows_pending_build_ до deadline (work-stealing,
    // launch_threads). Публикация — atomic release-store: конкурентные
    // get()-читатели (main между тиками) видят либо nullptr (Manhattan), либо
    // ПОЛНУЮ строку. pending/built трогает только worker, пока main ждёт
    // следующего boundary (launch перед мутациями ждёт worker idle) →
    // эксклюзивный handoff без локов. Не успевшее — в следующий prepare.
    void build_pending_goal_rows(TimePoint deadline);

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

    // Kind::TargetAStar: backward-A* из цели target_pos К агентам agent_nodes
    // (graph-nodes). Приоритет = g + h, h = min по агентам Manhattan(node.cell,
    // agent.cell). Manhattan admissible/consistent: рёбра весят ≥1 (default GG=1),
    // FORWARD меняет Manhattan на ±1 ≤ w, ROTATE/CR не двигают клетку (Δh=0 ≤ w).
    // Стоп: все agent_nodes сняты + margin единиц дистанции (окрестность агента
    // для PIBT-кандидатов), либо потолок LORR_HM_ASTAR_MAX_POPS (anti-blowup на
    // недостижимых в направленном графе агентах). Каждый снятый узел → out[node] =
    // точная dist. Уважает GG one-way (та же предшественник-релаксация, что build_row).
    static void build_row_astar(uint32_t target_pos,
                                const Graph &graph,
                                uint32_t max_weight,
                                const std::vector<uint32_t> &agent_nodes,
                                std::unordered_map<uint32_t, uint16_t> &out);

    // Kind::AgentBall: backward-Dijkstra из цели target_pos, покрывающий ШАР радиуса
    // `radius` (ходов) вокруг каждого агента из agent_nodes. Эвристика h(node) =
    // max(0, min_agent Manhattan(node.cell, agent.cell) − radius): вне шара — A*-коридор
    // к границе шара (эффективно), ВНУТРИ шара (Manhattan ≤ radius) h=0 → полный
    // Dijkstra-фронт (покрывает ВСЕ узлы шара, в т.ч. op-end планировщика — этого не
    // делал узкий A*-коридор TargetAStar). admissible/consistent (рёбра ≥1). Стоп:
    // все агенты сняты + f > g_max_agent + radius, либо потолок LORR_HM_ASTAR_MAX_POPS.
    // Каждый снятый узел → out[node] = точная dist. Уважает GG one-way (как build_row).
    static void build_row_ball(uint32_t target_pos,
                               const Graph &graph,
                               uint32_t max_weight,
                               uint32_t radius,
                               const std::vector<uint32_t> &agent_nodes,
                               std::vector<std::pair<uint32_t, uint16_t>> &out);

#ifdef LORR_ENABLE_ASSERT
    // Half-решётка, debug-страховка: на сэмпле нечётных свободных клеток
    // сверить Беллман-восстановление из половинной строки с полным build-полем.
    // Ловит рассинхрон индексации/маски/цен рёбер между build и lookup.
    // Насыщенные хвосты weighted-build (≥ kInvalidDist−1) считаются совпавшими.
    void verify_goal_row_half(const uint16_t *row,
                              const std::vector<uint16_t> &full_dists,
                              uint32_t target_pos) const;
#endif

    // Kind::GoalRows: заполнить dists (длина F+1, индекс pos_to_row_) числом ХОДОВ
    // до target_pos backward-BFS по направленному cell-графу (goal_rows_pred_mask_).
    // Unit-cost (семантика move-дистанций ClusterPDB), one-way уважается по
    // построению маски. queue_scratch переиспользуется потоком между строками
    // (ring-буфер ёмкости F — без 8.8 МБ malloc на каждую строку).
    void build_goal_row(uint32_t target_pos,
                        uint16_t *dists,
                        std::vector<uint32_t> &queue_scratch) const;

    // GoalRows-DHM: взвешенный вариант build_goal_row — backward Dial-Дейкстра
    // по тому же направленному cell-графу, cost(FW в клетку c) = 1 + penalty[c]
    // (penalty ∈ [0, max_penalty]). Результат сатурируется в uint16
    // (недостижимо = kInvalidDist; переполнение = kInvalidDist−1, чтобы «очень
    // далеко» не превращалось в «нельзя»). dist_scratch (uint32, длина F+1) и
    // bucket_scratch (Dial-кольцо max_penalty+2 вёдер) переиспользуются потоком.
    void build_goal_row_weighted(uint32_t target_pos,
                                 uint16_t *dists,
                                 const std::vector<uint16_t> &penalty_by_cell,
                                 uint32_t max_penalty,
                                 std::vector<uint32_t> &dist_scratch,
                                 std::vector<std::vector<uint32_t>> &bucket_scratch) const;

    // GoalRows-GG: backward Dial-Дейкстра по направленному cell-графу, где cost
    // входа в клетку по dir = вес FW-ребра (сосед v = pos − delta(dir) лицом dir →
    // pos) из GG, предпосчитанный в goal_rows_edge_cost_ (индекс pos·4+dir).
    // Отличие от build_goal_row_weighted: cost зависит от dir (направленная
    // разметка), а не от клетки-въезда. Сатурация uint16 как у weighted-варианта.
    void build_goal_row_gg_weighted(uint32_t target_pos,
                                    uint16_t *dists,
                                    std::vector<uint32_t> &dist_scratch,
                                    std::vector<std::vector<uint32_t>> &bucket_scratch) const;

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

    // Kind::TargetAStar: строка = карта ТОЛЬКО пройденных backward-A* узлов →
    // точная dist. Промах (клетка вне A*-окрестности агента, напр. кандидат
    // шедулера) → Manhattan. Хранит подмножество узлов, а не полную строку —
    // влезает при 10k агентов на iron.
    //
    // NEVER-FREE-модель (пуленепробиваемо против UAF): фоновый EPIBTX solve И
    // фоновый scheduler-worker читают astar_rows_[row] через get() КОНКУРЕНТНО с
    // sync_targets_astar (async persistent round перекрывает sync/solve; scheduler-BG
    // зовёт get() со своим бюджетом). Lock-free reclamation (2-поколенная / reader-
    // count RCU) для такого перекрытия оказалась хрупкой — гонки-UAF всплывали
    // латентной порчей кучи (краш std::list в Simulator::move; ASAN гонки НЕ ловит).
    // Поэтому: строка публикуется ОДНОКРАТНО (build-once) и в рантайме НЕ
    // освобождается/не пересобирается — только в деструкторе. Опубликованный
    // указатель вечно валиден → get() = простой atomic-load, UAF невозможен by
    // construction. Публикация: строим heap-карту ЛОКАЛЬНО (нет читателей →
    // emplace/rehash безопасны), затем atomic-exchange указателя (nullptr→карта).
    // Память ограничена числом РАЗЛИЧНЫХ целевых клеток за прогон (≤ F строк,
    // каждая — bounded A*-коридор) → на iron тысячи мелких карт, приемлемо для
    // experimental-бэкенда.
    using AstarRow = std::unordered_map<uint32_t, uint16_t>;
    std::vector<std::atomic<AstarRow*>> astar_rows_;   // owning; nullptr = строки ещё нет
    // sync_targets_astar зовётся из НЕСКОЛЬКИХ потоков (async persistent round +
    // main + scheduler-BG); сериализуем постройку/публикацию новых строк.
    // get()-читатели lock-free (never-free → atomic-load без блокировок/счётчиков).
    std::mutex astar_sync_mutex_;

    // AgentBall-only: радиус (ходов) точной окрестности вокруг агента — из
    // config.heuristic_matrix.agent_ball_radius, читается в конструкторе.
    uint32_t agent_ball_radius_ = 0;
    // AgentBall-only: fallback вне шара = BlockPDB-пришивка (block_pdb_estimate) вместо
    // Manhattan × max_weight. Конструктор доп. строит block_dist_ (общий BlockPDB-build).
    // Из config.heuristic_matrix.agent_ball_block_fallback (env LORR_HM_AGENT_BALL_PDB).
    bool agent_ball_block_fallback_ = false;
    // AgentBall persistent: per-target owning atomic-указатель на РАСТУЩЕЕ поле BallRow.
    // nullptr = поля ещё нет (лениво аллоцируется в первом recompute цели). Never-free в
    // рантайме (освобождается только в деструкторе): append-only поле НЕ пересобирается,
    // поэтому reclaim-кольцо не нужно (именно оно роняло rebuild-версию). Память = Σ по
    // РАЗЛИЧНЫМ целям за прогон × ёмкость поля (НЕ × перестройки) — приемлемо.
    std::vector<std::atomic<BallRow *>> agent_ball_rows_;
    // Ёмкость (степень двойки) поля одной цели — из env LORR_HM_AGENT_BALL_FIELD_CAP
    // (default 1<<16). Растущее поле не рехешится → ёмкость фиксируется при аллокации;
    // переполнение (клеток больше ёмкости) → insert клетки фейлит → её get() = rough.
    uint32_t agent_ball_field_capacity_ = 0;

    // GoalRows-only: goal_rows_[pos_to_row_[target]] — owning указатель на массив
    // (F+1) × uint16 (индекс = pos_to_row_[source_cell], kInvalidDist = направленно
    // недостижимо) либо nullptr (строки нет). Публикация — release-store ПОСЛЕ
    // полного построения, чтение — acquire-load в get(). Вытесненные строки живут
    // в goal_rows_retired_ ровно один sync-цикл и освобождаются в начале
    // следующего sync_goal_rows (или в деструкторе).
    std::vector<std::atomic<const uint16_t *>> goal_rows_;
    std::vector<uint32_t> goal_rows_built_;
    std::vector<const uint16_t *> goal_rows_retired_;
    // STEP-путь: цели, ожидающие build на worker'е (заполняет
    // sync_goal_rows_prepare на main при idle worker, потребляет
    // build_pending_goal_rows на worker'е — эксклюзивный handoff, см. декларации).
    std::vector<uint32_t> goal_rows_pending_build_;
    // GoalRows-DHM (config goal_rows_dhm_*): λ>0 → строки строятся взвешенной
    // Dial-Дейкстрой (cost = 1 + penalty из movement_heatmap, формула cell-DHM)
    // и перестраиваются батчами refresh_batch (круговой курсор по built) —
    // congestion-поле следует за заторами, оставаясь ЕДИНСТВЕННОЙ матрицей.
    double goal_rows_dhm_lambda_ = 0.0;
    double goal_rows_dhm_scale_ = 1.0;
    uint32_t goal_rows_refresh_batch_ = 0;
    uint32_t goal_rows_refresh_cursor_ = 0;
    // GoalRows-GG (config goal_rows_gg_weights): статический направленный вес
    // FW-рёбер из GG, предпосчитанный в конструкторе (индекс pos·DIRECTIONS_NUM+dir,
    // клампнут в [1, 4096]). Пуст, если режим off. goal_rows_edge_max_cost_ = max
    // по всем рёбрам; >1 → build идёт через build_goal_row_gg_weighted (иначе
    // разметка нейтральна → unit-BFS). Взаимоисключающ с DHM (GG приоритетнее).
    bool goal_rows_gg_weights_ = false;
    std::vector<uint16_t> goal_rows_edge_cost_;
    uint32_t goal_rows_edge_max_cost_ = 0;
    // Счётчик prepare-вызовов: канарейка-скан живых строк амортизирован (каждый
    // 16-й prepare) — полный скан 10k строк это ~80k разбросанных чтений по 42 ГБ
    // (кэш-миссы, ~8 мс) на boundary-тике main'а, каждый boundary — расточительно.
    uint32_t goal_rows_prepare_counter_ = 0;
    // Первые goal_rows_pending_new_count_ элементов pending — НОВЫЕ цели
    // (после build добавить в built); хвост — refresh уже построенных (в built
    // не дублировать, publish через exchange со сбором старой строки).
    uint32_t goal_rows_pending_new_count_ = 0;
    // Старые строки, вытесненные exchange'ем на WORKER'е при refresh-пересборке.
    // Пишет только worker (его solve-окно), забирает prepare (main, worker
    // idle) в goal_rows_retired_ → free ещё через цикл.
    std::vector<const uint16_t *> goal_rows_worker_retired_;
    // GoalRows-only: pred_mask[pos], бит d ∈ {0=E,1=S,2=W,3=N} — существует
    // FW-ребро из соседа v = pos − delta(d) лицом d В pos (v свободна, GG не
    // блокирует). Строится один раз в конструкторе по Graph → BFS-цикл
    // build_goal_row работает по плоскому массиву без обращений к graph.
    std::vector<uint8_t> goal_rows_pred_mask_;
    uint32_t goal_rows_max_ = 0;
    // GoalRows direction-aware: строка per-node (stride) через build_row вместо
    // per-cell move-BFS. Устанавливается в ctor = config.goal_rows_directed &&
    // mt==GAME (iron остаётся per-cell — per-node там 177 ГБ). Меняет payload_len
    // (stride vs F+1), build (build_row vs build_goal_row) и индексацию get()
    // (source_node vs pos_to_row_[source_pos]).
    bool goal_rows_directed_ = false;
    uint32_t goal_rows_build_ms_ = 0;
    // GoalRows half-решётка (config goal_rows_half, per-cell iron): строка хранит
    // дистанции только клеток с чётным (r+c) — payload = goal_rows_half_count_+1
    // вместо F+1 (iron 44 → 22 ГБ строк под eval-RAM 64 ГБ). Сетка двудольна:
    // у нечётной клетки все FW-соседи чётные → её дистанция восстанавливается
    // ТОЧНО (Беллман, goal_rows_half_neighbor_min). pos_to_half_row_[pos] ∈ [1, H]
    // для чётных свободных клеток, 0 иначе. goal_rows_half_source_row_[h] =
    // pos_to_row_ чётной клетки h — компакт-копия из полного build-скретча в
    // половинную строку без прохода по карте. Несовместимо с directed (per-node)
    // и DHM-λ>0 (penalty-снапшот build'а недоступен lookup'у) — конструктор
    // гасит half в этих режимах. GG-weights совместим: статический
    // goal_rows_edge_cost_ даёт lookup'у те же цены рёбер, что видел build.
    bool goal_rows_half_ = false;
    uint32_t goal_rows_half_count_ = 0;
    std::vector<uint32_t> pos_to_half_row_;
    std::vector<uint32_t> goal_rows_half_source_row_;
    // = goal_rows_gg_weights_ && edge_max_cost > 1 (разметка нетривиальна) —
    // единый признак «build и lookup считают цену ребра из goal_rows_edge_cost_».
    bool goal_rows_gg_cost_active_ = false;

    // GoalRows BG-билдер (config goal_rows_bg_builder): выделенный пул потоков
    // строит строки НЕПРЕРЫВНО в фоне вместо solve-окна worker'а — билды и
    // ramp-up перестают тратить бюджет планировщика. Очередь =
    // goal_rows_pending_build_ (в BG-режиме ВСЕ обращения к pending/built/
    // retired-спискам — под goal_rows_bg_mutex_; prepare заполняет и будит
    // cv, билдеры разбирают по одной цели). Публикация строки — тот же
    // atomic-exchange, что и на worker-пути: читатели lock-free, полная
    // строка или nullptr; вытесненные указатели идут в
    // goal_rows_worker_retired_ (под мьютексом) и освобождаются через
    // retire-цикл prepare (грация ≥ 1 boundary — читатель держит указатель
    // только внутри одного get()). Повторная цель (уже опубликована) —
    // skip по non-null слоту. Гейты: dhm_lambda == 0 (penalty-снапшот
    // heatmap'а публикуется при idle worker и несовместим с фоновой
    // стройкой); directed/half/GG-static совместимы (иммутабельные входы).
    // Env: LORR_HM_GOAL_ROWS_BG=0 — откат на worker-путь байт-в-байт.
    bool goal_rows_bg_builder_ = false;
    uint32_t goal_rows_bg_threads_ = 0;
    std::vector<std::thread> goal_rows_bg_pool_;
    std::mutex goal_rows_bg_mutex_;
    std::condition_variable goal_rows_bg_cv_;
    bool goal_rows_bg_stop_ = false;

    // Пер-поточные скретчи постройки одной GoalRows-строки (у каждого
    // билдера/worker-потока свои, переиспользуются между строками).
    struct GoalRowBuildScratch {
        std::vector<uint32_t> queue;
        std::vector<uint32_t> dist;
        std::vector<std::vector<uint32_t>> buckets;
        std::vector<uint16_t> full;
    };

    // Построить payload одной строки цели (directed / GG-weighted / DHM-weighted /
    // unit-BFS + half-компакт + канарейка) и вернуть owning-указатель. Общий
    // код worker-пути (build_pending_goal_rows) и BG-билдеров. penalty ==
    // nullptr → DHM-ветка недоступна (BG-режим).
    [[nodiscard]] const uint16_t *build_goal_row_payload(
            uint32_t target_pos,
            GoalRowBuildScratch &scratch,
            const std::vector<uint16_t> *penalty_by_cell,
            uint32_t max_penalty);

    void goal_rows_bg_worker_loop();
    void stop_goal_rows_bg_pool();

    // Длина payload одной GoalRows-строки (канарейка — сверх неё): per-node
    // (directed) — stride_; half-решётка — половина свободных клеток; иначе
    // полный per-cell F+1.
    [[nodiscard]] uint32_t goal_rows_payload_len() const {
        if (goal_rows_directed_) {
            return stride_;
        }
        if (goal_rows_half_) {
            return goal_rows_half_count_ + 1u;
        }
        return free_cells_count_ + 1u;
    }

    // Precomputed half-nodes (config precomputed_half_nodes, GAME/orz): matrix_flat_
    // хранит только узлы чётных (r+c) клеток — ширина строки precomputed_half_stride_
    // вместо stride_ (orz 74.7 → 37.4 ГБ, влезает в 64 ГБ eval). Нечётный узел (u,d)
    // восстанавливается ТОЧНО: оптимальный путь из узла = повороты внутри клетки
    // (кратчайшая из двух дуг 4-цикла ориентаций с весами ROTATE/COUNTER_ROTATE)
    // + FORWARD к соседу (сосед чётный → хранится) — min по 4 целевым ориентациям.
    // Статика шага (повороты + вес FORWARD) предвычислена в
    // precomputed_half_step_cost_ (kInvalidDist = шаг невозможен), half-индекс
    // FW-узла — в precomputed_half_step_target_; индексация обеих таблиц
    // source_node·DIRECTIONS_NUM + целевая ориентация (~9 МБ на orz).
    // node_to_half_row_[node] ∈ [1, H] для узлов чётных клеток, 0 иначе;
    // precomputed_half_node_[h] = node (для компакт-копии при build).
    // Матрица иммутабельна после конструктора → все потоки (включая scheduler)
    // читают без guard'ов, как обычный Precomputed.
    bool precomputed_half_ = false;
    uint32_t precomputed_half_stride_ = 0;
    std::vector<uint32_t> node_to_half_row_;
    std::vector<uint32_t> precomputed_half_node_;
    std::vector<uint16_t> precomputed_half_step_cost_;
    std::vector<uint32_t> precomputed_half_step_target_;

    // Заполняет node_to_half_row_ / precomputed_half_node_ / step-таблицы.
    // Вызывается из конструктора Precomputed-ветки до постройки строк.
    void build_precomputed_half_tables();

#ifdef LORR_ENABLE_ASSERT
    // Half-nodes, debug-страховка: на сэмпле нечётных узлов сверить
    // восстановление с полным build_row-полем строки. Узлы на самой
    // target-клетке пропускаются (get() отдаёт им 0 отдельной веткой).
    void verify_precomputed_half_row(const uint16_t *row_dists,
                                     const uint16_t *full_dists,
                                     uint32_t target_pos) const;
#endif

    // Half-nodes: точная дистанция нечётного узла = min по 4 целевым ориентациям
    // (статика поворотов+FORWARD из step-таблиц + хранимая дистанция чётного
    // FW-соседа). Уравнение Беллмана по всем способам покинуть клетку — не
    // приближение. Нет валидного шага / соседи недостижимы → kInvalidDist.
    [[nodiscard]] uint32_t precomputed_half_reconstruct(const uint16_t *row_dists,
                                                        uint32_t source_node) const {
        const size_t step_base = static_cast<size_t>(source_node) * DIRECTIONS_NUM;
        uint32_t best = kInvalidDist;
        for (uint32_t step_dir = 0; step_dir < DIRECTIONS_NUM; step_dir++) {
            const uint32_t step_cost = precomputed_half_step_cost_[step_base + step_dir];
            if (step_cost >= kInvalidDist) {
                continue;
            }
            const uint32_t neighbor_dist = static_cast<uint32_t>(
                    row_dists[precomputed_half_step_target_[step_base + step_dir]]);
            if (neighbor_dist >= kInvalidDist) {
                continue;
            }
            const uint32_t candidate = step_cost + neighbor_dist;
            if (candidate < best) {
                best = candidate;
            }
        }
        return best;
    }

    // Half-решётка: точная дистанция нечётной клетки source_pos = min по её
    // исходящим FW-рёбрам (цена ребра + хранимая дистанция чётного соседа).
    // Уравнение Беллмана на неотрицательных весах — не приближение: любой
    // кратчайший путь начинается с одного из этих рёбер. Валидный кандидат
    // сатурируется в kInvalidDist − 1 («очень далеко» ≠ «нельзя»), как у
    // weighted-build; нет достижимых соседей → kInvalidDist.
    [[nodiscard]] uint32_t goal_rows_half_neighbor_min(const uint16_t *dists,
                                                       uint32_t source_pos) const {
        const int32_t cols = static_cast<int32_t>(get_map().get_cols());
        const std::array<int32_t, DIRECTIONS_NUM> move_delta = {1, cols, -1, -cols};
        uint32_t best = kInvalidDist;
        for (uint32_t dir = 0; dir < DIRECTIONS_NUM; dir++) {
            const int32_t next = static_cast<int32_t>(source_pos) + move_delta[dir];
            if (next < 1 || next >= static_cast<int32_t>(matrix_size_)) {
                continue;
            }
            const uint32_t next_pos = static_cast<uint32_t>(next);
            if ((goal_rows_pred_mask_[next_pos] & (1u << dir)) == 0u) {
                continue;
            }
            const uint32_t next_dist = dists[pos_to_half_row_[next_pos]];
            if (next_dist >= kInvalidDist) {
                continue;
            }
            const uint32_t step_cost = goal_rows_gg_cost_active_
                    ? static_cast<uint32_t>(goal_rows_edge_cost_[
                              static_cast<size_t>(next_pos) * DIRECTIONS_NUM + dir])
                    : 1u;
            const uint32_t candidate =
                    std::min<uint32_t>(next_dist + step_cost, kInvalidDist - 1u);
            if (candidate < best) {
                best = candidate;
            }
        }
        return best;
    }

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

    // BlockPDB-only: если true, block_dist_ построен по НАПРАВЛЕННОМУ графу (BFS
    // обходит только незаблокированные в GG FORWARD-рёбра) и хранит АСИММЕТРИЧНУЮ
    // полную матрицу N² (block_dist_[A·N+B] = dist ИЗ блока A В блок B), а не
    // симметричный треугольник. Включается автоматически, когда GG содержит
    // one-way блоки (см. конструктор BlockPDB) — иначе wall-blind эвристика
    // тащит агента в проход, который в его направлении заблокирован. При
    // false (нет блоков / флагман) — прежний симметричный walls-only build,
    // байт-в-байт.
    bool blockpdb_directed_ = false;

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

    // Расстояние ИЗ блока a В блок b. В directed-режиме — асимметричный lookup
    // (a·N+b); иначе — симметричный треугольник. Хранит kInvalidDist для
    // недостижимых пар (get() падает на manhattan-fallback).
    [[nodiscard]] uint16_t block_dist_lookup(uint32_t a, uint32_t b) const {
        if (blockpdb_directed_) {
            return block_dist_[static_cast<std::size_t>(a) * num_blocks_ + b];
        }
        return block_dist_[block_dist_index(a, b)];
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
