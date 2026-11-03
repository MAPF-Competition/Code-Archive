#pragma once

#include <bridge/world.hpp>
#include <planner/epibt/operations.hpp>
#include <utils/matrix.hpp>
#include <utils/stats.hpp>
#include <utils/time.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <unordered_map>
#include <vector>


namespace straple {

// Immutable-снимок follow-the-flow guide (epibtx_tflow_service.hpp). Член EPIBTX
// держит shared_ptr на текущий снимок весь solve (грабится в init_smart_dist_dp).
struct TflowSnapshot;

// Debug trace state for EPIBTX add_path/build_impl. g_epibtx_debug_tick is the
// current simulator tick, stamped by the dispatch layer before solve();
// g_epibtx_debug_trace is derived internally in update_trace_active() from the
// env-configured LORR_EPIBTX_TRACE tick range. Both default off.
extern bool g_epibtx_debug_trace;
extern int g_epibtx_debug_tick;

// EPIBTX = EPIBT-Edge-aware:
//   1. Жёсткий primitive-lock на op[0] (см. primitive_lock_allows):
//        - робот в середине F/R/C обязан продолжить именно это действие
//          (Agent::move_phase ∈ {FORWARD, ROTATE, COUNTER_ROTATE}),
//        - робот в delay (robot.in_delay) и не в примитиве обязан
//          выбрать op[0]==WAIT — Simulator всё равно подменит action на W
//          (Simulator::move + validate_actions_with_delay), и planner не
//          должен зря резервировать next_cell / edges6 за движение,
//          которого физически не будет,
//        - FREE-роботы (move_phase == WAIT, primitive_progress на границе,
//          не в delay) выбирают свободно.
//   2. Расширенная модель резервирования рёбер: при F (A→B) занимаются
//      6 направленных рёбер вместо 1 ненаправленного:
//        (A→B), (B→A)  — основное движение + защита от swap
//        (A_left→A), (A_right→A) — запрет перпендикулярного въезда в A
//        (B→B_left), (B→B_right) — запрет перпендикулярного выезда из B
//      Параллельный flow в две полосы НЕ блокируется (рёбра разных
//      сосдених роботов имеют разные направления и не пересекаются).
//   3. Используется отдельное id-пространство Graph::to_directed_edge —
//      встречные направления имеют разные id, что и обеспечивает (1)+(2).
//   4. init_seed_desires Pass 1 резервирует forced-first-action агентов
//      (in-primitive ИЛИ in_delay) ПЕРВЫМИ — free агенты Pass 2 видят
//      их клетки/рёбра занятыми и не пытаются туда планировать.
//   5. Спецветка stuck-F: робот в in_primitive FORWARD + in_delay физически
//      на полпути и F не завершится пока delay активен (ActionModel:
//      W-команда оставляет state без изменений). На таких агентов
//      reserve_stuck_in_primitive_F резервирует ОДНИ И ТЕ ЖЕ ресурсы
//      одного F (curr_cell + next_cell + 6 edges6) на ВСЕХ depth — НЕ
//      как операцию FFF (которая бы двигала агента на 3 клетки), а
//      именно одни и те же ресурсы на всём горизонте планирования.
//      Очищается симметрично в cleanup_used_via_prev_paths по флагу
//      stuck_f_in_delay_.
//
// Прочих надстроек семейства (congestion-EMA, log-сжатий, multi-backtrack,
// pair-step и т.п.) НЕТ. Это «чистый EPIBT с правильной моделью ресурсов».
class EPIBTX {
protected:
    World &robots;

    TimePoint end_time;

    double cur_score = 0;

    double old_score = 0;

    uint32_t visited_counter = 1;

    uint32_t recursion_counter = 0;
    // Монотонный счётчик рекурсивных push'ей за окно (НЕ сбрасывается per-agent,
    // в отличие от recursion_counter). Для per-boundary EPIBTX-серий: worker
    // зовёт reset_recursion_total() перед solve и get_recursion_total() после.
    // Чисто диагностика — на решения солвера не влияет. См. epibtx_series.hpp.
    StatCounter<uint64_t> recursion_total_ = 0;

    uint32_t inheritance_priority = 0;

    std::vector<uint32_t> desires;

    // Initial seed (operations) сохранён для reuse через clear(): при сбросе
    // desires возвращается к initial_seed_, как сразу после ctor.
    std::vector<uint32_t> initial_seed_;

    // Operation inheritance (plan inertia): план прошлого boundary, сдвинутый на
    // исполненное действие и провалидированный (set_inherited_seed). Используется
    // как цель prefix-bias в get_smart_dist_IMPL во время WARM-START pass 1.
    std::vector<uint32_t> inherited_seed_;

    // Активен ли inheritance prefix-bias в get_smart_dist_IMPL. true только на
    // warm-start pass 1 (объектив смещён → solve строит решение, похожее на
    // прошлый план). recompute_objective_unbiased() снимает его перед основными
    // проходами, чтобы главный планер оптимизировал чистый objective.
    bool inherit_bias_active_ = false;

    // Сколько потоков использовать для построения. 0 = строить в вызывающем потоке
    // (без launch_threads); N≥1 = launch_threads(N). EPIBTX тратит это только на
    // build-фазу (init_smart_dist_dp/init_robot_desires) — сам solve() однопоточный.
    // STEP-портфель строит каждый из pn инстансов с threads=0 (параллелизм уже на
    // уровне портфеля), иначе вложенный launch_threads дал бы pn×N потоков на boundary.
    uint32_t threads_ = 0;

    std::vector<uint32_t> curr_visited;

    std::vector<uint32_t> visited;

    std::vector<uint32_t> visited_num;

    std::vector<uint32_t> order;

    std::vector<double> robot_power;

    // TASK 60 (planning-52): вес агента в OBJECTIVE (update_score, MT-LNS
    // chain-дельта, weighted_gap, collide_score_gate), развязанный от веса
    // ПОРЯДКА robot_power (сорты build-order). Заполняется в КОНЦЕ
    // recompute_order_and_power по objective_power_mode: 0 = копия robot_power
    // (default, байт-в-байт), 1 = uniform 1.0 активным, 2 = floor
    // max(robot_power, objective_power_floor).
    std::vector<double> objective_power;

    std::vector<int32_t> order_weight_scratch;

    // smart_dist_dp[r][desired] = get_smart_dist_IMPL(r, desired)
    std::vector<std::vector<int64_t>> smart_dist_dp;

    // Локальные per-robot пути операций (индекс r*local_ops_size_+op). Строятся в
    // init_smart_dist_dp (тот же threaded r×op проход) — это ЕДИНСТВЕННЫЙ источник
    // путей на горячем пути (глобальная OperationsMap-таблица удалена): меньше
    // памяти (нет шелла на все ноды графа) и лучше локальность.
    uint32_t local_ops_size_ = 0;
    std::vector<Path> local_op_nodes_;
    std::vector<Path> local_op_edges_;
    std::vector<Path> local_op_poses_;

    // Follow-the-flow guide: снимок guide-путей, взятый из get_epibtx_tflow()
    // ОДИН раз в init_smart_dist_dp (held весь build) → get_smart_dist_IMPL
    // читает его lock-free из всех build-потоков. nullptr при tflow_follow=false
    // (флагман байт-в-байт). Reward/penalty за следование руслу — epibtx_score.cpp.
    std::shared_ptr<const TflowSnapshot> tflow_follow_snap_;

    // Кэш off_path_penalty per-r (keyed by end_cell). Без него penalty сканирует
    // до prefix(600) клеток пути на каждый кандидат-op → 10-30s/план. cache[r]
    // пишется ТОЛЬКО потоком, владеющим r в init_smart_dist_dp (chunk по r) →
    // без гонок. Пересоздаётся в init_smart_dist_dp при наличии снимка.
    mutable std::vector<std::unordered_map<uint32_t, uint32_t>> tflow_off_path_cache_;

    // robot_desires[r] = { desired }, отфильтрованный по primitive-lock и
    // отсортированный по smart_dist (ближайший к target — первым).
    std::vector<std::vector<uint32_t>> robot_desires;

    // Fix C: BLOCK_PENALTY — для каждой свободной cell (1-based pos) → r или
    // UINT32_MAX. Заполняется в init_smart_dist_dp single-threaded ДО worker'а.
    // Используется в get_smart_dist_IMPL для штрафа ops, чей path заходит на
    // занятую другим агентом cell (если этот блокер имеет ≤ priority).
    std::vector<uint32_t> pos_to_robot_;

    // used_edge[directed_edge_id][depth] = robot id (row-major Matrix)
    Matrix<uint32_t> used_edge;

    // used_pos[pos][depth] = robot id
    Matrix<uint32_t> used_pos;

    // Per-tick reservation mode (config.planner.epibtx.reservation_mode, кэш в ctor):
    //   0 = used_pos/used_edge индексируются по op-depth [0, depth) — flagship;
    //   1 = по TICK [0, time_slots_), time_slots_ = depth × action_cost_,
    //       action_cost_ = max primitive_duration; все действия квантуются единым
    //       Δ = action_cost (legacy uniform-Δ, см. for_each_tick_reservation);
    //   2 = TICK-TRUE: время таблицы ≈ реальному времени симулятора — W = 1 тик
    //       (Simulator потребляет staged-W за один move), F/R/C = action_cost
    //       тиков, первый оп mid-primitive робота = остаток (duration − progress),
    //       после конца опа финальная клетка держится до time_slots_ (tail-hold).
    //       См. for_each_ticktrue_reservation в epibtx.cpp.
    // При mode!=0 multi_conflict/bargaining принудительно выключены (их undo-
    // журнал индексирован по depth). Default 0 → временные ветки не исполняются.
    uint32_t reservation_mode_ = 0;
    uint32_t action_cost_ = 1;
    uint32_t time_slots_ = 0;

    // Release-lag tick-true (mode 2): покидаемая F-ходом клетка держится ещё
    // столько тиков после модельного освобождения (запас против исполнительских
    // слипов). Кэш config.planner.epibtx.ticktrue_release_lag, клампится к
    // action_cost_ в init_used_pos_edge_and_order. mode 1 игнорирует.
    uint32_t ticktrue_release_lag_ = 0;

    // Tail-hold tick-true (mode 2) в СЛОТАХ: сколько тиков после конца опа
    // держать финальную клетку (клип по горизонту). Вычисляется в
    // init_used_pos_edge_and_order из ticktrue_tail_ac × action_cost_.
    uint32_t ticktrue_tail_slots_ = 0;

    // Длительность ведущих W tick-true (mode 2) в тиках: 1 = правда, action_cost
    // = оконное ожидание. Кэш config, кламп к action_cost_. Горизонт исполнения
    // разворачивает каждый ведущий W в это число staged-W (get_action_horizon).
    uint32_t ticktrue_leadw_ticks_ = 1;

    // Source-hold F-хода tick-true (mode 2): false = только назначения, как
    // mode 0 (см. config.hpp — хэндофф-тюрьма и амортизатор ActionModel).
    bool ticktrue_src_hold_ = true;

    // === EPIBTX2 collision-allowance (см. epibtx2.hpp) ===
    // Взводится ТОЛЬКО подклассом EPIBTX2 (ctor-параметр collide_enabled); в базовом
    // EPIBTX всегда false → все collide_* ветки ниже мертвы, флагман байт-в-байт.
    // На глубинах depth >= collide_from_depth_ агент вправе занять уже занятый ресурс
    // без push; вместо single-owner used_pos/used_edge такой слот учитывается в
    // count-матрице collide_*_count_, и за каждую пару на слоте в cur_score копится
    // телескопический штраф collide_penalty_scaled_ (применяется в collide_add_* /
    // collide_remove_*: add(+1)/remove(−1) точно гасят друг друга → корректно для
    // push-rollback и LNS). Требует reservation_mode_==0 (count-модель depth-индексна);
    // при collide несовместимые multi_conflict/bargaining принудительно выключены.
    bool collide_enabled_ = false;
    uint32_t collide_from_depth_ = static_cast<uint32_t>(-1);
    double collide_penalty_scaled_ = 0.0;
    bool collide_edges_ = true;
    bool collide_emit_safe_ = true;
    bool collide_vertices_ = true;
    bool collide_score_gate_ = true;
    uint32_t collide_stuck_thr_ = 0;
    // СПИСОК агентов на КОЛЛИЗИОННЫХ слотах (разрешённые глубины): ключ (id,depth) →
    // вектор agent-id. Строгие глубины используют single-owner used_pos/used_edge (≤1).
    // Список нужен, чтобы рекурсия перебрала ВСЕХ блокеров на depth>=collide_from_depth
    // и попыталась их вытолкнуть. Penalty — телескопические пары по размеру списка.
    std::unordered_map<uint64_t, std::vector<uint32_t>> collide_vlist_;
    std::unordered_map<uint64_t, std::vector<uint32_t>> collide_elist_;

    [[nodiscard]] bool collide_vertex_allowed(uint32_t depth) const {
        return collide_enabled_ && collide_vertices_ && depth >= collide_from_depth_;
    }
    [[nodiscard]] bool collide_edge_allowed(uint32_t depth) const {
        return collide_enabled_ && collide_edges_ && depth >= collide_from_depth_;
    }
    [[nodiscard]] static uint64_t collide_key(uint32_t id, uint32_t depth) {
        return (static_cast<uint64_t>(id) << 8) | depth;
    }
    // add/remove агента в список слота: телескопический штраф (пары) + журнал для rollback.
    void collide_list_add(std::unordered_map<uint64_t, std::vector<uint32_t>> &m, uint64_t key, uint32_t r);
    void collide_list_remove(std::unordered_map<uint64_t, std::vector<uint32_t>> &m, uint64_t key, uint32_t r);
    // RAW версии (без штрафа, без журнала) — используются rollback_multi_undo для
    // восстановления членства списка; cur_score откатывается отдельно через score_ckpt.
    static void collide_list_raw_add(std::unordered_map<uint64_t, std::vector<uint32_t>> &m, uint64_t key, uint32_t r);
    static void collide_list_raw_remove(std::unordered_map<uint64_t, std::vector<uint32_t>> &m, uint64_t key, uint32_t r);
    // Собрать блокеров op desires[r]: strict_out — агенты на НЕразрешённых (строгих)
    // слотах (used_pos/used_edge), relaxed_out — на collidable-слотах (из списков).
    // distinct, без r. Возвращает false если строгих блокеров > multi_max_deps_ (skip op).
    [[nodiscard]] bool collect_collide_blockers(uint32_t r,
            std::vector<uint32_t> &strict_out, std::vector<uint32_t> &relaxed_out) const;
    // Читает config (collide_from_depth/penalty/edges), резолвит sentinel→depth-1,
    // масштабирует penalty на |operations|. Зовётся из ctor при collide_enabled_.
    void configure_collision();

    // Snapshot robots[r].node на момент конца последнего solve(). Используется
    // в clear() для O(N) cleanup used_pos / used_edge через прохождение по
    // owned путям, вместо O(map_size × depth) full fill. Пустой = cold-start,
    // нечего cleanup'ить.
    std::vector<uint32_t> prev_node_for_cleanup_;

    // skipped_init_[r] = true если в init_seed_desires НЕ удалось зарезервировать
    // path для in-progress F-агента (его forced F edges6 пересекаются с уже
    // зарезервированными другим in-progress агентом). solve() пропускает
    // build для skipped агентов; их desires остаются в forced-F состоянии,
    // их get_action_horizon вернёт forced-F-первый (это совпадает с тем,
    // что физически делает agent — продолжает in-progress F через ActionModel).
    // Их staged actions в executor не перезаписываются → ActionModel сам
    // продолжит in-progress F.
    std::vector<bool> skipped_init_;

    // stuck_f_in_delay_[r] = true если r — in_primitive FORWARD + in_delay в
    // init_seed_desires Pass 1. На таких агентов вместо op-based add_path
    // вызывается reserve_stuck_in_primitive_F: резервируем curr_cell +
    // next_cell + 6 edges6 на ВСЕХ depth (одни и те же ресурсы для всего
    // горизонта планирования, не FFF op). Физически F не завершится пока
    // delay активен; ActionModel сохранит state без изменений. Соседи на
    // depth=1+ не должны въезжать в нашу F-зону.
    // Так же используется в cleanup_used_via_prev_paths: спецветка очищает
    // ровно те же resources на всех depth (через prev_node_for_cleanup_[r]
    // + desires[r] как в обычном cleanup). Соответственно solve() / clear()
    // не обнуляют этот вектор — он держит state прошлого тика до момента
    // когда новый init_seed_desires вызовет assign(N, false).
    std::vector<bool> stuck_f_in_delay_;

    // === Adaptive per-agent delay W-prefix ===
    // (config.planner.epibtx.delay_wait_prefix_adaptive; см. докстроку поля).
    // Все члены ПЕРЕЖИВАЮТ boundary (STEP reuse через EpibtxPersistentState) —
    // не сбрасываются в clear()/solve(); обновляются в update_adaptive_delay_prefix().
    // kDelayNotTracked — sentinel «агент не в delay / вход не зафиксирован».
    // delay_entry_tick_[r]  — тик (g_epibtx_debug_tick) входа r в delay, либо
    //   kDelayNotTracked. При смене числа агентов переинициализируется целиком
    //   (старые входы обессмысливаются → все not-tracked).
    // adaptive_delay_prefix_[r] — вычисленный per-agent X (0, если flag off /
    //   агент не in_delay / статистики ещё нет). Читается через effective_delay_prefix.
    // delay_duration_{sum,count,min,max}_ — global running-статистика длительностей
    //   завершённых delay-периодов (в тиках). avg_duration = sum/count. min/max —
    //   диагностический размах (в текущей формуле X не участвуют).
    static constexpr int kDelayNotTracked = -1;
    std::vector<int> delay_entry_tick_;
    std::vector<uint32_t> adaptive_delay_prefix_;
    uint64_t delay_duration_sum_ = 0;
    uint64_t delay_duration_count_ = 0;
    int delay_duration_min_ = INT32_MAX;
    int delay_duration_max_ = 0;

    // Idea 8 (TD): force-rotate override после solve(). -1 = no override,
    // иначе cast'ится в ActionType. Применяется только в get_actions() /
    // get_action_horizon(); reservation table и desires остаются consistent.
    std::vector<int8_t> forced_first_action_override_;

    StatCounter<uint64_t> op_considered_run_ = 0;
    StatCounter<uint64_t> op_accepted_run_ = 0;
    StatCounter<uint64_t> op_multi_conflict_skip_run_ = 0;
    // Multi-conflict backtracking диагностика (порт EPIBT5). Активны только
    // при config.planner.epibt.multi_conflict; при OFF остаются нулевыми.
    StatCounter<uint64_t> op_multi_conflict_attempt_run_ = 0;
    StatCounter<uint64_t> op_multi_conflict_resolved_run_ = 0;
    StatCounter<uint64_t> op_multi_conflict_overflow_skip_run_ = 0;
    StatCounter<uint64_t> op_multi_conflict_attempt_limit_skip_run_ = 0;

    // Гистограмма (vector) и buckets (array) — не скаляры, StatCounter не
    // оборачивает; их апдейты гейтятся через #ifdef LORR_STATS в epibtx.cpp.
    std::vector<uint64_t> op_accept_histogram_per_op_run_;

    // cur_push_chain_depth_ — ФУНКЦИОНАЛЬНЫЙ (лимит глубины push-chain в
    // build_impl), НЕ статистика; обычный тип.
    uint32_t cur_push_chain_depth_ = 0;
    StatCounter<uint32_t> cur_build_max_chain_depth_ = 0;
    StatCounter<uint32_t> max_push_chain_depth_run_ = 0;
    StatCounter<uint64_t> push_chain_depths_sum_run_ = 0;
    StatCounter<uint64_t> push_chain_count_run_ = 0;
    std::array<uint64_t, 8> push_chain_depth_buckets_run_ = {0, 0, 0, 0, 0, 0, 0, 0};

    StatCounter<uint64_t> build_total_run_ = 0;
    StatCounter<uint64_t> build_accept_first_try_run_ = 0;
    StatCounter<uint64_t> build_accept_via_chain_run_ = 0;
    StatCounter<uint64_t> build_rejected_run_ = 0;
    StatCounter<uint64_t> build_timeout_run_ = 0;
    StatCounter<bool> build_chain_used_ = false;
    StatCounter<bool> build_timed_out_ = false;

    // solve_multipass(): не сбрасывать накопительные диаг-счётчики на входе solve(),
    // чтобы op_*/build_*/push_*/phase_solve_loop суммировались по проходам одного
    // boundary (как recursion_total_). false → standalone solve() ресетит как раньше.
    bool accumulate_run_stats_ = false;

    StatCounter<uint64_t> phase_init_smart_dist_us_ = 0;
    StatCounter<uint64_t> phase_init_robot_desires_us_ = 0;
    StatCounter<uint64_t> phase_init_seed_desires_us_ = 0;
    StatCounter<uint64_t> phase_solve_loop_us_ = 0;
    StatCounter<uint64_t> phase_cleanup_us_ = 0;
    // Полная per-solve preprocess-фаза = весь clear() (чистка прошлого состояния +
    // recompute order/power + init smart_dist/robot_desires/seed_desires), ДО
    // solve-цикла. Надмножество cleanup+init_smart_dist. Getter get_phase_preprocess_us.
    StatCounter<uint64_t> phase_preprocess_us_ = 0;

    StatCounter<uint64_t> agents_with_wait_final_ = 0;
    StatCounter<uint64_t> agents_with_movement_final_ = 0;
    StatCounter<uint64_t> agents_skipped_init_final_ = 0;

    StatCounter<uint64_t> visited_num_max_run_ = 0;
    StatCounter<uint64_t> visited_num_total_run_ = 0;

    // --- Multi-dependency backtracking (порт механизма EPIBT5). ---
    // Кэш config-флагов (читаются один раз в ctor/clear, не на каждый get_used).
    bool multi_conflict_enabled_ = false;

    // Alternating-bargaining anti-ping-pong guard (порт EPIBT20 19.1, env-gated).
    // bargaining_enabled_ кэшируется из config в ctor. concession_balance_ —
    // per-build map (ключ (giver<<32)|receiver → cap-5 счётчик уступок): если
    // balance[(r<<32)|to_r]>0, r не вправе вытеснить to_r дважды подряд в этом
    // build. Чистится per-build в build() (рядом с multi_undo_log_). При
    // bargaining_enabled_=false map пустой и не трогается → byte-identical.
    bool bargaining_enabled_ = false;
    std::unordered_map<uint64_t, int8_t> concession_balance_;
    uint32_t multi_max_deps_ = 4;
    uint32_t multi_max_attempts_ = 32;
    // Счётчик multi-попыток за текущий корневой build() (сбрасывается в build()).
    uint32_t multi_attempts_build_ = 0;

    // Множество конфликтующих агентов для одной кандидат-операции.
    struct ConflictSet {
        std::vector<uint32_t> agents;
        bool overflow = false;          // > multi_max_deps_ различных блокеров.
        bool has_skipped_blocker = false;  // среди блокеров есть skipped_init_.
    };

    // --- Инкрементальный undo-журнал транзакции multi_conflict. ---
    // ⚠ Производительность: вместо O(matrix) snapshot/restore (как EPIBT5,
    // ~590 KB memcpy на fulfill за КАЖДУЮ multi-попытку) журналируем КАЖДУЮ
    // мутацию (slot, старое значение) и откатываем reverse-LIFO от end до
    // checkpoint — O(объём работы попытки), а не O(размера матриц).
    //
    // Журналирование активно ТОЛЬКО внутри multi-транзакции (in_multi_txn_):
    // baseline (multi_conflict OFF) НИКОГДА не входит в build_multi_conflict,
    // in_multi_txn_ остаётся false, журнальные helper'ы — no-op, путь
    // byte-identical baseline'у.
    enum class UndoKind : uint8_t {
        USED_POS,       // used_pos(idx_a, idx_b) := old_value
        USED_EDGE,      // used_edge(idx_a, idx_b) := old_value
        DESIRES,        // desires[idx_a]      := old_value
        VISITED,        // visited[idx_a]      := old_value
        VISITED_NUM,    // visited_num[idx_a]  := old_value
        CURR_VISITED,   // curr_visited[idx_a] := old_value
        // EPIBTX2 list-модель: ключ слота упакован в (idx_a=key_lo, idx_b=key_hi),
        // агент в old_value. Undo — RAW (без штрафа: cur_score откатывается отдельно
        // через score_ckpt, как и для USED_POS). ADDED→raw-remove, REMOVED→raw-add.
        VLIST_ADDED,
        VLIST_REMOVED,
        ELIST_ADDED,
        ELIST_REMOVED,
    };
    struct UndoEntry {
        UndoKind kind;
        uint32_t idx_a;
        uint32_t idx_b;
        uint32_t old_value;
    };
    bool in_multi_txn_ = false;
    std::vector<UndoEntry> multi_undo_log_;

    // Журнальные helper'ы: при in_multi_txn_ дописывают (slot, old_value) в
    // multi_undo_log_ ПЕРЕД мутацией; иначе no-op (один предсказуемый branch).
    void journal_used_pos(uint32_t pos, uint32_t depth);
    void journal_used_edge(uint32_t edge, uint32_t depth);
    void journal_desires(uint32_t r);
    void journal_visited(uint32_t r);
    void journal_visited_num(uint32_t r);
    void journal_curr_visited(uint32_t r);
    // EPIBTX2 list-модель: при in_multi_txn_ дописывает запись отката list-мутации
    // ПЕРЕД ней (kind ∈ {V,E}LIST_{ADDED,REMOVED}; ключ упакован в idx_a/idx_b).
    void journal_collide_list(UndoKind kind, uint64_t key, uint32_t r);

    // Reverse-LIFO откат журнала до checkpoint (восстанавливает точное
    // pre-checkpoint состояние слотов), затем truncate до checkpoint.
    void rollback_multi_undo(std::size_t checkpoint);

    [[nodiscard]] bool validate_path(uint32_t r, uint32_t desired) const;

    // Пути операции desired из узла робота r — из локального per-robot стора
    // (O(1), построен в init_smart_dist_dp). До его постройки (стор пуст) считают
    // on-the-fly через get_operations_map() (редко: до init).
    [[nodiscard]] const Path &op_nodes_path(uint32_t r, uint32_t op) const;
    [[nodiscard]] const Path &op_edges_path(uint32_t r, uint32_t op) const;
    [[nodiscard]] const Path &op_poses_path(uint32_t r, uint32_t op) const;

    [[nodiscard]] uint32_t get_used(uint32_t r) const;

    [[nodiscard]] int64_t get_smart_dist_IMPL(uint32_t r, uint32_t desired) const;

    [[nodiscard]] int64_t get_smart_dist(uint32_t r, uint32_t desired) const;

    // Hindrance-число op (PIBT preference construction, arXiv:2505.12623): сколько
    // смежных с r соседей op «подрезает». Общий helper для аддитивного штрафа
    // (get_smart_dist_IMPL, hindrance_lambda) и tiebreak-сорта (init_robot_desires,
    // hindrance_tiebreak). Дёшев: ≤4 соседей × 2 HM-lookup'а, только FORWARD-op.
    [[nodiscard]] uint32_t compute_hindrance(uint32_t r, uint32_t desired) const;

    void update_score(uint32_t r, uint32_t desired, int sign);

    void add_path(uint32_t r);

    void remove_path(uint32_t r);

    // Sentinel для primitive_lock_allows: «delay-префикс не передан, читать
    // fixed config.planner.epibtx.delay_wait_prefix» (реальный X ≤ depth, никогда
    // не UINT32_MAX). EPIBTX-каллеры передают effective_delay_prefix(r); прочие
    // подклассы (EPIBTX_Astar / EPIBTX_MICRO) не передают → fixed-config поведение.
    static constexpr uint32_t kDelayPrefixUseConfig = UINT32_MAX;

    // True если допустимо использовать desired как первое действие для робота r
    // с учётом текущего move_phase (primitive-lock). delay_prefix_override —
    // эффективный W-префикс для in_delay-агента (kDelayPrefixUseConfig → fixed
    // config; иначе — переданный fixed/adaptive X).
    [[nodiscard]] static bool primitive_lock_allows(const Agent &r, uint32_t desired,
                                                    uint32_t delay_prefix_override = kDelayPrefixUseConfig);

    // Эффективный delay-W-prefix агента r: adaptive_delay_prefix_[r] при
    // config.planner.epibtx.delay_wait_prefix_adaptive, иначе fixed
    // config.planner.epibtx.delay_wait_prefix. Bounds-safe (0 при несозданном
    // adaptive-векторе, напр. на cold-start до первого update).
    [[nodiscard]] uint32_t effective_delay_prefix(uint32_t r) const;

    // Пересчитывает delay-статистику и per-agent adaptive W-prefix. Вызывается из
    // clear() ДО init_robot_desires/init_seed_desires (там читается через
    // effective_delay_prefix / primitive_lock_allows). No-op при
    // delay_wait_prefix_adaptive=false. Идемпотентна при повторном вызове на том
    // же тике/составе (переход детектится по delay_entry_tick_ != kDelayNotTracked).
    void update_adaptive_delay_prefix();

    enum class RetType {
        FAILED,
        ACCEPTED,// success + accepted
        REJECTED,// success + not accepted
        CHAIN_DEAD_END,  // Fix B: все non-trivial ops натолкнулись только на
                         // in_curr_chain → caller должен попробовать другой
                         // op своей chain'ы (а не accept'нуться). Env-gated.
    };

    // Multi-conflict (порт EPIBT5, адаптирован под EPIBTX-модель ресурсов:
    // pos на каждый depth + 6 directed edges6 при FORWARD).
    //
    // Собирает все различные занятые агентами (≠ r) слоты на пути desires[r],
    // bounded multi_max_deps_. Отсортировано по robot_power desc (как EPIBT5).
    [[nodiscard]] ConflictSet collect_conflicts(uint32_t r) const;

    // Все блокеры можно вытеснить (none в curr_chain, revisit OK, priority >
    // inheritance, none skipped_init)? Зеркалит single-conflict gate build_impl.
    [[nodiscard]] bool can_inherit_all(const std::vector<uint32_t> &blockers) const;

    // Транзакционная попытка вытеснить ВСЕ блокеры и реплонировать их
    // совместно. Инкрементальный undo при провале (rollback_multi_undo).
    RetType build_multi_conflict(uint32_t r, const std::vector<uint32_t> &blockers);

    RetType build_impl(uint32_t r);

    // Рекурсия EPIBTX2 (модель списков): строгие 0..K-1 — ≤1 блокер (push-or-reject),
    // на K..depth-1 — вытолкнуть всех блокеров best-effort и поставить op в любом случае.
    RetType build_impl_collide(uint32_t r);

    // Источник упорядоченных кандидат-операций, который перебирает build_impl.
    // База EPIBTX: предпосчитанный пул robot_desires[r] (статичный, смарт-дист
    // сортировка). Подкласс EPIBTX_ASTAR переопределяет — генерит кандидатов
    // A*-поиском ВНУТРИ рекурсии (видя текущие used_pos/used_edge). Возвращает
    // const-ref: база — на robot_desires[r] (без копии, байт-в-байт флагман);
    // подкласс — на свой стабильный per-r буфер.
    [[nodiscard]] virtual const std::vector<uint32_t> &build_candidates(uint32_t r) {
        return robot_desires[r];
    }

    void build(uint32_t r);

public:
    // threads — сколько потоков использовать для построения (init_*_dp): 0 = в
    // вызывающем потоке (без launch_threads), N≥1 = launch_threads(N). solve()
    // однопоточный — это число влияет только на build-фазу.
    // collide_enabled — взводит EPIBTX2 collision-allowance (см. поля выше). Только
    // подкласс EPIBTX2 передаёт true; обычные конструкции (флагман) — false.
    EPIBTX(World &robots, TimePoint end_time, const std::vector<uint32_t> &operations,
           uint32_t threads = 0, bool collide_enabled = false);

    // Shared-init вариант: переиспользует уже посчитанные smart_dist_dp и
    // robot_desires (read-only во время LNS). Используется PEPIBTX_LNS,
    // чтобы не платить O(N × |ops|) init на каждом worker'е.
    EPIBTX(World &robots, TimePoint end_time, const std::vector<uint32_t> &operations,
           const std::vector<std::vector<int64_t>> &shared_smart_dist_dp,
           const std::vector<std::vector<uint32_t>> &shared_robot_desires,
           uint32_t threads = 0);

    void solve();

    // Multi-pass EPIBTX до сходимости по score: reset_recursion_total + pass 1 +
    // (op_inherit) recompute_objective_unbiased + до solve_passes доп-проходов с
    // early-stop. Инкапсулирует бывший цикл из planner_dispatch; сам суммирует
    // per-solve диагностику по проходам. reset_candidate_cache() — hook для ASTAR.
    void solve_multipass();

    virtual void reset_candidate_cache() {}

    /**
     * Полный re-init для переиспользования экземпляра между step boundaries
     * на тех же robots (то же n). Эквивалентно non-shared ctor по результату,
     * но без realloc там, где capacity уже выставлен:
     *   - end_time      := new_end_time;
     *   - desires       := initial_seed_;
     *   - order / robot_power, used_pos / used_edge — переинициализируются;
     *   - smart_dist_dp / robot_desires — пересчитываются под текущее robots[*];
     *   - skipped_init_, visited*, forced_first_action_override_ — сбрасываются;
     *   - init_seed_desires выполняется заново.
     *
     * Требование: robots[*] уже обновлён на текущий тик ДО вызова clear().
     * Не вызывать между двумя solve() на одном объекте (double-pass dispatch),
     * иначе сбросит desires к initial_seed_ и сломает второй проход.
     */
    void clear(TimePoint new_end_time);

    [[nodiscard]] double get_score() const;

    [[nodiscard]] std::vector<uint32_t> get_desires() const;

    // Operation inheritance (plan inertia): ВЫЗЫВАЕТСЯ ПЕРЕД clear() — вычисляет
    // унаследованный seed (план прошлого boundary prev_desires, сдвинутый на
    // исполненное действие по дельте prev_loc/prev_ori vs текущих pos/dir,
    // провалидированный) и кладёт в inherited_seed_. clear() стартует с него
    // вместо WWW → планер дорешивает прошлый план. Free-fallback на 0 (WWW).
    void set_inherited_seed(const std::vector<uint32_t> &prev_desires,
                            const std::vector<int> &prev_loc,
                            const std::vector<int> &prev_ori,
                            int tick);

    // Диагностика (LORR_EPIBTX_INHERIT_LOG): после solve логирует, сколько агентов
    // СОХРАНИЛИ унаследованный seed (desires[r] == inherited_seed_[r]) vs пере-решено.
    void log_inherit_kept(int tick) const;

    // Warm-start: включить inheritance prefix-bias перед pass 1 (до clear()).
    void set_inherit_bias_active(bool active) { inherit_bias_active_ = active; }

    // Warm-start: снять bias и ПЕРЕ-СЧИТАТЬ objective (smart_dist_dp + robot_desires)
    // без него, СОХРАНИВ desires/резервации pass 1. После этого основные проходы
    // solve() оптимизируют чистый objective, стартуя из inherited-like решения.
    void recompute_objective_unbiased();

    [[nodiscard]] std::vector<ActionType> get_actions() const;

    [[nodiscard]] std::vector<std::vector<ActionType>> get_action_horizon() const;

    // Диагностика рекурсии EPIBTX::build за окно (см. epibtx_series.hpp).
    void reset_recursion_total() { recursion_total_ = 0; }
    [[nodiscard]] uint64_t get_recursion_total() const { return recursion_total_; }

    // Глубина push-chain рекурсии за окно (см. epibtx_series.hpp, под LORR_STATS).
    [[nodiscard]] uint32_t get_max_push_chain_depth() const { return max_push_chain_depth_run_; }
    [[nodiscard]] uint64_t get_push_chain_depths_sum() const { return push_chain_depths_sum_run_; }
    [[nodiscard]] uint64_t get_push_chain_count() const { return push_chain_count_run_; }

    // Диагностика солвера за окно (под LORR_STATS, иначе StatCounter→0). Эти поля
    // УЖЕ накапливаются в build()/solve() (epibtx_build.cpp / epibtx_solve.cpp),
    // но раньше уходили только в log-only DiagDumpInput. Getter'ы поднимают их в
    // EpibtxCallStat → metrics.planner.epibtx.* / .series.* (кривые «как решал
    // планер»). Все StatCounter: в submission компилируются в 0, нулевой overhead.
    [[nodiscard]] uint64_t get_build_total() const { return build_total_run_; }
    [[nodiscard]] uint64_t get_build_accept_first_try() const { return build_accept_first_try_run_; }
    [[nodiscard]] uint64_t get_build_accept_via_chain() const { return build_accept_via_chain_run_; }
    [[nodiscard]] uint64_t get_build_rejected() const { return build_rejected_run_; }
    [[nodiscard]] uint64_t get_build_timeout() const { return build_timeout_run_; }
    [[nodiscard]] uint64_t get_op_considered() const { return op_considered_run_; }
    [[nodiscard]] uint64_t get_op_accepted() const { return op_accepted_run_; }
    [[nodiscard]] uint64_t get_agents_wait_final() const { return agents_with_wait_final_; }
    [[nodiscard]] uint64_t get_agents_move_final() const { return agents_with_movement_final_; }
    // Агентов, которых солвер пропустил на init (forced-F не зарезервировался — edges6
    // collided): per-boundary всплеск = локальный gridlock, который планер бросил.
    [[nodiscard]] uint64_t get_agents_skipped_init_final() const { return agents_skipped_init_final_; }
    // Фазовые тайминги solve (мкс): пик solve_ms = build-bound vs solve-loop-bound
    // vs cleanup-bound. LORR_STAT-gated chrono, считаются раз на solve (не на агента).
    [[nodiscard]] uint64_t get_phase_solve_loop_us() const { return phase_solve_loop_us_; }
    [[nodiscard]] uint64_t get_phase_cleanup_us() const { return phase_cleanup_us_; }
    [[nodiscard]] uint64_t get_phase_preprocess_us() const { return phase_preprocess_us_; }
    [[nodiscard]] uint64_t get_phase_init_smart_dist_us() const { return phase_init_smart_dist_us_; }

    [[nodiscard]] const std::vector<std::vector<int64_t>> &get_smart_dist_dp_ref() const {
        return smart_dist_dp;
    }

    [[nodiscard]] const std::vector<std::vector<uint32_t>> &get_robot_desires_ref() const {
        return robot_desires;
    }

private:
    void init_used_pos_edge_and_order();

    // Пересчёт order и robot_power под текущее robots[*]. Дёшево (O(N log N)).
    // Используется в clear() reuse path вместо init_used_pos_edge_and_order
    // (полный fill там не нужен — cleanup_used_via_prev_paths уже очистил).
    void recompute_order_and_power();

    // O(N × depth) cleanup used_pos / used_edge через прохождение по
    // финальным путям прошлого solve(). Использует prev_node_for_cleanup_[r]
    // (snapshot robots[r].node на момент конца last solve) + desires[r]
    // (финальные post-solve desires). Soft-remove: устанавливает vacant
    // только если owner == r (для skipped_init роботов часть slots может
    // быть owned кем-то другим через force-or-skip — их не трогаем).
    // На iron (3.4M cells × depth=3): вместо 49M cell writes — 10K × 3 × 7
    // = 210K writes (>200× ускорение). Вызывается из clear().
    void cleanup_used_via_prev_paths();

    // Заполнение smart_dist_dp[r][desired] под текущее robots[r] / target /
    // graph. resize() — no-op при неизменных размерах (reuse через clear()).
    void init_smart_dist_dp();

    // Заполнение robot_desires[r] под текущее robots[r] / smart_dist_dp.
    // vector::clear() на внутренних рядах сохраняет capacity (reuse через
    // clear()).
    void init_robot_desires();

    void init_seed_desires();
};

} // namespace straple
