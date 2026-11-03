#pragma once

#include <environment/robot.hpp>
#include <planner/epibt/operations.hpp>
#include <planner/epibt/plan_stats.hpp>
#include <utils/time.hpp>

#include <array>
#include <cstdint>
#include <utility>
#include <vector>


namespace straple {

// Тег-различитель сигнатуры protected-конструктора MSEPIBTX, который
// инициализирует всё КРОМЕ init_seed_desires(). Используйте константу
// `no_seed_init` при вызове из наследника.
struct no_seed_init_t {
    explicit no_seed_init_t() = default;
};
inline constexpr no_seed_init_t no_seed_init{};

// MSEPIBTX = Multi-Step EPIBTX, EPIBTX со скользящим окном на min_plan_steps шагов.
//
// МОТИВАЦИЯ
//
// Базовый EPIBTX/EPIBT планирует ровно epibt_depth=3 шага вперёд. Брижд же
// требует от планнера выдать действия на min_plan_steps шагов (в типичной
// серверной конфигурации ~20). Текущая стратегия в bridge —
// fill_plan_from_epibt_horizon (shared_env_bridge.cpp:1594) — добивает хвост
// плана WAIT-ами после первых epibt_depth настоящих действий. На длинных
// окнах это эквивалентно «ничего не делать оставшиеся min_plan_steps - depth
// тика», что роняет throughput когда коммуникационный лаг большой.
//
// Идея MSEPIBTX — растянуть планирование на всё окно. Используем тот же
// решатель EPIBTX (та же 6-edge модель, тот же primitive-lock, тот же
// inheritance в build_impl, та же OperationsMap), но индексация резервационных
// таблиц меняется: второе измерение used_pos[pos][step] теперь — позиция во
// времени step ∈ [0, min_plan_steps), а НЕ глубина внутри одной операции
// epibt_depth.
//
// КОНЦЕПЦИЯ «depth → step»
//
// В EPIBTX операция длиной epibt_depth кладёт ровно epibt_depth резерваций по
// глубинам [0, epibt_depth). Все агенты перекрывают друг друга в одном и том
// же окне «глубин операции». В MSEPIBTX операция длиной epibt_depth, начатая
// на шаге step, кладёт резервации по step-индексам [step, step + epibt_depth).
// Размер массивов used_pos / used_edge по второму измерению — min_plan_steps.
//
// СКОЛЬЗЯЩЕЕ ОКНО
//
// Solver идёт скользящим окном по step ∈ [0, min_plan_steps):
//   step=0 — все агенты получают свежие операции (как в EPIBTX); add_path
//            бронирует step-ы [0, epibt_depth).
//   step=1 — desires всех агентов сдвигаются через get_operation_next() (см.
//            solution/src/planner/epibt/operations.cpp): get_operation_next
//            сдвигает op на 1 шаг (ABC → BCW, последнее действие — WAIT).
//            Например, для FFF получаем FFW; для FRC получаем RCW.
//            У такой "сдвинутой" операции первые epibt_depth - 1 шагов уже
//            забронированы предыдущей итерацией. Solver добавляет/конкурирует
//            только за «голову» — step step + epibt_depth - 1.
//   ... и так далее до step = min_plan_steps - 1.
//
// На каждом step solver делает один проход по order, в точности как
// EPIBTX::solve, но с дополнительным аргументом-шагом во всех hot-path методах
// (validate_path/get_used/add_path/remove_path/build_impl/build).
//
// TAIL-СЕМАНТИКА
//
// agent_horizon[r][step] — это материализованный план длины min_plan_steps,
// который запрашивает bridge через get_action_horizon. Для шагов, на которых
// агент ничего не закреплял (например, операция короче окна, или агент не
// получил accept на этом step), используется ActionType::WAIT. Это делает
// fill_plan_from_epibt_horizon (shared_env_bridge.cpp:1594) корректным
// отображением в LoRR-действия.
//
// ГРАНИЦА ОКНА (D6 «обрезание хвоста»)
//
// Когда операция длиной L (= epibt_depth) начинается на шаге step и
// step + L > min_plan_steps, она обрезается: резервируется только префикс
// [step, min_plan_steps), хвост игнорируется. В hot-path это выражается
// верхней границей цикла effective_depth = min(L, min_plan_steps - step)
// (или ранним break при step + depth >= min_plan_steps — деталь .cpp).
// При min_plan_steps < epibt_depth первая же операция на step=0 обрезается
// до min_plan_steps; формула effective_depth = min(L, min_plan_steps - step)
// корректно покрывает этот случай.
//
// ЧТО НЕ МЕНЯЕТСЯ ОТНОСИТЕЛЬНО EPIBTX
//
//   - 6-edge модель FORWARD-резерваций (Graph::get_forward_edges).
//   - primitive-lock на op[0] (Robot::move_phase).
//   - inheritance в build_impl (recursion + revisit + priority cutoff).
//   - OperationsMap (read-only): пути нод/позиций по (start_node, op_id).
//   - smart_dist_dp: дистанции в id-пространстве операций, считаются один раз
//     в конструкторе.
//
// ПАМЯТЬ
//
// used_pos занимает map_size × min_plan_steps × sizeof(uint32_t). Для
// типичного random-32-32 (~1024 клеток) и min_plan_steps=20 это ~80 KB на
// solver. Это РАЗОВАЯ аллокация для всего solver'а, НЕ на агента: одна
// таблица used_pos общая на всех роботов. used_edge аналогично, его масштаб
// задаётся числом направленных рёбер графа.
class MSEPIBTX {
protected:
    Robots &robots;

    TimePoint end_time;

    // Длина окна планирования — фиксируется в ctor (приходит из bridge).
    // Размер второго измерения used_pos / used_edge / agent_horizon.
    const uint32_t min_plan_steps;

    double cur_score = 0;

    uint32_t visited_counter = 1;

    uint32_t recursion_counter = 0;

    uint32_t inheritance_priority = 0;

    // desired_op[r][step] — операция, выбранная агентом r на шаге step
    // скользящего окна. Размер [N_robots][min_plan_steps].
    // На step=0 — seed (init_seed_desires или ctor argument). На step>=1 либо
    // shift предыдущего step (через shift_desire_for_next_step в tail-phase),
    // либо новая op, выбранная build_impl на текущем step.
    std::vector<std::vector<uint32_t>> desired_op;

    std::vector<uint32_t> curr_visited;

    std::vector<uint32_t> visited;

    std::vector<uint32_t> visited_num;

    std::vector<uint32_t> order;

    std::vector<double> robot_power;

    // smart_dist_dp[r][desired] = get_smart_dist_IMPL(r, desired)
    std::vector<std::vector<int64_t>> smart_dist_dp;

    // robot_desires[r] = { desired }, отфильтрованный по primitive-lock и
    // отсортированный по smart_dist (ближайший к target — первым).
    std::vector<std::vector<uint32_t>> robot_desires;

    // used_edge[directed_edge_id][step] = robot id, step ∈ [0, min_plan_steps).
    // Ключевое отличие от EPIBTX: второе измерение теперь — глобальный шаг во
    // времени, а не локальная глубина внутри одной операции.
    std::vector<std::vector<uint32_t>> used_edge;

    // used_pos[pos][step] = robot id, step ∈ [0, min_plan_steps).
    std::vector<std::vector<uint32_t>> used_pos;

    // agent_horizon[r][step] — материализованный action-план длины
    // min_plan_steps, который отдаётся bridge через get_action_horizon.
    // Для шагов, которые агент не закреплял, остаётся ActionType::WAIT.
    std::vector<std::vector<ActionType>> agent_horizon;

    // agent_active_step[r] — step ∈ [0, min_plan_steps), на котором у агента
    // r сейчас лежит активное окно резервации длины op_len (фактические
    // shelves [step, step + op_len)). Значение -1 означает «нет
    // резерваций» — между remove_path и следующим add_path. Обновляется
    // в add_path / remove_path и в tail-phase (после ручного снятия
    // шапки + добавления tail-shelf активный step сдвигается с k на k+1).
    //
    // Для MSEPIBTX_LNS2 используется как идемпотентный destroy: чтобы снять
    // ВСЕ брони r — достаточно `remove_path(r, agent_active_step[r])`,
    // независимо от истории tail-phase.
    std::vector<int64_t> agent_active_step;

    // concept_node[r][step] — концептуальная позиция агента r в начале
    // шага step скользящего окна. concept_node[r][0] = robots[r].node;
    // concept_node[r][step+1] вычисляется в tail-phase step через
    // poses_path[0] выбранной операции. add_path / remove_path / get_used
    // / build_impl используют concept_node[r][step] вместо robots[r].node —
    // это даёт корректные позиции и smart_dist на каждом шаге окна.
    // Размер [N_robots][min_plan_steps].
    std::vector<std::vector<uint32_t>> concept_node;

    // concept_target[r][step] — текущая waypoint-цель агента r в начале
    // шага step скользящего окна (cell pos, формат cell+1). Если у агента
    // непустой robots[r].targets и в процессе ходов он достиг текущей цели,
    // tail-phase сдвигает индекс на следующий waypoint, и concept_target
    // обновляется. Когда задача полностью выполнена (все waypoint'ы пройдены),
    // concept_target_idx[r][step] >= robots[r].targets.size() и агент
    // считается "выключенным" на этом и последующих шагах: build/tail-phase
    // пропускают такого агента, agent_horizon[r][step..] остаётся WAIT.
    //
    // Для роботов без задачи (robots[r].targets пустой) или disabled-агентов
    // переключение не выполняется, concept_target всегда хранит начальный
    // robots[r].target.
    std::vector<std::vector<uint32_t>> concept_target;

    // concept_target_idx[r][step] — индекс активной цели в robots[r].targets.
    // Значение >= robots[r].targets.size() означает "task done" — для агентов
    // с непустым targets это маркер конца задачи (см. концепт concept_target).
    std::vector<std::vector<uint32_t>> concept_target_idx;

    uint64_t op_considered_run_ = 0;
    uint64_t op_accepted_run_ = 0;
    uint64_t op_multi_conflict_skip_run_ = 0;

    // PlanStats (see solution/src/planner/epibt/plan_stats.hpp). Активно
    // только при LORR_STRAPLE_PLAN_STATS=1. Mutable чтобы могли инкрементить
    // даже из const-методов (типа get_action_horizon — нет таких сейчас, но
    // safe-инвариант).
    mutable PlanStats plan_stats_;
    std::vector<uint64_t> per_agent_accepts_;
    std::vector<uint32_t> initial_agent_nodes_;

    // Помечает агентов, у которых на seed-шаге не нашлось ни одной валидной
    // начальной операции (mid-primitive робот, чья continuation конфликтует на
    // PREDICTED STEP-состоянии). Такие агенты НЕ резервируются и пропускаются в
    // build/tail — их agent_horizon остаётся WAIT, Simulator всё равно форсит
    // примитив. Аналог EPIBTX::skipped_init_ (epibtx.cpp:2636). Только seed-путь
    // (init_seed_desires); для no_seed_init (MSEPIBTX_LNS) остаётся all-false.
    std::vector<bool> skipped_init_;
    std::string plan_stats_planner_name_ = "MSEPIBTX";

    [[nodiscard]] bool validate_path(uint32_t r, uint32_t desired, uint32_t step) const;

    // Возвращает id робота, владеющего хотя бы одной из клеток/рёбер пути,
    // которые попытался бы занять робот r при desires[r], стартующий на
    // шаге step. -1 — путь свободен; -2 — конфликт сразу с двумя разными
    // роботами (multi-conflict skip).
    [[nodiscard]] uint32_t get_used(uint32_t r, uint32_t step) const;

    [[nodiscard]] int64_t get_smart_dist_IMPL(uint32_t r, uint32_t desired, uint32_t step) const;

    [[nodiscard]] int64_t get_smart_dist(uint32_t r, uint32_t desired) const;

    void update_score(uint32_t r, uint32_t desired, int sign);

    // step — шаг скользящего окна, на котором операция desires[r] начинается.
    // Бронирование идёт по step-индексам [step, min(step + epibt_depth,
    // min_plan_steps)) (D6 «обрезание хвоста»).
    void add_path(uint32_t r, uint32_t step);

    void remove_path(uint32_t r, uint32_t step);

    // True если допустимо использовать desired как первое действие для
    // робота r с учётом текущего move_phase (primitive-lock).
    [[nodiscard]] static bool primitive_lock_allows(const Robot &r, uint32_t desired);

    // True если агент r полностью завершил свою задачу к началу шага step:
    // robots[r].targets непустой и concept_target_idx[r][step] >= size.
    // Disabled-агенты или агенты без задачи (targets пустой) не считаются
    // "task done" — они идут штатно (через WAIT-op).
    [[nodiscard]] bool is_task_finished_at_step(uint32_t r, uint32_t step) const;

    enum class RetType {
        FAILED,
        ACCEPTED,// success + accepted
        REJECTED,// success + not accepted
    };

    RetType build_impl(uint32_t r, uint32_t step);

    void build(uint32_t r, uint32_t step);

    // Хук, вызываемый базовым solve() после build-phase каждого step окна,
    // ДО tail-phase того же step. В базовом MSEPIBTX — no-op. Дочерние
    // классы (MSEPIBTX_LNS и т.п.) переопределяют, чтобы крутить
    // destroy/repair над текущим step ровно в той точке, где резервации
    // ещё лежат в [step, step+op_len-1] и не сдвинуты shift-ом в
    // tail-phase.
    virtual void on_step_after_build(uint32_t step);

    // Объявлен protected (а не private как в EPIBTX) — превентивная
    // расширяемость для будущих наследников MSEPIBTX_LNS / MSEPIBTX_REPAIR
    // (D1). Логика та же, что в EPIBTX::init_seed_desires: переинициализирует
    // desires в primitive-lock-валидные значения и вызывает add_path с
    // step=0.
    void init_seed_desires();

    // Конструктор без init_seed_desires — для наследников
    // (MSEPIBTX_LNS / MSEPIBTX_REPAIR). Делает всё кроме финального
    // init_seed_desires(): наследник сам переопределяет/перестраивает
    // robot_desires и затем вызывает init_seed_desires() (объявлен protected
    // выше, см. D1). Параметр no_seed_init_t — тег-различитель сигнатур;
    // используйте константу `no_seed_init` при вызове из наследника.
    MSEPIBTX(Robots &robots, TimePoint end_time, const std::vector<uint32_t> &operations,
             uint32_t min_plan_steps, no_seed_init_t);

public:
    MSEPIBTX(Robots &robots, TimePoint end_time, const std::vector<uint32_t> &operations,
             uint32_t min_plan_steps);

    virtual ~MSEPIBTX() = default;

    // Диагностика солвера за окно (накапливаются в solve(); plain-счётчики, всегда
    // считаются). Поднимаются в metrics.planner.msepibtx.* через fill_family_diag.
    [[nodiscard]] uint64_t get_op_considered() const { return op_considered_run_; }
    [[nodiscard]] uint64_t get_op_accepted() const { return op_accepted_run_; }

    // solve() — один проход скользящим окном по step ∈ [0, min_plan_steps).
    //
    // Псевдокод:
    //
    //   // init_seed_desires() уже вызван в конструкторе: для каждого агента
    //   // выбран primitive-lock-валидный desire и сделан add_path(r, 0).
    //   // Поэтому к моменту solve() резервации шагов [0, epibt_depth) уже
    //   // расставлены seed-операциями.
    //
    //   for (step = 0; step < min_plan_steps; ++step) {
    //       ++visited_counter;
    //       for (r in order) {
    //           if (get_now() >= end_time) { return; }
    //           if (visited[r] != visited_counter) {
    //               build(r, step);
    //           }
    //       }
    //
    //       // Сдвигаем desired_op всех агентов через get_operation_next():
    //       // ABC → BCW (последнее действие — WAIT). Например, FFF → FFW,
    //       // FRC → RCW, FWF → WFW. Это превращает текущую операцию в её
    //       // "следующий шаг" — на итерации step+1 первые epibt_depth - 1
    //       // шагов операции уже забронированы предыдущим step, а голова
    //       // операции — свежий step + epibt_depth - 1. robot_desires[r]
    //       // также пересортируется per-r — детали в .cpp.
    //       // primitive_lock применяется ТОЛЬКО на step=0; на step>=1 все
    //       // роботы считаются синхронизированными (примитив завершён в
    //       // конце step=0), поэтому фильтр primitive_lock в re-build
    //       // robot_desires на step>=1 не применяется.
    //       for (r in robots) {
    //           desired_op[r][step + 1] = get_operation_next(desired_op[r][step]);
    //           concept_node[r][step + 1] = first node of path of desired_op[r][step];
    //       }
    //   }
    //
    //   // Tail: agent_horizon[r][step] для шагов, где агент ничего не
    //   // закреплял, остаётся ActionType::WAIT (значение по умолчанию,
    //   // выставленное при resize в конструкторе).
    void solve();

    // ----------------------------------------------------------------------
    // External step-by-step driver API. Используется PMSEPIBTX_LNS7 для
    // per-step parallel + sync контроля цикла извне.
    //
    // Контракт: вызвать reset_run_stats() в начале, затем для каждого
    // step ∈ [0, min_plan_steps): prepare_step → run_build_phase →
    // [LNS hook (run via наследник)] → run_tail_phase (если step+1 < min_plan_steps).
    // Эти методы вырезаны из тела solve() так, чтобы внешний цикл
    // воспроизводил то же поведение что и solve().
    void reset_run_stats();
    void prepare_step(uint32_t step);
    bool run_build_phase(uint32_t step);// returns false если по time-out досрочно
    void run_tail_phase(uint32_t step);
    void finalize_run_stats() const;// dump-stats если LORR_STRAPLE_OP_SELECT_STATS


    // Cross-thread state sync: глубокое копирование всех не-reference полей
    // другого солвера (Robots& reference остаётся unchanged — assumes,
    // что оба солвера имеют идентичные клоны Robots).
    void clone_state_from(const MSEPIBTX &other);

    [[nodiscard]] double get_score() const;

    [[nodiscard]] std::vector<uint32_t> get_desires() const;

    // Возвращает agent_horizon. Длина внутреннего вектора у каждого агента
    // ровно min_plan_steps. Шаги, которые агент не закреплял, заполнены
    // ActionType::WAIT.
    [[nodiscard]] std::vector<std::vector<ActionType>> get_action_horizon() const;

    [[nodiscard]] uint32_t get_min_plan_steps() const;

private:
    void init_used_pos_edge_and_order();
};

} // namespace straple
