#pragma once

// World — модель мира (задача 59): состояние = struct World {agents, tasks} ниже,
// машинерия наблюдения = WorldTracker. Каждый РЕАЛЬНЫЙ тик
// наблюдает связку агент↔задача по физическим позициям (env->system_states) и
// task-данным из TaskDataCache (executor-side env их не несёт, см.
// shared_env_bridge_internal.hpp), детектит события hard-commit (агент впервые
// дошёл до первого waypoint'а назначенной задачи, 0→1) и done (дошёл до
// последнего, idx==size) и копит их в metrics.world для офлайн-сверки с
// harness-ground-truth js["events"] (CompetitionSystem.cpp). НАБЛЮДАТЕЛЬ: никогда
// не мутирует env / staged_actions / расписание. Гейт — runtime-флаг
// world.observe (default OFF → байт-в-байт flagship, функция даже не зовётся).
//
// Скелет (per-tick system_timestep-gate, fixed-N вектора без per-tick аллокаций,
// snapshot под mutex, metrics-accessor + motion-drain) клонирован с
// ReassignThrashTracker (scheduler_dispatch.cpp:341-526); ТЕЛО детекции — реплей
// предиката TaskManager::check_finished_tasks (один if, ≤1 waypoint/агент/тик).
//
// Phase 1 отгрузил ТОЛЬКО writer + metrics-drain; Phase 2 добавляет read-side
// getter commit_view() (снимок bound_task_id_ + last_idx_ для scheduler-коррекции
// стейл-idx закоммиченных агентов, ниже); остальные read-геттеры — в фазах-
// потребителях (3-5), чтобы не плодить мёртвые символы (refactoring_patterns §6).

#include "States.h"

#include <environment/action_model.hpp>
#include <environment/position.hpp>

#include <cstdint>
#include <istream>
#include <mutex>
#include <vector>

class SharedEnvironment;

namespace straple::bridge::detail {

// kind detected-события в metrics.world.events.kind[] (ключ офлайн-джойна).
inline constexpr int kWorldEventHardCommit = 1;  // 0→1: первый waypoint назначенной задачи
inline constexpr int kWorldEventDone       = 2;  // idx==size: последний waypoint (задача закрыта)

// Дренится в out.json["metrics"]["world"] (motion_metrics.cpp, if observed_ticks>0).
// Суммарные счётчики копятся всегда (пока world.observe ON); разреженный SoA-поток
// событий пушится ТОЛЬКО под -DLORR_STATS (как reassign.series) — в submission пусто.
struct WorldObserveMetrics {
    long long observed_ticks        = 0;  // РЕАЛЬНЫХ тиков, обработанных трекером
    long long hard_commit_total     = 0;  // detected 0→1 first-waypoint переходов
    long long done_total            = 0;  // detected last-waypoint достижений
    long long agents_in_delay_ticks = 0;  // сумма (агент,тик) с inDelay==true
    int       max_delay_bracket     = 0;  // макс maxDelay среди in-delay агентов
    int       max_delay_age         = 0;  // макс непрерывный delay-age (step_delay_age)
    long long fresh_goal_idx_bumps  = 0;  // agent-тиков, где apply_world_fresh_idx реально
                                          // поднял стейл idx_next_loc до World.crossed_idx
                                          // (ceiling-прокси Phase-3/2 коррекции)
    long long validate_failures     = 0;  // full-state капчеров, проваливших World::validate()
                                          // (физика + связка агент↔задача; гейт world.validate)
    // Разреженный поток detected-событий, SoA (под -DLORR_STATS). Джойн с harness
    // js["events"] = (agent, task_id, seq); kind — см. константы выше.
    std::vector<int> event_tick;
    std::vector<int> event_agent;
    std::vector<int> event_task_id;
    std::vector<int> event_seq;
    std::vector<int> event_kind;
};

// Read-снимок для Phase-2 потребителя (scheduler continuous_hard_commit). Копия под
// ОДНИМ mutex_: привязка агент→задача (bound_task_id_) + СВЕЖИЙ пройденный индекс
// waypoint'а (last_idx_). Пустые векторы, если трекер не инициализирован
// (world.observe OFF / первый тик) → вызывающий делает no-op. crossed_idx[a] >= 1
// ⟺ агент прошёл первый waypoint (hard-commit) — третий вектор не нужен.
struct WorldCommitView {
    std::vector<int> bound_task_id;  // задача per-agent (или -1), как её видит World
    std::vector<int> crossed_idx;    // last_idx_: сколько waypoint'ов агент физически прошёл
};

// Агент мира — ПОЛНОЕ состояние одного робота: и «мировая правда» (физика по полям,
// источник — РЕАЛЬНЫЕ system_states), и planner-рабочий набор (граф-узел, HM-приоритет,
// цели в формате cell+1) — единый тип, на котором работает солвер (бывший straple::Robot).
// Физика ↔ ::State собирается/разбирается внутри World::predict для общей
// физики predict_advance_one_tick; planner-поля заполняет bridge::fill_robots_from_roll
// из env + roll-снапшота (см. bridge_state_convert.cpp), не отдельная build-функция.
struct Agent {
    // --- Мировая правда: физика (из system_states) ---
    int location = -1;                        // клетка (row * cols + col)
    int orientation = -1;                     // 0:восток, 1:юг, 2:запад, 3:север
    ::Action current_action = ::Action::NA;   // текущий примитив (FW/CR/CCR/W; NA — свободен)
    int counter_count = 0;                    // тиков ВНУТРИ текущего примитива (0 — на клетке);
                                              // длительность примитива — World::action_cost
    bool in_delay = false;                    // агент сейчас в delay (Simulator форсит W)
    int delay_age = 0;                        // тиков подряд в ТЕКУЩЕМ delay (0 — не в delay)
    int delay_left = -1;                      // W-prefix остатка delay: -1 — не инициализирован
                                              // (лениво заполняет первый тик World::predict по
                                              // стратегии world.predict_delay из бракета
                                              // World::delay_min/max + age; точный остаток в
                                              // рантайме принципиально неизвестен)
    bool stop = false;                        // executor-команда STOP (снимок launch-тика):
                                              // предикт даёт агенту W вместо staged.front()
                                              // на ВСЁМ горизонте предсказания
    std::vector<::Action> staged;             // остаток staged-плана этого агента
    int task_id = -1;                         // id задачи агента (-1 — нет)
    int task_index = -1;                      // индекс задачи в World::tasks (-1 — нет)

    // --- Planner-рабочий набор (бывшие поля straple::Robot; заполняет
    //     bridge::fill_robots_from_roll из env + roll-снапшота; солвер читает/мутирует) ---
    uint32_t node = 0;                        // граф-узел позиции (get_graph().get_node(pos))
    Position pos;                             // упакованные клетка+ориентация
    uint32_t target = 0;                      // текущая цель (cell+1); 0 — нет
    std::vector<uint32_t> targets;            // оставшиеся waypoint'ы (cell+1), targets.front()==target
    bool task_opened = false;                 // задача открыта (crossed_idx>0) — шедулер не отберёт
    uint32_t priority = static_cast<uint32_t>(-1);  // HM-приоритет (-1 — disabled agent)
    ActionType move_phase = ActionType::WAIT; // тип незаконченного примитива для солвера
    int16_t primitive_progress = 0;           // прогресс примитива (0..duration)
    int16_t primitive_duration = 0;           // длительность примитива (=counter.maxCount)
    int16_t delay_prefix_ticks = 0;           // ожидаемый W-prefix delay для солвера

    // inline (бывший robot.cpp): нужны и lifelong-, и tool-таргетам (epibtx_replay),
    // а world.cpp линкует только lifelong — потому определения в хедере.
    [[nodiscard]] bool is_disable() const {
        return priority == static_cast<uint32_t>(-1);
    }
    [[nodiscard]] bool in_forward_primitive() const {
        return move_phase == ActionType::FORWARD && primitive_duration > 0 &&
               primitive_progress > 0 && primitive_progress < primitive_duration;
    }
    [[nodiscard]] bool in_rotation_primitive() const {
        return (move_phase == ActionType::ROTATE || move_phase == ActionType::COUNTER_ROTATE) &&
               primitive_duration > 0 && primitive_progress > 0 &&
               primitive_progress < primitive_duration;
    }
    [[nodiscard]] bool in_clockwise_rotation_primitive() const {
        return move_phase == ActionType::ROTATE && primitive_duration > 0 &&
               primitive_progress > 0 && primitive_progress < primitive_duration;
    }
    [[nodiscard]] bool in_counter_rotation_primitive() const {
        return move_phase == ActionType::COUNTER_ROTATE && primitive_duration > 0 &&
               primitive_progress > 0 && primitive_progress < primitive_duration;
    }
};

// Задача мира — вся инфа про задачу, как её видит World: полный маршрут + СВЕЖИЙ
// прогресс (по реальным позициям, не по 30-тик-стейл кэшу).
struct Task {
    int task_id = -1;            // id задачи
    int agent_id = -1;           // индекс агента-владельца (-1 — свободна, ждёт шедулера)
    std::vector<int> locations;  // ВСЕ waypoint-клетки маршрута (pickup … dropoff)
    int crossed_idx = 0;         // пройдено waypoint'ов; следующая цель — locations[crossed_idx]
    bool hard_committed = false; // crossed_idx >= 1 — первый waypoint пройден (груз взят)
    bool done = false;           // crossed_idx == locations.size() — задача завершена
};

// Мир — ПОЛНОЕ состояние на реальном тике (задача 59): все агенты + ВСЕ задачи
// (привязанные И свободный пул) — самодостаточный вход и для ПЛАНЕРА (позиции +
// цели = tasks[agent.task_index].locations[crossed..]), и для ШЕДУЛЕРА (свободные
// агенты + свободные задачи agent_id==-1 + hard-commit'ы). Снимается КАЖДЫЙ реальный
// тик в observe_tick под флагом world.full_state (копия — через current_world()).
// Для STEP/LEAD_STEP: скопировать мир, вызвать predict(N) — и отдать
// потребителю ПРЕДСКАЗАННЫЙ мир.
struct World {
    int tick = -1;             // system_timestep снимка; predict() делает +1 за шаг
    // Глобальные константы сценария (одинаковы для ВСЕХ агентов — незачем хранить
    // per-agent): длительность примитива и delay-бракет. Бракет Simulator ставит
    // всем агентам одинаково из конфига DelayGenerator (Simulator.h:77-86);
    // -1/-1 — delay в сценарии выключен.
    int action_cost = 10;      // тиков на примитив (FW/CR/CCR)
    int delay_min = -1;        // бракет длительности delay: [delay_min, delay_max]
    int delay_max = -1;
    bool freeze_delayed = false;  // внешний запрос заморозки delayed-агентов в predict()
                                  // (LEAD_STEP mid-period launch). Эффективная заморозка =
                                  // это поле ИЛИ world.predict_delay != PESSIMISTIC
                                  // (вычисляет predict()); false при PESSIMISTIC → delayed
                                  // mid-primitive доигрывает примитив (STEP-флагман, #78).
    std::vector<Agent> agents;
    std::vector<Task> tasks;   // ВСЕ задачи (детерминированно отсортированы по task_id);
                               // agent_id==-1 — свободный пул; связка через Agent.task_index

    World() = default;
    // Контейнер-конструктор (бывший Robots(n)): создаёт n пустых агентов — солвер
    // получает World на вход, заполняет planner-поля агентов и решает по ним.
    explicit World(uint32_t agent_count) : agents(agent_count) {}

    // Robots-совместимый доступ: солвер обращается к агентам как world[i].
    [[nodiscard]] Agent &operator[](uint32_t index) { return agents[index]; }
    [[nodiscard]] const Agent &operator[](uint32_t index) const { return agents[index]; }
    [[nodiscard]] uint32_t size() const { return static_cast<uint32_t>(agents.size()); }

    friend std::istream &operator>>(std::istream &input, World &world);

    // Прокрутить мир на ticks предсказанных тиков вперёд (без аргумента — один тик;
    // ticks<=0 — no-op) — БЕЗ SharedEnvironment: мир самодостаточен. Карта —
    // straple::get_map() (lorr01-сетка, инициализирована init_from_shared_env на
    // preprocess; пустая → no-op); guard и ActionModel-оракул — env-независимые ядра
    // (apply_head_conflict_guard_core / predict_resolve_external(rows,cols,map,…)).
    // Реплей Simulator-семантики НА КАЖДОМ тике: mid-primitive continuation (пауза,
    // если оракул отверг — как реальный result_state при decided W), head-conflict
    // guard (config world.predict_guard), delay-W-prefix по стратегии
    // world.predict_delay (PESSIMISTIC / OPTIMISTIC / SMART, см. config.hpp),
    // staged.front() для свободных + оракул + stale-flush-реплика
    // (world.predict_stale_flush); после физики — ++/сброс delay_age, waypoint-предикат
    // TaskManager по предсказанной позиции (crossed_idx/hard_committed/done задачи
    // агента) и validate() (гейт world.validate; вход валидируется до первого
    // тика). ОПРЕДЕЛЕНИЕ — в executor_dispatch.cpp: физика
    // (predict_advance_one_tick, delay-политика)
    // TU-локальна там; единый источник истины, в bridge не дублируем.
    // Agent.delay_left лениво заполняется на первом тике из бракета delay_min/max +
    // age (точный остаток delay в рантайме принципиально неизвестен).
    void predict(int ticks = 1);

    // Валидность мира. Физика: клетки в карте и не препятствия, ориентации/counter
    // в диапазонах, НЕТ двух агентов в одной клетке, НЕТ box-пересечений с учётом
    // дробного смещения mid-FW (реплика sanity_check_states ActionModel), НЕТ
    // head-conflict пар (два mid-FW в одну целевую клетку / взаимный swap — permanent
    // deadlock). Задачи (когда tasks заполнены — full-state капчер): строгая
    // сортировка по task_id, waypoint'ы в карте и не препятствия, crossed_idx в
    // [0, size] и согласован с hard_committed/done, СИММЕТРИЯ связки агент↔задача
    // (agents[task.agent_id].task_index == индекс задачи, task_id совпадает, и
    // обратно). Зовётся на каждом изменении World (гейт world.validate): вход
    // предикта + каждый предсказанный тик + full-state капчер реального тика.
    // Нарушение → capped WARN-лог с деталями + false. ОПРЕДЕЛЕНИЕ — в
    // executor_dispatch.cpp (рядом с predict, та же геометрия/карта).
    [[nodiscard]] bool validate() const;
};

// Наблюдатель-трекер (машинерия; само СОСТОЯНИЕ мира — struct World выше). Единственный
// писатель — executor main-thread (раз на реальный тик); snapshot() снимается пост-ран
// под mutex_ (как ReassignThrashTracker::snapshot).
struct WorldTracker {
    // Writer (executor main-thread). Гейтится по env.system_timestep (next_command
    // может вызваться >1× за тик — heatmap re-entry). Читает env.system_states +
    // TaskDataCache под task_data_cache_mutex(); наблюдает, не мутирует. delay_age —
    // свежий step_delay_age() из вызывающего (передан by-param, не reach-in).
    // capture_full=true (флаг world.full_state) — дополнительно снимает ПОЛНЫЙ
    // World (agents+tasks: физика+staged+delay+задачи) этого тика в world_.
    void observe_tick(const SharedEnvironment &env, const std::vector<int> &delay_age,
                      bool capture_full);

    // Копия метрик под mutex_ (пост-ран, main-thread). Возврат ПО ЗНАЧЕНИЮ.
    [[nodiscard]] WorldObserveMetrics snapshot();

    // Read-снимок привязки + пройденного idx под mutex_ (executor main-thread,
    // uncontended — единственный писатель тот же поток). Возврат ПО ЗНАЧЕНИЮ.
    // Потребитель Phase-2 (scheduler continuous_hard_commit).
    [[nodiscard]] WorldCommitView commit_view();

    // Аккумулятор ceiling-прокси: сколько agent-тиков apply_world_fresh_idx реально
    // поднял стейл idx_next_loc до World.crossed_idx. Под mutex_ (executor main-thread,
    // uncontended), зеркалит инкременты metrics_ в observe_tick.
    void add_fresh_goal_idx_bumps(long long count);

    // Копия ПОЛНОГО мира последнего наблюдённого тика (под mutex_). Заполнен только
    // при world.full_state (иначе пустой, tick=-1 → вызывающий no-op). Публичная точка
    // доступа к трекнутому World (+ World::predict(X) для forward-роллинга); живого
    // потребителя на флагмане пока нет — STEP-предиктор строит свой локальный World из
    // env напрямую (build_world_agents_from_env). Substrate для будущего роутинга V1.
    [[nodiscard]] World current_world();

private:
    void reset_baseline(int agent_count, int now);
    void push_event(int tick, int agent, int task_id, int seq, int kind);

    std::mutex mutex_;
    WorldObserveMetrics metrics_;
    World world_;
    std::vector<int>  bound_task_id_;        // задача, к которой привязан агент (rebind по смене id)
    std::vector<int>  last_idx_;             // монотонный idx следующего waypoint'а (per-binding)
    std::vector<char> hard_commit_emitted_;  // hard-commit уже выдан для текущего binding
    std::vector<char> done_emitted_;         // done уже выдан для текущего binding
    int  last_system_tick_ = -1;
    bool initialized_ = false;
};

// Магик-статик, зеркалит get_task_data_cache(). Один инстанс на процесс — писатель
// (executor) и будущие читатели (scheduler/planner, фазы 2-5) линкуют один объект.
[[nodiscard]] WorldTracker &get_world_tracker();

// Свободный вход из Executor::next_command (зеркалит вызов reassign-трекера).
// Тонкая обёртка над get_world_tracker().observe_tick — единая точка входа под гейтом
// world.observe (гейт стоит на call-site, здесь его нет). capture_full —
// значение world.full_state с call-site (полный снимок WorldState этого тика).
void world_observe_tick(const SharedEnvironment &env, const std::vector<int> &delay_age,
                        bool capture_full);

// Тонкий accessor для motion_metrics.cpp-дренажа (зеркалит active_reassign_thrash_metrics).
[[nodiscard]] WorldObserveMetrics active_world_metrics();

// Read-getter для Phase-2 scheduler-коррекции (зеркалит active_world_metrics):
// снимок commit_view() текущего процесс-инстанса World. Возврат ПО ЗНАЧЕНИЮ.
[[nodiscard]] WorldCommitView world_commit_view();

// Коррекция стейл план-снапшота (задачи 59, Phase 2 scheduler / Phase 3 planner). Перед
// fill_robots_from_roll / async_scheduler_submit_fresh поднимает свопнутый в env стейл
// task_pool[tid].idx_next_loc ВВЕРХ до World.crossed_idx для каждого in-flight агента с
// совпадающей привязкой (guard-лестница: tid<0 / binding-mismatch / crossed<1 / not-in-pool
// / crossed>=waypoint_count — пропуск). Тогда planner целит свежий (ещё не пройденный)
// waypoint (dropoff), а не уже пройденный pickup; scheduler-guard пинит задачу за
// владельцем. Мутация — на by-value снапшоте, свопнутом в env (вызывающий восстановит его
// сам). Реальные bump'ы копятся в metrics.world.fresh_goal_idx_bumps. Гейт — на call-site
// (scheduler.continuous_hard_commit / planner.fresh_goals); при выкл. world.observe
// commit_view() пуст → helper no-op.
void apply_world_fresh_idx(SharedEnvironment &env);

// Копия полного мира последнего тика (зеркалит active_world_metrics):
// get_world_tracker().current_world(). Пустой (tick=-1) при world.full_state OFF.
// Публичная точка доступа к трекнутому World; живого потребителя на флагмане пока нет.
[[nodiscard]] World current_world();

// ЕДИНАЯ точка декомпозиции env → World (физическая часть): tick + глобалы
// (action_cost, delay-бракет) + agents (физика по полям, staged-план, delay_age;
// delay_left=-1 — лениво у предикта; stop=false; task_id=-1). ЗАДАЧИ НЕ трогает —
// их заполняет observe_tick из TaskDataCache (capture) либо оставляет пустыми
// (предикт задачи не катает). Потребители: capture world.full_state и
// predict_states_after_action_cost_multitick (локальный World предиктора) —
// весь маршрут env→предсказание идёт ТОЛЬКО через World.
void build_world_agents_from_env(World &world, const SharedEnvironment &env,
                                 const std::vector<std::vector<::Action>> &staged,
                                 const std::vector<int> &delay_age);

} // namespace straple::bridge::detail

namespace straple {

// World/Agent (задача 59) живут в straple::bridge::detail, но солвер/шедулер исторически
// в namespace straple ссылались на них неквалифицированно (бывшие Robots/Robot). Вносим
// имена в straple, чтобы и straple::World, и неквалифицированный World резолвились у всех
// потребителей world.hpp — без отдельного шима.
using straple::bridge::detail::Agent;
using straple::bridge::detail::World;

} // namespace straple
