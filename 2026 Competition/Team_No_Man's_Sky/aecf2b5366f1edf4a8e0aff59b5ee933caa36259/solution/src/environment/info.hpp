#pragma once

#include <cstdint>
#include <ostream>
#include <string>


namespace straple {

enum class MapType : uint8_t {
    RANDOM,
    CITY,
    GAME,
    WAREHOUSE,
    SIMPLE,
    ROOM,
    MAZE,
    IRON_HARVEST,

    NUM
};

// Числовые значения ЗАКРЕПЛЕНЫ явно: static_cast<int>(PlannerType) сериализуется
// в metrics.planner_type / out.json / CSV — нумерация должна оставаться сопоставимой
// с историческими прогонами. Дырки — от удалённых экспериментальных планеров
// (EPIBTX_TICK-линейка, MSEPIBTX_TICK-форк, PMSEPIBTX_LNS4..9, TICK_OPPOOL);
// их код удалён 2026-07-02 (refactor_history/2026-07-02_oop_refactor/), история — в git.
enum class PlannerType : uint8_t {
    DEFAULT = 0,
    PIBT = 1,        // pibt
    CAUSAL_PIBT = 2, // causal pibt
    PIBT_TF = 3,     // pibt + trafficflow
    EPIBT = 4,       // epibt
    EPIBT_LNS = 5,   // epibt + lns
    PEPIBT_LNS = 6,  // parallel epibt + lns
    EPIBTX = 7,
    EPIBTX_LNS = 8,
    PEPIBTX_LNS = 9, // Многопоточный EPIBTX: MT-постройка раундами по priority-order до
                     // сходимости (0 строго-улучшающих коммитов за раунд), затем MT-LNS
                     // до end_time. K воркеров кооперативно улучшают ОДНО общее состояние
                     // (push-chain в thread-local overlay, commit с валидацией base-значений
                     // под mutex). K<=1 → EPIBTX_LNS::solve(). Движок — solution/src/planner/
                     // pepibtx/pepibtx_lns2.hpp (класс PEPIBTX_LNS2, do_lns_phase=true).
    EPIBTX_MICRO = 10, // EPIBTX для per-tick режима с inheritance of operations
                       // между тиками (warm-start desires из прошлого тика).
                       // См. solution/src/planner/epibtx_micro/epibtx_micro.hpp.
    PEPIBTX_MICRO_LNS = 11, // Параллельный EPIBTX_MICRO: N потоков на per-tick budget,
                            // каждый запускает EPIBTX_MICRO с perturbed seed,
                            // master выбирает best score, сохраняет winner's
                            // desires для inheritance следующего тика.
    MSEPIBTX = 14, // multi-step EPIBTX: used_pos/used_edge размером min_plan_steps + op_len,
                   // скользящее окно по step ∈ [0, min_plan_steps), резервации копятся
                   // (см. solution/src/planner/msepibtx/msepibtx.hpp).
    MSEPIBTX_LNS = 17, // MSEPIBTX + per-step LNS внутри основного скользящего окна
                       // (LNS-цикл вызывается после build-phase каждого step через
                       // protected virtual hook on_step_after_build, см.
                       // solution/src/planner/msepibtx/msepibtx_lns.hpp).
    MSEPIBTX_LNS2 = 18, // MSEPIBTX + post-solve single-agent destroy/repair LNS
                        // (см. solution/src/planner/msepibtx/msepibtx_lns2.hpp).
                        // С iter4 поддерживает multi-agent destroy через
                        // env LORR_LNS2_K (default 1). При K>=2 atomic
                        // destroy/repair K окон на last_step.
    MSEPIBTX_LNS3 = 19, // MSEPIBTX_LNS (per-step LNS) + post-solve multi-agent
                        // destroy на last_step. См.
                        // solution/src/planner/msepibtx/msepibtx_lns3.hpp.
    PMSEPIBTX_LNS = 20, // Параллельная (портфолио) обёртка над MSEPIBTX_LNS:
                        // N потоков с разными seed, выбор лучшего по cur_score.
                        // См. solution/src/planner/msepibtx/pmsepibtx_lns.hpp.
                        // N задаётся LORR_THREADS (см. utils/config).
    PMSEPIBTX_LNS2 = 21, // Drop-in: PMSEPIBTX_LNS с MSEPIBTX_LNS3 внутри
                         // (per-step LNS + post-solve multi-agent destroy K=2).
    PMSEPIBTX_LNS3 = 22, // Heterogeneous portfolio: 50% потоков MSEPIBTX_LNS3,
                         // 25% MSEPIBTX_LNS2, 25% MSEPIBTX_LNS — разные стратегии
                         // покрывают разные регионы пространства решений.
    TFOG_PIBT = 29, // Traffic-Flow-Optimised Guided PIBT, чистая реализация
                    // в solution/src/planner/tfog_pibt/ (HM-based heuristic, своя
                    // flow + Frank-Wolfe + Causal PIBT с backtracking).
    TFOG_EPIBT = 30, // Тот же TFO-pipeline (Frank-Wolfe прогон в начале планинга),
                     // но вместо Causal PIBT внутри multi-step rollout запускается
                     // EPIBT-solver. Frank-Wolfe прогревает flow/guide paths, EPIBT
                     // выдаёт action_horizon[epibt_depth] напрямую через World API.
    TFOG_EPIBTX = 31, // Аналог TFOG_EPIBT, но внутри multi-step rollout вызывается
                      // EPIBTX-solver (см. solution/src/planner/epibtx/epibtx.hpp) с
                      // более точной моделью ресурсов (направленные edge-id) вместо
                      // обычного EPIBT.

    TICK_DIJKSTRA = 32, // Per-tick A* planner для micro-pipeline. Каждый агент
                        // строит путь через state-graph (node × primitive × progress × tick)
                        // с 4 atomic выборами (wait_1 / start_F / start_R_CW / start_R_CCW).
                        // Chain push встроен в A* через state.blocker (agent_id чьи
                        // reservations пройдём — single conflict, multi обрубается).
                        // См. solution/readme/planners/tick_dijkstra.md.

    EPIBTX_ASTAR = 34, // = EPIBTX (рекурсия build_impl под копирку), но кандидат-операции
                       // build_impl перебирает через A* ВНУТРИ рекурсии (видя текущие
                       // used_pos/used_edge), а не из статического пула robot_desires.
                       // См. solution/src/planner/epibtx_astar/epibtx_astar.hpp.

    EPIBTX2 = 35,  // = EPIBTX (рекурсия build_impl под копирку), но с параметризуемой
                   // моделью КОЛЛИЗИЙ: на глубинах depth >= collide_from_depth агент
                   // вправе занять ресурс, уже занятый другим (без push), получая
                   // телескопический штраф в score за каждую пару-коллизию; на
                   // глубинах < collide_from_depth — строгий запрет + рекурсивный
                   // push, как EPIBTX. collide_from_depth/penalty/edges — env-knobs
                   // LORR_EPIBTX2_* (default = только последний шаг).
                   // См. solution/src/planner/epibtx2/epibtx2.hpp.

    EPIBTX2_LNS = 36, // EPIBTX_LNS с взведённой моделью коллизий EPIBTX2: LNS максимизирует
                      // cur_score, в который входит телескопический штраф коллизий →
                      // оптимизирует throughput И коллизии совместно.
                      // См. solution/src/planner/epibtx2_lns/epibtx2_lns.hpp.

    PEPIBTX = 38, // Многопоточный plain EPIBTX: только MT-постройка раундами по
                  // priority-order до сходимости (тот же движок, что PEPIBTX_LNS, но
                  // без LNS-фазы — do_lns_phase=false). K<=1 → EPIBTX::solve(). Движок —
                  // solution/src/planner/pepibtx/pepibtx_lns2.hpp.

    // 39 (EPIBTX4) — удалён на main (planning-29, negative close); ординал не
    // переиспользуется, чтобы сериализованные CSV/out.json остались сопоставимы.

    NUM = 40
};

enum class SchedulerType : uint8_t {
    DEFAULT,
    GREEDY,
    MULTI_GREEDY,
    HUNGARIAN_GREEDY,
    TOPK_HUNGARIAN_GREEDY,
    SSP_GREEDY,
    LNS,
    LNS2,
    COMPONENT_TOPK_HUNGARIAN, // TOPK_HUNGARIAN_GREEDY + load-balancing по нарисованному
                              // графу компонент (ComponentField, слой "components"
                              // GG-редактора): маршрут каждой закоммиченной пары
                              // агент+задача проецируется в рёбра графа, кандидаты
                              // штрафуются на lambda·Σ load/capacity своего пути.
                              // См. solution/src/scheduler/hungarian/component_topk_scheduler.hpp.

    NUM
};

enum class GraphGuidanceType : uint8_t {
    DISABLE,   // нейтральный GG (guidance off); явный LORR_LOAD_GG всё равно грузит файл
    ENABLE,    // авто: файл guidance_graphs/<map>.txt если есть, иначе программный
    FILE,      // всегда из файла (auto-path / LORR_LOAD_GG); нет файла → нейтральный
    PROGRAM,   // всегда программно (GraphGuidance(map_type, map)); auto-path игнорируется,
               // но ЯВНЫЙ LORR_LOAD_GG имеет приоритет и перетирает PROGRAM (bridge)

    NUM
};

// Поле per-cell множителей приоритета агентов (PriorityField) — отдельная от
// GraphGuidance структура с зеркальными режимами; при FILE/ENABLE читается из
// ТОГО ЖЕ guidance_graphs/<map>.txt (PRIORITY-блок после GG-блока).
enum class PriorityFieldType : uint8_t {
    DISABLE,   // нейтральное поле (все множители 1.0)
    ENABLE,    // авто: guidance_graphs/<map>_priority.txt, затем PRIORITY-блок
               // guidance_graphs/<map>.txt, иначе программный построитель
    FILE,      // только из файла (те же auto-paths / LORR_LOAD_PRIORITY_FIELD); нет блока → нейтрально
    PROGRAM,   // программно (PriorityField(map_type, map): WAREHOUSE — перекрёстки
               // туннелей ×LORR_PRIORITY_FIELD_INTERSECTION_MULT + T-junctions
               // ×LORR_PRIORITY_FIELD_TEE_MULT); файлы игнорируются

    NUM
};

enum class ExecutorType : uint8_t {
    DEFAULT,    // starter-kit src/Executor.cpp behaviour via DefaultPlanner::execute_*
    ROLLING,    // solution/src/executor/executor_rolling_policy_common.cpp with rolling defaults
    CHAIN_PUSH, // same common TU with aggressive chain-push config
    SMART,      // solution/src/executor/executor_smart_policy.cpp — multi-step-aware clone of
                // DefaultPlanner::execute_* c tpg invariant asserts, принимает multi-step
                // plans от bridge без crash'а и даёт throughput >= DEFAULT.
                // См. solution/src/executor/executor_smart_policy.hpp.
    LOOKAHEAD,  // solution/src/executor/executor_lookahead_policy.cpp — без TPG-pre-reservation.
                // process_new_plan просто стейджит plan в staged. next_command каждый тик
                // решает GO/STOP через cell-occupant collision detection (без зависимости от
                // multi-step pre-reservation). Идея: TPG-pre-reservation хорош когда planner
                // отдает multi-step план, но плох когда single-step intent (DEFAULT/TFOG).
    MICRO,      // solution/src/executor/executor_micro_policy.cpp — full window-MCP в next_command.
                // Каждый тик делает короткую симуляцию вперёд по staged_actions (window=3..5
                // тиков), решает GO/STOP с учётом будущих коллизий. Idea B4 из improve_executor.md.
    SMART_CHAIN, // SMART executor с принудительно включённым chain-MCP в process_new_plan
                 // (внутренний fixed-point chain-pop в MCP-симуляции). Атакует root cause
                 // empty_staged'а (45% per tick): MCP отбрасывает 30-37% агентов до пустого
                 // staged каждый planning round. Chain-MCP позволяет агентам в chain'е
                 // продвигаться в одном subtick'е → больше agents pass MCP → меньше empty.
                 // Эквивалент `LORR_EXECUTOR=SMART LORR_EXECUTOR_CHAIN_MCP=1`, но без env.
                 // См. improve_executor.md::Сессия 2026-05-04 #2 для root cause analysis.
    SMART_ADAPT, // SMART executor с adaptive window_size: для больших N (1500+) увеличиваем
                 // window до 5-7 чтобы MCP успевала продвинуть chain'ы за subtick'и (без
                 // chain-MCP). Малое N (≤200) — default window. Эквивалент LORR_EXECUTOR=SMART
                 // LORR_EXECUTOR_ADAPTIVE_WINDOW=1.
    SMART_BEST,  // Combo: chain-MCP + adaptive window. Идея — длинный window даёт MCP
                 // больше subtick'ов, chain-MCP внутри каждого subtick'а пропускает chain'ы.
    PRIORITY_TPG, // solution/src/executor/executor_priority_tpg_policy.cpp — PIBT-style на
                  // executor-стадии. Каждый next_command(tick) пере-собирает таблицу
                  // резерваций с нуля; агенты сортируются по приоритету (близость к цели,
                  // длина staged-плана, anti-starvation age, delay penalty); greedy GO/STOP
                  // в этом порядке с проверкой taken_cell + taken_edge swap. Лечит
                  // head-of-line blocking в DEFAULT/SMART TPG, когда впереди в очереди
                  // delay-stuck агент. Идея B5 из executor/improve.md (2026-05-07).
                  // Prefix-invariant сохраняется: только GO/STOP, staged_actions не трогаем.

    NUM
};

// Микро-планировщик внутри executor::next_command. По умолчанию (DISABLE)
// executor только дёргает GO/STOP по уже спланированному `staged_actions`.
// Главный planner запускается раз в planCommTimeLimit (≈ десятки–сотни мс), и
// между его вызовами агент исполняет «старый план», даже если соседи
// успели поменять расклад. C ENABLE executor каждый тик прогоняет жадный
// 1-step lookahead по HM и перезаписывает первый элемент staged_actions[i],
// если найдено действие, которое снижает расстояние до цели И не вступает в
// конфликт с уже принятыми решениями (cell-reservation per tick). Аналогия —
// «больше FPS принятия решений»: главный planner задаёт стратегию, executor —
// тактику тик-в-тик. См. todo.md §8.5.
//
// ВАЖНО: для combined-трека нужен `--disableStagedActionValidation` (бенч-флаг
// `--combined-mode`), потому что в Execution-треке Simulator проверяет, что
// staged_actions остаётся префиксом previous + plan, а micro-planner это
// инвариант нарушает (см. validate_staged_actions_prefix в src/Simulator.cpp).
// PlannerMode — три концепции запуска planner'а. Тип алгоритма (PlannerType:
// EPIBT/EPIBTX/MSEPIBTX/...) выбирается отдельно через `--planners`. PlannerMode
// определяет КОГДА и ОТКУДА запускается этот планировщик:
//
//   DEFAULT — главный bridge::plan_paths_impl запускает раз в
//             min_planner_communication_time (десятки тиков), результат
//             уходит в Simulator::staged_actions через стандартный pipeline
//             (DefaultPlanner::execute_process_new_plan / TPG).
//
//   STEP    — bridge возвращает пустой план; executor вызывает планировщик
//             каждые action_cost тиков (на каждом step boundary).
//             См. next_command_step_planner в executor_dispatch.cpp.
//
//   TICK    — bridge возвращает пустой план; executor вызывает планировщик
//             КАЖДЫЙ тик (тот же pipeline, что раньше был MICRO_PLANNER=ENABLE).
//             См. next_command_micro_planner.
//   SYNC_STEP — то же что STEP, но БЕЗ async pipeline (worker thread).
//             На step boundary executor вызывает next_command_micro_planner
//             синхронно прямо в main thread. Никакого busy-wait, никакого
//             cold-start fallback'а, никакого warm-up. Каждый boundary —
//             свежий solve. Используется как baseline для async (sanity check)
//             и как площадка для multi-thread clustering внутри inner solver'а.
//
//   LEAD_STEP — интерполяция между SYNC_STEP и STEP по «lead-time» X тиков
//             (LORR_STEP_LEAD_TICKS, X ∈ [0, action_cost]). Async worker
//             запускается за X тиков ДО boundary (на тике boundary−X), получает
//             состояние агентов, предсказанное на X тиков вперёд (к boundary),
//             и планирует горизонт на этот boundary — как STEP, но с бюджетом
//             ~X·action_time вместо action_cost·action_time и с более точным
//             (короче-предсказанным) снапшотом. X=0 ≡ SYNC_STEP (синхронный
//             solve на факте boundary); X=action_cost ≡ STEP (launch на прошлом
//             boundary, предсказание на весь период). Мотивация: дать solver'у
//             больше времени, чем у SYNC_STEP (~move_time_limit), сохранив
//             близкое к SYNC качество входных данных. См.
//             next_command_step_planner / launch_async_step_solve_after_guard.
//
// Env: LORR_PLANNER_MODE=DEFAULT|STEP|SYNC_STEP|TICK|LEAD_STEP. Дефолт —
// kDefaults (utils/config.hpp): STEP, плюс per-test оверрайды на SYNC_STEP
// (см. test_config_override).
enum class PlannerMode : uint8_t {
    DEFAULT,
    STEP,
    SYNC_STEP,
    TICK,
    LEAD_STEP,

    NUM
};

// Где исполняется task-scheduler:
//   DEFAULT    — синхронно в planner-потоке, делит plan-бюджет (текущее поведение).
//   BACKGROUND — отдельный фоновый поток непрерывно считает расписание на снапшоте
//                env (без жёсткого TL); верхний уровень только публикует снапшот и
//                забирает последнее готовое расписание. Аналог STEP у planner.
enum class SchedulerMode : uint8_t {
    DEFAULT,
    BACKGROUND,

    NUM
};

// Идентификаторы тестов для per-test config override (см.
// solution/src/utils/config.hpp::test_config_override и
// solution/readme/problem/test_system.md). Тест определяется по
// (MapType, map_name, agents, action_cost):
//   - single-test карты (одна карта = один тест) → map-only, без action_cost
//     (eval-robust): random→RAND, game→ORZ, iron→IRON, city→BOS, а simple/tunnel
//     делят MapType::SIMPLE и разводятся по map_name (подстрока "tunnel" →
//     TUNNEL, иначе → SIMPLE; "tunnel" — реальное имя карты/домена/сценариев);
//   - multi-test карты → по action_cost: warehouse→FULFILL_A/B/C, room→ROOM_A/B,
//     maze→MAZE_A/B (это РАЗНЫЕ тесты с разным оптимумом конфига). У room/maze
//     любой НЕ-эталонный фингерпринт (team-size sweep'ы room-/maze-example_*) →
//     общий ROOM / MAZE-тест (не отдельный A/B). У warehouse общего теста нет —
//     не совпавший фингерпринт делает FAILED_ASSERT.
// Карта известна, но фингерпринт не лёг ни в эталон, ни в общий тест (warehouse,
// либо map_type == NUM) — infer_test_type делает FAILED_ASSERT (запрос
// пользователя: «не запускать стек со случайным конфигом»). UNDEFINED остаётся
// только как pre-init sentinel «тест ещё не определён» (get_test_type() до
// первого инференса).
enum class TestType : uint8_t {
    FULFILL_A,
    FULFILL_B,
    FULFILL_C,
    ROOM_A,
    ROOM_B,
    ROOM,
    RAND,
    MAZE_A,
    MAZE_B,
    MAZE,
    SIMPLE,
    TUNNEL,
    IRON,
    ORZ,
    BOS,
    UNDEFINED,

    NUM
};

// ==================================

std::string map_type_to_string(MapType type);

// Parse a string token to enum. Unknown / empty token → ::NUM (sentinel), not
// an exception — callers that want to validate decide what to do. Used e.g. by
// shared_env_bridge to read LORR_PLANNER / LORR_SCHEDULER / LORR_GUIDANCE env
// vars and fall back on the utils/config.hpp default on miss.
MapType string_to_map_type(const std::string &str);

std::string planner_type_to_string(PlannerType type);

PlannerType string_to_planner_type(const std::string &str);

std::string scheduler_type_to_string(SchedulerType type);

SchedulerType string_to_scheduler_type(const std::string &str);

std::string graph_guidance_type_to_string(GraphGuidanceType type);

GraphGuidanceType string_to_graph_guidance_type(const std::string &str);

std::string priority_field_type_to_string(PriorityFieldType type);

PriorityFieldType string_to_priority_field_type(const std::string &str);

std::string executor_type_to_string(ExecutorType type);

ExecutorType string_to_executor_type(const std::string &str);

std::string planner_mode_to_string(PlannerMode mode);

PlannerMode string_to_planner_mode(const std::string &str);

std::string scheduler_mode_to_string(SchedulerMode mode);

SchedulerMode string_to_scheduler_mode(const std::string &str);

std::string test_type_to_string(TestType type);

TestType string_to_test_type(const std::string &str);

// Определить тест по (MapType, map_name, agents, action_cost). map_name нужен,
// чтобы развести simple и tunnel, делящие MapType::SIMPLE. Single-test карты
// определяются map-only; multi-test (warehouse/room/maze) — по action_cost.
// Если карта известна, но фингерпринт не совпал ни с одним тестом — делает
// FAILED_ASSERT (НЕ возвращает UNDEFINED). См. solution/readme/problem/test_system.md.
TestType infer_test_type(MapType map_type, uint32_t agents, uint32_t action_cost, const std::string &map_name);

// Потоковый вывод enum'ов печатает ИМЯ значения (PlannerType::EPIBTX_LNS → "EPIBTX_LNS")
// поверх готовых *_to_string. Нужен для LOG(...)/DEBUG_LOG — ADL находит их по типу аргумента.
inline std::ostream &operator<<(std::ostream &output, MapType value) { return output << map_type_to_string(value); }
inline std::ostream &operator<<(std::ostream &output, PlannerType value) { return output << planner_type_to_string(value); }
inline std::ostream &operator<<(std::ostream &output, SchedulerType value) { return output << scheduler_type_to_string(value); }
inline std::ostream &operator<<(std::ostream &output, GraphGuidanceType value) { return output << graph_guidance_type_to_string(value); }
inline std::ostream &operator<<(std::ostream &output, PriorityFieldType value) { return output << priority_field_type_to_string(value); }
inline std::ostream &operator<<(std::ostream &output, ExecutorType value) { return output << executor_type_to_string(value); }
inline std::ostream &operator<<(std::ostream &output, PlannerMode value) { return output << planner_mode_to_string(value); }
inline std::ostream &operator<<(std::ostream &output, SchedulerMode value) { return output << scheduler_mode_to_string(value); }
inline std::ostream &operator<<(std::ostream &output, TestType value) { return output << test_type_to_string(value); }

// ==================================

MapType &get_map_type();

// Глобальный кэш текущего теста — выставляется bridge'ом один раз после
// определения map_type / num_of_agents / max_counter (см.
// solution/src/bridge/shared_env_bridge.cpp::straple_initialize). До первого
// вызова возвращает TestType::UNDEFINED.
//
// Используется для per-test fallback'ов через is_test_enabled() из
// utils/config.hpp.
TestType &get_test_type();

// Wall-время ОДНОРАЗОВОЙ фазы build backend (HM precompute + graph/GG + operations),
// выполняемой под std::call_once в ensure_backend ДО первого solve. Ставится там,
// читается сериализатором метрик (src/motion_metrics.cpp) →
// metrics.planner.<type>.backend_build_time_ms. Отличать от per-solve preprocess
// (clear() каждый boundary — metrics.planner.<type>.preprocess_time_ms_avg): это
// одноразовая инфраструктурная стоимость, не входящая в бюджет тика. Header-only
// inline с function-local static → единый экземпляр во всех TU (C++17). 0 до set.
[[nodiscard]] inline double &planner_backend_build_time_ms() {
    static double v = 0.0;
    return v;
}

} // namespace straple

