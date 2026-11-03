# Рефакторинг-аудит области: executor (dispatch + policies)

Файлы: `solution/src/executor/` — `executor_dispatch.cpp` (4500 LOC),
`executor_*_policy.cpp/.hpp`, `executor_rolling_policy_common.cpp`,
`executor_trace.*`, `epibtx_series.hpp`, `predict_quality_sink.*`.

Все идеи верифицированы по коду (file:line). Отсортировано по убыванию impact,
внутри impact — по возрастанию risk.

NB по риску: компилировать локально нельзя (только `scripts/run_remote.sh build`),
поэтому правки, которые трогают тела hot-path функций (next_command/
process_new_plan/predict_resolve), помечены повышенным risk. Большинство идей
ниже — чисто механические extract-helper, no-op по поведению (байт-в-байт), их
risk низкий, но проверять сборку всё равно через run_remote.sh.

---

## Вынести move-дельты (`make_moves` / `int moves[4]`) в один shared helper

Files: executor_smart_policy.cpp:31, executor_lookahead_policy.cpp:16,
executor_micro_policy.cpp:15, executor_priority_tpg_policy.cpp:32,
executor_rolling_policy_common.cpp:289, executor_rolling_policy_common.cpp:413,
executor_rolling_policy_common.cpp:642

Category: dedup (общая — extract helper)

Impact: medium

Effort: S

Risk: low

Rationale: Дельты соседних клеток `{1, env->cols, -1, -env->cols}` (для 4
ориентаций E/S/W/N) написаны 7 раз: 4 идентичные функции `make_moves` (по одной
на policy-namespace) + 3 сырых `const int moves[4]` в rolling_common. Это
буквально один и тот же массив, размноженный copy-paste'ом. Любая правка
семантики ориентаций (которая в проекте маловероятна, но это «магический»
порядок) требует синхронной правки 7 мест — типичный источник рассинхрона.
Один общий helper документирует порядок ориентаций в одном месте.

How: Добавить `inline std::array<int,4> orientation_moves(const SharedEnvironment*)`
(или `straple::exec::make_moves`) в общий заголовок области — кандидат
`executor/executor.hpp` (он уже включается всеми policy) или новый
`executor/executor_geometry.hpp`. Заменить 4 локальных `make_moves` и 3 сырых
`moves[4]` на вызов общей функции. Поведение байт-в-байт (тот же массив),
поэтому no-op.

---

## Дедуплицировать inline `env_bool`/`env_int` в policy-файлах — переиспользовать существующий `rolling_executor::env_bool/env_int`

Files: executor_lookahead_policy.cpp:20, executor_lookahead_policy.cpp:33,
executor_micro_policy.cpp:19, executor_micro_policy.cpp:32,
executor_smart_policy.cpp:35 (smart_env_bool);
готовый публичный API — executor_rolling_policy.hpp:101-102 +
executor_rolling_policy_common.cpp:130-136 (thread-safe cached impl)

Category: dedup (общая — extract helper) / §3 runtime-config helpers

Impact: medium

Effort: S

Risk: low

Rationale: `env_bool`/`env_int` (парсинг `0/f/F/n/N` → bool и `stoi` с
try/catch) скопированы в lookahead (2 функции), micro (2 функции) и smart
(`smart_env_bool`). При этом в `executor_rolling_policy.hpp` уже ЭКСПОРТИРОВАН
публичный `rolling_executor::env_bool(name, default)` / `env_int(...)`, причём
его реализация в `executor_rolling_policy_common.cpp` ЛУЧШЕ локальных копий:
кэширует значение в `unordered_map<name→value>` под mutex'ом, поэтому `getenv`
дёргается ровно 1 раз на ключ (а локальные копии в lookahead/micro вызывают
`getenv` на КАЖДОЕ обращение, если не обёрнуты в свой `static const`). `grep`
показал 0 ссылок на `rolling_executor::env_bool` извне rolling — то есть готовая
утилита есть, но дублируется вместо переиспользования (нарушение «проверь, нет ли
готового» из CLAUDE.md).

How: Убрать локальные `env_bool`/`env_int`/`smart_env_bool` из lookahead/micro/
smart. Вызывать `rolling_executor::env_bool/env_int` (include уже тянется через
`executor/executor.hpp`). Семантика парсинга идентична (тот же `0/f/F/n/N`),
поэтому поведение не меняется; бонус — единый кэш и меньше `getenv` в hot-path
тех policy, где сейчас читается без своего `static`.

---

## Извлечь head-on swap pre-pass (edge-reservation детектор) в общий helper

Files: executor_lookahead_policy.cpp:198-233, executor_micro_policy.cpp:225-264,
executor_smart_policy.cpp:637-681, executor_rolling_policy_common.cpp:427-476

Category: dedup (общая — extract helper)

Impact: medium

Effort: M

Risk: medium

Rationale: Детектор head-on swap («i хочет FW в клетку, занятую j, у которого
противоположная ориентация и FW staged → higher-id STOP») повторён почти
дословно 4 раза. Тело идентично с точностью до источника `staged.front()`
(`env->staged_actions[i]` vs sim-локальный `staged[action_idx]`) и проверки
границ. Ключевая строка `(ori_i + 2) % 4 != ori_j` встречается в этих же 4
файлах. Дубль ~30 строк × 4 = ~120 строк; и это логика корректности (tie-break
по id) — рассинхрон между копиями = тонкий баг (один policy лечит swap, другой
нет).

How: Вынести функцию вида
`detect_head_on_swaps(const SharedEnvironment*, const moves[4],
const cell_occupant[], FrontAction front_fn, vector<char>& out_swap_blocked)`
в общий TU области (рядом с move-helper). Передавать `front_fn` лямбдой (для
micro — sim-локальный action_idx, для остальных — `staged.front()`). Четыре
call-site заменить на вызов. Risk=medium: затрагивает per-tick decision logic
во всех TPG-free policy; проверить, что cell_occupant строится одинаково (в
lookahead/smart/rolling — по `system_states`, в micro — по sim-позициям; helper
должен принимать готовый occupant + позиции/ориентации через провайдеры, а не
лезть в env сам). Можно сделать поэтапно (сперва 3 «system_states» копии).

---

## Дедуплицировать формулу `window_size` + clamp в один helper

Files: executor_smart_policy.cpp:202-207, executor_smart_policy.cpp:251-255,
executor_lookahead_policy.cpp:85-89, executor_lookahead_policy.cpp:105-109,
executor_micro_policy.cpp:76-80, executor_micro_policy.cpp:96-100,
executor_priority_tpg_policy.cpp:739-743, executor_priority_tpg_policy.cpp:780-784,
executor_rolling_policy_common.cpp:211-214, executor_dispatch.cpp:3971-3972

Category: dedup (общая — extract helper) / magic числа

Impact: medium

Effort: S

Risk: low

Rationale: Выражение
`window_size = min_planner_communication_time / (action_time * max_counter) + 1`
с последующим `if (window_size < 1) window_size = 1;` повторено 10 раз (каждый
policy: в `initialize` И снова в `process_new_plan` как fallback). Это
формула «сколько simulator-тиков покрывает один planning round» — её
определение должно быть в одном месте. Сейчас 10 копий с риском, что какую-то
поправят, а остальные нет (в smart два места уже расходятся: одно делает
`< 1`, fallback — `<= 0`). Деление потенциально на 0, если `action_time *
max_counter == 0` — единый helper позволит добавить guard в одном месте.

How: `inline int derive_window_size(const SharedEnvironment*)` в общем заголовке
области:
`return std::max(1, env->min_planner_communication_time /
std::max(1, env->action_time * env->max_counter) + 1);`
(обратить внимание: dispatch:3971 уже использует `std::max(1, ...)` в знаменателе
— это ПРАВИЛЬНЫЙ вариант, остальные 9 копий делят без guard'а; helper закрывает
потенциальный div-by-zero UB). Заменить 10 мест. Поведение совпадает там, где
знаменатель > 0 (всегда в реальных конфигах), но единообразно.

---

## Свести россыпь inline env-flag-ридеров в dispatch к общему `parse_bool_env`/`parse_int_env`

Files: executor_dispatch.cpp:1003, :1074, :1132, :1985-1994, :2015-2024,
:2042-2051, :2117-2126, :2207-2216, :2223-2232, :2260-2269, :2284-2290 (примерно),
:3410-3413, :4284-4290; готовый прототип — utils/config.cpp:176 `parse_bool_env`

Category: §3 (runtime-config) / dedup

Impact: medium

Effort: M

Risk: low

Rationale: В dispatch ~19 раз повторяется идиома чтения bool-флага из env
(`p != nullptr && p[0] != '\0' && (p[0] != '0' || p[1] != '\0')`), каждый раз
обёрнутая в свой `static bool inited/enabled` блок (5-9 строк на флаг). Плюс
несколько int-ридеров через `std::atoi`. В `utils/config.cpp:176` уже есть
`parse_bool_env(name, fallback)` (полноценный: trim + case-insensitive +
warning на не-bool), но он лежит в anonymous namespace config.cpp и не
экспортирован — поэтому dispatch переизобретает урезанную версию 19 раз.
Это прямой случай §3 («конфигурацию читай единым helper'ом») + дубль ~120 строк.

How: Экспортировать из `utils/config.hpp` тонкий публичный
`straple::env_flag(const char* name, bool fallback)` и `env_int_or(name, def)`
(реализация — переиспользовать существующий `parse_bool_env`/`parse_int_env`,
просто снять anonymous-namespace и объявить в заголовке). В dispatch заменить
~19 `static bool ...()` геттеров на однострочные
`static const bool x = straple::env_flag("LORR_...", false);`. Это много мелких
изоморфных правок (по одной на флаг), поэтому effort=M, но каждая тривиальна и
поведение то же. Не трогать флаги, которые читают НЕ bool семантику (пороги
`_DIV`/`_REJ` — там atoi, для них отдельный int-helper).

---

## `0x9E3779B97F4A7C15ULL` (golden-ratio hash) → именованная `constexpr`

Files: executor_priority_tpg_policy.cpp:942, :948, :949

Category: const (constexpr вместо magic) / naming

Impact: low

Effort: S

Risk: low

Rationale: Magic-константа splitmix/golden-ratio множителя `0x9E3779B97F4A7C15`
зашита трижды в random-tie-break хеше. Без имени читателю неясно, что это и
почему именно она; три копии легко рассинхронизировать (опечатка в одной цифре
сломает воспроизводимость tie-break, тихо). Именованная `constexpr` документирует
назначение и гарантирует одинаковое значение во всех трёх местах.

How: В anonymous namespace priority_tpg добавить
`constexpr uint64_t kGoldenRatioHash = 0x9E3779B97F4A7C15ULL;` и заменить три
литерала. No-op по поведению.

---

## Извлечь дублирующийся reset transient-полей predicted_states (counter/current_action/delay)

Files: executor_lookahead_policy.cpp:158-162, executor_micro_policy.cpp:147-151,
executor_smart_policy.cpp:540-544, executor_priority_tpg_policy.cpp:1172-1176,
executor_priority_tpg_policy.cpp:1183-1187, executor_dispatch.cpp:1330-1334,
executor_dispatch.cpp:3994-3998, executor_dispatch.cpp:4112-4116

Category: dedup (общая — extract helper)

Impact: low

Effort: S

Risk: low

Rationale: Цикл «обнулить counter.count / current_action=NA / delay.inDelay=0 во
всех predicted-State перед возвратом из process_new_plan» повторён 8 раз
(каждый policy + DefaultExecutor + micro-pipeline + test-disabled путь). Это
один и тот же инвариант («planner следующего раунда должен видеть чистый
predicted без in-flight движения»). Дубль мелкий, но семантически связанный:
если инвариант изменится (добавится новое transient-поле State), легко
пропустить одну из 8 копий.

How: `inline void clear_transient_fields(std::vector<::State>& states)` (или
для одного State) в общем заголовке. Заменить 8 циклов. No-op.

---

## `[executor_staged]` debug-вывод через голый `std::cerr` → `DEBUG_LOG`

Files: executor_rolling_policy_common.cpp:253-277, :323-330, :336-346
(гейт `LORR_EXECUTOR_DEBUG_STAGED`, см. load_debug_from_env)

Category: §1 (отладочный вывод → DEBUG_LOG)

Impact: low

Effort: M

Risk: low

Rationale: Блок диагностики staged-actions печатает ~10 строк через прямой
`std::cerr << ...` (паттерн §1 явно называет это антипаттерном). Сейчас он
gated рантайм-флагом `LORR_EXECUTOR_DEBUG_STAGED`, а не compile-time — то есть
в submission-сборке (`LORR_DEBUG=OFF`) код всё равно остаётся в бинарнике и
проверяет env. Перевод на `DEBUG_LOG` даёт zero-overhead в submission
(аргументы не вычисляются) и единый формат логов с остальным проектом.

How: ВНИМАНИЕ к семантике гейта: `DEBUG_LOG` гейтится compile-time `LORR_DEBUG`,
а текущий блок — рантайм-`LORR_EXECUTOR_DEBUG_STAGED` (нужен на benchmark.py-
сборке, где LORR_DEBUG=ON, для выборочной трассировки). Поэтому НЕ просто
`std::cerr` → `DEBUG_LOG`, а: обернуть весь блок в `if (LORR_DEBUG активен)`
(compile) и внутри использовать `DEBUG_LOG(...)` со stream-стилем, сохранив
рантайм-гейт `dbg.staged_log` как условие. Либо, если рантайм-выборочность не
нужна, заменить целиком на `DEBUG_LOG`. Требует решения, поэтому effort=M.
Альтернатива (если выборочность важна) — оставить как есть и не считать
багом: это уже env-gated диагностика, близкая к exec_trace по природе.

---

## `static const bool cap_enabled` глубоко внутри двойного цикла → поднять из тела

Files: executor_smart_policy.cpp:344 (внутри `for timestep { for i { if(...){...}}}`)

Category: complexity / читаемость

Impact: low

Effort: S

Risk: low

Rationale: `static const bool cap_enabled = smart_staging_cap_enabled();` объявлен
в самой глубокой точке двух вложенных циклов + `if`. Функционально корректно
(function-local static инициализируется один раз), но читателю это выглядит как
«читаем env на каждой итерации», и проверять приходится дважды. Поднятие в
начало функции (рядом с другими `const bool ...` флагами, как сделано для
`keep_prev_staged` на :294) убирает когнитивную нагрузку и выравнивает стиль с
соседними флагами этой же функции.

How: Перенести `const bool cap_enabled = smart_staging_cap_enabled();` и
производный `cap_limit` (если он не зависит от `i` — а он зависит только от
`window_size`, известного до цикла) к остальным флагам в начало
process_new_plan. В цикле оставить только `if (size < cap_limit) push_back`.
No-op по поведению.

---

## Дедуплицировать DEFAULT-trace классификацию GO/STOP-reason (общая с SmartExecutor trace)

Files: executor_dispatch.cpp:240-335 (trace_default_next_command),
executor_smart_policy.cpp:704-818 (trace-блок в SmartExecutor::next_command)

Category: dedup (общая — extract helper)

Impact: low

Effort: M

Risk: low

Rationale: Логика построения `cell_occupant` + per-agent классификация причины
(`go_fw`/`go_wait`/`go_rotation`/`staged_empty`/`out_of_bounds`/
`rotation_invalid`/...) + агрегаты `go_count/stop_count/fw_blocked/
empty_staged_count` практически совпадает между `trace_default_next_command`
(dispatch) и trace-блоком внутри `SmartExecutor::next_command`. Различие —
наличие доступа к TPG (smart пишет `tpg_front`, default ставит -2). ~90 строк
дублируются. Оба пишут одинаковый NDJSON через `exec_trace::log_robot/log_tick`.

How: Вынести `emit_per_agent_trace(env, agent_command, moves, tpg_or_null)` в
`executor_trace.cpp` (или соседний helper TU), параметризовав доступ к
tpg_front через optional-провайдер (nullptr → -2). Smart и default зовут общую
функцию. Risk=low (код активен только при `LORR_EXECUTOR_TRACE`, на hot-path
flagship — no-op через `exec_trace::enabled()`), но это observability-код, не
корректность, поэтому impact=low. Effort=M из-за разной формы доступа к tpg.

---

## Заметка (не идея): commit-guard и compile-guard'ы — НЕ трогать

`DefaultExecutor::process_new_plan` (executor_dispatch.cpp:3980-4001) делает
локальный reset counter/current_action/delay в обход unmodifiable
`default_planner/default_executor.cpp` — это намеренный bugfix в модифицируемом
файле (см. комментарий :3982-3992), НЕ дубль для удаления. `std::fprintf(stderr,
"[exec_trace] ...")` в executor_trace.cpp:43,50 — инфраструктурные сообщения
самого trace-модуля (аналог логирования utils/debug_log), не отладочный вывод
для §1. Глобальные `g_micro_prev_*` (dispatch:402-406) и
`g_simulator_staged_ptr` (:390) — намеренный side-channel/persistent-state для
STEP/MICRO pipeline (подробно объяснено в комментариях), переводить в члены
класса рискованно (завязано на singleton-природу Executor) — не трогать без
явной задачи.
