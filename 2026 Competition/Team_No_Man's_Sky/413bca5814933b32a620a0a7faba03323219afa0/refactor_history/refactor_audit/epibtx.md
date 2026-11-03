# Refactor audit — planner/epibtx

Область: `solution/src/planner/epibtx/` (epibtx.cpp, pepibtx.cpp, *_lns*, *_micro*, *_tick*, *_snapshot*).

Замечание о контексте: бОльшая часть файла — намеренно гейченный экспериментальный
код (env-кнобы, «байт-в-байт flagship при λ=0», подробные комментарии). Поэтому
крупных «перепиши hot-path» идей мало — они дают высокий risk и низкий безопасный
выигрыш. Ниже — верифицированные по коду находки, отсортированы по impact ↓, затем
risk ↑.

Отдельно: голый `fprintf(stderr,...)` в epibtx.cpp (48 шт.) почти весь сидит внутри
**runtime-env-гейтов** (`g_epibtx_debug_trace`, `wr_active`, `diag_stats_enabled()`,
`opsel_stats_enabled()`). Это НЕ кандидаты на `DEBUG_LOG`: `DEBUG_LOG` гейчен
compile-флагом `LORR_DEBUG` (off в submission) и не вычисляет аргументы — перевод
сломал бы env-управляемость и semantics (паттерн §1 vs §4). Поэтому общая идея
«cerr→DEBUG_LOG» здесь НЕ предлагается; только точечные дедупы/мёртвый код.

---

## Удалить мёртвую функцию two_phase_enabled()

- **Files:** solution/src/planner/epibtx/epibtx.cpp:195-204
- **Category:** dead (refactoring_patterns.md §6)
- **Impact:** medium
- **Effort:** S
- **Risk:** low
- **Rationale:** `two_phase_enabled()` объявлена в анонимном namespace и НИГДЕ не
  вызывается (grep по всему `solution/src/` даёт ровно одно вхождение — само
  определение, epibtx.cpp:195). Логику `LORR_EPIBTX_TWO_PHASE` фактически читает
  отдельная лямбда `n_phases` на epibtx.cpp:2766-2771 (`getenv("LORR_EPIBTX_TWO_PHASE")`
  напрямую), так что функция полностью замещена и осиротела. Это `[[nodiscard]]`
  функция без `[[maybe_unused]]` → потенциальный `-Wunused-function` и лишний шум
  при чтении (создаёт ложное впечатление, что TWO_PHASE гейтится через неё).
- **How:** удалить определение `two_phase_enabled()` целиком (epibtx.cpp:190-204,
  вместе с предшествующим комментарием «Fix I: Two-phase build»). Поведение
  `n_phases`-ветки не меняется. Грепнуть `two_phase_enabled` ещё раз = 0 ссылок.

## Вынести дублированный opsel-stats (enabled-gate + лог) в общий хелпер

- **Files:** solution/src/planner/epibtx/epibtx.cpp:217-295, solution/src/planner/epibtx/pepibtx.cpp:26-68, solution/src/planner/epibtx/epibtx_tick.cpp:22-64
- **Category:** dedup
- **Impact:** medium
- **Effort:** M
- **Risk:** low
- **Rationale:** `opsel_stats_enabled()` (читает `LORR_STRAPLE_OP_SELECT_STATS`) и
  `log_opsel_stats_if_enabled(considered, accepted, multi_skip)` скопированы
  байт-в-байт в трёх TU; единственное отличие — строковый литерал `planner=EPIBTX` /
  `PEPIBTX` / `EPIBTX_TICK` (epibtx.cpp:284, pepibtx.cpp:57, epibtx_tick.cpp:53).
  Это ~50 строк × 3 одинакового кода с одинаковыми cum-аккумуляторами; правка
  формата лога/имени env придётся синхронно в трёх местах (риск рассинхрона).
- **How:** создать `solution/src/planner/epibtx/epibtx_diag.hpp/.cpp` (или
  расширить существующий общий util) с `bool epibtx_opsel_stats_enabled()` и
  `void log_epibtx_opsel_stats(const char *planner_name, uint64_t considered,
  uint64_t accepted, uint64_t multi_skip)`. Каждый planner зовёт с
  `"EPIBTX"`/`"PEPIBTX"`/`"EPIBTX_TICK"`. cum-счётчики держать как `static` внутри
  хелпера (поведение «накопление по всем планерам» приемлемо — в одном прогоне
  активен один planner; при желании сохранить per-planner — отдельный
  `static std::map<std::string,...>`). Снять три локальных копии.

## Хойстить get_config().planner.epibt.depth из условий hot-loop в локальный const

- **Files:** solution/src/planner/epibtx/epibtx.cpp:542,1155,1161,1211; solution/src/planner/epibtx/pepibtx.cpp:111,272,307
- **Category:** perf
- **Impact:** low
- **Effort:** S
- **Risk:** low
- **Rationale:** В `get_used`/`add_path`/`remove_path` (обоих планеров — самый
  горячий путь, зовётся миллионы раз за тик в push-chain) граница цикла —
  `get_config().planner.epibt.depth`, т.е. на КАЖДОЙ итерации делается вызов
  `get_config()`. `get_config()` (utils/config.cpp:442) возвращает ссылку на
  function-local `static config::Config` → каждый вызов несёт thread-safe-static
  guard-проверку (acquire-load инициализационного флага) + индирекцию, и компилятор
  не вправе её соптимизировать сам. Соседние функции области УЖЕ хойстят это
  (`collect_conflicts` epibtx.cpp:1345 `const uint32_t total_depth = ...`;
  `cleanup_used_via_prev_paths` epibtx.cpp:2102) — т.е. это и консистентность стиля,
  и микро-выигрыш в hot-path, а не голая микрооптимизация.
- **How:** в начале каждой из перечисленных функций добавить
  `const uint32_t total_depth = get_config().planner.epibt.depth;` и заменить
  условие на `depth < total_depth`. Семантика идентична (depth фиксирован на тик).
  Без изменения логики → безопасно даже без локальной сборки.

## Дедуп reserve_skipped_full: общий обход «vertex + 6 forward-edges по op-пути»

- **Files:** solution/src/planner/epibtx/epibtx.cpp:2204-2230, solution/src/planner/epibtx/pepibtx.cpp:540-566; родственный обход также в get_used/add_path/remove_path/collect_conflicts/cleanup_used_via_prev_paths
- **Category:** dedup
- **Impact:** low
- **Effort:** M
- **Risk:** medium
- **Rationale:** Лямбда `reserve_skipped_full` (force-or-skip заполнение
  used_pos/used_edge по op-пути с 6 directed-edges при FORWARD) идентична в EPIBTX и
  PEPIBTX (и третья per-tick версия в epibtx_tick.cpp:425). Тот же скелет обхода
  («идём depth по poses_path/nodes_path; на FORWARD берём get_forward_edges6(prev_node),
  пропуская edge_id==0; prev_node=to_node») повторяется в этих файлах ~6 раз с
  мелкими вариациями колбэка (check / set / journal). Это самый растиражированный
  паттерн области.
- **How:** ввести шаблонный walker (по аналогии с `for_each_reservation` в
  epibtx_tick.cpp:127, который уже это решает для tick-варианта):
  `template<class VertexFn, class EdgeFn> void for_each_path_slot(const Robots&,
  uint32_t r, uint32_t desired, uint32_t depth, VertexFn, EdgeFn)`. `get_used`/
  `add_path`/`remove_path`/`reserve_skipped_full`/`collect_conflicts` передают свои
  колбэки. RISK medium: это hot-path и инлайн критичен — нужна проверка через
  run_remote.sh build, что компилятор инлайнит шаблон (иначе регрессия). Делать
  осторожно, по одному планеру, держа diff обратимым.

## Заменить локальный atype_char на проектный action_to_char

- **Files:** solution/src/planner/epibtx/epibtx.cpp:148-156 (def), epibtx.cpp:162 (использование в op_to_string)
- **Category:** dedup
- **Impact:** low
- **Effort:** S
- **Risk:** low
- **Rationale:** `atype_char(ActionType)` (epibtx.cpp:148) — локальная копия
  маппинга ActionType→символ, который уже есть в проекте: `action_to_char(ActionType)`
  объявлен в `environment/action_model.hpp:17` и используется в этом же файле
  (epibtx.cpp:3164 `s += action_to_char(a)` в лямбде `op_to_str` — ровно тот же
  паттерн, что `op_to_string` строит через `atype_char`). Дубликат утилиты (нарушает
  «проверь, нет ли готового» из CLAUDE.md). Отличие сигнатур: `atype_char` →
  `const char*` ("F"/"?"), `action_to_char` → `char` ('F'); для построения строки
  `s += ...` оба годятся.
- **How:** удалить `atype_char` (epibtx.cpp:148-156); в `op_to_string` (epibtx.cpp:158-164)
  заменить тело на `for (const auto a: op) s += action_to_char(a);` (как уже сделано
  в `op_to_str` на 3158-3167 — заодно эти два локальных op→string хелпера можно
  свести к одному). Включить `<environment/action_model.hpp>` если не подтянут
  транзитивно. NB: `action_to_char` для неизвестного значения может возвращать
  иной символ, чем `atype_char`'s "?" — в debug-выводе непринципиально, но стоит
  свериться с реализацией в operations.cpp.

## Дедуп recompute_order_and_power (ordering + robot_power) между планерами

- **Files:** solution/src/planner/epibtx/epibtx.cpp:2003-2044, solution/src/planner/epibtx/pepibtx.cpp:417-444, solution/src/planner/epibtx/epibtx_tick.cpp:382-410
- **Category:** dedup
- **Impact:** low
- **Effort:** M
- **Risk:** medium
- **Rationale:** Базовый расчёт `order` (stable_sort по priority asc → weight →
  `power=(max_weight-weight)/max_weight`, обнуление для disable, `power*power`,
  финальный stable_sort по (power,id) desc) идентичен в трёх классах. EPIBTX-версия
  доп. содержит `robot_power_exponent` map-gate (epibtx.cpp:2023-2038) и
  STUCK_TIE_BREAK (2046-2076); PEPIBTX/EPIBTX_TICK — чистая база. ~25 строк ядра ×3.
- **How:** вынести ядро в свободную функцию `compute_order_and_power(const Robots&,
  std::vector<uint32_t>& order, std::vector<double>& power)` в общий util области;
  EPIBTX навешивает свои exponent/tiebreak поверх результата. RISK medium: классы не
  имеют общего базового слоя для order/power (каждый держит свои поля), плюс это
  влияет на порядок обработки (корректность solve) — нужна верификация через
  run_remote.sh, что выход байт-в-байт совпадает с текущим.

## Прокомментировать/убрать narrowing size_t→int32_t в max_weight

- **Files:** solution/src/planner/epibtx/epibtx.cpp:2015, solution/src/planner/epibtx/pepibtx.cpp:429, solution/src/planner/epibtx/epibtx_tick.cpp:395
- **Category:** const
- **Impact:** low
- **Effort:** S
- **Risk:** low
- **Rationale:** `const int32_t max_weight = robots.size() + 1;` — `robots.size()`
  это `size_t`, `+1` в `size_t`, затем неявное narrowing в `int32_t`. Для домена
  (N ≤ ~10K агентов) переполнения нет, но это implicit signed/unsigned narrowing,
  который ловится `-Wconversion` и слегка маскирует тип. Рядом `weight` —
  `std::vector<int32_t>`, и `(max_weight - weight[r])` смешивает знаковость с
  индексами-`uint32_t` в цикле. Чисто читаемость/чистота типов, не баг.
- **How:** сделать тип явным и осмысленным: `const int32_t max_weight =
  static_cast<int32_t>(robots.size()) + 1;` (или `int32_t` → понятная граница).
  Тривиально, поведение не меняется.
