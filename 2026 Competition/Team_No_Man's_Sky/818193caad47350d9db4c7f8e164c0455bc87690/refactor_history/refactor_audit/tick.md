# Рефактор-аудит: tick planners (tick_dijkstra + tick_oppool + traffic_flow)

Область: `solution/src/planner/tick_dijkstra/`, `tick_oppool/`, `traffic_flow/`.
Особый фокус — дублирование `tick_dijkstra.cpp` ↔ `tick_oppool.cpp`.

Все идеи верифицированы по коду (открыт и прочитан каждый файл). Отсортировано по
убыванию impact, затем по возрастанию risk.

---

## TICK_DIJKSTRA и TICK_OPPOOL — почти полный дубль одного планера

- **Files:** весь `solution/src/planner/tick_dijkstra/tick_dijkstra.cpp` (2513 строк) ↔
  `solution/src/planner/tick_oppool/tick_oppool.cpp` (2130 строк);
  `tick_dijkstra.hpp` ↔ `tick_oppool.hpp`.
- **Category:** dedup / дублирование → общая база (CRTP base или shared helpers).
- **Impact:** high
- **Effort:** L
- **Risk:** high
- **Rationale:** два класса различаются только тем, КАК генерируются path-candidates
  внутри `try_plan_agent` (TD — A* по macro-edge state-graph, tick_dijkstra.cpp:713-1432;
  OPPOOL — enumerate op-pool sequences, tick_oppool.cpp:730-1070). Всё остальное —
  **байт-в-байт одинаковое**: `make_state_key` (TD:47 / OPPOOL:48), `encode_blocker`,
  `kBlockerNone/kBlockerMulti`, `action_to_char`, `log_level`, `infer_action_cost`,
  `node_cell`, `hm_dist`, `init_state`/`init_order`/`init_targets`, `reservation_owner_pos/edge`,
  `pad_path_to_horizon` (TD:589 / OPPOOL:606 — идентичны), `can_displace`,
  `add_path`/`remove_path` (TD:1434-1610 / OPPOOL:1073-1249 — идентичны), весь `solve()`
  (Idea9 in-primitive reuse, Pass-1 force-commit, Idea9-lite FREE reuse, Pass-2,
  Pass-3 loop, scoring, Idea8 deadlock, save-state, stats), `get_actions`,
  `get_action_horizon`, и обе `Struct Step`/`OpenEntry`/`VisitedRecord`/`*PrevState`.
  Дубль ~1900 строк логики. Любой багфикс/правка (напр. в add_path reservation модели)
  требует ручной синхронизации двух файлов — это и есть источник дрейфа (см. ниже:
  Pass-2 уже разъехался). Вынести общую часть в `TICK_PLANNER_BASE` с виртуальным/CRTP
  hook'ом `generate_candidates(r) -> paths` (или, минимально, общие свободные функции
  `make_state_key`/`encode_blocker`/`action_to_char` + общий `Step`/`PrevState` в
  отдельный `tick_common.hpp`).
- **How:** поэтапно. Шаг 1 (низкий риск, можно отдельно — см. след. идею): вынести
  чистые helper-функции и типы (`Step`, `make_state_key`, `encode_blocker`,
  `kBlocker*`, `action_to_char`, `log_level`-шаблон, `*PrevState`) в общий заголовок
  `planner/tick_common/tick_common.hpp`. Шаг 2 (крупно): поднять `init_*`,
  `reservation_owner_*`, `pad_path_to_horizon`, `add_path`/`remove_path`, `solve()`,
  `can_displace` в базовый класс, оставив в наследниках только `try_plan_agent`
  (candidate-generation). Из-за запрета локальной сборки и hot-path статуса — крупный
  шаг рискованный, делать под отдельный прогон через run_remote.sh с обязательным
  smoke-тестом (флагман не использует эти планеры, но они вызываются в bench/replay).

## Idea-8 deadlock force-rotate дублирует уже существующий shared-хелпер

- **Files:** `tick_dijkstra.cpp:2276-2403` и `tick_oppool.cpp:1912-2020` vs готовый
  `solution/src/planner/epibt/deadlock_force_rotate.hpp:43-161`
  (`compute_deadlock_force_rotate`).
- **Category:** dedup / «проверь, нет ли уже готового в проекте».
- **Impact:** high
- **Effort:** M
- **Risk:** medium
- **Rationale:** `deadlock_force_rotate.hpp` явно помечен «Idea 8 (портирована из
  TICK_DIJKSTRA)» и уже используется тремя планерами (EPIBTX_TICK, MSEPIBTX,
  MSEPIBTX_TICK). При этом TD и OPPOOL так и не перешли на него и держат свою
  inline-копию all-wait/per-agent-stuck детекции + smart CW/CCW выбора (~90 строк ×2).
  Это ровно тот дубликат утилиты, который правила проекта запрещают плодить. Бонус:
  shared-хелпер УЖЕ содержит исправление, которого НЕТ в inline-копиях — он требует
  валидный F-neighbour после поворота (`cw_F`/`ccr_F`, строки 130-143), иначе
  force-rotate заводит агента в primitive без продолжения. Inline-версии TD/OPPOOL
  (TD:2352-2365, OPPOOL:1989-2002) выбирают direction только по HM, без F-check →
  потенциально загоняют агента в тупиковую ориентацию. То есть это не только dedup,
  но и латентный багфикс.
- **How:** заменить inline-блоки на вызов `compute_deadlock_force_rotate(robots_,
  first_actions, state, 5, 100)`, где `first_actions` собрать из `first_action_`,
  а `DeadlockForceState` хранить в `*PrevState` (заменив `consec_all_wait`,
  `consec_wait_per_agent`, `last_forced_agent`). Для TD дополнительно сохранить
  синхронизацию `paths_[forced]` под R-primitive (TD:2377-2386) — это TD-specific
  пост-обработка после получения decision. ВНИМАНИЕ: F-neighbour-gate изменит
  поведение на edge-картах → проверить bench (simple-7/-8 dense) перед фиксацией.

## ~370 строк per-tick stats-инфраструктуры (TDStats/OPPoolStats) почти идентичны и не gated

- **Files:** `tick_dijkstra.cpp:66-385` (TDStats/TDStatsAccum + emit/absorb/atexit) и
  `tick_oppool.cpp:67-437` (OPPoolStats — то же самое).
- **Category:** dead/debug / dedup.
- **Impact:** medium
- **Effort:** M
- **Risk:** medium
- **Rationale:** обе структуры статистики (поля, `reset`, `*_emit_summary`,
  `*_emit_tick`, `*_absorb`, atexit-registrar) — посимвольный дубль, отличаются только
  именем env-переменной (`LORR_TD_STATS` / `LORR_OPPOOL_STATS`) и префиксом строки лога.
  Это ~740 строк отладочного кода на два файла. Код всегда компилируется (нет
  `#ifdef LORR_DEBUG` гейта вокруг структур), а вывод идёт через голый
  `std::fprintf(stderr, ...)` (TD: 22 вызова, OPPOOL: 13) в обход `DEBUG_LOG` из
  `utils/debug_log.hpp`. По §1 refactoring_patterns.md отладочный вывод должен идти
  через `DEBUG_LOG`, а тяжёлая debug-инфраструктура — быть zero-overhead в submission.
- **How:** вынести общий `TickPlannerStats` (структура + accum + emit/absorb) в
  `planner/tick_common/tick_stats.hpp`, параметризовав префиксом строки и env-именем.
  Эмиссию завести под `DEBUG_LOG` либо под `LORR_DEBUG`-гейт, чтобы submission-сборка
  (`-DLORR_DEBUG=OFF`) не тащила fprintf-простыни. Это дешевле, чем полный мердж
  планеров, и снимает половину дубля без касания hot-path логики.

## Stale-комментарий: Pass-2 в TD и OPPOOL описан одинаково, но реализован по-разному

- **Files:** `tick_dijkstra.cpp:2089-2106` (Pass-2 = cell-level `owner_initial_` marker,
  O(n)) vs `tick_oppool.cpp:1728-1753` (Pass-2 = per-tick WAIT-placeholder paths,
  O(n×T_max)).
- **Category:** comment / устаревший комментарий + код-дрейф.
- **Impact:** medium
- **Effort:** S
- **Risk:** low
- **Rationale:** это прямое доказательство дрейфа дубля. В TD Pass-2 переписан на
  «S1: cell-level marker вместо per-tick placeholder paths» (`owner_initial_[cell]=r`,
  и `accumulate_pos*` применяют marker — TD:892-958, поле `owner_initial_` в
  tick_dijkstra.hpp:76). В OPPOOL остался старый per-tick placeholder
  (`used_pos_[cell][t]=r` по всем t, paths_[r] хранит каждый WAIT-Step). При этом
  верхний комментарий solve() в обоих файлах и шапка Idea-9 идентичны и не упоминают
  расхождение. Источник истины — код; коммент про «Pass-2 placeholder» в TD теперь
  относится к удалённому поведению. По §7 — поправить, и заодно это маркер того, что
  OPPOOL не получил оптимизацию owner_initial_ (его chain-push для
  `blocker_via_owner_initial` ветки нет — OPPOOL:1033 ASSERT'ит `!paths_[k].empty()`,
  т.е. в OPPOOL blocker всегда имеет path; в TD есть отдельная owner_initial-ветка
  TD:1360-1378). Минимально — синхронизировать комментарии; при дедупликации (идея 1)
  расхождение исчезнет само.
- **How:** на короткой дистанции — обновить коммент Pass-2 в `tick_oppool.cpp:1728`
  («per-tick placeholder, O(n×T_max)») и в `tick_dijkstra.cpp:2089` чтобы каждый
  описывал свою реализацию; пометить, что owner_initial_-оптимизация есть только в TD.

## Лишние / перепутанные include заголовки контейнеров

- **Files:** `tick_dijkstra.cpp:15` (`#include <unordered_map>` — не используется,
  в файле только `std::unordered_set` для `closed`); `tick_oppool.cpp:17`
  (`#include <unordered_set>` — не используется, в файле только `std::unordered_map`
  для op-pool кэша); `tick_dijkstra.hpp:7` (`#include <array>` — TICK_DIJKSTRA не
  использует `std::array`, в отличие от TICK_OPPOOL, где `std::array<uint8_t,4>`
  реально нужен — oppool.cpp:389,824,836).
- **Category:** dead / чистота include.
- **Impact:** low
- **Effort:** S
- **Risk:** low
- **Rationale:** грепнул — в `tick_dijkstra.cpp` `unordered_map` встречается только в
  строке include; `closed` объявлен как `std::unordered_set<uint64_t>` (TD:782).
  В `tick_oppool.cpp` `unordered_set` — только в include; кэш op-pool это
  `std::unordered_map<uint32_t, ...>` (oppool:385). В `tick_dijkstra.hpp` `<array>`
  не нужен (header был, видимо, скопирован с oppool, где array есть). Лишние include
  замедляют компиляцию и вводят в заблуждение о зависимостях.
- **How:** убрать `<unordered_map>` из tick_dijkstra.cpp, `<unordered_set>` из
  tick_oppool.cpp, `<array>` из tick_dijkstra.hpp. Тривиально, но проверить сборкой
  через run_remote.sh (вдруг транзитивно тянулось).

## `node_dir` (TICK_DIJKSTRA) объявлен и определён только ради одного debug-fprintf

- **Files:** `tick_dijkstra.hpp:90` (объявление), `tick_dijkstra.cpp:497-499`
  (определение), единственное использование — `tick_dijkstra.cpp:754` внутри
  `if (log_level() >= 3)`.
- **Category:** dead / debug-only код в публичном API.
- **Impact:** low
- **Effort:** S
- **Risk:** low
- **Rationale:** `node_dir` — protected-метод класса, но вызывается ровно один раз и
  только в отладочном `fprintf` под `log_level()>=3`. В TICK_OPPOOL такого метода нет
  вовсе (oppool.hpp не объявляет node_dir). Держать метод в API только под debug-вывод
  — лишний шум; при сборке submission (без debug) он становится мёртвым. Если debug-
  вывод переведут на `DEBUG_LOG`/гейт (см. идею про stats), вызов можно инлайнить
  как `get_graph().get_pos(node).get_dir()`.
- **How:** либо инлайнить `get_graph().get_pos(start_node).get_dir()` прямо в
  fprintf и удалить метод; либо оставить, но это валидный кандидат на удаление при
  общей чистке debug-слоя.

## `const char *reason` + `std::strcmp` для выбора из двух вариантов

- **Files:** `tick_dijkstra.cpp:2312` (`const char *reason = nullptr;`),
  `2332`/`2345` (присвоение строкового литерала), `2390` (`std::strcmp(reason,
  "per_agent_stuck")`); зеркально `tick_oppool.cpp:1948,1968,1981,2007`. Тянет
  `#include <cstring>` (TD:12 / OPPOOL:13) ради единственного `strcmp`.
- **Category:** complexity / naming (магическая строка как enum).
- **Impact:** low
- **Effort:** S
- **Risk:** low
- **Rationale:** `reason` принимает ровно два значения ("per_agent_stuck" /
  "all_wait") и используется только для выбора, какой stats-счётчик инкрементировать.
  Сравнение строк через `strcmp` вместо bool/enum — и медленнее, и тащит `<cstring>`
  только ради этого. Строковый литерал-как-тег — анти-паттерн (магическое значение).
- **How:** заменить на `enum class ForceReason { None, PerAgentStuck, AllWait }` или
  простой `bool per_agent_stuck`. Тогда `<cstring>` уходит из обоих файлов (strcmp —
  единственный его потребитель). При дедупликации (идея 2) уедет вместе с Idea-8 в
  shared-хелпер.

## traffic_flow.cpp: отладочный вывод через голый `std::cerr`, а не `DEBUG_LOG`

- **Files:** `traffic_flow.cpp:14` (`#include <iostream>`), `:466-467` (init-timeout),
  `:531-538` (compute done full), `:655-662` (compute done incr).
- **Category:** debug → DEBUG_LOG (§1 refactoring_patterns.md).
- **Impact:** low
- **Effort:** S
- **Risk:** low
- **Rationale:** три `std::cerr << "[TFLOW] ..."` — это диагностический вывод о ходе
  compute (тайминги, dirty/rebuilt counts). По §1 он должен идти через `DEBUG_LOG(...)`
  из `utils/debug_log.hpp`: тогда в submission-сборке (`-DLORR_DEBUG=OFF`) он zero-
  overhead (аргументы — `std::chrono::duration<double>` и счётчики — не вычисляются),
  а сейчас формирование строки и поток в stderr происходят всегда. `DEBUG_LOG` уже
  введён в проекте — это прямой кандидат на замену. Заголовок `<iostream>` останется
  нужен (debug_log.hpp его и тянет), но прямые `std::cerr` уйдут.
- **How:** заменить три `std::cerr << ... << "\n"` на `DEBUG_LOG("[TFLOW] ...", var, ...)`
  (stream-style, один вызов на строку). После — проверить, нужен ли ещё прямой
  `#include <iostream>` (debug_log.hpp подключит транзитивно).
