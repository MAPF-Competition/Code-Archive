# Refactor audit — область `bridge` (`solution/src/bridge/`)

Просмотрены целиком: `shared_env_bridge.hpp` (89), `shared_env_bridge_internal.hpp`
(150), `signal_backtrace.hpp` (22), `signal_backtrace.cpp` (202),
`shared_env_bridge.cpp` (706), `bridge_action_convert.cpp` (212),
`bridge_state_convert.cpp` (271), `bridge_logging.cpp` (383).

Каждая идея верифицирована по коду (открыто тело функции, проверены
вызовы/ссылки грепом по всему `solution/src`). Сортировка: по убыванию impact,
затем по возрастанию risk.

Общая оценка: область в целом аккуратная. Хелперы все живые (грепнул
`temp_grid_from_shared_env`, `action_model_agent_size`,
`delay_prefix_ticks_from_state`, `log_geo_snapshot` и др. — у каждого есть
caller в `planner_dispatch.cpp`). `signal_backtrace.cpp` — корректный
async-signal-safe код (ручной `write_dec`/`write_all`, без аллокаций в
обработчике), трогать не нужно. Проверил подозрение на off-by-one в
`sync_hm_targets` (`target_1based >= map_size`): `Map::get_size()` возвращает
`rows*cols+1` (1-based, слот 0 не используется — `map.cpp:18`), значит проверка
`>= rows*cols+1` корректно оставляет `1..rows*cols` — это НЕ баг. Реальные
находки ниже: дублирование тяжёлого include-блока, голый отладочный `cerr` вместо
`DEBUG_LOG`, дубль конвертера экшенов, мёртвые include и внутренняя видимость
одной функции.

---

## Мёртвый тяжёлый include-блок планировщиков в трёх converter/logging TU

- **Files:** `solution/src/bridge/bridge_action_convert.cpp:26-56`,
  `solution/src/bridge/bridge_state_convert.cpp:52-82`,
  `solution/src/bridge/bridge_logging.cpp:26-56` (по 31 `#include <planner/...>`
  в каждом).
- **Category:** мёртвый код / гигиена include (§6 refactoring_patterns).
- **Impact:** high
- **Effort:** S
- **Risk:** low
- **Rationale:** все четыре `.cpp` области несут БАЙТ-В-БАЙТ одинаковый блок из 31
  `#include <planner/...>` (весь EPIBT / EPIBTX / MSEPIBTX / PMSEPIBTX_LNS2..9 /
  pibt / causal_pibt / tfog / traffic_flow / operations_map семейства). Но из
  трёх «лёгких» TU НИ ОДИН не ссылается на эти типы: грепнул
  `EPIBT|MSEPIBTX|PMSEPIBTX|PIBT|OperationsMap|init_operations|TrafficFlow|CausalPIBT`
  — в `bridge_action_convert.cpp` и `bridge_logging.cpp` совпадений ноль, в
  `bridge_state_convert.cpp` единственное `EPIBTX` — это слово в комментарии
  (строка 22), не код. Эти TU используют только лёгкие типы (`::State`, `Plan`,
  `Robot`, `Graph`, `HeuristicMatrix`, `ActionType`, `Position`). Каждый из ~30
  planner-заголовков сам тянет тяжёлые шаблоны LNS/operation-search — это десятки
  тысяч строк, парсящихся в трёх TU впустую при каждой сборке (а локально
  компилировать нельзя — каждая лишняя минута билда бьёт по циклу через
  `run_remote.sh`). `pmsepibtx_lns2..9` — девять почти одинаковых тяжёлых
  заголовков; держать их в логгере экшенов нет причины. Реально planner-headers
  нужны только `shared_env_bridge.cpp` (там `planner_is_epibt_family`/`ensure_backend`
  дёргают `init_operations`/`OperationsMap`).
- **How:** в трёх лёгких TU удалить весь блок `#include <planner/...>` и оставить
  ровно те заголовки, что нужны: `bridge_state_convert.cpp` —
  `environment/{graph,heuristic_matrix,map,position,robot,action_model}.hpp` +
  `environment/info.hpp`; `bridge_action_convert.cpp` — то же минус hm +
  `environment/action_model.hpp` (ActionModelWithRotate не нужен здесь — проверить);
  `bridge_logging.cpp` — `States.h`/`SharedEnv.h`/`ActionModel.h` + лёгкие
  environment-хедеры. Сборку прогнать через `run_remote.sh` (по include-graph
  может вылезти транзитивная зависимость — добавить явно). Заодно это §6/§7:
  устранить копипасту include между TU.

## Голый отладочный `std::cerr` под env-флагами → `DEBUG_LOG`

- **Files:** `solution/src/bridge/bridge_logging.cpp` (23 `std::cerr`: блоки
  `log_curr_vs_system_if_debug` 193-211 под `LORR_STRAPLE_DEBUG_STATE`,
  `log_fw_geo_line` 228-287 + `log_geo_snapshot` 299-332 под
  `LORR_STRAPLE_BRIDGE_GEO_LOG`, `log_wait_replacements_if_enabled` 371-380 под
  `LORR_STRAPLE_WAIT_REPLACE_STATS`); `solution/src/bridge/bridge_state_convert.cpp:157-159`
  (`clamp_cell_index` под `LORR_STRAPLE_STATE_CLAMP_LOG`); диагностические
  one-time-баннеры в `shared_env_bridge.cpp:195-198, 228-230, 356-359, 449-450,
  483-486, 626-631, 642-644, 656-658`.
- **Category:** отладочный вывод → `DEBUG_LOG` (§1 refactoring_patterns).
- **Impact:** medium
- **Effort:** M
- **Risk:** low
- **Rationale:** это ровно антипаттерн §1 — «прямой `std::cerr` для отладки,
  обёрнутый в разрозненные флаги (`LORR_STRAPLE_DEBUG_STATE`,
  `LORR_STRAPLE_BRIDGE_GEO_LOG`, `LORR_STRAPLE_WAIT_REPLACE_STATS`,
  `LORR_STRAPLE_STATE_CLAMP_LOG`)». Соседние TU той же подсистемы УЖЕ переведены:
  `planner_dispatch.cpp` и `scheduler_dispatch.cpp` печатают debug через
  `DEBUG_LOG(...)` (проверено грепом — `planner_dispatch.cpp:94-153`,
  `scheduler_dispatch.cpp:196`). Перевод даёт: единый формат логов, zero-overhead
  в submission (`-DLORR_DEBUG=OFF` разворачивает в `((void)0)`, аргументы не
  вычисляются — сейчас же `env_flag("LORR_STRAPLE_*")` дёргает `getenv` каждый
  planning-tick даже когда логи не нужны, см. `log_curr_vs_system_if_debug:179`,
  `log_geo_snapshot:292`, вызываемые из `plan_paths_impl`), и убирает россыпь
  отладочных env-флагов. `DEBUG_LOG` принимает переменное число аргументов и
  печатает `std::vector` как `[a,b,c]` — стрим-строки вида
  `std::cerr << a << b << "\n"` ложатся в один вызов.
- **How:** заменить `std::cerr << ... << "\n"; std::cerr.flush();` на
  `DEBUG_LOG(...)` (он сам добавляет `\n`; явный `flush` не нужен). Для
  env-gated-блоков можно оставить внешнюю проверку `if (env_flag(...))` (это
  per-flag selection поверх общего `LORR_DEBUG`), но сам вывод — через
  `DEBUG_LOG`. **Исключения — НЕ трогать:** error-сообщения перед `std::exit(1)`
  (`shared_env_bridge.cpp:415, 430, 439, 465` — `LORR_LOAD_GG`/`LORR_DUMP_GG`
  fatal-пути) и `warning` про невалидный `LORR_STRAPLE_MAP_TYPE` (216): это
  операционные сообщения, они обязаны печататься и в submission-сборке (иначе
  процесс молча упадёт с exit(1) без диагностики). `#include <utils/debug_log.hpp>`
  добавить в эти TU.

## Дубль конвертера ActionType → `::Action`: `straple_actions_to_lorr` повторяет `straple_action_type_to_lorr`

- **Files:** `solution/src/bridge/bridge_action_convert.cpp:140-165`
  (`straple_actions_to_lorr`) и `:178-191` (`straple_action_type_to_lorr`).
- **Category:** дублирование → reuse helper (Б).
- **Impact:** medium
- **Effort:** S
- **Risk:** low
- **Rationale:** `straple_action_type_to_lorr` (178-191) — канонический
  поэлементный конвертер: `FORWARD→FW, ROTATE→CR, COUNTER_ROTATE→CCR, WAIT→W,
  default→W`. `straple_actions_to_lorr` (140-165) внутри цикла вручную
  переписывает ТУ ЖЕ switch-таблицу с тем же маппингом. Два источника правды для
  одного соответствия: если в straple добавят новый `ActionType` (или поменяют
  маппинг CR/CCR), легко поправить один switch и забыть второй — получится тихое
  расхождение между векторным и скалярным путём. Это hot-path-конвертер, но замена
  на вызов уже существующей функции в теле цикла нулевая по перфу (та же ветка,
  inline-кандидат).
- **How:** тело цикла `straple_actions_to_lorr` свести к
  `out[ui] = (i < (int)at.size()) ? straple_action_type_to_lorr(at[ui]) : W;`.
  Switch удалить. Маппинг сохранится байт-в-байт (default уже `W` в обоих).

## Неиспользуемые стандартные include в converter-TU (`<atomic>`, `<type_traits>` и пр.)

- **Files:** `solution/src/bridge/bridge_state_convert.cpp:13-14, 87-100`
  (`<atomic>`, `<type_traits>`, плюс `<random>`, `<filesystem>`, `<fstream>`,
  `<chrono>`, `<climits>`, `<limits>`); `solution/src/bridge/bridge_action_convert.cpp:13-14`
  (`<atomic>`, `<type_traits>`, `<unordered_set>`, `<climits>`, `<limits>`,
  `<chrono>`); `solution/src/bridge/bridge_logging.cpp:13-14`
  (`<atomic>`, `<type_traits>`, `<random>`, `<filesystem>`, `<fstream>`,
  `<chrono>`, `<climits>`, `<limits>`).
- **Category:** мёртвый код / гигиена include (§6).
- **Impact:** low
- **Effort:** S
- **Risk:** low
- **Rationale:** грепнул фактические (не-include) использования: ни в одном из
  трёх TU нет `std::atomic` / `is_same`/`decay`/`enable_if`. `<random>`,
  `<filesystem>`, `<fstream>` реально нужны ТОЛЬКО `bridge_action_convert.cpp`
  (там `temp_grid_from_shared_env:95-119` использует `fs::`, `std::mt19937`,
  `std::ofstream`) — в `state_convert` и `logging` их нет (0 использований).
  `<unordered_set>` нужен `bridge_logging.cpp` (4 использования) и НЕ нужен
  `action_convert` (там его нет). Эти заголовки — копипаста единого «шапочного»
  блока из `shared_env_bridge.cpp`, разъехавшаяся по всем TU. `<atomic>`/
  `<type_traits>` тяжеловаты для нулевого использования. Гигиена include + чуть
  быстрее парсинг каждого TU.
- **How:** в каждом TU оставить ровно нужное: `state_convert` — убрать `<atomic>`,
  `<type_traits>`, `<random>`, `<filesystem>`, `<fstream>` (оставить `<algorithm>`
  для `std::clamp/min/max`, `<string>`, `<vector>`, `<cstdint>`, `<cstdlib>` для
  `strtol`/`getenv`); `action_convert` — убрать `<atomic>`, `<type_traits>`,
  `<unordered_set>`; `logging` — убрать `<atomic>`, `<type_traits>`, `<random>`,
  `<filesystem>`, `<fstream>`. Лучше делать одним заходом с идеей №1 (там же
  чистится planner-блок). Проверить сборкой через `run_remote.sh`.

## `log_fw_geo_line` — TU-локальная функция без анонимного namespace

- **Files:** `solution/src/bridge/bridge_logging.cpp:214-288` (определение),
  используется только на `:312` и `:325` внутри того же файла.
- **Category:** видимость символов / гигиена (Б; смежно §6).
- **Impact:** low
- **Effort:** S
- **Risk:** low
- **Rationale:** `log_fw_geo_line` объявлена как обычная функция в
  `namespace straple::bridge::detail` (не в анонимном namespace, не `static`), но
  в публичный `shared_env_bridge_internal.hpp` НЕ вынесена (грепнул — её там нет) и
  вызывается исключительно из `bridge_logging.cpp`. Все остальные TU-локальные
  хелперы этого файла (`forward_neighbor_linear`, `action_name`,
  `parse_agent_id_list_env`, `wait_repl_stats_enabled`) корректно лежат в
  анонимном `namespace {` (78-176). `log_fw_geo_line` из него выпала — она
  получает внешнюю линковку зря: загрязняет символьную таблицу и теоретически
  конфликтует по имени с одноимённым символом в другом TU при будущем рефакторе.
- **How:** перенести определение `log_fw_geo_line` внутрь анонимного
  `namespace { ... }` этого файла (или пометить `static`). Поведение не меняется —
  оба вызова в том же TU.

## Многократное `robots[static_cast<uint32_t>(i)]` в `fill_robots_from_roll` — ввести ссылку

- **Files:** `solution/src/bridge/bridge_state_convert.cpp:192-269`
  (`fill_robots_from_roll` — выражение `robots[static_cast<uint32_t>(i)]`
  повторяется ~20 раз).
- **Category:** читаемость / лишние повторы индексации (Б).
- **Impact:** low
- **Effort:** S
- **Risk:** low
- **Rationale:** в теле цикла одна и та же запись `robots[static_cast<uint32_t>(i)].<field>`
  повторяется ~20 раз (строки 203-265: `.pos`, `.node`, `.move_phase`,
  `.primitive_progress`, `.primitive_duration`, `.in_delay`, `.delay_prefix_ticks`,
  `.task_id`, `.priority`, `.target`, `.targets` × несколько веток). Это шумно,
  тяжело читается, и каждое обращение тащит `static_cast<uint32_t>(i)` в исходнике
  (компилятор-то соптимизирует, но глазами — мусор). Один `Robot &robot =
  robots[static_cast<uint32_t>(i)];` в начале тела цикла превращает всё в
  `robot.pos = ...` — короче и яснее, заодно гарантирует, что во всех ветках
  пишется ровно тот же объект. Это не hot-path-микрооптимизация (поведение и
  кодоген идентичны) — чисто читаемость.
- **How:** в начале `for`-тела (после `const ::State &st = ...`) добавить
  `Robot &robot = robots[static_cast<uint32_t>(i)];` и заменить все
  `robots[static_cast<uint32_t>(i)]` на `robot`. Аналогично можно ввести
  `const uint32_t target_cell = static_cast<uint32_t>(cell + 1);` (используется в
  нескольких ветках, строки 203/219/229/237/244).
