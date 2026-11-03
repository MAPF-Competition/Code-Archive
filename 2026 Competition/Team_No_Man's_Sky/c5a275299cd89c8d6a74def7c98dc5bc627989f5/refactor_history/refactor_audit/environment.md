# Refactor audit — area: environment

Область: `solution/src/environment/` (heuristic_matrix, graph_guidance, graph, map,
position, guidance_map, info, dynamic/partition heuristic matrices, movement_heatmap).

Каждая идея верифицирована по коду (file:line). Сортировка: по убыванию impact,
затем по возрастанию risk.

---

## env_u32() — внешняя линковка + дубль канонических config-парсеров

- **Files:** `solution/src/environment/graph_guidance.cpp:20-31` (+ ~30 вызовов в том же файле, 139..713); канонические парсеры — `solution/src/utils/config.cpp:151` (`parse_positive_uint_env`), `:208` (`parse_nonneg_uint_env`)
- **Category:** dedup / compile-guard-vs-config (runtime-config §3) / correctness
- **Impact:** medium
- **Effort:** S
- **Risk:** low
- **Rationale:** `env_u32` объявлен как свободная функция в `namespace straple` БЕЗ `static` и БЕЗ анонимного namespace (проверено: в `.hpp` не объявлена, grep по дереву — только в graph_guidance.cpp). Это внешняя линковка → если в любом другом TU появится `straple::env_u32` с тем же прототипом — ODR-нарушение/коллизия линкера, тихо или громко. При этом это ещё и параллельная реализация уже существующего `parse_nonneg_uint_env` из `utils/config.cpp` (тот же `strtoul` + fallback на ошибке парсинга), нарушая правило «не плоди дубликаты». Канонические парсеры в config.cpp — `static` (анон-linkage), а этот — нет.
- **How:** Минимум-риск: пометить `env_u32` `static` (или завернуть в анонимный namespace в этом файле) — убирает внешнюю линковку, поведение не меняется. Лучше: заменить тело на вызов `parse_nonneg_uint_env` (он уже public в `utils/config.hpp`? проверить экспорт; если static — поднять в hpp), чтобы единый парсер env-uint жил в одном месте. Все `LORR_GG_*` — экспериментальные tuning-env (не submission-флагман), так что семантика «fallback при пустом/битом значении» сохраняется.

## Дублирование вектора направлений kDr/kDc = {0,1,0,-1}/{1,0,-1,0}

- **Files:** `solution/src/environment/heuristic_matrix.cpp:66-67, 124-125, 305-306, 469-470, 602-603, 870-871, 1027-1028` (7× в одном файле); те же литералы в `partition_dynamic_heuristic_matrix.cpp:58-59, 137-... (kDr/kDc)` и `graph_guidance.cpp:683-684, 819-820 (kDx/kDy)`
- **Category:** dedup / magic-numbers
- **Impact:** medium
- **Effort:** S
- **Risk:** low
- **Rationale:** Один и тот же 4-связный offset-вектор скопирован дословно 7 раз только в heuristic_matrix.cpp (и ещё в двух соседних файлах). Это и шум, и риск рассинхрона при правке (поменяли порядок dir в одном месте — забыли в шести). Все семь идентичны (E,S,W,N order). Семантика совпадает с `DirectionType` (EAST=+col, SOUTH=+row, WEST=-col, NORTH=-row) из `action_model.hpp:21-26`.
- **How:** Вынести один раз: `inline constexpr std::array<int32_t,4> kDirRow{0,1,0,-1};` и `kDirCol{1,0,-1,0}` в namespace-scope (можно прямо в `environment/position.hpp` рядом с `DIRECTIONS_NUM`, либо в анонимный namespace heuristic_matrix.cpp для одного файла). Заменить локальные `static constexpr int32_t kDr[4]=...` на ссылку на общий массив. Логика не меняется — чистая дедупликация литералов.

## Голый std::cerr для диагностики → DEBUG_LOG

- **Files:** `solution/src/environment/heuristic_matrix.cpp` (28 вызовов `std::cerr`: 239, 442, 447, 542, 550, 593, 729, 741-752, 818-841 (внутри print()), 945, 952, 1006, 1023, 1708, 1721, 1731, 1735, 1747, 1756, 1768, 1808, 1811); `partition_dynamic_heuristic_matrix.cpp` (5: 387, 527, 530, 535, 537)
- **Category:** debug→DEBUG_LOG (refactoring_patterns §1)
- **Impact:** medium
- **Effort:** M
- **Risk:** low
- **Rationale:** Весь вывод `[HM] ...`, `[DHM-CMP] ...`, `[HM] BlockPDB validate ...` — это диагностика построения/валидации (build-time backend selection, BlockPDB diag, DHM comparison), не функциональный stdout. Паттерн §1 прямо требует переводить остаточный отладочный `std::cerr` на `DEBUG_LOG(...)` (`utils/debug_log.hpp` подтверждён: stream-style, gated `LORR_DEBUG`, в submission разворачивается в no-op без вычисления аргументов). Сейчас в submission-сборке (`-DLORR_DEBUG=OFF`) эти строки всё равно печатаются и тратят I/O, тогда как DEBUG_LOG дал бы zero-overhead.
- **How:** Заменить `std::cerr << a << b << "\n";` → `DEBUG_LOG("[HM] ...", a, b);` (DEBUG_LOG сам добавляет перевод строки). Для многострочных блоков (BlockPdbGapStats::print, init_hm backend-печать) — по одному DEBUG_LOG на строку. Диагностики под env-гейтами (`LORR_HM_BLOCKPDB_VALIDATE`, `LORR_DHM_COMPARE`) можно оставить на cerr ИЛИ тоже перевести — но они и так default-off, так что приоритет на «горячую» backend-печать в init_hm/конструкторе. Включить `<utils/debug_log.hpp>`, убрать `<iostream>` если больше не нужен (см. ниже).

## Дублированный блок «seed-from-center + BFS-distance» в set_room и set_maze

- **Files:** `solution/src/environment/graph_guidance.cpp:648-709` (set_room) и `:784-845` (set_maze)
- **Category:** dedup / complexity
- **Impact:** medium
- **Effort:** M
- **Risk:** low
- **Rationale:** ~62 строки почти дословно совпадают: (1) `cx_init/cy_init = center`, спиральный поиск ближайшей валидной клетки если центр — стена (656-674 ≈ 791-809); (2) 4-связный BFS-distance от seed с `kUnreached=-1`, `kDx/kDy`, `max_dist` (677-709 ≈ 813-845). Единственная разница — что потом делается с `dist[]` (room штрафует по far_peak с пропуском wall-row/col; maze — только wait-bump). Любой баг в seed-fallback или BFS надо чинить в двух местах.
- **How:** Вынести приватный хелпер `std::vector<int32_t> bfs_dist_from_center(int32_t &max_dist) const` (или свободную функцию, принимающую rows/cols/Position-валидатор) в graph_guidance.cpp, возвращающий `dist[]` и `max_dist`. set_room и set_maze зовут его и применяют свой per-cell штраф. Снимает ~55 строк дубля, оставляет map-специфичную логику штрафа раздельной.

## set_iron / set_game snake-loop = точный вызов set_grid(P,OK,1,1)

- **Files:** `solution/src/environment/graph_guidance.cpp:113-130` (set_iron), `:202-219` (set_game); эталон `set_grid(...)` `:67-93`
- **Category:** dedup
- **Impact:** medium
- **Effort:** S
- **Risk:** medium
- **Rationale:** Snake-loop в set_iron и set_game побайтово воспроизводит тело `set_grid(penalty, ok, 1, 1)`. Проверено: при `row_sections=col_sections=1` в set_grid `flip = (x*1/rows)&1 == 0` для всех x<rows, поэтому `x_odd = x&1` — ровно как `if (x & 1)` в set_iron/set_game. Т.е. обе функции = `set_grid(IRON_PENALTY, IRON_OK, 1, 1)` / `set_grid(GAME_PENALTY, GAME_OK, 1, 1)` + (для game) density-bumps. Дубль ~18 строк × 2. set_maze НЕ сюда (там `flip = x>=rows/2` — другой паттерн, не сводится к set_grid).
- **How:** В set_iron заменить ручной двойной цикл на `set_grid(IRON_PENALTY, IRON_OK, 1, 1);`. В set_game — на `set_grid(GAME_PENALTY, GAME_OK, 1, 1);`, сохранив density-bump блок (229-259) ниже. Risk=medium только потому, что локальная сборка запрещена и это GG hot-config path по картам iron/game — нужно убедиться прогоном через run_remote.sh что веса бит-в-бит те же (они должны быть). Эквивалентность доказуема статически, так что регрессии не ожидается.

## kLazyNotBuiltDist — мёртвая константа (только в комментариях)

- **Files:** `solution/src/environment/heuristic_matrix.hpp:114` (определение); ссылки `heuristic_matrix.cpp:1246, 1263`, `heuristic_matrix.hpp:288, 316`, `bridge/shared_env_bridge.cpp:522`, `planner/planner_dispatch.cpp:583`, `scheduler/greedy/greedy_scheduler.cpp:55` — ВСЕ в комментариях
- **Category:** dead / const
- **Impact:** low
- **Effort:** S
- **Risk:** low
- **Rationale:** `static constexpr uint32_t kLazyNotBuiltDist = 1'000'000'000u;` нигде не читается в коде — grep по всему дереву даёт только упоминания в комментариях. Сам комментарий у определения (hpp:108-113) признаёт: «Удалён 2026-04-28: теперь возвращаем manhattan×max_weight_... Константа сохранена как историческая ссылка, ничего больше на неё не завязано.» Это ровно паттерн §6 (символ собирается, но не читается). Висящая константа путает (кажется, что Lazy всё ещё возвращает 1e9, хотя нет).
- **How:** Удалить определение `kLazyNotBuiltDist` (hpp:108-114) и поправить комментарии, которые на неё ссылаются (Lazy get() в hpp:281-303 уже описывает реальное поведение `manhattan*max_weight_` — просто убрать слова «kLazyNotBuiltDist» из shared_env_bridge.cpp:522 / planner_dispatch.cpp:583 / greedy_scheduler.cpp:55, заменив на «manhattan-fallback»). Паттерн §6: снимать определение и упоминания парой.

## Неиспользуемый include <functional> в heuristic_matrix.cpp

- **Files:** `solution/src/environment/heuristic_matrix.cpp:21`
- **Category:** dead
- **Impact:** low
- **Effort:** S
- **Risk:** low
- **Rationale:** `#include <functional>` есть, но в файле нет ни `std::function`, ни `std::ref/cref/bind` (проверено grep — 0 совпадений). `std::greater<>` для priority_queue (строка 353) тянется из `<queue>`/`<functional>` — но `<queue>` уже включён и сам подтягивает comparator-объекты; формально `std::greater` объявлен в `<functional>`, поэтому если убирать — надо проверить, что `std::greater<FrontierEntry>` (heuristic_matrix.cpp:353) всё ещё резолвится. Уточнение: `std::greater` ДЕЙСТВИТЕЛЬНО из `<functional>`, так что include нужен из-за строки 353 — это НЕ мёртвый include. (Оставляю как замечание: при ревью показалось мёртвым, но `std::greater` на :353 его удерживает — НЕ удалять.)
- **How:** НЕ удалять `<functional>` — он держит `std::greater<FrontierEntry>` на строке 353. Идея сведена к «проверено, include нужен»; помечаю чтобы следующий ревьюер не убрал по ошибке. (Если строку 353 переписать без `std::greater` — тогда include станет мёртвым.)

## Дублированные walls-only-BFS реализации в HM (диагностики)

- **Files:** `solution/src/environment/heuristic_matrix.cpp` — `find_largest_component_first_cell:57`, `physical_bfs_reachable_cells:113`, BlockPDB build BFS `:488`, `exact_bfs_dist:607`, `grid_bfs_from:874`, `grid_bfs_dist:1033` — все 4-связный BFS по `map.is_free` с одинаковыми kDr/kDc
- **Category:** dedup / complexity
- **Impact:** low
- **Effort:** L
- **Risk:** medium
- **Rationale:** Минимум 6 раздельных рукописных 4-связных walls-only BFS. Большинство (exact_bfs_dist, grid_bfs_from, grid_bfs_dist) — внутри диагностик под env-гейтами `LORR_HM_BLOCKPDB_VALIDATE`/`LORR_DHM_COMPARE`, не в hot-path. Но `physical_bfs_reachable_cells` и BlockPDB build BFS — в реальном пути построения HM (iron). Полная консолидация уменьшила бы ~150 строк, но затрагивает BlockPDB build-цикл (горячий по preprocess на iron) и требует общего scratch-reset контракта (touched-list vs full fill различаются).
- **How:** Консервативно: вынести ТОЛЬКО общий «single-source BFS-distance в scratch с touched-reset» хелпер для диагностик (exact_bfs_dist/grid_bfs_from/grid_bfs_dist — одинаковая структура с early-out на tgt). НЕ трогать BlockPDB build BFS и physical_bfs_reachable_cells (разные контракты: multi-source seed-set, full bitmap). Effort=L и сборка только через run_remote.sh → выносить аккуратно и проверять прогоном. Низкий приоритет: диагностики default-off, выгода в основном читаемость.
