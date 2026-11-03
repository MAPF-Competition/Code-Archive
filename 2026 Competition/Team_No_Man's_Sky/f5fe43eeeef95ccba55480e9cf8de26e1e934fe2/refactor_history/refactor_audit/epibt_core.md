# Рефакторинг-аудит области: planner/epibt + planner dispatch

Область: `solution/src/planner/epibt/`, `solution/src/planner/planner_dispatch.cpp`,
`solution/src/planner/*.hpp` (включая `planner/pibt/`, `planner/planner_metrics.hpp`).

Каждая идея верифицирована по коду (открыт файл, прочитано тело). Сортировка:
по убыванию impact, затем по возрастанию risk.

Локальная сборка запрещена (только `scripts/run_remote.sh build`), поэтому
крупные правки hot-path оценены как повышенный risk.

---

## PIBT::get_paths берёт Robot по значению — копия vector<targets> на каждый вызов в hot-path

- **Files:** `solution/src/planner/pibt/pibt.cpp:11` (`std::vector<std::array<uint32_t, PIBT_DEPTH>> get_paths(Robot robot, DirectionType desired)`), call-sites `pibt.cpp:52,56,60`
- **Category:** perf (лишние копии/аллокации)
- **Impact:** high
- **Effort:** S
- **Risk:** low
- **Rationale:** `get_paths` принимает `Robot` **по значению**. `Robot` (см. `environment/robot.hpp:12-48`) содержит `std::vector<uint32_t> targets` — копирование робота копирует и этот вектор (heap-аллокация) на КАЖДЫЙ вызов. `get_paths` мутирует только `robot.node` и `robot.pos` как рабочие переменные; `targets` не используется вовсе. Вызывается из `get_nodes_path/get_poses_path/get_edges_path` (по 1 разу каждый), которые в свою очередь дёргаются многократно в `build()` (компаратор сортировки `pibt.cpp:151` зовёт `get_nodes_path` дважды на сравнение) и `get_used()`/`add_path()`/`remove_path()`. Итого десятки лишних vector-копий на агента за один build.
- **How:** Сменить сигнатуру на `get_paths(const Robot &robot, DirectionType desired)` и завести локальные рабочие копии только нужных полей: `uint32_t node = robot.node; Position pos = robot.pos;` — далее работать с ними. Убирает аллокацию `targets` из hot-path без изменения логики.

## PIBT пересчитывает все 3 пути (nodes/poses/edges) трижды там, где нужен один

- **Files:** `solution/src/planner/pibt/pibt.cpp:51-61` (`get_nodes_path`/`get_poses_path`/`get_edges_path` каждый зовёт полный `get_paths`), использование в `add_path` (66,74), `remove_path` (88,95), `get_used` (109,121), `build` (146,151)
- **Category:** perf / dedup
- **Impact:** high
- **Effort:** M
- **Risk:** medium
- **Rationale:** `get_paths` (`pibt.cpp:11-49`) всегда строит все три массива `nodes/poses/edges`, но обёртки `get_nodes_path`/`get_poses_path`/`get_edges_path` берут только один из трёх и выбрасывают два. В `add_path`/`remove_path`/`get_used` подряд вызываются `get_poses_path` И `get_edges_path` для одного `(r, desired)` — это **два** полных прогона `get_paths` вместо одного. В `build()` компаратор сортировки (`pibt.cpp:150-152`) вызывает `get_nodes_path(r, lhs)` и `get_nodes_path(r, rhs)` на каждое сравнение — каждый снова полный `get_paths`. Это O(directions·log) лишних полных пересчётов на агента.
- **How:** Один раз посчитать `auto [nodes, poses, edges] = get_paths(robots[r], desired);` в `add_path`/`remove_path`/`get_used` и переиспользовать оба массива. Для сортировки в `build` — предпосчитать `back()`-узел для каждого направления один раз в локальный массив до `std::sort`, сортировать по предпосчитанным значениям (убирает повторные `get_paths` в компараторе). Сравнить с EPIBT-подходом, где пути кэшируются в `OperationsMap` заранее (`operations_map.hpp`).

## EPIBT_LNS::consider() — магическое число 1e-6 без имени

- **Files:** `solution/src/planner/epibt/epibt_lns.cpp:11` (`return old_score - 1e-6 <= cur_score;`)
- **Category:** const / naming (магические числа)
- **Impact:** medium
- **Effort:** S
- **Risk:** low
- **Rationale:** `1e-6` — порог принятия LNS-хода (accept, если score не упал больше чем на epsilon). Голая константа в выражении не объясняет смысл и дублируема при копировании логики в EPIBTX/MSEPIBTX-наследники. Именованная `constexpr` (паттерн §2 refactoring_patterns.md: константа → constexpr) самодокументирует «допуск на float-дрожание счёта».
- **How:** В `epibt_lns.cpp` (или в `epibt.hpp` рядом с классом) объявить `static constexpr double kLnsScoreAcceptEpsilon = 1e-6;` и использовать в `consider()`. Тип-безопасно, область видимости namespace, понятный смысл.

## PEPIBT_LNS::solve — избыточная сортировка всего results + последующий линейный scan лучшего

- **Files:** `solution/src/planner/epibt/pepibt_lns.cpp:47-58`
- **Category:** complexity / perf
- **Impact:** medium
- **Effort:** S
- **Risk:** low
- **Rationale:** `results` — vector тяжёлых tuple (каждый содержит `std::vector<ActionType>` + `std::vector<uint32_t>`). Код сначала делает полный `std::sort` по score (по убыванию), затем линейным циклом `if (best_score < score)` снова ищет лучший. После сортировки лучший уже в `results.front()` — цикл избыточен; либо сортировка избыточна (нужен только максимум). Сортировка переставляет тяжёлые tuple'ы (move больших векторов) без необходимости.
- **How:** Заменить `std::sort` + цикл на один `std::max_element(results.begin(), results.end(), by-score-less)` и присвоить `best_*` из него (с проверкой `!results.empty()`). O(n) вместо O(n log n) и без перестановки больших объектов.

## PEPIBT_LNS::solve — ручной цикл копирования роботов вместо копи-конструктора

- **Files:** `solution/src/planner/epibt/pepibt_lns.cpp:29-32`
- **Category:** dedup / naming (читаемость)
- **Impact:** low
- **Effort:** S
- **Risk:** low
- **Rationale:** `Robots local_robots(robots.size()); for (...) local_robots[ri] = robots[ri];` — это поэлементная ручная копия. `Robots` (см. `environment/robot.hpp:50-65`) имеет неявный копи-конструктор (объявлены только default- и size-ctor, копирование не удалено; член — `std::vector<Robot>`). Ручной цикл многословнее и легче ошибиться (off-by-one, забыть поле), чем прямое копирование контейнера.
- **How:** `Robots local_robots = robots;` — одна строка, тот же эффект, читаемее. (Каждый из N потоков в `launch_threads` делает свою копию — семантика сохраняется.)

## operations.cpp: тяжёлые лямбды сортировки берут Operation/элементы по значению

- **Files:** `solution/src/planner/epibt/operations.cpp:93` (`auto get_operation_weight = [&](Operation op)`), `operations.cpp:104` (`std::stable_sort(pool.begin(), pool.end(), [&](auto lhs, auto rhs) {...})`)
- **Category:** perf (лишние копии)
- **Impact:** low
- **Effort:** S
- **Risk:** low
- **Rationale:** `get_operation_weight` принимает `Operation` (= `std::vector<ActionType>`) **по значению** — копия вектора на каждый вызов. Компаратор `stable_sort` берёт `auto lhs, auto rhs` по значению — две копии `Operation` на каждое сравнение (O(n log n) копий векторов). Это init-time (один раз на старте процесса), не hot-path планинга, поэтому impact low, но это явная лишняя аллокация и противоречит правилу «const& для больших объектов».
- **How:** `[&](const Operation &op)` и `[&](const auto &lhs, const auto &rhs)`. Логика идентична, копии устранены.

## operations.hpp тянет полный <iostream> ради forward-объявлений потоков → раздувает компиляцию 28 TU

- **Files:** `solution/src/planner/epibt/operations.hpp:6` (`#include <iostream>`)
- **Category:** dead/комментарий-гигиена (compile hygiene)
- **Impact:** low
- **Effort:** S
- **Risk:** low
- **Rationale:** Заголовок объявляет только `operator<<(std::ostream&, ...)` и `operator>>(std::istream&, ...)` (`operations.hpp:27,29`) — для этого достаточно `<iosfwd>` (forward-декларации `std::ostream`/`std::istream`). Полного `<iostream>` (с инстанцированием глобальных `cin/cout/cerr` объектов и тяжёлых шаблонов) заголовок не использует (grep: ни одного `cout/cerr/endl` внутри). При этом `operations.hpp` включается **28 файлами** (проверено grep), среди них широко-инклудимые `epibt.hpp`, `epibtx.hpp`, `msepibtx.hpp` — то есть тяжёлый `<iostream>` протаскивается в большую часть сборки. Реальные stream-операции (`<fstream>`/`<sstream>`) уже подключены в `operations.cpp`.
- **How:** Заменить `#include <iostream>` на `#include <iosfwd>` в `operations.hpp`. Объявления компилируются как есть; .cpp уже тянет нужные тяжёлые потоковые заголовки сам.

## EPIBT: дублирование pos/edge-петель в get_used / add_path / remove_path

- **Files:** `solution/src/planner/epibt/epibt.cpp:70-97` (`get_used`), `129-152` (`add_path`), `154-175` (`remove_path`)
- **Category:** dedup
- **Impact:** low
- **Effort:** M
- **Risk:** medium
- **Rationale:** Во всех трёх функциях идут парные циклы по `poses_path` и `edges_path` глубины `get_config().planner.epibt.depth` с почти идентичной структурой (разница: edge-цикл имеет guard `if (to_edge)`, pos — нет; merge-логика -1/-2 в `get_used` одинакова для обоих массивов). Это ~3 повторённых пары циклов; при правке инварианта резервирования легко рассинхронизировать pos и edge ветки.
- **How:** Вынести общий обход в шаблон/лямбду, параметризованную массивом пути и флагом «пропускать нулевой id» (edge) / callback на каждый `(slot, depth)`. Например `for_each_reserved_slot(r, [&](uint32_t slot, uint32_t depth, ResKind){...})`. Снизит дубль, но это hot-path (вызывается в рекурсии build) — нужна сборка через run_remote.sh и проверка отсутствия регрессии перформанса/score; отсюда risk medium.
