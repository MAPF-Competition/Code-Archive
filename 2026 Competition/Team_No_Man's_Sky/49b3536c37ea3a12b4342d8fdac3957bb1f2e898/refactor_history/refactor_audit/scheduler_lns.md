# Refactor audit — scheduler/lns

Область: `solution/src/scheduler/lns/` — `lns_scheduler.cpp` (1394), `lns2_scheduler.cpp` (1499),
плюс заголовки `lns_scheduler.hpp`, `lns2_scheduler.hpp`.

Контекст для оценки risk: флагманский scheduler — `TOPK_HUNGARIAN_GREEDY`
(`config.hpp:1521`), а НЕ LNS/LNS2. Эти два класса компилируются и достижимы, но
включаются только при явном `LORR_SCHEDULER=LNS` / `LNS2`. То есть они вне hot-path
стандартного бенча — поэтому даже структурные правки тут имеют умеренный, а не
высокий риск регрессии флагмана. Но локально не собрать (только `run_remote.sh`),
поэтому крупные правки всё равно требуют ремоут-сборки → risk не ставлю ниже medium
для нетривиальных изменений.

Идеи отсортированы по убыванию impact, затем по возрастанию risk.

---

## Дедуплицировать hungarian_min_sum: 4 байт-идентичные копии JV-алгоритма

- **Files:** solution/src/scheduler/lns/lns_scheduler.cpp:1239-1299, solution/src/scheduler/lns/lns2_scheduler.cpp:764-822, solution/src/scheduler/hungarian/hungarian_greedy_scheduler.cpp:298-360, solution/src/scheduler/hungarian/topk_hungarian_greedy_scheduler.cpp
- **Category:** dedup
- **Impact:** high
- **Effort:** M
- **Risk:** medium
- **Rationale:** Алгоритм венгерки (Jonker-Volgenant, ~60 строк) скопирован минимум 4 раза. Я сдиффил тела `LnsScheduler::hungarian_min_sum` и `Lns2Scheduler::hungarian_min_sum` — они идентичны с точностью до кодов ASSERT (920/921/922 vs 1422/1423/1424), строк сообщений ("lns-" vs "lns2-") и пары выравниваний пробелами; `HungarianGreedyScheduler::hungarian_min_sum` (hungarian_greedy_scheduler.cpp:298) — тот же код с кодами 420/421. Комментарии в обоих LNS-файлах прямо признают копипасту: lns_scheduler.cpp:1238 «Same JV-based hungarian как в HungarianGreedyScheduler», lns2_scheduler.hpp:257 «Hungarian min-sum (JV)». Это ~240 строк дублированного нетривиального алгоритма: баг/улучшение надо править в 4 местах, легко разъехаться.
- **How:** Вынести в свободную функцию `straple::hungarian_min_sum(const std::vector<int64_t>& cost, uint32_t n, uint32_t m)` в новый `utils/hungarian.hpp`/`.cpp` (или `scheduler/hungarian_solver.hpp`). Коды ASSERT параметризовать или дать общий. Все 4 класса вызывают одну реализацию; убрать `static` методы из 4 заголовков. Сначала грепнуть, нет ли уже общего хелпера (его нет — проверил `find -iname '*hungar*'`).

---

## Вынести SUM/SUM_SQ/P95 objective-deltas в общий хелпер: 6 копий switch в lns_scheduler.cpp

- **Files:** solution/src/scheduler/lns/lns_scheduler.cpp:85-97 (pair_contribution), :702-709 (recompute_local_score inline), :747-763 (local_obj_delta_repl), :764-783 (local_obj_delta_swap), :1355-1375 (obj_delta_swap), :1379-1391 (obj_delta_repl)
- **Category:** dedup
- **Impact:** high
- **Effort:** M
- **Risk:** medium
- **Rationale:** Формула вклада objective (SUM=d, SUM_SQ=d², P95=max(0,d−thr)) и её дельты по replacement/swap размазаны по 6 местам одного файла. `local_obj_delta_repl` (:747) — функциональный дубль члена `obj_delta_repl` (:1379): обе ветки SUM и SUM_SQ совпадают; P95-ветка эквивалентна для repl (константа thr сокращается в разности одного добавленного и одного убранного терма). Член-функции `obj_delta_swap`/`obj_delta_repl` ВООБЩЕ не используются параллельным путём (`lns_loop_parallel` переопределяет их локально как лямбды с `local_p95` вместо `p95_threshold`, см. :745 коммент «чтобы не дёргать this->p95_threshold (race)»). Шесть копий формулы = легко внести расхождение между sequential и parallel ветками, что даст разный score при одинаковом objective. ВНИМАНИЕ при дедупе swap: член использует `contrib(d)=max(0,d−thr)`, а локальная лямбда — `if(d>thr) +=d`; для swap (2 added − 2 removed) эти формы НЕ всегда равны (расходятся на thr·(#in_added − #in_removed)) — поэтому хелпер должен параметризоваться threshold'ом и сохранять точную формулу каждого call-site, а не «склеивать» их.
- **How:** Ввести `objective` enum для LnsScheduler (сейчас сырой int 0/1/2, см. ниже отдельную идею) и хелперы вида `contribution(obj, thr, d)`, `delta_repl(obj, thr, d_old, d_new)`, `delta_swap(obj, thr, ...)`, принимающие threshold параметром. Sequential зовёт с `p95_threshold`, worker — с `local_p95`. Удалить дублирующие лямбды и неиспользуемые члены. Verify по коду: после рефактора sequential и parallel дают идентичную формулу.

---

## Удалить неиспользуемый `#include <iostream>` в обоих .cpp

- **Files:** solution/src/scheduler/lns/lns_scheduler.cpp:20, solution/src/scheduler/lns/lns2_scheduler.cpp:21
- **Category:** dead
- **Impact:** medium
- **Effort:** S
- **Risk:** low
- **Rationale:** Грепнул весь каталог `scheduler/lns/` — ни одного `std::cerr` / `std::cout` / `printf`. `<iostream>` не нужен ни в одном из файлов. Это лишний тяжёлый заголовок (тянет статические init объекты потоков ввода-вывода + замедляет компиляцию). По §1/§6 паттернов отладочного вывода тут нет — голого `cerr` чистить не надо, просто снять мёртвый include. (Дополнительно: это снимает соблазн писать отладку через `cerr` вместо `DEBUG_LOG`.)
- **How:** Удалить строку `#include <iostream>` в обоих файлах. Проверить (через run_remote.sh build), что больше ничто транзитивно не зависело от него.

---

## Извлечь общий параллельный rebuild_dp(TimePoint) — идентичен в двух классах

- **Files:** solution/src/scheduler/lns/lns_scheduler.cpp:169-222, solution/src/scheduler/lns/lns2_scheduler.cpp:446-499
- **Category:** dedup
- **Impact:** medium
- **Effort:** M
- **Risk:** medium
- **Rationale:** Сдиффил тела `LnsScheduler::rebuild_dp(TimePoint)` и `Lns2Scheduler::rebuild_dp(TimePoint)` — единственное различие имя класса в сигнатуре; ВСЁ остальное (stable_sort по timestep_updated, 6 atomics, launch_threads-лямбда work-stealing по next_index, запись stats.rdp_*) посимвольно совпадает (~54 строки). Оба зовут `this->rebuild_dp(uint32_t r)`, которая в LNS работает от `robots[r].node`, а в LNS2 — тоже (одиночная версия). Дубль ~50 строк многопоточного кода: правка одного (напр. изменение memory_order или таймчека) легко забывается во втором.
- **How:** Вынести каркас в шаблон-хелпер `utils/tools.hpp`, напр. `parallel_for_with_deadline(order, end_time, per_item_fn, stats_out)`, либо в общий базовый метод scheduler-а. Тело per-item = `rebuild_dp(order[i])`. Поля stats.rdp_* у обоих классов одинаковые по имени — можно передавать через small POD. Поскольку это многопоточная зона, верифицировать сборкой и smoke-прогоном с LNS/LNS2.

---

## Дать LnsScheduler enum objective вместо сырого int 0/1/2 (как в Lns2)

- **Files:** solution/src/scheduler/lns/lns_scheduler.hpp:142 (objective_kind), solution/src/scheduler/lns/lns_scheduler.cpp:86,90,96,479,1357,1362,1380,1383
- **Category:** naming
- **Impact:** medium
- **Effort:** M
- **Risk:** low
- **Rationale:** `objective_kind` в LnsScheduler — голый `uint32_t` со сравнениями `== 0/1/2` в 8 местах, смысл («SUM/SUM_SQ/P95_SUM») держится только в комментариях (:86,:91,:96, и docstring заголовка :45-49). Это магические числа в логике выбора формулы. Соседний `Lns2Scheduler` уже сделал это правильно — `enum class Lns2Objective : uint8_t { SUM, SUM_SQ, P95_SUM, ... }` (lns2_scheduler.hpp:67). Тип-безопасность + читаемость + защита от «== 3» опечатки. Это прямо §2-родственный паттерн (именованная константа вместо литерала) и приведёт оба класса к единому стилю.
- **How:** Объявить `enum class LnsObjective : uint8_t { SUM, SUM_SQ, P95_SUM, NUM };` в lns_scheduler.hpp, заменить поле и все `objective_kind == N` на enum-сравнения. Чтение из config (`cfg.objective_kind`, config.cpp) оставить как uint и кастить с проверкой `< NUM` (как делает Lns2 в update(), lns2_scheduler.cpp:524). Хорошо сочетается с идеей про дедуп objective-delta (общий хелпер примет этот enum).

---

## Убрать избыточный второй клэмп в циклах суммирования top-5% (compute_objective)

- **Files:** solution/src/scheduler/lns/lns2_scheduler.cpp:369, :428
- **Category:** complexity
- **Impact:** low
- **Effort:** S
- **Risk:** low
- **Rationale:** `const size_t top = std::max<size_t>(1, dists.size()*5/100);` гарантирует `top <= dists.size()` (т.к. `x*5/100 <= x` для целочисленного деления, а max с 1 срабатывает только когда `dists` непуст — выше уже есть ранний `if (dists.empty()) return 0`). Поэтому условие цикла `i < top && i < dists.size()` имеет лишний второй предикат — он никогда не отсекает. Мелкая, но это лишняя проверка в каждой итерации + сбивает с толку читателя («а может ли top превысить размер?»). Идентичный паттерн в двух местах (SINGLE-ветка :369 и MULTI-ветка :428).
- **How:** Упростить до `for (size_t i = 0; i < top; i++) s += dists[i];` (и аналогично для `all_edges` на :428). Поведение не меняется. Это не hot-path (compute_objective вызывается раз в pass для P95/MAKESPAN), так что чисто читаемость.

---

## Уточнить расходящийся комментарий про MULTI LNS-moves (cross-swap не реализован)

- **Files:** solution/src/scheduler/lns/lns2_scheduler.hpp:46-48, solution/src/scheduler/lns/lns2_scheduler.cpp:1157-1167
- **Category:** comment
- **Impact:** low
- **Effort:** S
- **Risk:** low
- **Rationale:** Источник истины — код (§7). Докстринг класса (lns2_scheduler.hpp:47) обещает для MULTI «insertion ... + cross-swap (поменять (r1, i) и (r2, j))», и блок-комментарий над `lns_loop_multi` (lns2_scheduler.cpp:1160-1166) перечисляет «(A) INSERTION ... (B) IN-QUEUE REORDER ... (C) CROSS-SWAP». Но в теле `lns_loop_multi` реализован ТОЛЬКО insertion (вынуть из (r,k), append в best_r2) — `best_kind` принимает лишь значение 1 (:1331), ветвей для reorder/cross-swap нет. Комментарии описывают задуманный дизайн, а не реализацию → вводят в заблуждение следующего, кто будет искать «куда делся cross-swap».
- **How:** Привести комментарии к факту: оставить только INSERTION (вынуть из (r1,i) и append в (r2)), а пункты IN-QUEUE REORDER / CROSS-SWAP либо убрать, либо пометить «TODO/не реализовано». Параллельно в докстринге заголовка (:47) убрать обещание cross-swap для MULTI. Никаких изменений поведения — только синхронизация комментария с кодом.
