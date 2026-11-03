# Improvement loop — iteration 1 (results)

Дата: 2026-06-15. Метод: ultracode-оркестрация (12 агентов: 6 idea-кластеров →
3 ревью-линзы [impact/correctness/safety] → синтез → кодер → состязательный
verify). **Без сборки и бенчей** (`run_remote.sh` оставлен пользователю). Каждая
находка перепроверена ПО КОДУ (не по тексту аудита). 24 кандидата.

---

## Мета-исправление приоритетов аудита (verified по коду)

Handoff помечал #1/#2 как ⭐ «бьют по текущей дефолтной конфигурации». **Это
неверно.** Флагман-scheduler = `TOPK_HUNGARIAN_GREEDY` (`config.hpp:1557`,
`scheduler_dispatch.cpp:377` `make_scheduler`). LNS/LNS2 — отдельные кейсы
фабрики (379/380), внутри TOPK не вызываются.

Более того — **ни один из 8 P0 не срабатывает в shipped-дефолте** (EPIBTX_LNS +
TOPK + PRIORITY_TPG, дефолтные флаги). Каждый дремлет за гейтом:

| P0 | гейт срабатывания | флагман? |
|----|-------------------|----------|
| #1 LNS2 no-op | `scheduler.type=LNS2` | нет |
| #2 LNS P95 desync | `scheduler.type=LNS` + `destroy_max_iters>0` (def 0) | нет |
| #3 flow-A* exit(1) | planner PIBT_TF/TFOG | нет (флагман EPIBTX) |
| #4 int overflow flow | planner causal/tfog | нет |
| #5 PEPIBTX uninit | planner PEPIBTX standalone | нет |
| #6 MSEPIBTX early-target | planner MSEPIBTX + `*_lambda>0` | нет |
| #7 TOPK lookahead steal | `lookahead_k>0` (флагман 0) | да (класс), но default-off |
| #8 recompute_counter | `dhm_lambda>0` (флагман 0) | да (класс), но default-off |

Вывод: P0 — баги в экспериментальных/гейченных путях, ценны только если
пользователь будет оценивать соответствующий путь. Это меняет мотивацию «чинить
P0 срочно».

**Следствие «без бенча»:** вслепую безопасно мёржить можно ТОЛЬКО байт-в-байт
изменения (perf-identical / default-off no-op / non-default bugfix). А они по
своей природе **низко-EV по throughput**. Реальные рычаги throughput
(priority-tie eviction, greedy_source_weight, predict_resolve scratch) меняют
поведение флагмана → требуют A/B-бенча, который отложен. Поэтому главный продукт
этой итерации — **верифицированная, исправленная, приоритизированная очередь** +
один безопасный shipped-change.

---

## Реализовано (verify-вердикт: SHIP) — `xcut-1`

**Gate `verify_all_reachable` walls-BFS за `#ifdef ENABLE_ASSERT`** в
`solution/src/environment/heuristic_matrix.cpp`.

- Лямбда `verify_all_reachable` (def :1390) делает полный walls-BFS
  (`physical_bfs_reachable_cells`) + O(F·4)-цикл, **единственный эффект** —
  `ASSERT(false,178,msg)`, который `assert.hpp:22` разворачивает в `(false)`
  (no-op) без `ENABLE_ASSERT`.
- Вызывалась безусловно в конце каждого `build_row` (2 пути: :1461 BFS-ветка,
  :1528 Dial-ветка).
- **Байт-в-байт в eval-сборке** (`ENABLE_ASSERT` off): гейченный код в `dists[]`
  не пишет, только читает граф + строит msg для no-op ASSERT. Debug-сборка
  (`ENABLE_ASSERT` on) без изменений.
- **Без нового runtime-флага** — переиспользует существующий compile-gate
  (тот же, что уже оборачивает ASSERT внутри лямбды и 10+ scheduler-диагностик).
- `physical_bfs_reachable_cells` (:117) НЕ тронута — у неё второй независимый
  вызыватель `largest_component_mask` (:1790).
- Diff: def обёрнута (1389/1422), оба вызова обёрнуты; `#ifdef`/`#endif` 3/3
  сбалансированы; ссылки = def(1390)+calls(1461,1528), упоминания :48/:1431 —
  комментарии.

**EV-оговорка (честно):** экономит preprocess-работу (30s-бюджет), НЕ per-tick
planning. На throughput влияет только если preprocess был узким местом на
больших картах (iron). Иначе нейтрально по скору, но строго ≥0 и нулевой риск.
Impact-линза дала 5/10 именно поэтому. Выбран как самый безопасный «merge без
бенча», не как макс-EV.

**Статус: UNVERIFIED.** Локально не компилировалось (правило проекта). Нужна
remote-проверка через `scripts/run_remote.sh`: сборка с `ENABLE_ASSERT` OFF
(дефолт) и один раз с `-DENABLE_ASSERT` ON — подтвердить, что обе ветки
компилируются.

---

## Очередь на следующие итерации (runner-up, verified)

### Безопасные «merge без бенча» (perf-identical / non-default bugfix) — можно сразу
- **`fplan-recompute-order-weight-scratch`** (score 8.4, perf-identical): hoist
  per-boundary `vector<int32_t> weight(robots.size())` в член `EPIBTX`
  (`epibtx.cpp:1998`, зовётся из `clear()` каждый boundary). Каждый индекс пишется
  до чтения (order — перестановка) → байт-в-байт. ~40KB churn/boundary на iron
  N=10k. Нужны `epibtx.hpp`+`epibtx.cpp`, без флага.
- **`xcut-2`** (8.2, perf-identical): `Matrix::fill`/copy-ctor (`matrix.hpp:153-158,
  75-78`) ручные циклы → `std::fill_n`/`std::copy` (только `Matrix<uint32_t>` POD).
  **ОБЯЗАТЕЛЬНО добавить `#include <algorithm>`** (сейчас отсутствует) — иначе не
  скомпилируется. Win на iron ~49M-cell init.
- **`fexec-nullptr-ub-predict-prep`** (7.3, UB-removal): `executor_dispatch.cpp:2631`
  ссылка биндится к `*(const ::State*)nullptr` ДО guard'а `continue` — UB при
  bind. Передвинуть `if(ui>=size)continue;` перед биндом (безопасный шаблон уже на
  :2665-2667). На реальных входах `ui<size` → байт-в-байт. Single-tick путь
  default-off.
- **`xcut-3`** (7.6, correctness): `DynamicHeuristicMatrix::reset()`
  (`dynamic_heuristic_matrix.cpp:41-46`) не сбрасывает `graph_max_weight_`. Добавить
  `graph_max_weight_ = -1;`. Безопасно без флага (флагман one-process-per-task,
  stale-кэш не триггерится). Дёшево.

### Высокий impact, но ТРЕБУЮТ A/B-бенча (default-off флаг, ON не доверять вслепую)
- **`fplan-epibtx-priority-tie-secondary-key`** (raw impact 8 — топ рычаг): флагман
  push-gate `epibtx.cpp:1642-1644` `priority<=inheritance_priority` блокирует
  равноудалённых агентов (целочисленные HM-sum ties) → взаимный WAIT на dense/random.
  Ацикличный secondary-key (`to_r<r`). Флаг `LORR_EPIBTX_PRIORITY_TIE_EVICTION`
  (default false) + `*_RANDOM_ONLY`-компаньон, править ОБА гейта (1642 и 1395). →
  пользователю на A/B.
- **`fsched-greedy-source-weight-split`** (5.4): отдельный `greedy_source_weight`
  для greedy-heap-режима больших карт (orz/fulfill/iron, ~85% gap). Default
  ==`source_weight`=5 → байт-в-байт. Кэшировать `effective_source_weight` в
  `update()` (get_dist бежит в rebuild_dp до выбора режима). A/B {1,2,5}.
- **`fexec-predict-resolve-scratch`** (5.6): `predict_resolve` 12 векторов +
  `unordered_map reserve(n*4)` на вызов на ДЕФОЛТНОМ multitick-STEP-пути (fulfill
  N=5-10k). Один main-thread caller → thread_local. Флаг default-off.

### Non-flagship crash/UB фиксы (ценны если используешь те планеры)
- `causal-re-expansion-exit1` (3.4): flow-A* `exit(1)` на re-expansion (causal
  `search.cpp:136-143`) → заменить на `continue` (как в tfog). За флагом (guide
  меняется → A/B).
- `causal-tfog-flow-int64-overflow` (3.3): int op_flow/contraflow + int*int
  произведения вдоль пути → signed overflow на dense. Расширить ПРОИЗВЕДЕНИЯ
  (`temp_op`/`contra_step`), не только поля. 5 файлов, inspection-only без компиляции.
- `causal-pibt-recursion-depth-guard` (2.9): `causalPIBT` рекурсия без потолка
  (`pibt.cpp:91`), глубина ~N=10k → stack overflow. За флагом.

---

## Полный ранкинг 24 кандидатов (score = синтез по 3 линзам)

| score | id | verdict | suмма |
|------:|----|---------|------|
| 9.2 | xcut-1 | **IMPLEMENTED** | HM verify_all_reachable за ENABLE_ASSERT |
| 8.4 | fplan-recompute-order-weight-scratch | queue-safe | hoist weight scratch (EPIBTX) |
| 8.2 | xcut-2 | queue-safe | Matrix fill→std::fill_n (+`<algorithm>`) |
| 7.6 | xcut-3 | queue-safe | DHM reset() graph_max_weight_ |
| 7.3 | fexec-nullptr-ub-predict-prep | queue-safe | nullptr-ref UB перед guard |
| 6.4 | fplan-msepibtx-early-target-ordering | queue | reorder early-hit (impact спорный) |
| 6.0 | fplan-epibtx-priority-tie-secondary-key | **bench** | priority-tie eviction (топ-рычаг) |
| 5.6 | fexec-predict-resolve-scratch | bench | thread_local scratch predict_resolve |
| 5.4 | fsched-greedy-source-weight-split | bench | per-mode greedy_source_weight |
| 5.2 | fexec-spin-cv-wait | bench | busy-spin → CV wait (MT worker) |
| 4.6 | fsched-lookahead-joint-task-steal | queue | #7 fix (lookahead_k=0 default) |
| 4.3 | fsched-hungarian-compact-col-buffers | queue | compact task_to_col |
| 4.2 | fplan-smart-dist-dp-row-reuse-cache | queue | dp-row cache (нужен epoch-counter) |
| 4.0 | fexec-column-wrap-priority-tpg | queue | column-wrap FW (priority_tpg dormant) |
| 3.9 | fsched-hungarian-warm-start-potentials | queue | warm-start JV (нужен static, race-risk) |
| 3.4 | causal-re-expansion-exit1 | queue | flow-A* exit(1)→continue |
| 3.3 | causal-tfog-flow-int64-overflow | queue | int64 flow-счётчики |
| 3.0 | causal-pibt-get-paths-noalloc | queue | get_paths alloc churn |
| 2.9 | causal-pibt-recursion-depth-guard | queue | рекурсия без потолка |
| 2.8 | xcut-4 | queue | bridge get_hm(target) без валидации (flagship-input UB) |
| 1.5 | lns-01-lns2-soft-makespan-noop | queue | #1 (verified no-op, LNS2 non-flagship) |
| 1.3 | lns-02-p95sum-pair-contribution | queue | #2 (reporting-only, dormant) |
| 1.2 | lns-03-multi-makespan-cur-score | queue | MAKESPAN MULTI mis-track (triple-gated) |
| 1.2 | lns-04-multi-loop-buffer-reuse | queue | edges hoist (MULTI dead-code) |

Замечание: `lns-01` (#1 из аудита) — реальный no-op подтверждён, но score 1.5:
LNS2 non-flagship. Если будешь оценивать LNS2 как scheduler — это первый фикс
(плюс тогда «sweep best SINGLE+SOFT_MAKESPAN» в `config.hpp:1662` надо
перемерить, он получен на инертном loop'е).
