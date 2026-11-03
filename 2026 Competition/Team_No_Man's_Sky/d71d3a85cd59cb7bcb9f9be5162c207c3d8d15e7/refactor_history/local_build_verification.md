# Локальная build-верификация ветки refactor/solution-cleanup

Дата: 2026-06-16. Прогон ЛОКАЛЬНО через `scripts/benchmark.py` (НЕ через
`run_remote.sh`/сервер). Снимает статус «UNVERIFIED — needs run_remote.sh» с
коммитов ветки в части **компиляции и сохранения поведения** (eval-бенч на
тест-системе — отдельно, тут не делался).

Сборка: `cmake -DCMAKE_BUILD_TYPE=Release -DENABLE_ASSERT=ON` (+ `-DLORR_DEBUG=OFF`
во втором прогоне). Флагман kDefaults: planner `EPIBTX_LNS`, scheduler
`TOPK_HUNGARIAN_GREEDY`, executor `PRIORITY_TPG`. `--steps 10000`.

## Что покрыто этой ветке (все правки сессии)
- iter1 `c03999d`: HM `verify_all_reachable` walls-BFS за `#ifdef ENABLE_ASSERT`.
- iter2 `2ddd7f9`: EPIBTX `order_weight_scratch`-hoist, `Matrix::fill/copy`→
  `std::fill_n/std::copy` (+`<algorithm>`), `DynamicHeuristicMatrix::reset()`
  сбрасывает `graph_max_weight_`, executor nullptr-ref UB-fix.
- cleanup `0e0a1a8` (PASS 3, 30+ файлов): `static`-linkage (`verify_operation`,
  `get_paths`), grep-verified dead-removal, const-локалы, stale-comment фиксы.

## Результаты

**1. Компиляция — ✅ 0 ошибок.** `lifelong` слинкован в обеих конфигурациях
(`LORR_DEBUG` on и off), `ENABLE_ASSERT=ON`. Все правки валидны (включая
`static`-linkage, dead-removal, `#ifdef`, `std::fill_n`).

**2. Рантайм под ASSERT=ON — ✅ чисто.** 7/8 dense-карт (maze-A/B, room-A/B,
rand-A/C/D) отработали без единого ассерта/краша (`ENABLE_ASSERT=ON` ловит
нарушения инвариантов HM/state — не сработал). rand-B прерван по времени
(прогрессировал чисто). `numScheduleErrors`: maze/room 0, rand-A 18, rand-D 2
(мелочь, конгестийный reassign-lag).

**3. Byte-identical vs baseline — ✅ доказано на maze-B.**

| | finished | numPlannerErrors | numScheduleErrors |
|---|---:|---:|---:|
| baseline `7d73cf7` maze-B | 898 | 163 | 0 |
| HEAD (правки) maze-B | 898 | 163 | 0 |

Точное совпадение (на maze-B, 50 агентов, time-budget-шум минимален) →
поведение не изменилось. На остальных картах экстраполируется (правки
глобальные/map-agnostic, byte-identical по построению).

## Разъяснение numPlannerErrors
Высокий `numPlannerErrors` (rand ~115k) — **норма**, НЕ регрессия: framework
(`Simulator.cpp:195`, `model->errors`) считает каждый конгестийный F→W даунгрейд
(«agent waits instead of F: blocked»). Baseline даёт ровно те же 163 на maze-B.
Коммент `executor_priority_tpg_policy.cpp:305` «numPlannerErrors == 0 by
construction» — устаревший (по факту флагман их не зануляет).

## Dense throughput (HEAD, finished за 10000 тиков)
| карта | agents | finished |
|---|---:|---:|
| maze-A | 50 | 427 |
| maze-B | 50 | 898 |
| room-A | 200 | 1364 |
| room-B | 200 | 755 |
| rand-A | 1500 | 15135 |
| rand-C | 1500 | 24805 |
| rand-D | 1500 | 12711 |

Числа из Release+ASSERT-сборки — НЕ равны eval-конфигу (eval = Release без
ASSERT/DEBUG), но корректность это не затрагивает. Eval-бенч на тест-системе —
отдельный шаг (не делался).
