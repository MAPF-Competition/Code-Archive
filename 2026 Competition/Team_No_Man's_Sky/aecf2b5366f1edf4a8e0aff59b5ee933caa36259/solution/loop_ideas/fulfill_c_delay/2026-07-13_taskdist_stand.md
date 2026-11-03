# fulfill-C: H-taskdist стенд — distance-based задачи как кандидат eval-сигнатуры (2026-07-13)

Продолжение [2026-07-12_calibration_stand.md](2026-07-12_calibration_stand.md): все delay-оси,
threads (16→30) и throttle исчерпаны, знак SYNC>STEP (eval #71/#72: STEP 9678 / SYNC 11368,
ratio 1.17) локально НЕ воспроизведён ничем. Последняя непроверенная ось — СТРУКТУРА ЗАДАЧ.

## 1. Матмодель мотор-бюджета (НОВОЕ, считано по карте)

Мотор-бюджет = sim_ticks / action_cost действий на агента (A: 30000/5=6000, C: 25000/10=2500).
L = мотор × N / finished = фактических действий на выполненную задачу. Чистый путь random-задачи
по карте (BFS, скрипт [analyze_tasks_geometry.py](analyze_tasks_geometry.py)): подъезд от
случайного агента 219 + сегменты 215×1.5 ≈ 548 клеток ≈ 555 действий (с поворотами).

| кто/карта | finished | L (действий/задачу) | «эффективность» (555/L) |
|---|---:|---:|---:|
| мы fulfill-A eval (#55) | 23539 | 2549 | 21.8% |
| мы fulfill-C eval STEP (#71) | 9678 | 2583 | **21.5%** |
| мы fulfill-C eval SYNC (#72) | 11368 | 2199 | 25.3% |
| конкурент fulfill-C eval | 22235 | **1124** | **49.4%** |
| конкурент fulfill-A eval | 20433 | 2936 | 18.9% |
| мы, ЛОКАЛЬНО base-C @25k STEP (мягкий delay) | 21273 | 1175 | 47.2% |

**Выводы:**
1. Наша eval-эффективность на A и C ИДЕНТИЧНА (21.8% vs 21.5%) — наш стек выдаёт одно и то же;
   fulfill-C НЕ «наш особый провал» в per-action терминах, если задачи равной длины.
2. Конкурент на C (49.4%) ведёт себя ровно как МЫ на почти-без-delay (47.2%); на A он ХУЖЕ нас.
3. Если же eval-C задачи КОРОЧЕ (distance-based), картина переворачивается: при чистом пути
   ~180-200 действий (B8-профиль ниже) конкурент C = его же нормальные ~17-19%, а МЫ на C
   падаем до ~8-10% — втрое ниже собственного уровня. Тогда весь разрыв = наша неспособность
   конвертировать короткие задачи, и знак SYNC>STEP объясним (см. §3).

## 2. Официальная механика Distance-based (НАЙДЕНА)

Benchmark-Archive 2024 `Problem Generator/script/warehouse_task_generator.py` (org MAPF-Competition):
- storage-локации группируются в `num_buckets` равношироких бакетов по манхэттен-дистанции
  от референсной точки (в 2024 — от emitter / первой errand задачи);
- вероятность бакета `1/2^i` (нормированная) — ближний бакет ~половина массы;
- внутри бакета — равномерно. Режим «Fulfilment» дополнительно концентрирует у emitters
  («storage locations closer to emitters are assigned higher probabilities, creating congestion
  at pickup points»).
- 2026-спека (web_resource/evaluation.md): «Task distribution: Random or Distance-based»,
  «Errands per task 2–5». Наша карта БЕЗ E/S-разметки → адаптация: первая errand равномерна,
  каждая следующая — бакетами от предыдущей.

Реализовано в `scripts/generate_test_system_inputs.py::sample_tasks_distance_buckets`
(+ GENERATORS `fulfill-dist-b8-10000`, `fulfill-dist-b20-10000`, seeds 5200/5201).

Фактическая геометрия потоков (BFS по карте):

| поток | сегмент между errands (mean/median) | задача целиком от случайного агента |
|---|---|---|
| random (base) | 215 / 184 | 548 |
| distB8 (8 бакетов) | **92.6 / 64** | 360 |
| distB20 (20 бакетов) | **36.8 / 25** | 272 |

## 3. Почему короткие задачи могут дать знак SYNC>STEP (механика)

- Оборот errands ×2.3-5.8 быстрее → чаще завершения ВНУТРИ слепого 10-тикового STEP-окна;
  committed-план продолжает вести агента по старой цели до конца окна (re-target latency),
  SYNC ре-таргетит на каждом boundary из факта. (iter5: «task completion + re-target within
  horizon» — discrepancy #2, unknowable, large.)
- Кластеризация errand-цепочек → локальные hot-spots → пробки; STEP-prediction (delay-free
  forward-roll) в пробках систематически врёт; SYNC решает из факта.
- Быстрый оборот задач ×2-3 нагружает scheduler (Hungarian/reassign на каждый finish) —
  гипотеза юзера «scheduler не справляется» усиливается при коротких задачах.

## 4. Клоны и партия 1 (стенд-протокол юзера: 10k тиков, p1, t30, EPIBTX(3), без LNS)

Клоны (JSON в example_problems/warehouse.domain/, регистрация в benchmark.py @10k):
- **fulfill-C-D1** = distB8 + base delay (0.003, 2-8, ~1.5%)
- **fulfill-C-D2** = distB20 + base delay
- **fulfill-C-D1H** = distB8 + жёсткий delay C-7 (0.033, 6-18, ~40%)
- **fulfill-C-D2H** = distB20 + жёсткий delay C-7

Партия 1 (запущена 2026-07-13):
```
./scripts/run_remote.sh --scenario fulfill-C-D1H fulfill-C-D2H fulfill-C-7 \
    --planners "EPIBTX(3)" --env-sweep LORR_PLANNER_MODE=STEP,SYNC_STEP \
    --steps 10000 --plan-budget-ms 3000 --parallel 1 --threads 30 --build-jobs 32
```
C-7 = random+тот же delay = контроль в идентичных условиях. Критерий: знак SYNC>STEP на D-клонах
при STEP>SYNC на C-7. База кода: 7cb734f7 (flip #72 откачен, STEP-флагман).

## 5. Код-разведка (2 агента, всё верифицировано по коду)

### Планер-механика (executor_dispatch.cpp, async_step_planner.cpp)
- **SYNC_STEP**: солв на каждом action-boundary (каждые 10 тиков) в MAIN-потоке с бюджетом
  `0.8 × exec_time_limit ≈ 80ms` (`next_command_micro_planner`, solver_ms=(budget*8)/10) —
  НЕ масштабируется ни с action_cost, ни с plan-budget. `LORR_SYNC_STEP_FULL_BUDGET` (→800ms)
  задокументирован как failed lever (блокировка main-потока = W-простой агентов).
- **STEP**: async-воркер, запуск каждый boundary, планирует из forward-roll предсказания
  (delay-free кроме программируемого prefix), бюджет 980ms, коммит всего горизонта в staged.
- **DHM (djl=6): рекомпьют ЖИВЁТ ТОЛЬКО в async-воркере STEP** (async_step_planner.cpp:563-707;
  publish heatmap только в launch()). **В SYNC_STEP планерный DHM никогда не рекомпьютится**
  (fallback на базовую HM) — и SYNC на eval всё равно выигрывает → у SYNC-override есть
  незадействованный апсайд (дать DHM), а STEP проигрывает НЕ из-за DHM.
- **Цели обновляются только на plan-cadence (30 тиков)**: TaskDataCache снапшотится в
  plan_paths_impl; STEP-воркер на launch читает кэш. Внутри задачи цепочка errands планеру
  ВИДНА (bridge_state_convert.cpp:207-222 targets=остаток waypoints), но НОВАЯ задача после
  finish — только через scheduler->plan()+update_goal_locations.
- `LORR_PREDICT_DELAY_PREFIX` default = **−3** (data-driven E[remaining|age]) — сменён с −1
  коммитом fc274dfc; на длинном delay C-4 «−3» мерился −8.8% хуже «−1» → ручка для стенда.
- `LORR_STEP_PERIOD<action_cost` на fulfill = катастрофа в ТЕКУЩЕМ коде (in-code данные
  loop_ideas/pertick_replan iter2: C −62.3%, mid-primitive реплан → «no valid continuation
  op» → WWW-flood); iter6-успех period=1 (8326@10k) был на старом коде. Не переигрывать
  как есть (возможен ре-тест на faithful-стенде с фиксом continuation).

### Шедулер-механика (scheduler_dispatch.cpp, topk_hungarian_greedy_scheduler.cpp, dp_scheduler.cpp)
- BACKGROUND-воркер: ОДИН цикл на 30-тиковое окно (submit коалесируется), бюджет 1000ms,
  затем ИДЛИТ ~2/3 окна. Main-поток НЕ ждёт: применяет **last-ready = результат ПРОШЛОГО
  снапшота** → **структурный лаг: finish задачи → движение к новой цели через ~2.5 окна
  (60-90 тиков, типово ~75)** vs ~1.5 окна у синхронного DEFAULT. На каждое завершение задачи.
- **rebuild_dp капнут 300ms** (`persist_dp_rebuild_budget_ms`): на 10⁴×1.5·10⁴ полное
  обновление невозможно → большинство строк dp СТУХШИЕ (oldest-first рефреш); при коротких
  distance-based задачах относительная ошибка дистанций растёт → назначения квази-случайные.
- На fulfill-C **Hungarian НЕ работает вообще**: free_robots ≫ threshold=2000 → greedy heap.
  K=100 top-K — только в Hungarian-ветке. Стоимость = static HM (agent→e1) + полная цепочка
  задачи (task_metric); DHM шедулера выключен (dhm_lambda=0, dhm_random_only=true).
- Reassign: манхэттен-гейты (is_taken: idx_next_loc>0 или manh≤2), cap 3000 самых дальних;
  **in_delay агентов шедулер не видит вообще**.
- В BACKGROUND scheduler->plan() на main-потоке ~мгновенен; в STEP main-thread планер no-op →
  **~весь 3000ms бюджет окна свободен и не используется никем**.

## 6. Фикс S1 (реализован, default-off): BACKGROUND fresh-wait

`LORR_SCHEDULER_BG_FRESH_WAIT_MS=N` (config.hpp `scheduler.bg_fresh_wait_ms`, kDefaults 0):
после submit свежего снапшота ждать (до N мс, но не дольше остатка plan-бюджета минус 250ms
резерв) завершения воркера → применяется расписание ЭТОГО снапшота, а не прошлого окна.
Схлопывает лаг назначения ~2.5 окна → ~1.5 (минус 30 тиков на каждый finish). Плата —
блокировка main-потока ~1000ms внутри окна, что в STEP/SYNC_STEP бесплатно (планер no-op).
Файлы: config.{hpp,cpp}, scheduler_dispatch.cpp (после async.submit), motion_metrics.cpp.
Рекомендуемое значение: 1300 (воркер-бюджет 1000 + margin).

## 7. Результаты

### Партия 1 (@10k, p1, t30, EPIBTX(3), djl=6, COMBINED, budget 3000)

| клон | задачи | delay | STEP | SYNC_STEP | SYNC/STEP |
|---|---|---|---:|---:|---:|
| fulfill-C-7 (контроль) | random (seg 215) | 40% mag6-18 | 3206 | 3411 | 1.06 |
| fulfill-C-D1H | distB8 (seg 93) | 40% mag6-18 | 7916 | **9028** | **1.14 🎯 ЗНАК!** |
| fulfill-C-D2H | distB20 (seg 37) | 40% mag6-18 | 13498 | **16208** | **1.20 🎯** |

Знак РАСТЁТ с концентрацией задач (1.06 → 1.14 → 1.20); eval 1.17 — внутри диапазона
D1H..D2H. ⚠ Контроль C-7 на НОВЫХ условиях (@10k p1 t30, код с PREDICT_DELAY_PREFIX=-3
default) уже слегка SYNC-положителен — против 0.76 @25k p2 t16 на прошлом коде; вклад
осей (тики/threads/prefix-дефолт) разложит партия 3 (prefix-свип). Дифференциал task-dist
(+0.08..0.14 к ratio поверх контроля) устойчив в одинаковых условиях.
Метрики одинаковы по режимам (motion_ratio 0.25-0.27, congW 0.33-0.37); pos_miss STEP
16-18% (SYNC 0 by construction); planner/scheduler main-thread ~0.5/5ms (BACKGROUND).

**ПЕРВЫЙ локальный конфиг с SYNC>STEP за всю историю** (все delay/threads/throttle оси
давали 0.41-0.76). Ratio 1.14 ≈ eval 1.17. **H-taskdist подтверждается: eval fulfill-C —
Distance-based задачи.** D1H STEP-метрики: in_delay 39.6% (по модели), planner solve 39ms
(4% бюджета), scheduler solve 596ms avg (Hungarian-ветка работает: free_agents_avg 1287 <
threshold 2000, hungarian_share 0.91), rebuild_dp 84ms (не упирается в 300ms cap).

### Партия 3 (рычаги на D1H): fresh-wait НОЛЬ, prefix-дефолт оправдан

| конфиг | finished | вердикт |
|---|---:|---|
| STEP, WAIT=0 (повтор базы) | 7927 | between-run шум STEP **±0.14%** (7916/7927) |
| STEP, WAIT=1300 (фикс S1) | 7933 | **+0.08% = НОЛЬ** |
| SYNC, WAIT=0 (повтор) | 8754 | SYNC-серия: 9028/8754/9049/9052 → mean ~8970, ±1.7% |
| SYNC, WAIT=1300 | 9049 | в пределах SYNC-шума = НОЛЬ |
| STEP, PREDICT_DELAY_PREFIX=-1 | 7649 | дефолт **-3 лучше на +3.5%** — ось закрыта |
| SYNC, PREDICT_DELAY_PREFIX=-1 | 9052 | (prefix на SYNC не влияет — чистый повтор) |

**Вердикт S1 (fresh-wait): механика работает (sched_ms main 4.8→525 — расписание реально
на окно свежее), но throughput НОЛЬ.** Пост-фактум матмодель: финиш ~0.9 задачи/агента
за 10k тиков × 30 сэкономленных тиков = ~0.3% бюджета — рычаг ничтожен. Гипотеза
«шедулер не справляется» на оси СВЕЖЕСТИ назначений опровергнута (Hungarian работает,
dp не голодает, лаг незначим). Фикс остаётся в коде default-off (negative-знание).

### Шедулер-свип на D2H (вопрос юзера «может шедулер лучше/оперативнее раздавать задачи») — ВСЁ В ШУМЕ

Все на D2H, SYNC_STEP (сабмит-режим C), @10k p1 t30 EPIBTX(3). База: 16033 / 16208
(между-прогонный разброс 1.1%). Реплей-прогон для вьюеров дал ещё пару STEP 13423 /
SYNC 16033 (знак 1.19 стабилен).

| ось | значения | finished | вердикт |
|---|---|---|---|
| fresh-wait (свежесть назначений) | 1300ms | (партия 3, D1H) | НОЛЬ — финиш редок, ~0.3-0.5% бюджета |
| sched_cong_weight (анти-кластерное endpoint-load поле) | 2/8/16/32 | 15875/16406/16006/16057 | лестница без структуры — В ШУМЕ |
| reassign switch-margin warehouse 5→0 (агрессивный reassign) | 0 | 16540 / 16068 (mean 16304, разброс 2.9%) | +1.1% при разбросе 2.9% — В ШУМЕ |
| greedy_zone_* | — | скип | живёт в greedy-ветке, на D2H работает Hungarian (share 0.91) |

**Вердикт: шедулер на distance-based fulfill-C — НЕ рычаг.** Свежесть капнута
архитектурой (цели доезжают раз в 30 тиков через Entry::compute, executor задач не
видит), вычислительно не голодает, качество назначений не двигает throughput (BG-reassign
уже извлекает выгоду — согласуется с историческим «regret greedy = within-noise»).
Разрыв с конкурентом живёт в планировании/исполнении под кластерными пробками.

## 8. План следующих партий (стенд-протокол тот же)

**Партия 3 (рычаги на D1H, после партии 1):**
```
./scripts/run_remote.sh --scenario fulfill-C-D1H --planners "EPIBTX(3)" \
    --env-sweep LORR_SCHEDULER_BG_FRESH_WAIT_MS=0,1300 \
    --env-sweep LORR_PLANNER_MODE=STEP,SYNC_STEP \
    --steps 10000 --plan-budget-ms 3000 --parallel 1 --threads 30 --build-jobs 32
```
4 ячейки: A/B фикса S1 в обоих режимах (компилит и валидирует фикс заодно).
Затем one-off R3: `LORR_PREDICT_DELAY_PREFIX=-1` (default −3) на D1H STEP/SYNC — 2 ячейки.
S2 (dp budget) СКИП: rebuild_dp 84ms не душится.

**Партия 2 (изоляция осей, после 3):** D1 (dist+soft) и fulfill-C (random+soft) STEP vs
SYNC — 4 ячейки: нужен ли жёсткий delay для знака или чистый task-dist достаточен.
