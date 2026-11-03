# Кампания planner mode × EPIBTX-family + исторические mode-матрицы

> Вынесено из [`results.md`](results.md) (раздел разросся). Индекс и краткие итоги — там.

## Кампания 2026-06-22: верификация mode × family (вызовы / дедлайны / простой)

Зеркало (рабочий лог) —
[`loop_ideas/planner_mode_campaign/results.md`](../../../loop_ideas/planner_mode_campaign/results.md).
Парсер верификации — [`scripts/parse_planner_sweep.py`](../../../scripts/parse_planner_sweep.py)
(per-combo: bad_exit / planner_errors / solve_ms_max vs budget / wait_share /
calls_avg). Все прогоны: simple+tunel+maze-A/B+room-A/B+rand-A/B/C/D (29 сценариев), 10k тиков, реальный
delay, `--parallel 16 --threads 1`, depth=3 (CONFIG), `PULL_JSON=0`. Сырьё CSV —
`bench_results/{msepibtx_modes,epibtx_modes_inherit,tick_variants_modes,epibtx_step_period,epibtx_lns_deadline}_20260622/`.

**Как читаем верификацию (3 вопроса):** (1) **режим применён?** — `planner type`
содержит `[planner_mode=…]`, плюс `calls_avg` различает режимы (DEFAULT ≈
ticks/action_cost; TICK ≈ ticks; STEP_PERIOD=N → 10000/N). (2) **дедлайн?** —
`solve_ms_max` vs `plan budget (ms)`; `budget_viol` = ячейки где solve > budget
(для синхронных DEFAULT/SYNC_STEP/TICK; STEP идёт async через многотактовое окно,
его solve законно больше тик-бюджета). (3) **простой?** — `wait_share` (доля
запланированных WAIT) + throughput.

### Главное (TOTAL finished, сумма по 29 сценариям)
| planner | DEFAULT | STEP | SYNC_STEP | TICK |
|---------|--------:|-----:|----------:|-----:|
| EPIBTX (inh0) | 40551 | 56468 | 58798 | 48399 |
| **EPIBTX** (inh1) | 40723 | 57014 | **59878** | 51857 |
| MSEPIBTX | 40051 | 37860 | 40743 | 22961 |
| EPIBTX_TICK | 33559 | 40521 | 46035 | 36016 |
| MSEPIBTX_TICK | 39301 | 32795 | 41685 | 24436 ⚠️crash |
| **EPIBTX_LNS** (inh1) | 51147 | 68225 | **72285** 🏆 | 64578 |

**SYNC_STEP — лучший режим для ВСЕХ планеров.** TICK худший **только для
MSEPIBTX-семейства** (rank 4/4); для EPIBTX-семейства (EPIBTX/EPIBTX_TICK/
EPIBTX_LNS) худший — **DEFAULT**, а TICK средний (rank 3/4).

---

#### Run 1 — MSEPIBTX × {DEFAULT,STEP,SYNC_STEP,TICK}
`./scripts/run_remote.sh --scenario simple tunel maze-A maze-B room-A room-B rand-A rand-B rand-C rand-D --planners MSEPIBTX --env-sweep LORR_PLANNER_MODE=DEFAULT,STEP,SYNC_STEP,TICK --parallel 16 --threads 1 --steps 10000`

| mode | simple | tunel | maze-A/B+room-A/B+rand-A/B/C/D | **TOTAL** | bad_exit | planner_err | solve_ms_max | budget_viol | wait | calls/cell |
|------|----:|----:|-----:|----:|:-:|----:|----:|:-:|---:|----:|
| DEFAULT | 927 | 2404 | 36720 | 40051 | 0 | 38326 | 2322 | 7 | 0.428 | 1046 |
| STEP | 774 | **3000** | 34086 | 37860 | 0 | 729367 | 2540 | 7 | 0.431 | 1713 |
| SYNC_STEP | 770 | 1999 | **37974** | **40743** | 0 | 413843 | 3072 | 7 | 0.486 | 1711 |
| TICK | 552 | 641 | 21768 | 22961 | 0 | 1959982 | 2540 | 11 | 0.622 | 9924 |

**Выводы:** краш MSEPIBTX·STEP устранён (bad_exit=0 во всех режимах). Режимы
применяются корректно (calls/cell: TICK=9924≈каждый тик, DEFAULT=1046≈
ticks/action_cost). SYNC_STEP≈DEFAULT > STEP ≫ TICK. STEP лучший на tunel
(prediction в коридорах), SYNC_STEP на maze-A/B+room-A/B+rand-A/B/C/D. TICK вырождается (1.96M errors,
wait 0.62). MSEPIBTX переполняет тесные бюджеты (solve 2.3–3.0s vs rand-A 250ms).

#### Run 2 — EPIBTX × 4 mode × op_inherit{0,1}
`PULL_JSON=0 ./scripts/run_remote.sh --scenario simple tunel maze-A maze-B room-A room-B rand-A rand-B rand-C rand-D --planners EPIBTX --env-sweep LORR_PLANNER_MODE=DEFAULT,STEP,SYNC_STEP,TICK --env-sweep LORR_EPIBTX_OP_INHERIT=0,1 --parallel 16 --threads 1 --steps 10000`

| mode | inh | simple | tunel | maze-A/B+room-A/B+rand-A/B/C/D | **TOTAL** | bad_exit | budget_viol |
|------|:-:|----:|----:|-----:|----:|:-:|:-:|
| DEFAULT | 0 | 990 | 3894 | 35667 | 40551 | 0 | 0 |
| DEFAULT | 1 | 979 | 3981 | 35763 | 40723 | 0 | 0 |
| STEP | 0 | 795 | 4283 | 51390 | 56468 | 0 | 0 |
| STEP | 1 | 839 | 4219 | 51956 | 57014 | 0 | 0 |
| SYNC_STEP | 0 | 997 | 4892 | 52909 | 58798 | 0 | 0 |
| **SYNC_STEP** | **1** | 976 | 4752 | **54150** | **59878** | 0 | 0 |
| TICK | 0 | 1036 | 4180 | 43183 | 48399 | 0 | 0 |
| TICK | 1 | 1085 | 4491 | 46281 | 51857 | 0 | 0 |

**Выводы:** **EPIBTX ≫ MSEPIBTX (+47%)** на мелких. Для EPIBTX **предиктивные
режимы +45% к DEFAULT** (SYNC_STEP/STEP ≫ DEFAULT) — буст и на мелких. **op_inherit=1
помогает** (TICK +7.1%, SYNC_STEP +1.8%; DEFAULT no-op +0.4% — inheritance активен
только в персистентном `epibtx_persistent_round`, не на MSEPIBTX). **EPIBTX
укладывается в дедлайн** (budget_viol=0, solve ~40ms). Лучший дефолт = op_inherit=1.

#### Run 3 — TICK-reservation варианты (EPIBTX_TICK, MSEPIBTX_TICK) × 4 mode
`PULL_JSON=0 ./scripts/run_remote.sh --scenario simple tunel maze-A maze-B room-A room-B rand-A rand-B rand-C rand-D --planners EPIBTX_TICK MSEPIBTX_TICK --env-sweep LORR_PLANNER_MODE=DEFAULT,STEP,SYNC_STEP,TICK --parallel 16 --threads 1 --steps 10000`

| planner | mode | simple | tunel | maze-A/B+room-A/B+rand-A/B/C/D | **TOTAL** | bad_exit | budget_viol |
|---------|------|----:|----:|-----:|----:|:-:|:-:|
| EPIBTX_TICK | DEFAULT | 880 | 1632 | 31047 | 33559 | 0 | 0 |
| EPIBTX_TICK | STEP | 679 | 2344 | 37498 | 40521 | 0 | 0 |
| **EPIBTX_TICK** | **SYNC_STEP** | 879 | 2774 | **42382** | **46035** | 0 | 0 |
| EPIBTX_TICK | TICK | 1009 | 3758 | 31249 | 36016 | 0 | 0 |
| MSEPIBTX_TICK | DEFAULT | 931 | 2441 | 35929 | 39301 | 0 | 3 |
| MSEPIBTX_TICK | STEP | 738 | 2788 | 29269 | 32795 | 0 | 5 |
| **MSEPIBTX_TICK** | **SYNC_STEP** | 788 | 2128 | **38769** | **41685** | 0 | 4 |
| MSEPIBTX_TICK | TICK | 624 | 325 | 23487 | 24436 | **1 ⚠️** | 11 |

**Выводы:** **EPIBTX_TICK < EPIBTX (−22%)** на мелких — per-tick reservation
(паровозики на action_cost>1) это инструмент для warehouse (fulfill), на мелких
теряет. MSEPIBTX_TICK ≈ MSEPIBTX. И тут SYNC_STEP лучший, TICK худший.
🐛 **MSEPIBTX_TICK·TICK·simple-7 → SIGSEGV** (см. «Краши»).

#### Run 4 — STEP(N)/SYNC_STEP(N) свип (EPIBTX, op_inherit=1)
`LORR_STEP_PERIOD=N` — boundary каждые N тиков (default = action_cost: 10 simple,
1 maze-A/B+room-A/B+rand-A/B/C/D). Baseline (N=action_cost) — из Run 2: STEP=57014, SYNC_STEP=59878.
`PULL_JSON=0 ./scripts/run_remote.sh --scenario simple tunel maze-A maze-B room-A room-B rand-A rand-B rand-C rand-D --planners EPIBTX --env-sweep LORR_PLANNER_MODE=STEP,SYNC_STEP --env-sweep LORR_STEP_PERIOD=1,2,4,8 --env-sweep LORR_EPIBTX_OP_INHERIT=1 --parallel 16 --threads 1 --steps 10000`

| mode | N | simple | tunel | maze-A/B+room-A/B+rand-A/B/C/D | **TOTAL** | calls/cell | wait |
|------|--:|----:|----:|-----:|----:|----:|---:|
| STEP | 1 | 1048 | 4280 | 50813 | 56141 | 9998 | 0.286 |
| STEP | 2 | 1045 | 2871 | 38998 | 42914 | 4999 | 0.306 |
| STEP | 4 | 883 | 2927 | 32078 | 35888 | 2500 | 0.345 |
| STEP | 8 | 734 | 2226 | 25868 | 28828 | 1250 | 0.432 |
| SYNC_STEP | 1 | 1089 | 4451 | 45787 | 51327 | (n/a) | 0.290 |
| SYNC_STEP | 2 | 1076 | 3947 | 40295 | 45318 | (n/a) | 0.301 |
| SYNC_STEP | 4 | 956 | 3403 | 39835 | 44194 | (n/a) | 0.343 |
| SYNC_STEP | 8 | 853 | 3287 | 34460 | 38600 | (n/a) | 0.412 |

**Выводы:** период применяется точно (`calls/cell` = 10000/N, верифицировано).
**Throughput монотонно падает с ростом N**; **wait_share растёт** (реже планируешь
→ больше холостого простоя). N=1 ≈ дефолт, не лучше. **N=action_cost около-оптимум;
ручной STEP(N) с N>1 только вредит.** budget_viol=0.

#### Run 5 — EPIBTX_LNS: дедлайн + качество
Свёрнуто до 2 LNS-релевантных режимов (полный 4-mode ~2ч, LNS жжёт полный бюджет
каждый цикл). DEFAULT + SYNC_STEP (STEP/TICK — отдельным прогоном ниже).
`PULL_JSON=0 ./scripts/run_remote.sh --kill-running --scenario simple tunel maze-A maze-B room-A room-B rand-A rand-B rand-C rand-D --planners EPIBTX_LNS --env-sweep LORR_PLANNER_MODE=DEFAULT,SYNC_STEP --env-sweep LORR_EPIBTX_OP_INHERIT=1 --parallel 16 --threads 1 --steps 10000`

| mode | simple | tunel | maze-A/B+room-A/B+rand-A/B/C/D | **TOTAL** | vs EPIBTX | budget_viol | дедлайн |
|------|----:|----:|-----:|----:|---:|:-:|---|
| DEFAULT | 1212 | 4522 | 45413 | 51147 | **+25.6%** | 4/29 | вылезает на <1s бюджетах |
| **SYNC_STEP** | 1180 | 5445 | **65660** | **72285** | **+20.7%** | **0** | укладывается всегда ✅ |

**Выводы:** **качество EPIBTX_LNS ≫ EPIBTX** (+20–26%). **EPIBTX_LNS·SYNC_STEP =
72285 — глобальный максимум.** bad_exit=0. **Дедлайн: SYNC_STEP — строгий winner**
(budget_viol=0, executor режет по per-tick cap, и быстрее). **DEFAULT имеет ~979ms
solve-floor** → игнорит бюджеты <1000ms (rand-A 250→979=**3.9×**, maze-B 500→980,
room-A 600→979, rand-C 900→979): в DEFAULT планер крутится параллельно executor'у
с окном ~1s, не по scenario plan_budget. Для строгого дедлайна → **SYNC_STEP**.

#### Run 6 — EPIBTX_LNS × {STEP, TICK} (op_inherit=1)
`PULL_JSON=0 ./scripts/run_remote.sh --scenario simple tunel maze-A maze-B room-A room-B rand-A rand-B rand-C rand-D --planners EPIBTX_LNS --env-sweep LORR_PLANNER_MODE=STEP --env-sweep LORR_EPIBTX_OP_INHERIT=1 --parallel 16 --threads 1 --steps 10000` (TICK — отдельно).

| mode | simple | tunel | maze-A/B+room-A/B+rand-A/B/C/D | **TOTAL** | vs EPIBTX·mode | vs LNS·SYNC_STEP | bad_exit | budget_viol |
|------|----:|----:|-----:|----:|---:|---:|:-:|:-:|
| STEP | 942 | 4645 | 62638 | **68225** | +19.7% | −5.6% | 0 | 1 |
| TICK | 1238 | 4967 | 58373 | **64578** | +24.5% | −10.7% | 0 | 0 |

**Вывод:** **полный ранг EPIBTX_LNS: SYNC_STEP (72285) > STEP (68225) > TICK
(64578) > DEFAULT (51147).** LNS поднимает КАЖДЫЙ режим над базовым EPIBTX:
STEP +19.7% (57014), TICK +24.5% (51857). **EPIBTX_LNS·TICK НЕ падает**
(bad_exit=0, budget_viol=0) — в отличие от MSEPIBTX_TICK·TICK (тот крашит):
краш специфичен для multi-step per-tick класса, не для LNS-обёртки EPIBTX.
Дедлайн: STEP budget_viol=1 (async), TICK 0. Архивы:
`bench_results/epibtx_lns_{step,tick}_20260622/`.

### Краши (ответ на «пофикси все баги, чтобы всё работало»)
- ✅ **MSEPIBTX·STEP segfault — ИСПРАВЛЕН** (commit `84a936b2`, порт `skipped_init_`
  из EPIBTX): mid-primitive робот без валидной continuation на PREDICTED-состоянии
  ронял ASSERT 433/434 в async-воркере → SIGSEGV. Теперь помечается skipped, не
  резервируется, пропускается в build/tail; bad_exit=0 во всех 4 режимах × 29
  сценариев. Плюс force-or-skip на add_path/remove_path/tail (417/419/424/426/441/
  444/445). CURRENT-роботы (DEFAULT/SYNC/TICK) не конфликтуют → byte-identical.
- ⚠️ **НАЙДЕН новый: MSEPIBTX_TICK·TICK·simple-7 → SIGSEGV** (exit 139) на тике
  ~9990 внутри unmodifiable `Simulator::move` (вставка в std::list) → планер
  отдаёт невалидный horizon. НЕ reservation-OOB (`for_each_reservation_at_step`
  корректно бьёт tick<time_slots_total), НЕ ASSERT (9800 вызовов без abort).
  Отдельный класс (не покрыт фиксом MSEPIBTX). Бэктрейс —
  `bench_results/tick_variants_modes_20260622/msepibtx_tick_TICK_simple7_crash.txt`.
  Заведена follow-up задача на ASAN-root-cause (не слепой патч).

### Где улучшать (по данным)
- **SYNC_STEP — универсально лучший режим** (у всех 5 планеров). Дефолт держать
  SYNC_STEP. DEFAULT — худший для EPIBTX-семейства (план строится заново, без
  предсказания); рассмотреть депрекацию DEFAULT для EPIBTX.
- **TICK деградирует ТОЛЬКО у MSEPIBTX-семейства** (rank 4/4: MSEPIBTX 22961,
  MSEPIBTX_TICK 24436 — per-tick replan дорогого multi-step не окупается + max
  planner-errors/wait). У EPIBTX-семейства TICK средний (rank 3/4) и даже растёт
  с LNS (EPIBTX_LNS·TICK 64578). Чинить именно MSEPIBTX·TICK или не использовать.
- **MSEPIBTX дорогой** (переполняет дедлайн, solve 2.3–3s) и слабее EPIBTX на
  мелких — multi-step здесь не окупается.
- **MSEPIBTX_TICK·TICK краш** — починить (invalid horizon → Simulator).
- **Телеметрия вызовов** непоследовательна: `dispatch.calls` читается из метрики
  **singleton**-планера (`active_planner_metrics` → `get_planner().get_metrics()`,
  planner_dispatch.cpp:1282). EPIBTX-цепочка в SYNC_STEP/TICK гоняет солвер через
  ОТДЕЛЬНЫЙ owned-инстанс `make_planner` (его `get()` инкрементит СВОЙ `metrics_`,
  не singleton'а) → CSV=0, хотя солвер реально вызывается и режим активен.
  MSEPIBTX-семейство этот owned-путь не использует → счётчик заполнен во всех
  режимах (потому и MSEPIBTX·TICK=9924, EPIBTX·STEP=1713 — populated). Это НЕ
  «executor минует Planner::get()» (get() вызывается, просто на другом инстансе).
  Источник-комментарий [`planner_metrics.hpp:10-12`](../../src/planner/planner_metrics.hpp)
  тоже неточен (его «STEP/TICK → calls==0» опровергается данными) — унифицировать.
- **EPIBTX_LNS·DEFAULT** игнорит тесные бюджеты (~979ms floor) — для строгого
  дедлайна использовать SYNC_STEP.

## Матрица: tasks (delay enable, 10k, depth=3)

Прогон 2026-05-31. **Жирным** — лучший режим в строке.

### simple-1..8 (Sum)

| planner | STEP | SYNC_STEP | DEFAULT | TICK |
|---------|-----:|----------:|--------:|-----:|
| EPIBTX  | 793 | 1031 | 1011 | **1035** |
| MSEPIBTX| 714 | 781 | **945** | 641 |

### tunnel-2..24 (Sum)

| planner | STEP | SYNC_STEP | DEFAULT | TICK |
|---------|-----:|----------:|--------:|-----:|
| EPIBTX  | 4066 | **4288** | 3607 | 3788 |
| MSEPIBTX| **3610** | 1951 | 2244 | 829 |

### maze-A/B+room-A/B+rand-A/B/C/D (Sum)

| planner | STEP | SYNC_STEP | DEFAULT | TICK |
|---------|-----:|----------:|--------:|-----:|
| EPIBTX  | **34854** | 34315 | 22949 | 27565 |
| MSEPIBTX| **35281** | 30905 | 28147 | 14611 |

### Выводы из матрицы

- **EPIBTX SYNC_STEP — самый сбалансированный по бенчу** (1031 / 4288 / 34315): лучший
  или почти-лучший на всех трёх семействах. Но это бенч-победитель, а **не** shipped-режим:
  kDefaults = STEP (config.hpp:1378), потому что STEP≈SYNC_STEP на maze-A/B+room-A/B+rand-A/B/C/D/fulfill (см. ниже),
  а async STEP не блокирует main-поток.
- **EPIBTX STEP ≈ SYNC_STEP на maze-A/B+room-A/B+rand-A/B/C/D** (34854 vs 34315; STEP даже чуть выше), но SYNC_STEP
  лучше на tunnel (4288 vs 4066) и simple (1031 vs 793). SYNC (синхронный
  вызов без async worker'а) выигрывает там, где async STEP теряет на boundary-latency;
  на maze-A/B+room-A/B+rand-A/B/C/D/fulfill, где разница в пределах шума, выбран STEP.
- **MSEPIBTX STEP — чемпион maze-A/B+room-A/B+rand-A/B/C/D** (35281, чуть выше EPIBTX STEP 34854), но
  на tunnel/simple проваливается в SYNC_STEP/TICK. Multi-step horizon помогает
  только на больших открытых картах.
- **DEFAULT слабее везде** кроме MSEPIBTX-simple (945) — параллельный
  planner+тяжёлый PRIORITY_TPG executor проигрывают синхронному side-channel'у.
- **TICK**: ОК только для EPIBTX-simple (1035, лучший там); для MSEPIBTX
  деградирует катастрофически (maze-A/B+room-A/B+rand-A/B/C/D 14611, tunnel 829) — per-tick replan для
  multi-step планера несовместим.
- **delays стоят дороже на maze-A/B+room-A/B+rand-A/B/C/D, чем на fulfill**: EPIBTX STEP maze-A/B+room-A/B+rand-A/B/C/D 39841
  (disable, прошлые прогоны) → 34854 (enable) = −13%. На fulfill было всего −2%.

### Re-run 2026-06-04 (`--parallel 32`, + heatmap) — воспроизведение

Повтор матрицы с теми же флагами, но `--parallel 32 --threads 1` и `--heatmaps png`
(C++ пишет `out.json["heatmap"]`, benchmark.py рендерит PNG; maze-A/B+room-A/B+rand-A/B/C/D — `-c 2`, чтобы
не раздувать out.json). **Жирным** — лучший режим в строке.

| family · planner | STEP | SYNC_STEP | DEFAULT | TICK |
|---|-----:|----------:|--------:|-----:|
| simple EPIBTX   | 778 | 997 | 992 | **1017** |
| simple MSEPIBTX | 786 | 781 | **904** | 682 |
| tunnel EPIBTX   | 3656 | **4378** | 3687 | 3823 |
| tunnel MSEPIBTX | **3691** | 1772 | 1792 | 955 |
| maze-A/B+room-A/B+rand-A/B/C/D EPIBTX    | 32832 | **34103** | 23166 | 26972 |
| maze-A/B+room-A/B+rand-A/B/C/D MSEPIBTX  | **33085** | 29951 | 27890 | 14361 |

**Воспроизводится 1:1 по выводам** (variance ≤ ~6%, от parallel 32-контеншена vs
16): EPIBTX SYNC_STEP сбалансирован (997/4378/34103), MSEPIBTX STEP — чемпион maze-A/B+room-A/B+rand-A/B/C/D
(33085), DEFAULT слаб на tunnel/maze-A/B+room-A/B+rand-A/B/C/D, TICK убивает MSEPIBTX (maze-A/B+room-A/B+rand-A/B/C/D 14361, tunnel 955),
TICK лучший на EPIBTX-simple (1017). Heatmap'ы (visit/wait/forward/rotate, 64×64…3×3)
и CSV — в `logs_modematrix_{simple,tunnel,dense}/`; heatmap-конвейер и раскладка
логов — [`mode_matrix_heatmap.md`](mode_matrix_heatmap.md).
Оговорка: maze-A/B+room-A/B+rand-A/B/C/D out.json 17/64 — вырожденная MSEPIBTX×TICK/rand пишет ~1.5GB
несжимаемый `actualPaths`, не грузится/не тянется (heatmap+throughput для неё есть).

### fulfill-A/B (tasks, delay enable, 10k, threads 32)

**Жирным** — лучший режим в строке.

#### fulfill-A (10000 агентов, budget 5000ms)

| planner | STEP | SYNC_STEP | DEFAULT | TICK |
|---------|-----:|----------:|--------:|-----:|
| EPIBTX  | 15267 | **15454** | 4449 | 15066 |
| MSEPIBTX| **15727** | 952 | 9481 | 264 |

#### fulfill-B (5000 агентов, budget 900ms)

| planner | STEP | SYNC_STEP | DEFAULT | TICK |
|---------|-----:|----------:|--------:|-----:|
| EPIBTX  | 20883 | **21546** | 17434 | 19938 |
| MSEPIBTX| **20937** | 2993 | 18609 | 699 |

#### Выводы из fulfill-матрицы

- **EPIBTX SYNC_STEP — лучший на fulfill по бенчу** (15454 / 21546), но shipped-режим
  STEP идёт по пятам (15267 / 20883, разница <1.3% / <3%) — поэтому flagship = STEP.
- **MSEPIBTX STEP ≈ EPIBTX SYNC_STEP** (15727/20937 vs 15454/21546) — на fulfill
  MSEPIBTX-STEP даже чуть выше на A. Но MSEPIBTX в SYNC_STEP/TICK **рушится**
  (952/264 на A, 2993/699 на B) — assert dirty-state / per-tick несовместимость.
- **DEFAULT на fulfill-A провал** (EPIBTX 4449) — тяжёлый PRIORITY_TPG
  process_new_plan на 10000 агентов не успевает; на fulfill-B (5000) терпимо (17434).
- **TICK** для EPIBTX рабочий (15066/19938) но медленный (~1000с wall), для
  MSEPIBTX мёртв.
- Вердикт: **связка EPIBTX STEP (kDefaults, config.hpp:1378) держится и на fulfill** —
  STEP≈SYNC_STEP в пределах шума, async STEP выбран как shipped-режим.

## Матрица: non-LNS EPIBTX-family × planner mode × op_inherit (2026-06-21)

Цель — найти лучшую комбинацию (планер × режим × inheritance). Полная декартова
матрица, 1392 ячейки:

```
./scripts/run_remote.sh --scenario simple tunel maze-A maze-B room-A room-B rand-A rand-B rand-C rand-D \
  --planners EPIBT EPIBTX MSEPIBTX EPIBTX_TICK EPIBTX_MICRO MSEPIBTX_TICK \
  --env-sweep LORR_PLANNER_MODE=DEFAULT,STEP,SYNC_STEP,TICK \
  --env-sweep LORR_EPIBTX_OP_INHERIT=0,1 --parallel 16 --threads 1 --steps 10000
```
scheduler/executor/guidance = CONFIG (TOPK_HG·BG / PRIORITY_TPG / GG ENABLE), 10k, real delay.
`finished_total` = simple Σ8 + tunel Σ13 + maze-A/B+room-A/B+rand-A/B/C/D Σ8 (29 сценариев). op0/op1 = LORR_EPIBTX_OP_INHERIT.

| planner | DEFAULT op0/op1 | STEP op0/op1 | SYNC_STEP op0/op1 | TICK op0/op1 |
|---|---:|---:|---:|---:|
| EPIBT | 29009 / 28259 | 39872 / 40351 | 43650 / 42978 | 25491 / 27595 |
| **EPIBTX** | 39799 / 41390 | 56048 / 55629 | 58708 / **60003** | 43546 / 55312 |
| EPIBTX_MICRO | 41211 / 40669 | 53354 / 53761 | 57806 / 57976 | 44662 / 48079 |
| MSEPIBTX | 39997 / 39394 | ⚠CRASH | 41732 / 41579 | 24987 / 23741 |
| EPIBTX_TICK | 33033 / 32183 | ⚠CRASH | 12281*/ 22309* | 36206 / 35221 |
| MSEPIBTX_TICK | 38685 / 39001 | ⚠CRASH | 41945 / 41088 | 16244*/ 24973 |

(`*` = неполная группа — остаток rand-ячеек EPIBTX_TICK·SYNC_STEP (26-27/29) + MSEPIBTX_TICK·TICK
op0 (28/29) флаки-крашатся в параллели даже на дозапуске; SYNC_STEP/TICK основной массой
заполнены 29/29 после re-run. DEFAULT/STEP/прочие планеры — из исходного прогона.)

**Лучшая комбинация: `EPIBTX · SYNC_STEP · op_inherit=1` = 60003.** Топ-тир —
EPIBTX/EPIBTX_MICRO в SYNC_STEP. Для лучшего планера (EPIBTX) режимы ранжируются
**SYNC_STEP (60003) > STEP (56048) > TICK (55312) > DEFAULT (41390)** — SYNC_STEP бьёт
STEP (predict на async-boundary хуже свежего sync-состояния; согласуется с прежними
наблюдениями). EPIBT — слабейший (нет X-резервации); MSEPIBTX-семейство хуже EPIBTX везде.

**op_inherit (применяется к EPIBTX-цепочке — реально влияет на EPIBTX):**
DEFAULT +4.0% (39799→41390), SYNC_STEP +2.2% (58708→60003), **TICK +27%** (43546→55312),
STEP −0.7% (шум). → inheritance помогает во всех персистентных режимах (особенно TICK),
нейтрально в STEP. **Лучшее везде с op_inherit=1, кроме STEP (нейтрал).**

⚠ **CRASH-находка → корень найден + 2/3 пофикшено (коммит 9132ea23).**
`MSEPIBTX`/`MSEPIBTX_TICK`/`EPIBTX_TICK`·STEP **детерминированно падали** (abort, не contention —
`--parallel 1` тоже) для multi-agent. **Корень (addr2line):** в STEP воркер планирует на
PREDICTED робото-снапшоте; forward-roll может оставить агента **mid-primitive без валидной
continuation-операции** (`robot_desires[r]` пуст) → `ASSERT(437/544/436)` прямо в async
`worker_loop` → abort. На CURRENT-роботах (DEFAULT/SYNC/TICK) кейс не возникает (там 29/29).
EPIBTX (epibtx.cpp:2895) тот же кейс делает **fallback на op 0 (WWW)** — Simulator всё равно
форсит примитив. Зеркалю в 3 планерах. **Верифиц (STEP, simple+tunel, --parallel 16):
MSEPIBTX_TICK 42/42 ✓, EPIBTX_TICK 42/42 ✓** (фикс работает).
**MSEPIBTX — частично:** проходит assert 437, но упирается во ВТОРОЙ, более глубокий
`ASSERT 417` («pos already used», add_path/seed-резервация, msepibtx.cpp:414) — его алгоритм
**assumes conflict-free input**, а STEP-предикт создаёт конфликты (два агента форсятся в одну
клетку). EPIBTX резолвит PIBT-стилем, MSEPIBTX — нет. Нужен PIBT-резолв конфликтов в seeding
MSEPIBTX (глубже, отдельная задача; MSEPIBTX·STEP всё равно ≈0 finished — broken). Не флагман.
Fallback в DEFAULT/SYNC/TICK = no-op → без регресса.

---

## STEP(N) / SYNC_STEP(N): свип периода boundary — EPIBTX (2026-06-21)

Фича (коммит 82c72149): `LORR_STEP_PERIOD=N` задаёт период вызова планнера. STEP(N) —
boundary каждые N тиков + бюджет worker'а = N тиков; SYNC_STEP(N) — решать каждые N тиков,
бюджет фиксирован (синхронно до executor-дедлайна). `N=0`/unset = action_cost (дефолт).

```
./scripts/run_remote.sh --scenario simple tunel maze-A maze-B room-A room-B rand-A rand-B rand-C rand-D --planners EPIBTX \
  --env-sweep LORR_PLANNER_MODE=STEP,SYNC_STEP --env-sweep LORR_STEP_PERIOD=0,1,2,3,5 \
  --env-sweep LORR_EPIBTX_OP_INHERIT=1 --parallel 16 --threads 1 --steps 10000
```
EPIBTX, op_inherit=1, finished_total (simple Σ8 + tunel Σ13 + maze-A/B+room-A/B+rand-A/B/C/D Σ8 = 29):

| mode | N=0 (=action_cost) | N=1 | N=2 | N=3 | N=5 |
|---|---:|---:|---:|---:|---:|
| STEP | **57017** | 56056 | 40314 | 44856 | 43106 |
| SYNC_STEP | **59854** | 54856 | 45761 | 49838 | 50783 |

**Вывод: дефолтный период (action_cost, N=0) — лучший в обоих режимах; фиксированный
малый N только ХУЖЕ.** N=0≈N=1 — топ; N=2 — худший (−29% STEP / −24% SYNC vs N=0); N=3/5
между. Немонотонно → период должен совпадать с границей action-примитива (action_cost);
произвольный N (особенно не-делитель) ре-планит агентов в середине примитива → срыв
координации. SYNC_STEP·N=0 = 59854 ≈ матрица EPIBTX·SYNC_STEP·op1 60003 (в пределах шума,
воспроизводит лучшую комбинацию). **Фича работает (свип прошёл), но укорачивать период не
окупается на этих картах — дефолт остаётся оптимальным.** (Свипнут лучший планер EPIBTX как
репрезентативный; для MSEPIBTX-семейства STEP(N) недоступен из-за worker-ctor-краша выше.)
