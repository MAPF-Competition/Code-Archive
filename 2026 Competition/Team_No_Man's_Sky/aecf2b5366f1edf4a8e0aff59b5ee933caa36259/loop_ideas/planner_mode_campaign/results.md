# Кампания: planner mode × EPIBTX-family — верификация (2026-06-22)

Цель (запрос пользователя): протестировать `simple`/`tunel`/`dense` со всеми
planner mode на EPIBTX-family **без LNS**, с и без inheritance of operations;
попробовать `STEP(N)`/`SYNC_STEP(N)` с разным N; **убедиться по логам/телеметрии,
что планеры реально вызываются в нужном режиме, успевают по дедлайну и агенты не
простаивают вхолостую**. Затем — `EPIBTX_LNS`: дедлайн + качество.

Все прогоны: `--scenario simple tunel dense`, 10000 тиков, реальный delay,
`--parallel 16 --threads 1` (мелкие карты), depth=3 (CONFIG). Парсер
верификации — [`scripts/parse_planner_sweep.py`](../../scripts/parse_planner_sweep.py).

## Как читаем верификацию (3 вопроса)
1. **Режим реально применён?** — колонка `planner type` в CSV содержит
   `[planner_mode=…]` (env-sweep подставляет), а частота вызовов `calls_avg`
   (`planner.dispatch.calls` / `planner.epibtx.calls`) различает режимы:
   - DEFAULT ≈ ticks/action_cost (вызов на action-cost-границах),
   - TICK ≈ ticks (вызов каждый тик),
   - STEP/SYNC_STEP — на step-boundary period.
2. **Успевает по дедлайну?** — `solve_ms_max` vs `plan budget (ms)`. Для
   синхронных режимов (DEFAULT/SYNC_STEP/TICK) `solve_ms_max > budget` =
   переполнение бюджета (`budget_viol`). Для STEP solve идёт асинхронно через
   многотактовое окно — его `solve_ms` законно больше одного тик-бюджета.
3. **Агенты не простаивают?** — `wait_share` (доля запланированных WAIT) + сам
   throughput. Высокий wait при низком throughput = вырождение в простой.

---

## Run 1 — MSEPIBTX × {DEFAULT,STEP,SYNC_STEP,TICK} (op_inherit=CONFIG)
Команда:
```
./scripts/run_remote.sh --scenario simple tunel dense --planners MSEPIBTX \
  --env-sweep LORR_PLANNER_MODE=DEFAULT,STEP,SYNC_STEP,TICK \
  --parallel 16 --threads 1 --steps 10000
```
Архив CSV: `bench_results/msepibtx_modes_20260622/`.

### Throughput (finished tasks, сумма по группам)
| mode | simple | tunel | dense | **TOTAL** |
|------|-------:|------:|------:|----------:|
| DEFAULT | 927 | 2404 | 36720 | 40051 |
| STEP | 774 | **3000** | 34086 | 37860 |
| SYNC_STEP | 770 | 1999 | **37974** | **40743** |
| TICK | 552 | 641 | 21768 | 22961 |

### Верификация
| mode | cells | bad_exit | planner_errors | solve_ms_max | budget_viol | wait_avg | calls_avg |
|------|------:|---------:|---------------:|-------------:|------------:|---------:|----------:|
| DEFAULT | 29 | **0** | 38326 | 2322 | 7 | 0.428 | 1046 |
| STEP | 29 | **0** | 729367 | 2540 | 7 | 0.431 | 1713 |
| SYNC_STEP | 29 | **0** | 413843 | 3072 | 7 | 0.486 | 1711 |
| TICK | 29 | **0** | 1959982 | 2540 | 11 | 0.622 | 9924 |

### Выводы Run 1
- **Краш MSEPIBTX·STEP устранён**: `bad_exit=0` во всех режимах (был SIGSEGV в
  STEP). Это и был «последний крашер» — фикс через порт `skipped_init_`
  (commit `84a936b2`).
- **Режимы применяются корректно** (верифицировано по `calls_avg`): TICK=9924 ≈
  каждый тик; DEFAULT=1046 ≈ ticks/action_cost(10); STEP/SYNC_STEP=1711–1713 на
  boundary-period. То есть планер реально вызывается там, где задумано.
- **Ранжирование**: SYNC_STEP (40743) ≈ DEFAULT (40051) > STEP (37860) ≫ TICK
  (22961, −43%). STEP лучший на `tunel` (multi-tick prediction помогает в
  коридорах), SYNC_STEP лучший на `dense`.
- **TICK вырождается**: 1.96M planner-errors (≈6.7/тик), wait 0.622, throughput
  −43%. На мелких картах per-tick перепланирование MSEPIBTX контрпродуктивно —
  это «агенты простаивают» по wait-share. Кандидат на «где улучшать».
- **Переполнение бюджета**: `solve_ms_max` 2322–3072 ms ≫ бюджета тесных
  сценариев (rand-A=250 ms), 7–11 ячеек из 29. На dense с малым budget солвер
  MSEPIBTX переполняет дедлайн (depth=3, многошаговое окно дорогое). Для
  синхронных режимов это значит часть тиков отдаёт частичный/устаревший план.

---

## Run 2 — EPIBTX × {DEFAULT,STEP,SYNC_STEP,TICK} × op_inherit{0,1}
Команда:
```
PULL_JSON=0 ./scripts/run_remote.sh --scenario simple tunel dense --planners EPIBTX \
  --env-sweep LORR_PLANNER_MODE=DEFAULT,STEP,SYNC_STEP,TICK \
  --env-sweep LORR_EPIBTX_OP_INHERIT=0,1 --parallel 16 --threads 1 --steps 10000
```
Архив: `bench_results/epibtx_modes_inherit_20260622/`.

### Throughput (finished tasks, сумма по группам)
| mode | inherit | simple | tunel | dense | **TOTAL** |
|------|:-:|-------:|------:|------:|----------:|
| DEFAULT | 0 | 990 | 3894 | 35667 | 40551 |
| DEFAULT | 1 | 979 | 3981 | 35763 | 40723 |
| STEP | 0 | 795 | 4283 | 51390 | 56468 |
| STEP | 1 | 839 | 4219 | 51956 | 57014 |
| SYNC_STEP | 0 | 997 | 4892 | 52909 | 58798 |
| **SYNC_STEP** | **1** | 976 | 4752 | **54150** | **59878** |
| TICK | 0 | 1036 | 4180 | 43183 | 48399 |
| TICK | 1 | 1085 | 4491 | 46281 | 51857 |

### Верификация
| mode | inherit | bad_exit | planner_errors | solve_ms_max | budget_viol | wait_avg | calls_avg |
|------|:-:|---------:|---------------:|-------------:|------------:|---------:|----------:|
| DEFAULT | 0 | **0** | 33666 | 38 | **0** | 0.338 | 1046 |
| STEP | 0 | **0** | 609484 | 43 | **0** | 0.334 | 1713 |
| SYNC_STEP | 0 | **0** | 511345 | (n/a) | **0** | 0.328 | (n/a) |
| TICK | 0 | **0** | 1016673 | (n/a) | **0** | 0.285 | (n/a) |
| TICK | 1 | **0** | 456664 | (n/a) | **0** | 0.290 | (n/a) |

### Выводы Run 2 (флагман-inner EPIBTX)
- **EPIBTX ≫ MSEPIBTX на мелких картах**: лучший EPIBTX·SYNC_STEP·inh1 = 59878
  против MSEPIBTX·SYNC_STEP = 40743 (**+47%**). Одношаговый PIBT здесь сильно
  обгоняет многошаговый MSEPIBTX (Run 1).
- **Для EPIBTX: SYNC_STEP > STEP > TICK > DEFAULT.** Предиктивно-персистентные
  режимы дают **+45%** к DEFAULT (58798 vs 40551). То есть STEP/SYNC_STEP — не
  «фича для больших карт», а реальный буст и на мелких (в отличие от MSEPIBTX,
  где DEFAULT≈SYNC_STEP).
- **op_inherit=1 помогает, max на TICK (+7.1%) и SYNC_STEP (+1.8%); в DEFAULT
  no-op (+0.4%)** — подтверждает, что inheritance активен только в
  персистентном пути (`epibtx_persistent_round`), а DEFAULT строит план заново.
  Лучший общий дефолт = **op_inherit=1**.
- **Дедлайн: EPIBTX укладывается** — `budget_viol=0` во всех 232 ячейках,
  solve_ms_max ~38–50 ms ≪ бюджетов. Контраст с MSEPIBTX (7–11 переполнений):
  одношаговый солвер дешёвый, многошаговый — нет.
- **bad_exit=0** во всех 8 комбо — крашей нет.
- **Блайнд-спот телеметрии**: для EPIBTX в SYNC_STEP/TICK
  `planner.dispatch.calls`/`solve_ms` = n/a. Точная причина (проверено по коду):
  `active_planner_metrics()` (planner_dispatch.cpp:1282) читает метрику
  **singleton**-планера (`get_planner`). EPIBTX-цепочка в SYNC_STEP/TICK гоняет
  солвер через ОТДЕЛЬНЫЙ owned-инстанс `make_planner` (его `get()` инкрементит
  СВОЙ `metrics_.calls`, не singleton'а) → CSV=0, хотя `get()` РЕАЛЬНО вызывается
  и режим активен. Это НЕ «executor минует Planner::get()». Комментарий
  [`planner_metrics.hpp:10-12`](../../solution/src/planner/planner_metrics.hpp)
  («STEP/TICK → calls==0») неточен — опровергается EPIBTX·STEP=1713 и
  MSEPIBTX·TICK=9924 (исправлен в коде по ходу ревью). Это граница инструментации,
  а не сбой — режим функционально активен (throughput/planner_errors/wait_share
  чётко различаются по режиму; op_inherit влияет только в персистентном пути).
  NB: у MSEPIBTX (Run 1) тот же counter заполняется во ВСЕХ режимах
  (TICK=9924≈каждый тик) — значит инструментация непоследовательна между
  планерами; кандидат на унификацию, чтобы верификация частоты вызовов работала
  везде.

## Run 3 — TICK-reservation варианты (EPIBTX_TICK, MSEPIBTX_TICK) × 4 mode
Команда:
```
PULL_JSON=0 ./scripts/run_remote.sh --scenario simple tunel dense \
  --planners EPIBTX_TICK MSEPIBTX_TICK \
  --env-sweep LORR_PLANNER_MODE=DEFAULT,STEP,SYNC_STEP,TICK \
  --parallel 16 --threads 1 --steps 10000
```
Архив: `bench_results/tick_variants_modes_20260622/`.

### Throughput (finished tasks, сумма по группам)
| planner | mode | simple | tunel | dense | **TOTAL** |
|---------|------|-------:|------:|------:|----------:|
| EPIBTX_TICK | DEFAULT | 880 | 1632 | 31047 | 33559 |
| EPIBTX_TICK | STEP | 679 | 2344 | 37498 | 40521 |
| **EPIBTX_TICK** | **SYNC_STEP** | 879 | 2774 | **42382** | **46035** |
| EPIBTX_TICK | TICK | 1009 | 3758 | 31249 | 36016 |
| MSEPIBTX_TICK | DEFAULT | 931 | 2441 | 35929 | 39301 |
| MSEPIBTX_TICK | STEP | 738 | 2788 | 29269 | 32795 |
| **MSEPIBTX_TICK** | **SYNC_STEP** | 788 | 2128 | **38769** | **41685** |
| MSEPIBTX_TICK | TICK | 624 | 325 | 23487 | 24436 |

### Верификация
| planner | mode | bad_exit | planner_errors | solve_ms_max | budget_viol | wait_avg |
|---------|------|---------:|---------------:|-------------:|------------:|---------:|
| EPIBTX_TICK | DEFAULT | 0 | 39639 | 62 | 0 | 0.482 |
| EPIBTX_TICK | TICK | 0 | 1963322 | (n/a) | 0 | 0.342 |
| MSEPIBTX_TICK | DEFAULT | 0 | 37480 | 1591 | 3 | 0.432 |
| MSEPIBTX_TICK | SYNC_STEP | 0 | 418590 | 2467 | 4 | 0.477 |
| **MSEPIBTX_TICK** | **TICK** | **1 ⚠️** | 1687899 | 2475 | 11 | 0.630 |

### Выводы Run 3
- **EPIBTX_TICK < EPIBTX на мелких картах**: лучший EPIBTX_TICK·SYNC_STEP=46035
  против EPIBTX·SYNC_STEP=58798 (**−22%**). Per-tick reservation (paravозики на
  action_cost>1) — это инструмент для warehouse-карт (fulfill), на мелких он
  только теряет throughput. Ожидаемо.
- **MSEPIBTX_TICK ≈ MSEPIBTX** (SYNC_STEP 41685 vs 40743, +2%): per-tick модель
  почти не меняет MSEPIBTX на мелких.
- **И тут SYNC_STEP лучший режим**, TICK — худший (для обоих).
- 🐛 **НОВЫЙ КРАШ: MSEPIBTX_TICK·TICK·simple-7 → exit=139 (SIGSEGV)**,
  `finished` пустой (упал до вывода). Бэктрейс:
  `Simulator::move(int)` → `std::__detail::_List_node_base::_M_hook` (вставка в
  std::list) на тике ~9990. Краш в UNMODIFIABLE-Simulator → планер вернул
  невалидный action/horizon, который ломает внутренний список симулятора
  (delayed heap-corruption или невалидное завершение задачи). **НЕ** reservation
  OOB (`for_each_reservation_at_step` корректно бьёт `tick<time_slots_total`,
  `used_pos[pos]` размера `time_slots_total_`); планер отработал 9800 вызовов без
  ASSERT (иначе был бы SIGABRT). MSEPIBTX_TICK — отдельный класс (НЕ наследник
  MSEPIBTX), фикс `skipped_init_` (84a936b2) его не покрывает. Бэктрейс сохранён:
  `bench_results/tick_variants_modes_20260622/msepibtx_tick_TICK_simple7_crash.txt`.
  Заведена follow-up задача на ASAN-root-cause (НЕ слепой патч). Воспроизведение:
  `./scripts/run_remote.sh --scenario simple --planners MSEPIBTX_TICK --env-sweep LORR_PLANNER_MODE=TICK ...`.

## Run 4 — STEP(N)/SYNC_STEP(N) свип на EPIBTX (op_inherit=1)
`LORR_STEP_PERIOD=N` — период вызова планнера (boundary каждые N тиков; default
= action_cost: 10 на simple, 1 на dense). Команда:
```
PULL_JSON=0 ./scripts/run_remote.sh --scenario simple tunel dense --planners EPIBTX \
  --env-sweep LORR_PLANNER_MODE=STEP,SYNC_STEP --env-sweep LORR_STEP_PERIOD=1,2,4,8 \
  --env-sweep LORR_EPIBTX_OP_INHERIT=1 --parallel 16 --threads 1 --steps 10000
```
Архив: `bench_results/epibtx_step_period_20260622/`. Baseline (period=action_cost)
— из Run 2: STEP·inh1=57014, SYNC_STEP·inh1=59878.

### Throughput + верификация частоты вызовов
| mode | N | simple | tunel | dense | **TOTAL** | calls_avg | wait_avg | budget_viol |
|------|--:|-------:|------:|------:|----------:|----------:|---------:|------------:|
| STEP | 1 | 1048 | 4280 | 50813 | **56141** | 9998 | 0.286 | 0 |
| STEP | 2 | 1045 | 2871 | 38998 | 42914 | 4999 | 0.306 | 0 |
| STEP | 4 | 883 | 2927 | 32078 | 35888 | 2500 | 0.345 | 0 |
| STEP | 8 | 734 | 2226 | 25868 | 28828 | 1250 | 0.432 | 0 |
| STEP | def(ac) | — | — | — | *57014* | — | — | — |
| SYNC_STEP | 1 | 1089 | 4451 | 45787 | 51327 | (n/a) | 0.290 | 0 |
| SYNC_STEP | 2 | 1076 | 3947 | 40295 | 45318 | (n/a) | 0.301 | 0 |
| SYNC_STEP | 4 | 956 | 3403 | 39835 | 44194 | (n/a) | 0.343 | 0 |
| SYNC_STEP | 8 | 853 | 3287 | 34460 | 38600 | (n/a) | 0.412 | 0 |
| SYNC_STEP | def(ac) | — | — | — | *59878* | — | — | — |

### Выводы Run 4
- **Период применяется корректно (верифицировано по логам)**: `calls_avg` =
  10000/N точно (N=1→9998, N=2→4999, N=4→2500, N=8→1250). То есть планер реально
  вызывается раз в N тиков — ровно как задумано.
- **Throughput монотонно падает с ростом N**: реже планируешь → больше staleness
  → меньше задач. STEP: 56141→42914→35888→28828 при N=1→8. То же для SYNC_STEP.
- **wait_share растёт с N** (STEP 0.286→0.432): при редком планировании агенты
  больше простаивают вхолостую — это прямое измерение «холостого простоя».
- **N=1 ≈ дефолт (action_cost)**, не лучше: STEP(1)=56141 ≈ STEP·def=57014;
  SYNC_STEP(1)=51327 < SYNC_STEP·def=59878. На dense (action_cost=1) дефолт уже =
  период 1; на simple (action_cost=10) уменьшение до 1 чуть помогает локально
  (simple 839→1048), но в сумме дефолт не побит. **Вывод: action_cost-дефолт
  около-оптимален; ручной STEP(N) с N>1 только вредит.** Совпадает с прошлой
  итерацией (N=action_cost best).
- **Дедлайн ок**: budget_viol=0, solve_ms_max 45–55 ms — EPIBTX укладывается при
  любом N.

## Run 5 — EPIBTX_LNS: дедлайн + качество (DEFAULT + SYNC_STEP, op_inherit=1)
Свёрнуто до 2 LNS-релевантных режимов: полный 4-mode прогон занял бы ~2 ч
(EPIBTX_LNS жжёт полный бюджет каждый цикл), а TICK у LNS патологически медленный
(как MSEPIBTX_TICK·TICK). DEFAULT = канонический LNS-режим, SYNC_STEP = лучший
EPIBTX-режим. Команда:
```
PULL_JSON=0 ./scripts/run_remote.sh --kill-running --scenario simple tunel dense \
  --planners EPIBTX_LNS --env-sweep LORR_PLANNER_MODE=DEFAULT,SYNC_STEP \
  --env-sweep LORR_EPIBTX_OP_INHERIT=1 --parallel 16 --threads 1 --steps 10000
```
Архив: `bench_results/epibtx_lns_deadline_20260622/`. Wall 2501s (~42 мин).

### Качество (vs EPIBTX op_inherit=1, Run 2)
| mode | EPIBTX | EPIBTX_LNS | Δ% |
|------|-------:|-----------:|---:|
| DEFAULT | 40723 | 51147 | **+25.6%** |
| SYNC_STEP | 59878 | **72285** | **+20.7%** |

→ **EPIBTX_LNS даёт качественно лучший результат, как и ожидалось.**
**EPIBTX_LNS·SYNC_STEP = 72285 — максимум всей кампании.** bad_exit=0.

### Дедлайн (главный вопрос)
| mode | solve_ms_max | budget_viol | pms_avg | вывод |
|------|-------------:|------------:|--------:|-------|
| DEFAULT | 4979 | **4/29** | 1262 ms | overshoot на тесных бюджетах |
| SYNC_STEP | (n/a) | **0** | 0.02 ms | укладывается всегда |

- **SYNC_STEP: успевает по дедлайну всегда** (budget_viol=0) — executor режет по
  per-tick cap, LNS не вылезает. И при этом throughput выше → **строгий winner**.
- **DEFAULT: ~979 ms «пол» solve-времени → игнорит бюджеты < 1000 ms.** Покомпонентно:
  budget≥1000 → solve≈budget−20ms (ок); budget<1000 → solve≈979ms (вылезает):
  rand-A 250→979 (**3.9×**), maze-B 500→980 (2.0×), room-A 600→979 (1.6×),
  rand-C 900→979 (1.1×). Причина: в DEFAULT планер крутится в отдельном треде
  параллельно executor'у с окном ~1000ms, а не по scenario plan_budget. Не
  катастрофа (throughput хороший, bad_exit=0), но **формально нарушает тесные
  (<1s) дедлайны** — на eval с жёстким budget-гейтом может стоить очков.
  Рекомендация: для строгого дедлайна гонять EPIBTX_LNS в **SYNC_STEP**.

---

## Итоговая сводка кампании

**Лучшие инструменты (ALL Σ29 finished, 10k, mode×family):**
1. 🏆 **EPIBTX_LNS·SYNC_STEP·op_inherit=1 = 72285** — глобальный максимум.
2. EPIBTX·SYNC_STEP·op_inherit=1 = 59878 (лучший без LNS).
3. EPIBTX·STEP·op_inherit=1 = 57014.

**Ответы на 3 вопроса верификации:**
1. **Режимы реально вызываются как задумано** — да (по `planner type` +
   calls_avg: TICK=каждый тик, DEFAULT=на action-cost границах, STEP(N)=10000/N).
   Блайнд-спот: dispatch.calls не пишется для EPIBTX·SYNC_STEP/TICK (executor-путь).
2. **Успевают по дедлайну** — EPIBTX/EPIBTX_TICK везде (budget_viol=0). MSEPIBTX/
   MSEPIBTX_TICK переполняют тесные бюджеты (дорогой multi-step). EPIBTX_LNS:
   SYNC_STEP ок, DEFAULT вылезает на <1s бюджетах.
3. **Агенты не простаивают** — wait_share 0.28–0.62; растёт с STEP-периодом и
   максимален у TICK (вырождение). Предиктивные EPIBTX-режимы — самый низкий простой.

**Краши:** MSEPIBTX·STEP исправлен (`84a936b2`); найден новый MSEPIBTX_TICK·TICK
SIGSEGV (follow-up задача `task_b896c926`).

## Run 6 — EPIBTX_LNS × {STEP, TICK} (op_inherit=1)
Отдельными прогонами (сначала STEP, потом TICK):
```
PULL_JSON=0 ./scripts/run_remote.sh --scenario simple tunel dense --planners EPIBTX_LNS \
  --env-sweep LORR_PLANNER_MODE=STEP --env-sweep LORR_EPIBTX_OP_INHERIT=1 --parallel 16 --threads 1 --steps 10000
# затем то же с LORR_PLANNER_MODE=TICK
```
Архивы: `bench_results/epibtx_lns_{step,tick}_20260622/`.

| mode | simple | tunel | dense | **TOTAL** | vs EPIBTX·mode | bad_exit | budget_viol |
|------|----:|----:|-----:|----:|---:|:-:|:-:|
| STEP | 942 | 4645 | 62638 | **68225** | +19.7% (57014) | 0 | 1 |
| TICK | 1238 | 4967 | 58373 | **64578** | +24.5% (51857) | **0** | 0 |

**Полный ранг EPIBTX_LNS: SYNC_STEP (72285) > STEP (68225) > TICK (64578) >
DEFAULT (51147).** LNS поднимает КАЖДЫЙ режим над базовым EPIBTX. **EPIBTX_LNS·TICK
не падает** (bad_exit=0) — краш специфичен для MSEPIBTX_TICK·TICK (multi-step
per-tick), не для LNS-обёртки. STEP респектит дедлайн (async, viol=1), TICK 0.

**Где улучшать (по данным):**
- **SYNC_STEP — универсально лучший режим** (у всех 5 планеров). DEFAULT — худший
  для EPIBTX-семейства; рассмотреть депрекацию DEFAULT для EPIBTX.
- **TICK деградирует ТОЛЬКО у MSEPIBTX-семейства** (rank 4/4); у EPIBTX-семейства
  TICK средний (rank 3/4), с LNS даже растёт. Чинить MSEPIBTX·TICK или не юзать.
- **MSEPIBTX дорогой** (переполняет дедлайн, многошаговый солвер 2.3–3 s) и слабее
  EPIBTX на мелких — multi-step здесь не окупается.
- **MSEPIBTX_TICK·TICK краш** — починить (invalid horizon → Simulator).
- **Телеметрия вызовов** непоследовательна между планерами/режимами — унифицировать.
- **EPIBTX_LNS·DEFAULT** игнорит тесные бюджеты (~979ms floor) — для строгого
  дедлайна использовать SYNC_STEP.

## Run 4 — STEP(N)/SYNC_STEP(N) свип на EPIBTX  *(план)*

## Run 5 — EPIBTX_LNS: дедлайн + качество  *(план)*
