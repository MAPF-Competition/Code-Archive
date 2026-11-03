# Executor — результаты замеров

## 2026-06-29 — Dev-baseline E-track фрейм: PRIORITY_TPG vs DEFAULT executor (MSEPIBTX, mode=DEFAULT)

**Цель кампании:** улучшать executor. Тест-фрейм (см. [[project_executor_etrack_recipe]]):
быстрый планер MSEPIBTX(3) в `PlannerMode::DEFAULT` (executor реально активен,
`executor_dispatch.cpp:4294`), top scheduler `TOPK_HUNGARIAN_GREEDY`/BACKGROUND/reassign, GG ENABLE.
DEFAULT/TFOG-планер — отдельный отложенный reference (TFOG ~hours-медленный, не для каждой итерации).

**Команда (ветка `execution-1`):**
```
run_remote.sh --scenario dense --planners MSEPIBTX --schedulers TOPK_HUNGARIAN_GREEDY \
  --guidances ENABLE --executors DEFAULT PRIORITY_TPG \
  --env-sweep LORR_PLANNER_MODE=DEFAULT --env-sweep LORR_TEST_OVERRIDES=0 \
  --steps 10000 --parallel 64 --threads 1
```
Конфиг: scheduler TOPK_HUNGARIAN_GREEDY (BACKGROUND+reassign+guard=6) · planner MSEPIBTX(3) mode=DEFAULT ·
guidance ENABLE · 10k тиков · real pDelay · p64×t1. Метрика = `numTaskFinished`. Single-run (шум:
maze/tunnel ±7-14% per-cell, rand ~1-1.5%, dense Σ ~1.5%).

### Итог по группам (finished, ЧЕСТНО — краш-ячейки исключены из ОБЕИХ сторон)

| группа | DEFAULT exec | PRIORITY_TPG | Δ% | заметка |
|---|---:|---:|---:|---|
| simple  |   736 |   792 | **+7.61%** | low-agent open |
| tunnel  |  1689 |  1856 | **+9.89%** | corridor; tunnel-8/10/12 +; tunnel-22/24 шумят |
| maze    |  5500 |  5464 | −0.65% | **flat** (within ±7-14% шума) — единственная не-win группа |
| room    | 16248 | 17025 | **+4.78%** | dense rooms |
| **rand**| **28663** | **33711** | **+17.61%** | open-congestion 1500 агентов — ДОМИНАНТА (+5048 задач) |
| **TOTAL** | **52836** | **58848** | **+11.38%** | |

Per-scenario: rand-C +37% (8916→12220), rand-B +23%, rand-A +15%, **rand-D −8.6%** (единств. rand-loss);
room +2..+8.5%; maze смешанно (maze-80 +47%, maze-300 −60% — шум).

**Вердикт:** PRIORITY_TPG = **+11.38%** над starter-kit DEFAULT executor, **выигрывает на всех группах
кроме maze (flat)**. Прежний research-эталон «+24.85%» был на GREEDY-шедулере; top scheduler
(BACKGROUND+reassign) уже извлекает часть координации → меньше остаётся executor'у. Рычаги дальше:
rand доминирует абсолютно (но PTPG уже там лидер — push сложен); веса priority НЕ свипались на этом
фрейме (config.hpp:2354 «нуждаются в sweep'е») → первый эксперимент = weight/max_passes sweep на rand/room.

**Важно про метод:** «проигрыши» simple/tunnel в первом (черновом) подсчёте были артефактом —
отсутствующие из-за краша PTPG-ячейки считались как 0. Честный подсчёт исключает краш-ячейки из обеих
сторон. Источник истины о конфиге = имя `out_*.json`, не память.

### ⚠️ Интермиттентный краш MSEPIBTX (планер, НЕ executor) — толерируем

~3% ячеек упали с **SIGSEGV в `straple::MSEPIBTX` конструкторе** (malloc, через
`bridge::plan_paths_epibt_family` → `BaseSystem::planner_wrapper`): этот прогон — PTPG simple-2/tunnel-4
+ DEFAULT-exec room-1. Падают ОБА executor'а → флакость планера MSEPIBTX (heap в/до конструктора),
НЕ executor-induced. Нондетерминизм run-to-run ([[project_sim_nondeterministic]]) → интермиттентно
(ASAN-репро simple-2/tunnel-4 НЕ воспроизвёл: 131/355 finished, PTPG там выигрывает +4.8%/+12%).
Решение: НЕ рабит-холить (планерный баг вне executor-задачи, не влияет на E-track где planner=TFOG);
исключать краш-ячейки из агрегатов. Ловить дорого (нужен loop-ASAN до триггера).

## 2026-06-29 — Эксперимент 1: `max_passes` свип (ВЫИГРЫШ +7.29% within-run)

Свип `LORR_PRIORITY_TPG_MAX_PASSES` ∈ {2,3,4} на dense, PRIORITY_TPG, тот же фрейм (within-run,
без between-run шума; крашей в этом прогоне не было). `max_passes` = лимит fixpoint-проходов
координации (`executor_priority_tpg_policy.cpp:1004,1352`): больше проходов → длиннее цепочки
contention резолвятся (STOP'нутый агент получает retry когда выше-приоритетный освободил клетку).

| группа | mp2 | mp3 | mp4 | mp4 vs mp2 |
|---|---:|---:|---:|---:|
| simple | 909 | 925 | 941 | +3.5% |
| tunnel | 2025 | 2115 | 2146 | +6.0% |
| maze | 4553 | 5510 | 4692 | +3.1% (mp3=+21% — maze-шум ±7-14%) |
| room | 17137 | 17372 | 17292 | +0.9% |
| **rand** | 33207 | 34622 | **36974** | **+11.3%** |
| **TOTAL** | **57831** | 60544 | **62045** | **+7.29%** |

**Вердикт: реальный выигрыш вне шума, монотонный** (mp3 +4.69%, mp4 +7.29%), драйвер — rand +11.3%
(congestion: больше проходов = больше агентов находят свободную клетку за тик). Цена — ~2× fixpoint-
compute, но executor <2% тика и dense planner-bound → бесплатно. Дефолт mp=2 был занижен на этом фрейме
(research-намёк «mp=2 уже достаточно» был на GREEDY-frame).

**NEXT:** (a) свип выше — mp ∈ {4,6,8} на dense (где плато?); (b) проверить mp4 на fulfill (real load,
бюджет жёстче — там цена проходов может кусаться); (c) если держится без регресса и на fulfill — сменить
дефолт config.hpp:2363 `max_passes` 2→оптимум, валидировать. Сырьё: `logs/_maxpasses_sweep.csv`.

## 2026-06-29 — FULFILL baseline (real warehouse load): executor — ДОМИНАНТНЫЙ рычаг

Команда: `--scenarios fulfill-A fulfill-B --planners DEFAULT MSEPIBTX --executors DEFAULT PRIORITY_TPG
--guidances ENABLE --env-sweep mode=DEFAULT,overrides=0 --parallel 4 --threads 16` (mp=2 дефолт).
DEFAULT/TFOG ~15-23мин/ячейка (10k тиков, congestion замедляет хвост). Single-run (fulfill ~1-3% шум).

| scen | планер | DEFAULT exec | PRIORITY_TPG | Δ% (PTPG vs DEF-exec) |
|---|---|---:|---:|---:|
| fulfill-A | MSEPIBTX (dev) | 7103 | 7751 | +9.12% |
| fulfill-A | **DEFAULT/TFOG (E-track)** | 4109 | 4974 | **+21.05%** |
| fulfill-B | MSEPIBTX (dev) | 12953 | 17367 | +34.08% |
| fulfill-B | **DEFAULT/TFOG (E-track)** | 11715 | **25153** | **+114.71%** |

**Вердикт: на реальной warehouse-нагрузке PRIORITY_TPG МАССИВНО бьёт starter-kit DEFAULT executor**,
особенно с реальным TFOG-планером: fulfill-A +21%, fulfill-B **+114.7%** (удвоение!). DEFAULT-exec
(TPG-FIFO) стопорится в warehouse-congestion; PTPG priority+predict_resolve разруливает. **Executor —
доминантный рычаг на fulfill** (где живёт E-track-скор) → улучшение PRIORITY_TPG (напр. max_passes)
здесь стоит больше всего. Это сильнейшая валидация executor-кампании.

Побочное (планерное, не executor): на fulfill-B с PTPG — TFOG (25153) > MSEPIBTX (17367) (−31% MSEPIBTX):
TFOG-план хуже скоординирован → PTPG добавляет больше; MSEPIBTX уже координирован → PTPG добавляет меньше.
(На fulfill-A MSEPIBTX лучший абсолют 7751 vs TFOG 4974.) Возможен intermittent-MSEPIBTX-фактор; не копаем
(планерное). Главное: PTPG > DEFAULT-exec на ВСЕХ 4 (планер × scen).

## 2026-06-29 — Эксперимент 1b: max_passes плато (mp{4,6,8,12} dense)

| group | mp4 | mp6 | mp8 | mp12 |
|---|---:|---:|---:|---:|
| simple | 925 | 957 | 949 | 939 |
| tunnel | 2594 | 1987 | 2269 | 2450 |
| maze | 5065 | 5537 | 5849 | 5347 |
| room | 16942 | 17405 | 17308 | 17325 |
| rand | 36553 | 34997 | 32718 | 37308 |
| **TOTAL** | **62079** | 60883 (−1.9%) | 59093 (−4.8%) | 63369 (+2.1%) |

**За mp4 — ПЛАТО, дальше шум** (не монотонно: mp6/8 ниже mp4, mp12 чуть выше — всё в пределах
dense ~2.5% между-прогонного шума; tunnel ±23%/maze ±15% — мелкие карты). **mp4 воспроизвёлся**
(62079 ≈ прошлый прогон 62045) → надёжен. Вывод: **выигрыш = mp2→mp4 (+7.29%), дальше не растёт.**
mp4 = sweet spot; выше mp только дороже на больших картах (rand mp12 ~150s vs mp4 ~50s wall). Сырьё:
`logs/_maxpasses_high_sweep.csv`. NEXT: валидировать mp4 на fulfill (running) → если без регресса,
сменить дефолт config.hpp:2363 mp 2→4 + полный прогон + PR. Если на fulfill mp4 дорог/вреден →
идея #2 time-budgeted convergence (exec_time_limit, policy:1232 не используется).

## 2026-06-29 — Эксперимент 1c: mp4 на fulfill (MSEPIBTX, PTPG) — НЕЙТРАЛ

| scen | mp2 | mp4 | Δ% |
|---|---:|---:|---:|
| fulfill-A | 8348 | 8121 | −2.72% |
| fulfill-B | 18773 | 19130 | +1.90% |

Смешанно, **в пределах fulfill single-run шума** (baseline fulfill-A PTPG был 7751, тут mp2=8348 →
between-run ~7.7%! fulfill шумит сильнее, чем ±1-3%). Вывод: **mp4 на fulfill нейтрален** (не вредит).
mp4 чуть медленнее по wall (больше проходов на 10000 агентов), но cell завершается. Сырьё:
`logs/_fulfill_mp_test.csv`.

**ИТОГ max_passes: mp2→mp4 = +7.29% dense (solid, reproduced) + нейтрал fulfill = чистый net-плюс,
reversible (env `LORR_PRIORITY_TPG_MAX_PASSES`).** Кандидат на смену дефолта config.hpp:2363 mp 2→4.
Гейт перед коммитом дефолта: валидация mp4 на DEFAULT/TFOG-планере (running, bt9dm7flx — переносится ли
dense-win на E-track-планер) + DEFAULT-planner dense reference (запрос юзера).

## 2026-06-29 — DEFAULT/TFOG-planner dense baseline (E-track планер) + mp4-валидация (bt9dm7flx, 200 ячеек)

DEFAULT/TFOG = реальный E-track-планер (~15-22мин/ячейка). E-track dense reference + перенос mp4-win.

| group | DEFexec | PTPG mp2 | PTPG mp4 | PTvsDEF(mp2) | mp4 vs mp2 |
|---|---:|---:|---:|---:|---:|
| simple | 1095 | 1300 | 1259 | +18.7% | −3.2% |
| tunnel | 2997 | 4973 | 5084 | **+65.9%** | +2.2% |
| maze | 5904 | 6780 | 7388 | +14.8% | **+9.0%** |
| room | 8956 | 7905 | 8730 | **−11.7%** | **+10.4%** |
| rand | 29934 | 34507 | 34099 | +15.3% | −1.2% |
| **TOTAL** | **48886** | **55465** | **56560** | **+13.5%** | **+1.97%** |

1. **PRIORITY_TPG над starter DEFAULT-executor на TFOG = +13.5%** (tunnel +66%!). Единств. проигрыш —
   **room −11.7%** (на MSEPIBTX PTPG room +4.8%; на TFOG-планах priority-сорт на room вредит при mp2).
2. **mp4 vs mp2 на TFOG = +1.97% (net-плюс)** — сильно maze +9% / room +10.4% (mp4 почти закрывает
   room-провал −11.7%→−2.5%); слегка минус simple/rand. **max_passes=4 подтверждён на обоих планерах**
   (MSEPIBTX +7.29%, TFOG +1.97%).
3. **room — слабое место PTPG на TFOG** (зацепка для след. итераций). Сырьё: `logs/_defaultplanner_dense_mp.csv`.

**E-track сабмит подтверждён:** `etrack-1/priority-tpg-maxpasses4` (config #42 + max_passes=4),
compile-smoke OK (build 21s, executor активен при mode=DEFAULT, simple-1=8/simple-3=19). Запушено.

## 🚨 2026-06-30 — CORRECTION: max_passes=4 = E-track РЕГРЕСС (откачено на mp2)

**Весь max_passes-вывод выше (mp2→mp4 «чистый плюс») ОПРОВЕРГНУТ eval-данными.** Сабмит #53 (mp4
поверх #42) на E-track eval:
- **#53 (mp4) = 70132 tasks / 4.243** vs **#42 (mp2) = 71268 / 4.351** → **РЕГРЕСС −1136 tasks / −0.11.**
- Локальный dense-выигрыш (+5.6..+7.29%) НЕ воспроизвёлся. Long-window карты (iron/orz/fulfill-A,
  window=11) чуть выросли, коротко-window просели; решающий минус **fulfill-B −1570 (−6.6%, window=4)**.

**Корень ошибки:** dev-фрейм (MSEPIBTX + TOPK scheduler + GG ENABLE + фикс. window) **НЕ представлял
E-track** (stock TFOG planner + stock scheduler + GG DISABLE + per-map window_size 4-11). max_passes
взаимодействует с per-map window; на коротком window mp4 вредит. **Урок: для E-track валидировать ТОЛЬКО
в реальном E-track-фрейме (planner=DEFAULT, scheduler=DEFAULT, guidance=DISABLE), не в dev-фрейме.**

**Действие:** дефолт max_passes откачен 4→2 (config.hpp). **Сабмитить #42 (`86fe488`, mp2) = 4.351**,
НЕ #53. etrack-1 (mp4) = регресс. (executor-код #42↔main различается 268 строк → не реконструировать,
брать именно #42.) Источник истины = eval-данные.

## 2026-06-30 — GG (guidance) ENABLE vs DISABLE для PRIORITY_TPG на E-track (fulfill-A/B) — НЕГАТИВ

**Вопрос:** нужен ли GraphGuidance нашему лучшему executor'у (PRIORITY_TPG) на E-track. **Механика (по
коду):** на E-track планер stock (TFOG) и scheduler stock GG НЕ читают; GG влияет ровно одним каналом —
executor `PriorityTpgExecutor::initialize_policy` сам строит GG→Graph→HM (`init_from_shared_env`,
`executor_priority_tpg_policy.cpp:758`), а `compute_priorities`→`distance_to_goal`→`get_hm().get()` (:214)
при `use_hm_distance=true` (default) даёт **GG-biased priority-distance**. ENABLE → HM с warehouse-GG-весами
(weighted-Dijkstra), DISABLE → plain-BFS. `get_hm()` — статичный base-HM, НЕ congestion-DHM (DHM читает
только планер). guidance per-test override НЕ трогает. Фрейм подтверждён эмпирически: `executor.active.calls
=10000` на всех ячейках (policy реально активна), `planner.active` пусто (планер stock).

**Команда (E-track-фрейм, baseline = #42 = GG DISABLE):**
```
run_remote.sh --scenarios fulfill-A fulfill-B --planners DEFAULT --schedulers DEFAULT \
  --guidances DISABLE ENABLE --executors PRIORITY_TPG \
  --env-sweep LORR_PLANNER_MODE=DEFAULT --env-sweep LORR_SCHEDULER_MODE=DEFAULT \
  --steps 10000 --parallel 2 --threads 16 --build-jobs 64
```
Конфиг: planner DEFAULT (stock TFOG) · planner_mode DEFAULT · scheduler DEFAULT (stock) · executor
PRIORITY_TPG (#42) · 10k тиков · real pDelay. `finished` = numTaskFinished. 3 прогона (run1 p4 — грязный,
run2/run3 p2 — чистые).

### Результаты (Δ = ENABLE − DISABLE, within-run, оба плеча под равной нагрузкой)

| прогон | fulfill-A DISABLE | fulfill-A ENABLE | Δ_A | fulfill-B DISABLE | fulfill-B ENABLE | Δ_B |
|---|---:|---:|---:|---:|---:|---:|
| run1 (p4, грязный) | 3751 | 3818 | +1.79% | 13829 | **OOM (−9)** | — |
| run2 (p2) | 3887 | 3780 | −2.75% | 14794 | 14645 | −1.01% |
| run3 (p2) | 4010 | 3904 | −2.64% | 14432 | 14311 | −0.84% |
| **AVG (p2)** | — | — | **−2.70%** | — | — | **−0.92%** |

**Вердикт: GG=ENABLE СТАБИЛЬНО УХУДШАЕТ PRIORITY_TPG — GG executor'у НЕ нужен, DISABLE (#42) правилен.**
- Абсолюты шумят ±2.5-3.2% между прогонами (TFOG budget-bound нондетерминизм; p4→p2 ещё и CPU-budget сдвиг:
  DISABLE-плечо 3751→3887/4010), НО **within-run Δ устойчива**: fulfill-A −2.70% (run2/run3 −2.75/−2.64),
  fulfill-B −0.92% (−1.01/−0.84). Знак воспроизвёлся → НЕ шум.
- run1 (+1.79% A) был артефактом грязного p4 (ENABLE-ячейки тяжелее по RAM → неравная нагрузка плеч +
  OOM-давление). Чистые p2 (равная нагрузка, без OOM) → устойчивый негатив.
- **GG=ENABLE дороже по RAM:** GraphGuidance(warehouse) + weighted-Dijkstra HM vs plain-BFS DISABLE →
  при p4 вызвал OOM (RAM peak 193/193GB). На eval (single-instance) менее критично, но overhead реален.
- **Причина (гипотеза):** GG-biased HM искажает priority-distance — порядок становится по «traffic-lane»
  дистанции, а не по чистой близости к цели; для priority-sort executor'а (near-goal-first разруливает
  contention в проходах) важна честная близость. Согласуется с config.hpp:2372 (в priority важна
  относительная упорядоченность, HM-distance спорен; Manhattan ≈ HM) — GG-bias эту упорядоченность ломает.
- **Следствие для submit:** #42 (DISABLE) подтверждён. НЕ включать GG на E-track. Связанный рычаг
  `use_hm_distance=0` (Manhattan, убирает И HM-форму, И остаточный GG) — отдельный открытый A/B (handoff TODO-2).

## 2026-06-30 — use_hm_distance Manhattan vs HM (E-track-фрейм, fulfill-A/B, 1-run) — HM лучше

Продолжение GG-находки: раз GG-bias в HM вредит, нужен ли сам HM-distance в priority, или Manhattan не хуже?
Фрейм = E-track (planner DEFAULT/TFOG, mode DEFAULT, scheduler DEFAULT, GG DISABLE, PRIORITY_TPG), p2, ось
`LORR_PRIORITY_TPG_USE_HM=0,1`. baseline = USE_HM=1 (#42).

| | fulfill-A | fulfill-B |
|---|---:|---:|
| Manhattan (use_hm=0) | 3948 | 14561 |
| **HM (use_hm=1, #42)** | **4061** | **14581** |
| Δ Manhattan vs HM | −2.78% | −0.14% |

**HM лучше Manhattan на fulfill-A (+2.86% в пользу HM), нейтрал на fulfill-B.** (1-run; fulfill-A −2.78%
близко к границе шума ±3%, confirm-прогон прерван по решению юзера «HM юзаем».) Картина согласована:
**plain-BFS HM (= #42: GG DISABLE + use_hm=true) = оптимальная priority-distance** — и GG-bias, и огрубление
до Manhattan хуже на fulfill-A. config.hpp:2372 заметка (Manhattan≈HM на старом dev) на fulfill+E-track НЕ
подтвердилась. **Итог HM-кампании: используем HM, без GG.** Дефолт #42 не трогаем.

## 2026-06-30 — Скрининг ВСЕХ 10 executor-типов на fulfill-A/B (dev-фрейм MSEPIBTX(3)+GG) — PRIORITY_TPG доминирует

**Цель:** сравнить все executor-типы на warehouse. **Быстрый dev-фрейм** (юзер выбрал ради скорости —
MSEPIBTX ~7мин/ячейка vs TFOG ~15мин): planner **MSEPIBTX** depth=3 mode=DEFAULT (executor активен) ·
scheduler TOPK_HUNGARIAN_GREEDY · GG ENABLE · `LORR_TEST_OVERRIDES=0` · 10k тиков · real pDelay · p3×t16
(RAM 39GB/3 ячейки — MSEPIBTX+GG сильно легче TFOG, OOM нет). baseline = DEFAULT (starter executor).
```
run_remote.sh --scenarios fulfill-A fulfill-B --planners MSEPIBTX \
  --schedulers TOPK_HUNGARIAN_GREEDY --guidances ENABLE \
  --executors DEFAULT PRIORITY_TPG SMART SMART_ADAPT SMART_BEST SMART_CHAIN ROLLING CHAIN_PUSH LOOKAHEAD MICRO \
  --env-sweep LORR_PLANNER_MODE=DEFAULT --env-sweep LORR_TEST_OVERRIDES=0 \
  --steps 10000 --parallel 3 --threads 16 --build-jobs 64
```

| executor | fulfill-A | Δ vs DEFAULT | fulfill-B | Δ vs DEFAULT | exit |
|---|---:|---:|---:|---:|:--:|
| **PRIORITY_TPG** | **7993** | **+10.4%** | **18002** | **+45.6%** | ✓ |
| SMART_ADAPT | 7518 | +3.9% | 12549 | +1.5% | ✓ |
| DEFAULT (baseline) | 7239 | — | 12368 | — | ✓ |
| SMART | 7237 | −0.0% | 12411 | +0.3% | ✓ |
| SMART_BEST | 7103 | −1.9% | 12131 | −1.9% | ✓ |
| SMART_CHAIN | 6804 | −6.0% | 12358 | −0.1% | ✓ |
| ROLLING | 1552 | −78.6% | 8576 | −30.7% | ✓ |
| CHAIN_PUSH | 1481 | −79.5% | 8643 | −30.1% | ✓ |
| LOOKAHEAD | — | crash | — | crash | **85** |
| MICRO | — | crash | — | crash | **85** |

**Вердикт: PRIORITY_TPG — однозначный лучший executor на warehouse** (+10.4% fulfill-A, **+45.6% fulfill-B**
над starter DEFAULT), с большим отрывом. SMART_ADAPT — скромный второй (+3.9%/+1.5%); SMART/DEFAULT паритет;
SMART_BEST/SMART_CHAIN лёгкий негатив. ROLLING/CHAIN_PUSH — катастрофа (chain-push несовместим с multi-step
планами, −78%/−30%, подтверждает research). LOOKAHEAD/MICRO — краш (exit 85, FAILED_ASSERT; pErr-broken,
подтверждает research). **Flagship-выбор PRIORITY_TPG подтверждён.** ⚠ Это dev-фрейм MSEPIBTX — относительный
порядок (PRIORITY_TPG ≫ остальные) надёжен, но абсолютные дельты (особенно fulfill-B +45.6%) на E-track/TFOG
будут другими (там PRIORITY_TPG проигрывает competitor'ам на structured — см. eval_competitor_analysis.md);
скрининг = фильтр кандидатов, не E-track-вердикт. Архив: `bench_results/exec_screen_fulfill_20260630/`.

## 2026-07-06 — E-track fleet-квота park_top_fraction («disabling agents», задача 35) — ❌ НЕГАТИВ на всех 7 картах

**Идея (запрос юзера):** сортировать агентов по остаточной дистанции до выполнения задачи,
топ f·N ходят, остальные forced STOP (либо ходят, если их «толкают» ходящие). Реализовано в
PRIORITY_TPG policy (`solution/src/executor/executor_priority_tpg_policy.cpp`, квота-блок в
`next_command`): ранжирование nth_element по HM-дистанции до первого waypoint
`env->goal_locations` + манхэттен по цепочке остальных (в mode=DEFAULT executor цели ВИДИТ —
«exec_env без task-info» относится только к async-STEP), исключения committed_in_flight и
не-FW front. Флаги (default-off, byte-identical): `LORR_PRIORITY_TPG_PARK_TOP_FRACTION` (1.0=off),
`_PARK_TOP_STUCK` (гейт по стагнации позиции, 0=off), `_PARK_TOP_HOLD` (пульс живости, 0=off).

**Фрейм:** E-track (`--planners DEFAULT --schedulers DEFAULT --executors PRIORITY_TPG
--guidances DISABLE` + пины `LORR_PLANNER_MODE=DEFAULT`, `LORR_SCHEDULER_MODE=DEFAULT`),
10k тиков, real pDelay. Threading по картам: orz/iron p2t16, fulfill-A/B/C+bos p4t16, rand-A p8t1.

**Три версии механики (итерации на orz):**
| версия | «толкают — уступи» | orz @ f=0.9 | orz @ f=0.7 |
|---|---|---:|---:|
| v1 | push только по front-клетке | — | 23 (−98%) |
| v2 | транзитивное замыкание по всему staged-окну + goal-клеткам активных | 812 (−43%) | 156 (−89%) |
| v3 | v2 + stuck-гейт (паркуем только стоящих ≥16 тиков) | **1143 (−20%)** | 681 (−53%) |

(v1 @ f≤0.5 = тотальный фриз карты: 0 finished, stuck 100% за 500 тиков, душатся и активные —
go_avg 153/4000 при baseline 1069.)

**Свод по картам (baseline f=1.0 vs лучший вариант f=0.9×stuck=16):**
| карта | baseline | квота | Δ |
|---|---:|---:|---:|
| orz | 1435 | 1143 | −20% |
| fulfill-A | 3924/3855 | 1427 | −64% |
| fulfill-B | 13886 | 1011 | −93% |
| fulfill-C | 3174 | 313 | −90% |
| bos | 8276 | 4998 | −40% |
| rand-A | 8318 | 3576 | −57% |
| iron | 4017 | 3855 | −4% |

**Вердикт: не окупается нигде, ось закрыта. ПРИЧИНА по данным:** executor умеет только veto
(STOP), не redirect; stock TFOG строит координированный joint-план в предположении «все едут»
— veto любого участника рушит цепочки («поезда»), планер о veto не знает и продолжает
планировать сквозь замороженные тела, которые вдобавок сидят на чужих goal-клетках. Паттерн
монотонный по f (меньше паркуем → ближе к baseline СНИЗУ) на обеих полярных топологиях
(orz game-узости, fulfill-широкие проходы) → зоны выигрыша нет, тюнинг бессилен. Контраст с
S-track ANF (+36..74%) — там квота жила в scheduler: инактивные получали -1 и планер САМ
уводил их с дороги. Смягчения (замыкание, stuck-гейт) двигают асимптоту к baseline, знак не
меняют. iron −4% — executor там вообще мало решает (navigation-limited). Согласуется с
валидацией M5 (map-wide jam −20%) и planner-throttle PR#32.

**Побочная ценность:** первые E-track baseline-якоря всех 7 карт в одном фрейме (см.
[`baselines.md`](baselines.md) §2026-07-06); подтверждение видимости `env->goal_locations` в
policy при mode=DEFAULT. Сырьё и полный лог итераций —
[`etrack_park_experiments.md`](etrack_park_experiments.md).

## World substrate — Phase 1 (observe-only tracker) — 2026-07-16

**Task 59 / branch `combined-1/world-per-tick-substrate`.** New bridge-singleton `World` + per-tick observer in `Executor::next_command` (gated `world.observe` / `LORR_WORLD_OBSERVE`, default-off → byte-identical flagship). Observe-only: detects hard-commit (0→1 first waypoint) / done (last waypoint) by replaying `TaskManager` `idx_next_loc`; emits validation metrics to `out.json metrics.world` (+ SoA event stream under `-DLORR_STATS`) for offline diff vs harness `js["events"]`.

Command: `./scripts/run_remote.sh --scenario dense --env-sweep LORR_WORLD_OBSERVE=0,1 --parallel 16 --threads 1 --steps 10000 --build-jobs 32`
Config: flagship kDefaults (PEPIBTX_LNS/STEP, TOPK_HUNGARIAN_GREEDY/BACKGROUND, PRIORITY_TPG, guidance ENABLE + PriorityField PROGRAM); dense 50 scenarios × {off,on}; 10k; real delay; p16×t1.

Result: build clean (31.5s), 0 crashes. Σ finished OFF vs ON flat (+0.31% total; within dense noise; per-cell swings = known nondeterminism / maze bimodality, mixed-sign). Detection matches harness ground truth: `done_total` vs `numTaskFinished` residual mean 0.017%; event-join `(task_id, seq)` 99.99–100%, FP≈0, FN≤staleness (0–9).

**Verdict: observe-only substrate validated, default-off shipped.** No throughput change (by design). Feeds phases 2–5. Detail: `solution/loop_ideas/world/phase1_*.md`.
