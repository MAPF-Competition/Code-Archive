# Heuristics / DHM / congestion baselines

Эталоны и A/B по congestion-сигналам (reactive DHM, anticipatory TrafficFlow, static-HM,
heatmap-spread). Методология, шум и расшифровка «CONFIG» — [`../baselines.md`](../baselines.md);
обзор подсистемы — [`README.md`](README.md), разборы — [`results.md`](results.md). Пути в `code`-спанах — от корня репо.

## Anticipatory congestion (TrafficFlow→DHM penalty) — dense Σ8 (Фаза 1, 2026-06-19)
threading: `--parallel 16 --threads 1` (мелкие карты). dense = maze-A/B + room-A/B + rand-A/B/C/D,
10000 тиков, реальный pDelay. Флагман CONFIG: planner=EPIBTX·STEP, scheduler=TOPK_HUNGARIAN_GREEDY·
BACKGROUND, executor=PRIORITY_TPG, guidance=GG ENABLE. anticipatory: `scale=4`, `radius=0`,
`random_only=false`, TF cadence по умолчанию (`tflow_recompute_every=1`). env-sweep
`LORR_EPIBTX_DIJKSTRA_ANTICIPATORY_LAMBDA`. λ=0 = baseline (anticipatory off → flagship байт-в-байт).
finished = Σ по 8 картам; within-run A/B (один build, rc=0, schedule errors 0–4 = норма).

| дата | anticipatory λ | finished Σ8 | Δ vs λ=0 | rand-only Σ4 | rand Δ | прим. |
|---|---|---|---|---|---|---|
| 2026-06-19 | 0 (baseline=flagship) | 62804 | — | 59286 | — | реактивный DHM λ6 |
| 2026-06-19 | 2 | 62332 | −0.75% | 58853 | −0.73% | шум |
| 2026-06-19 | 4 | 62448 | −0.57% | 58978 | −0.52% | шум |
| 2026-06-19 | 6 | 63005 | **+0.32%** | 59501 | **+0.36%** | шум (< 0.5% within / 2.5% between) |

per-map (λ0 → best-of λ{2,4,6}): rand-A 15110→15100, rand-B 6702→6672, rand-C 24769→**24964**,
rand-D 12705→**12784**, maze-A 407→413, maze-B 931, room-A 1365→1371, room-B 815→812.

**Вывод (Фаза 1):** MVP (`radius=0`) **нейтрален** на dense — все дельты в пределах шума 1-прогона. Overhead
TF-compute (гонится каждый boundary при дефолтном `tflow_recompute_every=1`) НЕ уводит в минус →
стоимость приемлема на мелких картах. Сигнала нет: на open-random загрузка ~равномерна (MAXNORM
плоский) + реактивный DHM λ6 уже ловит congestion. Не протестировано: `radius>0` (градиент вместо
точечного штрафа), warehouse (fulfill — длиннее русла/явнее бутылочные горлышки, главная цель). Фича
default-off (`dijkstra_anticipatory_lambda=0`).

## Anticipatory congestion — изоляция слагаемых, dense 2D (Фаза 2, 2026-06-20)
Развязка reactive/anticipatory (`dijkstra_lambda=0 + anticipatory>0` → DHM-поле ТОЛЬКО из
anticipatory). 2D-свип `LORR_EPIBTX_DIJKSTRA_LAMBDA={0,6} × ..._ANTICIPATORY_LAMBDA={0,2,4,6}` =
8 combos × 8 dense. Флагман CONFIG (как выше), `scale=4 radius=0 random_only=false`, TF cadence
дефолт. 64 ячейки, build OK (развязка скомпилировалась), `rc=0`. Σ8 finished:

| | react=0 (нет 1-го слаг.) | react=6 (flagship 1-е слаг.) |
|---|---|---|
| **ant=0** | 62515 (чистый HM, нижний baseline) | 62847 (reactive-only, **+0.53%** vs HM) |
| **ant=2** | 62726 (ant-only **+0.34%** vs HM) | 62602 (both, **−0.39%** vs flagship) |
| **ant=4** | 62865 (ant-only **+0.56%** vs HM) | 62532 (both, **−0.50%** vs flagship) |
| **ant=6** | 62704 (ant-only **+0.30%** vs HM) | 62103 (both, **−1.18%** vs flagship) |

rand-only Σ4: HM 59022 → reactive(6,0) 59405 (+0.65%) ≈ ant-only(0,4) 59273 (+0.43%); both(6,6)
58619 (**−1.32%** vs flagship).

**Выводы:** (1) Второе слагаемое (anticipatory) изолированно даёт ≈ столько же, сколько первое
(reactive): ant-only(0,4) +0.56% ≈ reactive-only(6,0) +0.53% над чистым HM — оба работают, но оба
слабые (на грани шума). (2) **Стэк НЕ складывается — деградирует МОНОТОННО** с ростом anticipatory
поверх reactive (−0.39 → −0.50 → −1.18%): это систематический тренд, не шум. **Двойной счёт**:
reactive («что накопили») и anticipatory («что предсказано») на dense штрафуют ОДНИ И ТЕ ЖЕ
congested-зоны (будущее ≈ прошлому на стабильной загрузке) → суммирование = пере-штраф. (3) Слагаемые
НЕ ортогональны: anticipatory не добавляет информации поверх reactive на dense. Anticipatory как
ДОБАВКА к flagship — вредна; как ЗАМЕНА reactive — эквивалентна. Default-off оправдан на dense.
Потенциал — там, где будущее ≠ прошлому (warehouse: длинные русла, cold-start/переходы).

## Anticipatory-ONLY DHM (прошлое off, будущее из TrafficFlow) — dense 3D (2026-06-20)
Направление: «вернуться к АДАПТИВНОМУ DHM с TrafficFlow, смотреть в будущее, прошлое выключить» =
`dijkstra_lambda=0` (reactive movement_heatmap OFF) + `dijkstra_anticipatory_lambda>0` (DHM-поле ТОЛЬКО
из guide-русла TrafficFlow, пересчитывается каждые 5 boundary — адаптивно). Развязка из Фазы 2.
3D-свип `DIJKSTRA_LAMBDA={0,6} × ANTICIPATORY_LAMBDA={0,6} × ANTICIPATORY_RADIUS={0,2}` = 8 combos × 8
dense. Флагман CONFIG (EPIBTX·STEP / TOPK_HG·BG / PRIORITY_TPG / GG ENABLE), 10000 ticks,
`--parallel 16 --threads 1`. 1 прогон.

| режим (dj, ant, r) | Σ8 finished | Δ vs flagship(6,0,0) | Δ vs HM(0,0,0) |
|---|---|---|---|
| pure HM (0,0,0) | 62592 | +0.11% | baseline |
| flagship reactive (6,0,0) | 62525 | baseline | −0.11% |
| **ant-only (0,6,0)** | **63043** | **+0.83%** | **+0.72%** |
| ant-only + radius (0,6,2) | 62469 | −0.09% | −0.20% |
| both (6,6,0) | 62802 | +0.44% | +0.34% |
| both + radius (6,6,2) | 61564 | −1.54% | −1.64% |

per-map ant-only(0,6,0) vs flagship(6,0,0): rand-A **+0.7%**, rand-B +0.3%, rand-C **+0.9%**, rand-D
**+1.0%**, maze-A +7.8% (мелк.abs 411→443), maze-B −2.0%, room-A +0.7%, room-B **+3.7%**. RAND-only Σ4
ant-only 59468 vs flagship 59002 = **+0.79%**.

**Выводы:** (1) **«Прошлое off, будущее on» РАБОТАЕТ** — ant-only(0,6,0) бьёт и flagship-reactive
(+0.83%), и pure-HM (+0.72%), согласованно положительно per-map (ВСЕ random +0.3…+1.0%, room +0.7/+3.7%,
maze-A +7.8%; теряет только maze-B −2.0%). Это лучший congestion-результат в серии anticipatory. (2)
**radius ВРЕДИТ** anticipatory (r2: ant-only −0.09%, both −1.54%) — в ОТЛИЧИЕ от heatmap (где spread дал
+4.2%). Гипотеза: guide-русло TrafficFlow уже линейно-распределено вдоль пути, доп. spread размывает
сигнал; stuck-heatmap точечный → spread помогал. Лучший конфиг: **dijkstra_lambda=0, anticipatory_lambda=6,
radius=0**. (3) Дельты в пределах between-run шума (~2.5%), НО per-map согласованность убедительна →
кандидат на 3-run median подтверждение. ⚠ Интеграция в flagship: `dijkstra_lambda=0` убирает reactive,
который даёт +23% на WAREHOUSE — ant-only нельзя включить глобально, нужен map-split (ant-only на
random/dense, reactive на warehouse) через RANDOM_ONLY-гейт.

### 3-way (без DHM / обычный DHM / ant-only) на dense + fulfill-A/B (2026-06-20)
Подтверждение map-split. fulfill: `--parallel 2 --threads 16` (по запросу), 10000 ticks. finished:

| режим (dj, ant) | dense Σ8 | fulfill-B (5000) | fulfill-A (10000) |
|---|---|---|---|
| без DHM (0,0) | 62592 | 28011 | 18253 |
| **обычный DHM (6,0)** | 62525 | **34539** | **21033** |
| **ant-only (0,6)** | **63043** | 29876 | 17792 |
| both (6,6) | 62802 | 31816 | 19144 |
| обычный-DHM gain vs без | −0.1% | **+23.3%** | **+15.2%** |
| ant-only vs обычный-DHM | **+0.83%** | **−13.5%** | **−15.4%** |

**Чёткий вывод:** congestion-сигнал нужен РАЗНЫЙ по типу карты:
- **warehouse (fulfill-A/B): обычный reactive DHM ДОМИНИРУЕТ** (+23%/+15% над без-DHM; дельты ВНЕ шума).
  ant-only сильно хуже (−13…−15%, на fulfill-A даже хуже без-DHM); both хуже чистого reactive (−8…−9%).
  Reactive heatmap точно ловит реальные bottleneck-заторы (узкие проходы между стеллажами); guide-русла
  TrafficFlow идеализированы (кратчайшие пути без учёта конфликтов) → не отражают warehouse-заторы.
- **dense/random: ant-only лучший** (+0.83% vs reactive; в пределах шума, но per-map согласованно).
  reactive heatmap на open-картах шумный, guide-русла дают более чистый congestion-сигнал.
→ Текущий flagship (reactive dijkstra=6 на всех) ОПТИМАЛЕН для warehouse, чуть subopt на dense.
Потенциал ant-only — только под RANDOM_ONLY-гейтом (random/dense), reactive держать на warehouse.

## Static congestion-HM (heatmap→GG→single-HM, без DHM) — rand-C two-pass (Фаза 3, 2026-06-20)
Идея: вместо рантайм-DHM накопить movement_heatmap, вшить congestion в GG-веса FORWARD-входа,
построить HM ОДИН РАЗ (HM::build_row читает get_weight → congestion в backbone), убрать DHM. Реализация:
two-pass через файл-профиль (прогон 1 `LORR_HM_CONGESTION_DUMP=randC` дампит heatmap в /tmp; прогон 2
`LORR_HM_CONGESTION_LOAD=randC LORR_EPIBTX_DIJKSTRA_LAMBDA=0 LORR_HM_CONGESTION_LAMBDA=6` вшивает в GG
в preprocess → congestion-HM без DHM). Bake в preprocess (до worker/scheduler потоков) → нет
concurrency-rebuild. rand-C, флагман CONFIG, 10000 ticks, `--parallel 1 --threads 1`. 1 прогон/режим.

| режим | finished | Δ vs adaptive DHM | прим. |
|---|---|---|---|
| adaptive DHM (flagship, dijkstra_lambda=6) | **24611** | baseline | рантайм-пересчёт каждые 5 boundary |
| static congestion-HM, cap=8 | 24394 | **−0.88%** | bake max_penalty=8 (cap насытил почти все клетки) |
| static congestion-HM, cap=0 (градиент 0–24) | 24328 | **−1.15%** | bake max_penalty=24; градиент НЕ помог |
| (ref) pure HM, no congestion (iter2 (0,0), др. build) | 24640 | +0.12% | static-cong хуже даже чистого HM |

**Вывод:** static congestion-HM **регрессирует** на rand-C (−0.9…−1.2% vs adaptive DHM; хуже и pure-HM).
Дельты в пределах between-run шума (~2.5%), НО согласованно отрицательны и монотонны (больше
congestion-bake → хуже: cap8 −0.88% → cap0 −1.15%). Подтверждает предсказание understand-фазы: (1)
статический HM теряет темпоральную адаптивность (заторы движутся, DHM пересчитывается — в этом
выигрыш); (2) presence-heatmap, вшитый статически, не дифференцирует маршруты (на random загрузка
~равномерна) и лишь искажает HM (inadmissible). bake-механика РАБОТАЕТ (3685 клеток, congestion в HM,
no DHM, no concurrency, no uint16-overflow) — но идея на random не даёт выигрыша. Возможные докрутки
(не тестированы): WAIT-сигнал вместо PRESENCE (`stuck_signal_mode=0`, реальные заторы), spread-форма,
warehouse (где будущее≠прошлому). Фича default-off (`hm_congestion_lambda=0`, flagship байт-в-байт).

## Heatmap spatial-spread ВКЛЮЧЁН (cheby r2 f0.5) — 2026-06-23, ветка planning-2
Stuck-signal movement-heatmap spatial spread: `stuck_spread_mode 0→2` (chebyshev-8),
`stuck_radius 0→2` (falloff 0.5). Разлёт heat-вклада по ядру r2 → DHM/stuck градиент.
EPIBTX, 10k, p16×t1. Архив `bench_results/heatspread_iter1_20260623/`. Коммит `fc0bac94`.

**3-rep MEDIAN by family (base m0 / ortho m1 / cheby m2):**
| family | base | ortho | **cheby (выбран)** |
|---|--:|--:|--:|
| rand Σ4 | 50396 | +0.82% | **+2.27%** |
| tunnel Σ13 | 4059 | +3.92% | **+5.54%** |
| simple Σ8 | 831 | +0.48% | **+1.32%** |
| maze Σ2 | 1255 | −7.09% | **+0.40%** |
| room Σ2 | 2225 | +2.65% | **−0.67%** |
| **TOTAL Σ29** | 58766 | +0.93% | **+2.33%** |

**fulfill регресс (p2×t16, 1-rep):** cheby A −0.05% / B −0.21% (нейтрально, в шуме);
ortho A +0.85% / B +0.02%. Build-verify (baked default, no-env): rand-C 20957 vs base
20427 (+2.6%), planner type `EPIBTX(3)`, exit 0.

**Вывод:** CHEBY выбран (+2.33% Σ29 3-rep median, 4/5 семейств +, нейтрал fulfill;
ortho даёт maze −7%). Прир-арт +4.2% (2026-06-20) декейнул до +2.33% (кодбейз эволюц.).
Reversible: `LORR_EPIBTX_STUCK_SPREAD_MODE=0`. **Остаток:** iron/orz/bos не проверены
(orz/bos крашат на baseline; iron navigation-limited) — прогнать перед submission.

## fulfill-A/B — DHM λ-curve (EPIBTX d3, 2026-06-26)
EPIBTX(3) STEP, TOPK_HUNGARIAN_GREEDY·BACKGROUND, PRIORITY_TPG, GG ENABLE, 10000 тиков, реальный
pDelay, budget A=5000/B=900ms, threading **p4×t16**. `--env-sweep LORR_EPIBTX_DIJKSTRA_LAMBDA=0,3,6,9,12`.
Источник out_*.json. (sched BACKGROUND недетерминирован → ±1-3% шум на fulfill.)

| λ | fulfill-A (10000) finished | fulfill-B (5000) finished |
|---|---|---|
| 0 (DHM off) | 16942 | 25653 |
| 3 | 19870 | **30248** |
| **6 (default)** | **20038** | 30017 |
| 9 | 19955 | 29994 |
| 12 | 19671 | 29515 |

DHM **+18.3%** (A) / **+17.0%** (B) над off (подтверждает DHM-ablation выше). λ-плато [3,6] (±0.8%),
λ12 −1.8/−2.4% и медленнее → **λ насыщена, не рычаг.** Дальше — signal_mode / decay / threshold/cap /
reward (iter1B+, `loop_ideas/dhm_fulfill/`).

## fulfill-A/B + dense — DHM signal_mode WAIT vs PRESENCE (EPIBTX d3, 2026-06-26, planning-10)
Что копит heatmap-коллектор (executor_dispatch.cpp:695). fulfill p4×t16, dense p64×t1, GG ENABLE, 10k.

| signal_mode | fulfill-A | fulfill-B | dense rand-Σ |
|---|---|---|---|
| 2 MOVEMENT | 18916 | 29747 | — |
| 1 PRESENCE (старый деф) | 20122 | 30129 | 57852 |
| **0 WAIT (НОВЫЙ деф)** | **20529–20632** | **30486–30553** | 57750 (−0.2%) |

WAIT **+1.5-2.4%** warehouse (мульти-реп: A 20038/20122→~20570; B 30017/30129→~30520), random нейтрально,
инертно везде ещё (DHM off на не-RANDOM/не-WAREHOUSE). λ/decay насыщены; obj_path_progress reward −4..−16%
(антагонист DHM, награда за прямоту = затор). **ШИП: компилируемый дефолт `stuck_signal_mode` 1→0** (08494b45).
Откат `LORR_EPIBTX_STUCK_SIGNAL_MODE=1`.

## iron — GoalRows HM (точный направленный per-goal BFS) vs ClusterPDB, матрица GG (2026-07-10, planning-40)
planner **EPIBTX(3)·STEP** (`LORR_PLANNER_MODE=STEP`), scheduler TOPK_HUNGARIAN_GREEDY·BACKGROUND (CONFIG),
executor CONFIG (STEP обходит), iron 10000 тиков, `--parallel 1 --threads 16`, реальный pDelay, 1 запуск/ячейка.
GG-режим guidances=DISABLE; one-way ячейки грузят явный `LORR_LOAD_GG=gg_viz/scene_mp_2p_01_lanes2/
scene_mp_2p_01_oneway_scc_gg.txt` (полные hard-полосы lane_gg2→lane_dirs→lane_gg_dump `--w-against 0
--w-rotate-against 1` + SCC-repair, 95% one-way, главная компонента сильно связна). HM-ось:
`LORR_HM_GOAL_ROWS=0` (ClusterPDB c10, дефолт) vs `=1` (GoalRows). CSV:
`bench_results/2026-07-10_iron_goal_rows/run{1_disable,2_oneway}/`. Разбор — [results.md](results.md) §0c.

| дата | GG | HM | finished | Δ | прим. |
|---|---|---|--:|--:|---|
| 2026-07-10 | DISABLE | ClusterPDB c10 | 18312 | — | якорь 18262 (todo/40) воспроизведён (+0.3% шум) |
| 2026-07-10 | DISABLE | **GoalRows** | **18413** | +0.55% | в шуме 1-run (1-3%); solve 50 vs 69 мс; RSS ~59 ГБ (строки 41.8 ГБ) |
| 2026-07-10 | one-way hard | ClusterPDB c10 | 628 | −96.6% vs DISABLE | zero_task 93.9% — танец у запрещённых проходов |
| 2026-07-10 | one-way hard | **GoalRows** | **15061** | **×24.0 vs ClusterPDB** | zero_task 5.35%, stuck 0; остаток до 18312 = цена самого hard-GG |

## iron — GoalRows × ручной one-way GG юзера (90 блоков), 2026-07-10
Стенд как выше (EPIBTX(3)·STEP, TOPK·BACKGROUND, iron 10k, p1×t16, real delay).
GG = `solution/guidance_graphs/iron_empty.txt` (нейтраль + 90 hard FW-блоков в узле проходов
r994-1060/c1607-1624; .gz tracked). HM = GoalRows (`LORR_HM_GOAL_ROWS=1`), код без компактизации.

| дата | конфиг | finished | Δ vs DISABLE 18312 | прим. |
|---|---|--:|--:|---|
| 2026-07-10 | GoalRows × user-GG | **18113** | −1.1% | exit 0; zero_task **1.25%**; wait_share 0.175. Прогоны №1-2 этого конфига на коде С компактизацией (`1cee32eb`) падали SIGSEGV t≈994x (heap corruption, НЕ OOM: 57-64/193 ГБ) → компактизация откачена, бисект подтвердил. |

## ★ iron — GoalRows ФИНАЛ после dead-tick фикса (2026-07-10, planning-40, коммит 27cd346c)
Тот же стенд (EPIBTX(3)·STEP, TOPK·BACKGROUND, iron 10k, p1×t16, real delay). Пересъёмка матрицы:
прежние GoalRows-числа (18413/15061/18113) были занижены 900-1200 dead-тиками (builds на main-пути);
после переноса builds на worker environment.calls = 9997 во всех ячейках. user-GG — 2 репа.

| дата | GG | HM | finished | Δ vs ClusterPDB-DISABLE 18312 | прим. |
|---|---|---|--:|--:|---|
| 2026-07-10 | DISABLE | GoalRows fix | **21181** | **+15.7%** | zero_task 3.02%; чистый выигрыш точности HM |
| 2026-07-10 | user-GG (90 блоков) | GoalRows fix | **21817 / 21857** (ср. 21837) | **+19.2%** | разброс репов 0.18%; +3.1% сверх GoalRows-DISABLE; zero_task 0.13-0.19% |
| 2026-07-10 | oneway_scc (полные полосы) | GoalRows fix | 17857 | −2.5% | полосы работоспособны (vs 628 у слепого HM = ×28), но детуры не окупаются |

## iron — GoalRows half-решётка (2026-07-21, planning-56, фикс eval-OOM 64 ГБ)
Стенд: planner EPIBTX(3) STEP + scheduler CONFIG (TOPK BACKGROUND+reassign) + executor CONFIG
(PRIORITY_TPG) + guidance CONFIG (ENABLE = user-GG авто-файл), iron 10k тиков, **p1×t30**
(прежний якорь был p1×t16 — threading двигает throughput ~5%), real delay, plan-budget 3000 (таб.).
Строки хранят только чётные (r+c) клетки, нечётные восстанавливаются точным Беллман-min по
FW-соседям (см. iron_hm_goal_rows.md §9). CSV: `bench_results/2026-07-21_goal_rows_half/iron_epibtx/`.

| дата | конфиг | finished | RSS пик / avg | Δ vs user-GG якорь 21837 | прим. |
|---|---|--:|--:|--:|---|
| 2026-07-21 | `goal_rows_half=1` (новый default) | **21952** | **39.3 / 35.4 ГБ** | +0.5% (шум) | exit 0, calls 9996, zero_task 0.15%; прежний замер полных строк 77.8 / 67.8 ГБ (§8 iron_hm_goal_rows.md) → пик −38.5 ГБ, запас до 64 ГБ eval ≈ 25 ГБ |

## iron — GoalRows BG-билдер (2026-07-21, planning-58)
Стенд: ФЛАГМАН CONFIG (PEPIBTX_LNS+ALNS STEP, TOPK BACKGROUND, PRIORITY_TPG, GG ENABLE
user-GG), iron 10k, p1×t30, real delay, half-решётка default. A/B одним свипом
`LORR_HM_GOAL_ROWS_BG=0,1`. CSV: `bench_results/2026-07-21_goal_rows_bg/`.

| дата | конфиг | finished | RSS пик | cpu avg | lns_time avg | прим. |
|---|---|--:|--:|--:|--:|---|
| 2026-07-21 | bg=0 (билды в solve-окне) | 22278 | 38.9 ГБ | 14.6 | 96.6 мс | exit 0; ≈ утренний якорь 22217 |
| 2026-07-21 | **bg=1 (фоновый пул =threads, новый default)** | 22224 | **29.6 ГБ** | 18.0 | **134.2 мс (+39%)** | exit 0; шум по finished; RAM −9.3 ГБ (ramp-up пик сгладился); LNS-время вернулось солверу, конверсии нет пока итерации пустые (задача 64) |

## orz — Precomputed half-nodes vs GoalRows-directed (2026-07-21, planning-57)
Стенд: planner EPIBTX(3) + прочее CONFIG (mode/TOPK BACKGROUND+reassign/PRIORITY_TPG/GG ENABLE),
orz 10k тиков, p1×t30, real delay, plan-budget 3000 (таб.). A/B одним свипом
`LORR_HM_PRECOMPUTED_HALF=0,1`. half=1 = полный direction-aware Precomputed, хранящий только
узлы чётных (r+c) клеток + точное восстановление нечётных (повороты+FORWARD, см.
results.md §0e); scheduler на точном HM. half=0 = GoalRows-directed (#83, scheduler на
Manhattan-guard). CSV: `bench_results/2026-07-21_precomputed_half/orz_ab/`.

| дата | конфиг | finished | RSS пик / avg | wall | прим. |
|---|---|--:|--:|--:|---|
| 2026-07-21 | half=0 (GoalRows-directed, #83) | 7929 | 5.7 / 4.1 ГБ | 398s | exit 0, sched_err 62 |
| 2026-07-21 | **half=1 (Precomputed half-nodes, новый default)** | **8217** | **37.3 / 35.8 ГБ** | 467s | **+3.6%**; exit 0, sched_err 141; RSS ровно по расчёту 37.4, запас до 64 ГБ eval ≈ 26 ГБ; wall +69s = Precomputed-build на препроцессе |

⚠ orz 1-run шумит до ~7-12% — +3.6% согласуется с ожиданием (возврат GoalRows-цены −4..7% dev),
но одиночный прогон вне-шумовым не считать; механизм-обоснование (scheduler точный vs Manhattan) +
RAM-подтверждение — главные результаты.

## iron — GoalRows-DHM (congestion-режим, LORR_HM_GOAL_ROWS_DHM_LAMBDA) — нейтрал/негатив (2026-07-10)
Стенд как выше (user-GG `iron_empty.txt`, EPIBTX(3)·STEP, 10k, p1×t16). DHM живёт ВНУТРИ GoalRows
(единственная матрица): penalty = round(λ·norm(heatmap)·scale) на FW-вход, Dial-Дейкстра на worker'е.

| дата | конфиг | finished | calls | вердикт |
|---|---|--:|--:|---|
| 2026-07-10 | без DHM (якорь ×3) | 21829 | 9997 | — |
| 2026-07-10 | λ6 scale1 + refresh 64/boundary | 8796 | **7076** | **−60%: dead-тики.** Сим не спит (δ≈0 между boundary) → main ждёт хвост worker-builds каждый boundary (класс sparse-idle LNS; нужен adaptive-бюджет) |
| 2026-07-10 | λ6 scale1, refresh=0 (penalty при первом build) | 21705 | 9997 | −0.57% = шум; снапшот затора на момент создания строки адаптивности не даёт |

Вывод: механика работает (поле строится, penalty живой, exit 0 после dev-фикса Simulator-clamp
`cca705df`), но в текущей worker-окно архитектуре refresh не влезает в тайминги dev-стенда, а
single-shot нейтрален. Default λ=0 (off). Следующий рычаг, если возвращаться: подключить
adaptive-бюджет (механика async_step_lns_adaptive) либо выделенный builder-поток вне solve-окна.

## DHM congestion-источник = TrafficFlow AgentField(presence) — NEGATIVE (2026-07-16, planning-50)

Новое поле `dijkstra_anticipatory_source` (0=traffic, 1=presence, 2=bad, 3=both): DHM-Дейкстра
берёт congestion из снимка presence-сервиса (`get_epibtx_tflow`) вместо movement_heatmap. iter1 —
source=1 (presence) АДДИТИВНО поверх флагманского movement-DHM, presence-score заглушён
(`TFLOW_CONGESTION_PENALTY_LAMBDA=0`). fulfill-A/B, 10000 тиков, p2×t16.

| карта | λ0 (baseline) | λ8 | λ16 | λ24 | вердикт |
|---|---|---|---|---|---|
| fulfill-A | 14046 | 13746 (−2.1%) | 13001 (−7.4%) | 12265 (−12.7%) | монотонный регресс |
| fulfill-B | 27544 | 25889 (−6.0%) | 24980 (−9.3%) | 24789 (−10.0%) | монотонный регресс |

**Вывод:** presence→DHM аддитивно = дозозависимый вред на warehouse. «Больше λ» (гипотеза
масштаба vs GG) делает хуже → presence неверный СИГНАЛ для warehouse-DHM (маркирует продуктивные
GG-магистрали как затор → мисдирекшн), а не слишком слабый. Default-off (`source=0`). Разбор —
`loop_ideas/dhm_field_source/iter1_results.md`.

### bos (CITY) + source=2 bad fulfill-A (дополнение 2026-07-16, planning-50)
- bos source=1 presence λ0/16/32 = 16111 / 16181 (+0.4%) / 16075 (−0.2%) — ПЛОСКО (шум).
- fulfill-A source=2 bad λ0/16 = 14235 / 13783 (−3.2%) — вред (мягче presence −7.4%).
Итог planning-50: field→DHM аддитивно = warehouse вред / city нейтрал → отрицательный.
