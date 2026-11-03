# Промпт кампании: per-map подбор mode/X (SYNC↔LEAD_STEP(X)↔STEP) на deadline-модели

## Цель
STEP/LEAD_STEP починены deadline-моделью (planning-54/step-deadline-model, merged main
`380cca0d`, PR #47) — freeze вылечен в корне. Теперь надо ПЕРЕМЕРИТЬ per-map оптимум оси
«режим планирования» и выбить максимальный eval-score: для каждой карты выбрать
SYNC_STEP (X=0) / LEAD_STEP X=1..period−1 / STEP, внести победителей в
`TestConfigOverride` (`solution/src/utils/config.hpp`) и закрыть PR-ом со статусом.
Главная метрика — `finished` (numTaskFinished) per map; скоринг соревнования награждает
ровность по картам (нормализация к глобальному максимуму), поэтому проигрывать нельзя
ни на одной карте.

## Почему все старые mode/X-замеры НЕВАЛИДНЫ
Все прежние сравнения (LEAD-свипы planning-54, «SYNC доминирует малые», «LEAD dominated»
PR#40, оптимум X=2 на fulfill-B/iron, X=1 на bos) сделаны на СТАРОЙ budget-модели:
worker получал бюджет `period·at−20`, стохастически промахивался мимо harvest
(budget>окна + отсутствие deadline-чеков в MT-циклах) → freeze ~50% на эндпоинтах, и
конкуренция режимов шла на фоне этого артефакта. Теперь worker ГАРАНТИРОВАННО отдаёт
план на каждом boundary (arm `tick_entry+80ms`, block p95 ≤83ms, used_async 99.9%) —
баланс «короче предикт (меньше X) vs больше worker-окна (больше X)» мог сдвинуться.
Подтверждённые приоры: после фикса предиктора (2026-07-17) plain-EPIBTX на dense давал
STEP +15.7% и LEAD X=5 БИЛ STEP — но флагман (PEPIBTX_LNS) не перемерялся.

## Как устроена ось X на новой модели (код — источник истины)
- **SYNC_STEP** = X=0: синхронный solve на факте, main-thread, worker не используется.
- **LEAD_STEP X ∈ [1, period−1]**: launch за X тиков до boundary, predict depth X,
  mid-period freeze-предикт (planning-53), sync-fallback на miss.
- **STEP** = launch на phase-1 тике (`t%period==1`, depth period−1) — геометрически
  ≡ LEAD X=period−1; отличия: у STEP нет mid-period sync-fallback (miss → stale staged,
  но miss теперь единичные за прогон). Ожидается STEP ≈ LEAD X=period−1 — проверить.
- **LEAD X=period НЕ гонять**: launch попадает на boundary-тик → harvest+predict на одном
  тике > move_tl → dead-тик каждый период (перегруз, ради которого launch и переносили).
- Периоды (= action_cost): rand/fulfill-A/fulfill-B/iron/bos → period=3 (X ∈ {0,1,2});
  малые (simple/tunnel/maze/room) и fulfill-C → period=10 (X ∈ {0..9}).
- Worker-окно ≈ X·(at−margin)+80ms; aux-подзадачи (GoalRows/tflow/dijkstra) слайсятся от
  `aux = depth·at + 80ms` — при изменении механики окна ПРОВЕРЯТЬ iron (GoalRows-слайс:
  уполовинивание окна дало −50% throughput БЕЗ freeze — сигнатура «деградация эвристики»).

## Текущий сабмит-конфиг (после planning-54/step-deadline-model)
| карта | mode сейчас | комментарий |
|---|---|---|
| simple/tunnel | SYNC_STEP (+d4) | выигрывал на СТАРОЙ модели из-за predict-промахов |
| maze/room (+A/B) | SYNC_STEP | то же |
| rand | STEP | |
| fulfill-A | STEP (+throttle 0.5) | |
| fulfill-B | STEP (+throttle 0.8) | новая модель: 36456/36379/36551 ×3 |
| fulfill-C | **LEAD X=3** (kDefaults lead=3) | throughput-выбор probe-свипа 2026-07-17 (+75.8% vs SYNC); на НОВОЙ модели не перемерен |
| iron | STEP (+throttle 0.5) | новая модель: 22249/22300 ×2 |
| bos | **LEAD X=2** (+throttle 0.85, tflow λ1) | 87a08c00 поверх; STEP-числа новой модели: 16711/16658 ×2 |
| orz | **LEAD X=1** | 87a08c00 (был SYNC_STEP); RAM ~69GiB, серийно p1×t30 |
| rand-A | **LEAD X=4** | 87a08c00 |

⚠ Оверрайды 87a08c00 (orz X=1 / bos X=2 / rand-A X=4) добавлены БЕЗ прогонов на новой
deadline-модели и БЕЗ сборки на сервере — их валидация входит в эту кампанию (сравнить
vs STEP-якоря новой модели и vs SYNC-контроль, откатить если не подтвердятся).

## Матрица прогонов (приоритет по ожидаемому score-выигрышу)
1. **Малые карты** (дёшево, p16×t1, 10k): X-свип {0(=текущий SYNC), 2, 4, 6, 8, STEP}
   на simple/tunnel/maze-A/B/room-A/B. Приор: STEP/high-X могут вернуть +7..27%, которые
   SYNC забирал из-за старых predict-промахов. d4-override на simple/tunnel сохраняется
   (ось depth не трогать). 2 сэмпла на победителя.
2. **rand + fulfill-A/B + iron + bos** (period=3): добить X=1 и SYNC-контроль к уже
   имеющимся STEP-числам новой модели; LEAD X=2 vs STEP — проверка «fallback не решает».
   Threading: rand p16×t1; fulfill p2×t16; iron/orz p1×t30 СТРОГО серийно.
3. **orz**: SYNC (текущий) vs STEP vs LEAD X=2 — по 1 прогону (шум orz ~7-10%, дельту
   считать значимой только >10%; серийно, RAM).
4. **fulfill-C** (только если 1-3 дали запас времени): X-свип {2,3,5,9} probe-методикой
   (readme/problem/fulfill_c_probe_results.md, exit≈finished/100) — полный C НЕ гонять
   (25k тиков, правило). Приор: на новой модели worker-окно больше → оптимум X мог
   вырасти с 3.
Все прогоны: 10k тиков (`--steps 10000`), real delay (НЕ `--delay disable`), сравнение
vs pure-flagship контроль (НЕ форсить mode глобально в сабмит — только как тестовую ось
`--env-sweep LORR_PLANNER_MODE=... LORR_STEP_LEAD_TICKS=...`; помнить: env-пин сильнее
TestConfigOverride, поэтому для «текущего флагмана» гнать БЕЗ пинов).

## Freeze/здоровье-мониторинг (обязателен на каждом прогоне)
`scripts/extract_step_metrics.py out.json out.csv` → `used_async` (>99%), `sync_consume_ms`
(mean ~80, p95 <90), `agents_empty_staged` (~0), `pred_node_miss`; из CSV бенча —
`motion.dead_tick_fraction` (<0.01). Сигнатуры: freeze = block>100/empty=5000/dead 0.67;
«эвристика голодает» (iron-класс) = всё здорово, но finished −десятки %.

## Оформление
- Ветка `planning-56/mode-x-sweep-deadline-model` (или следующий свободный номер).
- Baselines: КАЖДЫЙ прогон → строка в `readme/planners/baselines_modes_depth.md`
  (полный конфиг: scheduler+planner+mode+X+executor+guidance+карта+ticks+threading+delay).
- Разбор → `readme/planners/results.md` (+ ссылка на сырьё в `bench_results/<run>/` —
  сохранять СРАЗУ, benchmark.py чистит logs/out; PULL_JSON=0 для тяжёлых карт, метрики
  извлекать на сервере).
- Победителей вносить в `TestConfigOverride` с комментом (дата, числа, разброс); дельта
  должна быть ВНЕ шума (2 запуска среднее+разброс, НЕ 3-run median; шум: rand ~2.5%
  between-run, fulfill/iron 1-3%, orz 7-10%, малые карты — бимодальность maze, смотреть Σ).
- PR по канону: title-тег [Submit]/[negative]/[in process], «Статус:» первой строкой,
  таблица по картам vs baseline, вывод.
- Бенчи в авто-цикле пред-одобрены; серийность (один build-каталог); команды показывать.

## Правила (solution/CLAUDE.md — обязательны)
Локальная сборка запрещена — всё через `./scripts/run_remote.sh`. Код — источник истины
(комменты про budget-эпоху могут лгать). Никаких гибридных planner/scheduler по картам —
per-map override только для mode/X-оси (это существующий механизм). Не трогать
unmodifiable-файлы. 10k тиков всегда. Threading по размеру карты.

---

# ЖУРНАЛ КАМПАНИИ (planning-55/mode-x-sweep-deadline-model, 2026-07-20)

## Коррекции плана перед стартом (код/данные — источник истины)

1. **Периоды в секции «Как устроена ось X» частично НЕВЕРНЫ.** Фактические
   action_cost (agentCounter в problem-JSON = test_system.md): **rand-A=5,
   fulfill-A=5, maze-B=5, room-A=3**; period=10 только у maze-A, room-B,
   fulfill-C (и dev-simple). X-сетки взяты по фактическим периодам:
   ac10 → X{2,4,6,8}, ac5 → X{1,2,3,4}, ac3 → X{1,2}.
2. **simple/tunel НЕ на eval** (test_system.md: 11 задач, «simple-* (не на
   eval)»; SUBMISSIONS-реестр score — те же 11 карт). Score-ценность их свипа
   нулевая → демочены в опциональный хвост кампании (после orz), приоритет-1
   сужен до eval-малых maze-A/B + room-A/B.
3. **Свипы 2026-07-19/20 (rand-A/bos/iron/orz таблица §planning-54) сделаны ДО
   merge deadline-модели** (STEP в них ещё мёрз) — используются как приоры, но
   все контрольные точки перемеряются.
4. Ячейки свипа — cross-product `LORR_PLANNER_MODE={SYNC_STEP,LEAD_STEP,STEP} ×
   LORR_STEP_LEAD_TICKS=<grid>` (X игнорируется в SYNC/STEP → дубли этих mode —
   бесплатные доп. сэмплы эндпоинтов для оценки шума). X=period не гоняется
   (launch на boundary = патология); сетки разведены по period-классам, чтобы
   кламп [0, ac] не превращал X>ac−1 в X=period.
5. Ветка: **planning-55** (не 56 — 55 свободен: последний занятый planning-54).

## Прогоны и результаты (инкрементально)

### 1.1 maze-A + room-B (ac10) — MODE×X cross, 24 ячейки ✅
```bash
PULL_JSON=1 ./scripts/run_remote.sh --scenarios maze-A room-B \
  --env-sweep LORR_PLANNER_MODE=SYNC_STEP,LEAD_STEP,STEP \
  --env-sweep LORR_STEP_LEAD_TICKS=2,4,6,8 \
  --steps 10000 --parallel 16 --threads 1 --build-jobs 32
```
Конфиг: флагман CONFIG (PEPIBTX_LNS + TOPK BACKGROUND + PRIORITY_TPG + GG ENABLE/PF PROGRAM),
per-map overrides активны (maze-A: throttle 0.8 + tflow λ1; room-B: throttle 0.4 + d4 +
inherit24), 10k тиков, real delay (SMART), per-scenario budget 3000ms. X игнорируется в
SYNC/STEP → 4 сэмпла каждого эндпоинта. Сырьё:
`bench_results/modex_sweep_2026-07-20/mazeA_roomB/` (корень репо). dead_frac=0.001 у ВСЕХ
24 ячеек — freeze на deadline-модели отсутствует.

| finished | SYNC ×4 (mean) | LEAD X2 | X4 | X6 | X8 | STEP ×4 (mean) |
|---|--:|--:|--:|--:|--:|--:|
| maze-A | 494/488/486/482 (**487.5**) | 460 | 470 | 463 | 432 | 447/478/469/464 (464.5) |
| room-B | 829/872/873/831 (**851.3**) | **896** | 803 | 833 | 789 | 783/811/801/794 (797.3) |

**maze-A: SYNC подтверждён** и на deadline-модели — mean +5.0% над STEP, все 4 SYNC-сэмпла ≥
максимума STEP; LEAD монотонно хуже с ростом X (X8=432). Приор «STEP вернёт +7%» НЕ
подтвердился: SYNC-выигрыш maze был не артефактом старых predict-промахов.
**room-B: SYNC mean +6.8% над STEP; единственный кандидат лучше — LEAD X2=896** (+5.3% к SYNC
mean, выше SYNC max 873, но 1 сэмпл при межъячеечном шуме ~±2.6%) → нужен 2-й сэмпл X2 (+
соседи X1/X3, нечётные X не покрыты сеткой) — см. прогон 1b (запрос юзера: добавить X=1).

### 1.2 maze-B (ac5) — MODE×X{1,2,3,4}, 12 ячеек ✅
Та же команда с `--scenarios maze-B`, X-сетка 1..4. Сырьё:
`bench_results/modex_sweep_2026-07-20/mazeB/`. dead ≤0.0009 везде, freeze нет.

| finished | SYNC ×4 (mean) | LEAD X1 | X2 | X3 | X4 | STEP ×4 (mean) |
|---|--:|--:|--:|--:|--:|--:|
| maze-B | 685/702/702/702 (**697.8**) | 562 | 576 | 574 | 692 | 692/693/692/693 (692.5) |

**maze-B: SYNC ≈ STEP (паритет, SYNC +0.8% в пределах шума) — SYNC остаётся.** Шум обоих
эндпоинтов крошечный (три идентичных 702 у SYNC, 692/693 у STEP). LEAD mid-X (1-3)
структурно проваливается −18..19% (562-576) — тот же паттерн, что low-X на rand-A; X4
(=period−1, геометрия STEP) = 692 ≈ STEP, т.е. провал — свойство именно короткого
mid-period лида на этой карте, не механики LEAD как таковой.

### 1.3 room-A (ac3) — MODE×X{1,2}, 6 ячеек ✅
Та же команда с `--scenarios room-A`. Сырьё: `bench_results/modex_sweep_2026-07-20/roomA/`.
dead ≤0.0013, freeze нет.

| finished | SYNC ×2 (mean) | LEAD X1 | X2 | STEP ×2 (mean) |
|---|--:|--:|--:|--:|
| room-A | 1657/1622 (**1639.5**) | 1655 | 1460 | 1495/1455 (1475.0) |

**room-A: SYNC подтверждён — +11.2% над STEP** (самый громкий SYNC-выигрыш малых карт).
LEAD X1=1655 = паритет с SYNC (в разбросе SYNC-сэмплов), НЕ лучше → выигрыша нет, SYNC
остаётся (X1 не даёт запаса — при ac=3 лид 1 тик почти не двигает forward-roll). X2=1460 ≈
уровень STEP: чем длиннее слепое окно, тем хуже на room-A — согласуется с fulfill-C-механикой
(быстрый оборот целей ценит решения из факта).

### 1b. Refinement ac10 (запрос юзера: LEAD X=1 + нечётные) — LEAD X{1,2,3} ×2 сэмпла ✅
```bash
PULL_JSON=1 ./scripts/run_remote.sh --scenarios maze-A room-B \
  --env-sweep LORR_PLANNER_MODE=LEAD_STEP --env-sweep LORR_STEP_LEAD_TICKS=1,2,3 \
  --env-sweep LORR_SMOKE_SAMPLE=1,2 --steps 10000 --parallel 16 --threads 1 --build-jobs 32
```
Сырьё: `bench_results/modex_sweep_2026-07-20/refine_ac10/`. dead ≤0.0012, freeze нет.

| LEAD finished ×2 | X1 | X2 | X3 | (SYNC-репер из 1.1) |
|---|--:|--:|--:|--:|
| maze-A | 469/473 | 467/474 | 460/464 | 487.5 (482-494) |
| room-B | 853/851 | 831/789 | 842/846 | 851.3 (829-873) |

**room-B X2=896 из прогона 1.1 НЕ реплицировался** (2-й/3-й сэмплы 831/789 → X2 mean по 3
сэмплам 838.7) — это был шум (межъячеечный разброс room-B до ±6%). X1 (852) и X3 (844) =
паритет с SYNC. **maze-A: LEAD на любом X (вкл. 1) ниже всех SYNC-сэмплов** (−3..5%).

## ✅ ВЕРДИКТ ГРУППЫ 1 (малые eval-карты): SYNC_STEP остаётся на всех четырёх
| карта | SYNC | лучший не-SYNC | дельта | решение |
|---|--:|--|--|--|
| maze-A | **487.5** | STEP 464.5 / LEAD-best 474 | SYNC +5.0% | SYNC (без изменений) |
| maze-B | **697.8** | STEP 692.5 | SYNC +0.8% (шум) | SYNC (без изменений) |
| room-A | **1639.5** | LEAD X1 1655 (паритет) / STEP 1475 | SYNC +11.2% над STEP | SYNC (без изменений) |
| room-B | **851.3** | LEAD X1 852 (паритет) / STEP 797.3 | SYNC +6.8% над STEP | SYNC (без изменений) |

Приор кампании «STEP/high-X могут вернуть +7..27% на малых» ОПРОВЕРГНУТ: SYNC-выигрыш малых
карт не был артефактом старой budget-модели — на deadline-модели STEP всё так же проигрывает
(freeze при этом нигде нет, dead≤0.0013 во всех 54 ячейках). `TestConfigOverride` малых карт
не трогаем.

### 2. rand-A (ac5) — MODE×X{1,2,3,4}, 12 ячеек ✅
```bash
PULL_JSON=1 ./scripts/run_remote.sh --scenarios rand-A \
  --env-sweep LORR_PLANNER_MODE=SYNC_STEP,LEAD_STEP,STEP \
  --env-sweep LORR_STEP_LEAD_TICKS=1,2,3,4 \
  --steps 10000 --parallel 16 --threads 1 --build-jobs 32
```
Сырьё: `bench_results/modex_sweep_2026-07-20/randA/`. dead ≤0.0001, freeze нет.

| finished | SYNC ×4 | LEAD X1 | X2 | X3 | X4 | STEP ×4 (mean) |
|---|--:|--:|--:|--:|--:|--:|
| rand-A | 2968-3088 | 13542 | 13244 | 13441 | **19274** | 19385/19226/19288/19198 (**19274.3**) |

**rand-A: LEAD X4 = 19274 — точный паритет со STEP mean 19274.3** (разброс STEP ±0.5%).
Форма кривой с pre-deadline свипа не изменилась: low-X −30% (13.2-13.5k), SYNC·d4-коллапс
~3.0k. **Override rand-A LEAD X=4 (87a08c00) ВАЛИДИРОВАН на deadline-модели** — эквивалент
STEP (X4=period−1 = STEP-геометрия + sync-fallback), оставляем как есть.

### 3. fulfill-B + bos (ac3) — SYNC ×2 + LEAD X{1,2}, 8 ячеек ✅ ⚠ НАХОДКА
```bash
PULL_JSON=1 ./scripts/run_remote.sh --scenarios fulfill-B bos \
  --env-sweep LORR_PLANNER_MODE=SYNC_STEP,LEAD_STEP \
  --env-sweep LORR_STEP_LEAD_TICKS=1,2 \
  --steps 10000 --parallel 2 --threads 16 --build-jobs 32
```
Сырьё: `bench_results/modex_sweep_2026-07-20/fulfillB_bos/` — CSV всех 8 ячеек + ⚠ только
2 out.json (bos SYNC X1/X2, по 4.6G): pull остальных 6 оборвался — следующий прогон был
запущен до завершения rsync-pull и затёр logs/ на сервере. Урок: НЕ стартовать следующий
run_remote, пока предыдущий таск не отрапортовал completion (pull тяжёлых out.json на
больших картах идёт десятки минут после «Wrote csv»). Headline-метрики (finished,
dead_frac) всех 8 ячеек сохранены в CSV; потерян только per-boundary дамп X2-коллапса.
STEP-якоря новой модели: fulfill-B 36456/36379/36551 ×3, bos 16711/16658 ×2 (валидация
deadline-модели, campaign_results.md).

| finished | SYNC ×2 | LEAD X1 | LEAD X2 | STEP-якоря (mean) |
|---|--:|--:|--:|--:|
| fulfill-B | 33327/33298 | 35701 | **17986 ❌ dead=0.334** | 36462 |
| bos | 16621/16641 | 16742 | **10997 ❌ dead=0.334** | 16684.5 |

**⚠ ГЛАВНАЯ НАХОДКА КАМПАНИИ: LEAD X=period−1 (X=2 при ac3) на deadline-модели
СИСТЕМАТИЧЕСКИ КОЛЛАПСИТ на больших картах** — dead_frac ровно 1/3 = dead-тик КАЖДЫЙ период
(fulfill-B −51%, bos −34%; позже orz X2 = 529, −93%). На старой budget-модели X=2 был здоров
(fulfill-B 36.7k, bos 16672) — это РЕГРЕССИЯ deadline-модели для LEAD-эндпоинта X=period−1.

**МЕХАНИЗМ НАЙДЕН И ВЕРИФИЦИРОВАН (по метрикам orz X2/iron X2/fulfill-A + коду):
cold-start-замок между LEAD sync-fallback и launch-гейтом.**
Данные: orz X2 — `used_async=false` на ВСЕХ 3334 boundary, `budget_ms=-1`,
`async_solve_ms=0` (worker НИ РАЗУ не запущен за прогон), `sync_consume≈170ms` каждый
boundary. Цепочка (код):
1. Первый boundary (t=0, cold): async-плана нет → LEAD mid-period **sync-fallback**
   (executor_dispatch.cpp:4210, LEAD-only) решает синхронно ~170-250ms > move_tl=100ms.
2. Simulator (`src/Simulator.cpp::move`) на overrun `diff` съедает `k=ceil(diff/move_tl)`
   тиков БЕЗ вызова executor'а (`move_all_wait(1)` в цикле) → executor очнётся на тике
   `1+k`.
3. Launch-гейт LEAD — `(t+X) % period == 0` (executor_dispatch.cpp:5434), т.е. launch
   ТОЛЬКО на тике t≡period−X. Для X=period−1 это t≡1 — ровно тот тик, что съеден при
   k=1..2 → launch пропущен → на следующем boundary снова нет плана → снова fallback →
   замок навечно: worker не запускается вообще, dead-тик каждый период.
4. **Почему STEP на той же геометрии здоров:** его cold-miss стоит ~0ms (едет по stale/
   empty staged, sync-fallback НЕ делает) → тик t≡1 не съедается → launch происходит.
5. **Почему iron X2 — исключение:** его первый sync-solve 354ms → k=3 ≡ 0 (mod 3) →
   executor очнулся на t=4 ≡ 1 — СЛУЧАЙНО снова launch-фазис → worker запустился
   (used_async 3331/3333) → здоров. Ирония: iron спасла БОЛЬШАЯ длительность первого solve.
6. Лёгкие карты (room-A X2, maze-B X4, rand-A X4): sync-solve < 100ms → overrun'а нет →
   launch-тик жив → здоровы.
Отдельный механизм **fulfill-A X1** (dead 0.19): worker ЗАПУСКАЕТСЯ (budget=180ms), но
окно X=1 мало́ для warehouse-solve → 660/2000 boundary miss → fallback 238ms → шторм
dead-тиков. Это честный «low-X слишком короток», не замок.

**ФИКС РЕАЛИЗОВАН (по директиве юзера «LEAD_STEP должен быть именно LEAD_STEP», две
пронги, обе reversible через env; executor_dispatch.cpp):**
1. **Catch-up launch (корень), `LORR_STEP_LAUNCH_CATCHUP` default ON:** точечный гейт
   `(t+X) % period == 0` заменён оконным — job для ближайшего boundary стартует на ПЕРВОМ
   живом тике окна [boundary−X, boundary) с глубиной predict = остаток до boundary
   (`g_step_launch_done_boundary` предотвращает повторный запуск). На непроглоченных тиках
   поведение байт-в-байт прежнее; при съеденных `move_all_wait` тиках запуск не теряется
   ни при каком X. Применён к ОБОИМ режимам (LEAD и STEP+coop — у STEP тот же слот t≡1,
   он терял cold-start launch на 1-2 периода).
2. **Sync-fallback default OFF, `LORR_STEP_LEAD_SYNC_FALLBACK=1` — легаси:** на miss LEAD
   теперь едет по stale staged ровно как STEP — никакого вырождения в синхронный solve.
   Фоллбек был фиксом СИСТЕМАТИЧЕСКИХ промахов budget-эпохи (planning-53); на
   deadline-модели worker обязан выйти к armed-дедлайну (miss — редкое событие), а
   fallback-solve>move_tl — доказанный механизм коллапса (глотает launch-тики).
Валидация (после якорей iron/orz): fulfill-B/bos LEAD X2 (ожидание: восстановление к
~STEP-уровням 36.5k/16.7k) + STEP-контроль регрессии; отдельно orz X2, iron X2 (был здоров
«по счастливой случайности» k=3≡0 — после фикса должен остаться здоров), rand-A X4
(сабмит-конфиг: фикс делает его робастным к медленному cold-start на eval), fulfill-A X2
(самый жёсткий тест снятия фоллбека — класс карт planning-53-гридлока).

### ✅ Валидация фикса, партия A (fulfill-A/B + bos × {LEAD X2, STEP}, p2×t16)
Сырьё: `bench_results/modex_sweep_2026-07-20/validation_fix_A/`. Крашей нет.

| ячейка | до фикса | после фикса | STEP-репер |
|---|--:|--:|--:|
| bos LEAD X2 | 10997 ❌ dead=0.334 | **16549** dead=0.0003 | 16662 (в этой же партии) |
| fulfill-B LEAD X2 | 17986 ❌ dead=0.334 | **36415** dead=0 | 36363 |
| fulfill-A LEAD X2 | 15021 dead=0.039 | **15356** dead=0.001 | — |
| bos STEP | 16684.5 mean | 16662 | ✓ без регрессии |
| fulfill-B STEP | 36462 mean | 36363 | ✓ в шуме |
| fulfill-A STEP | 24659 mean | **25053** | ✓ лучший сэмпл |

**Catch-up + fallback-off работают: X=period−1-коллапс вылечен (паритет со STEP), fallback-
штормы fulfill-A X2 ушли (dead 0.039→0.001), STEP нигде не регрессировал.** Снятие фоллбека
НЕ вернуло planning-53-гридлок (fulfill-A X2 = 15356, лучше чем с фоллбеком).

### ✅ Валидация фикса, партия C (iron/orz × {LEAD X2, STEP}, p1×t30 серийно)
Сырьё: `bench_results/modex_sweep_2026-07-20/validation_fix_C/`.

| ячейка | до фикса | после фикса | вердикт |
|---|--:|--:|---|
| orz LEAD X2 | 529 ❌ dead=0.334 | **8284** dead=0.0003 | вылечен, паритет STEP |
| iron LEAD X2 | 22313 (везение k≡0) | **22279** dead=0.0009 | здоров и после фикса |
| orz STEP | 8270 | 8278 | без регрессии |
| iron STEP | 22274.5 mean | 22298 | без регрессии |

Фикс подтверждён на ВСЕХ картах коллапс-класса (fulfill-B, bos, orz) + не сломал
iron-исключение и STEP.

### ✅ Валидация, партии B+D (rand-A/maze-B X{1..4}; room-A/maze-A/room-B X{1,2}, p16×t1)
Код: финальный (catch-up + fallback-off + World-MT + flat-структуры). Сырьё:
`validation_fix_BD1/`, `validation_fix_D/`.

| LEAD post-fix | X1 | X2 | X3 | X4 | pre-fix / SYNC-репер |
|---|--:|--:|--:|--:|---|
| rand-A | 12782 | 13376 | 13990 | **19277** | X4≡STEP 19274.3 — сабмит-X4 подтверждён |
| maze-B | 562 | 576 | 574 | 697 | байт-в-байт pre-fix; X4≈SYNC 697.8 |
| maze-A | 475 | 468 | — | — | в pre-fix полосе 469-474 < SYNC 487.5 |
| room-A | 1586 | 1556 | — | — | X2 1460→1556 (+6.6% от фикса), оба < SYNC 1639.5 |
| room-B | 854 | 807 | — | — | ≈ pre-fix; X1 ≈ SYNC 851.3 (паритет) |

Малые карты: SYNC-вердикт устоял на финальном коде; фикс немного поднял room-A X2
(X=period−1-класс), но не до SYNC. rand-A low-X — структурный провал (короткое
worker-окно), не баг.

Замер flat-структур на серийном пути (rand-A n=1500 < MT-порога): predict
5.56→**3.24ms** mean (−42%), max 8→5ms.

## Оптимизация World-операций (World-MT, по запросу юзера)
Замеры launch-тика на fulfill-A (10k агентов): predict_states 27.3ms mean / **72ms max**
(впритык к 90ms-pace), fill_robots 8.2ms — риск переливов на eval-железе/fulfill-C(d9).
1. **`utils/parallel_for.hpp`** — персистентный мини-пул (`LORR_WORLD_MT_THREADS`, default
   8, kill-switch ≤1). Параллель ТОЛЬКО по thread-local opt-in `ParallelForScope`,
   который ставит launch-путь main-потока: общие функции зовутся и из scheduler-BG/
   planner-worker — их fan-out обошёл бы `hm_scheduler_thread()`-защиты HM (класс гонки
   AgentBall-recompute) и гонял бы job-slot пула. ⚠ Первая версия без scope-гейта
   ПОЙМАЛА эту гонку в деле (fulfill-A краш ASSERT hm:459 из scheduler-BG fill_robots) —
   подтверждение угрозы; после гейта краш ушёл.
2. Параллелятся (байт-в-байт, записи дизъюнктны по i): prep-цикл оракула
   `predict_resolve`, advance-цикл `predict_advance_one_tick`, unpack/pack
   `World::predict`, `fill_robots_from_roll`. Серийными остаются: биннинг (порядко-
   чувствителен), guard core, рекурсивный resolve (цепочки конфликтов).
3. **Аллокационные хот-споты** (безусловные, вне scope): flat epoch-биннинг
   `PredictCellBins` вместо `unordered_map<int,vector<int>>` (count→prefix→fill, те же
   per-cell последовательности по возрастанию i → resolve байт-в-байт); flat
   epoch-владельцы в `World::validate` (зовётся на КАЖДЫЙ predicted-тик) вместо двух
   unordered_map; thread_local-реюз всех рабочих векторов `predict_resolve` (~1MB
   аллокаций на predicted-тик убрано).
Первый замер эффекта (только п.1-2, до п.3): fill_robots 8.2→**2.1ms** (×3.8); predict
27.3→23.6ms (серийные части доминировали — отсюда п.3). Финальный замер — после
валидационных партий.

⚠ Пойманный на п.3 SEGV (fulfill-A, exit −11 на 33s): **thread_local-буферы лямбдой НЕ
захватываются** — имя внутри лямбды на pool-потоке резолвится в ЕГО пустой TL-экземпляр →
OOB-запись. Малые карты не ловили (n<2048 → серийный путь). Фикс: локальные ссылки
вызывающего потока пробрасываются в лямбды (prep-цикл predict_resolve, unpack/pack
World::predict). Урок для всех будущих parallel_for-секций этого проекта.

**Финальный замер (fulfill-A STEP, 10k агентов, полный оптимизированный код):**
| метрика launch-тика | до | после | эффект |
|---|--:|--:|---|
| predict_states_ms mean | 27.3 | **20.9** | −23% |
| predict_states_ms max | 72 | **36** | ×2 запас до 90ms-pace |
| fill_robots_ms mean | 8.2 | **1.03** | ×8 |
| fulfill-A STEP finished | 24743/24575 | 25053/**25139** | dead 0.0015→0.0001 |

## ИТОГ КАМПАНИИ (2026-07-21)

| карта (ac) | сабмит-mode | обоснование (10k, real delay, deadline-модель) |
|---|---|---|
| simple/tunnel (dev) | SYNC_STEP+d4 | не на eval, не перемерялись (демочены) |
| maze-A (10) | **SYNC_STEP** | 487.5 vs STEP 464.5 (+5.0%), LEAD-best 475 |
| maze-B (5) | **SYNC_STEP** | 697.8 ≈ STEP 692.5 (паритет), mid-X −18% |
| room-A (3) | **SYNC_STEP** | 1639.5 vs STEP 1475 (+11.2%), LEAD X1 1655/1586 паритет |
| room-B (10) | **SYNC_STEP** | 851.3 vs STEP 797.3 (+6.8%), LEAD X1/X2 ≤ паритета |
| rand-A (5) | **LEAD X=4** (≡STEP) | 19277 ≡ STEP 19274.3; low-X −30% |
| fulfill-A (5) | **STEP** | 24.7-25.1k vs LEAD-best 15.4k (−37%), SYNC 9.2k |
| fulfill-B (3) | **STEP** | 36.4k; SYNC −8.6%, X1 −2.1% |
| fulfill-C (10) | LEAD X=3 | probe-выбор 2026-07-17, не перемерялся (25k-правило) |
| iron (3) | **STEP** | 22.3k ≡ LEAD X2; SYNC 19.5k, X1 2.6k |
| bos (3) | **STEP** (откат X2) | 16.7k; X1/SYNC паритет; X2 коллапсил до фикса |
| orz (3) | **STEP** (откат X1) | 8270-8284; SYNC 8117 паритет; X1 7360 −11% |

Плюс: вылечен cold-start-замок LEAD X=period−1 (catch-up launch), снят sync-fallback
(LEAD = честный LEAD), World-операции launch-тика ускорены ×1.6 mean / ×2 по max-пику.
- **fulfill-B: STEP остаётся** (сабмит-конфиг уже STEP): SYNC −8.6%, X1 −2.1%, X2 коллапс.
- **bos: override LEAD X=2 (87a08c00) НЕ ПОДТВЕРДИЛСЯ — это −34% на deadline-модели,
  ОТКАТИТЬ на флагман STEP.** X1=16742 = паритет со STEP-якорями (+0.3%, шум) и SYNC
  (16621/16641) — оснований для override нет. → Откат внесён в config.hpp (case BOS).

### 4. fulfill-A (ac5) — LEAD X{1,2,3,4} (часть 1) ✅ + SYNC/STEP ×2 (часть 2, идёт)
```bash
PULL_JSON=1 ./scripts/run_remote.sh --scenarios fulfill-A \
  --env-sweep LORR_PLANNER_MODE=LEAD_STEP --env-sweep LORR_STEP_LEAD_TICKS=1,2,3,4 \
  --steps 10000 --parallel 2 --threads 16 --build-jobs 32
```
Сырьё: `bench_results/modex_sweep_2026-07-20/fulfillA/`.

| LEAD | X1 | X2 | X3 | X4 |
|---|--:|--:|--:|--:|
| finished | 12527 | 15021 | **15421** | 6669 |
| dead_frac | 0.193 ❌ | 0.039 ⚠ | 0.0018 ✓ | 0.202 ❌ |

**Паттерн X=period−1-коллапса подтверждён на ac5-тяжёлой: X4 dead≈1/5 (−57%).** Плюс на
fulfill-A деградирует и low-X: X1 dead≈0.19 (тяжёлый solve не влезает в короткое
worker-окно → систематический miss), X2 частично (dead 0.04). Здоров только X3.

Часть 2 (SYNC/STEP × X{1,2} — X игнорируется, это 2 сэмпла каждого):
`bench_results/modex_sweep_2026-07-20/fulfillA_anchors/`.

| finished | SYNC ×2 (mean) | LEAD-best (X3) | STEP ×2 (mean) |
|---|--:|--:|--:|
| fulfill-A | 9192/9298 (9245) | 15421 | 24743/24575 (**24659**) |

**fulfill-A: STEP доминирует с разгромом** — лучший здоровый LEAD (X3) −37%, SYNC −62.5%
(предикт-roll на 10k-агентном warehouse критичен, а полное worker-окно STEP незаменимо).
dead STEP ≤0.0016, freeze нет. **Сабмит-конфиг fulfill-A (флагман STEP) валидирован на
deadline-модели, override не нужен.**

### 5. iron (ac3, p1×t30 серийно) — LEAD X{1,2} ✅
```bash
PULL_JSON=1 ./scripts/run_remote.sh --scenarios iron \
  --env-sweep LORR_PLANNER_MODE=LEAD_STEP --env-sweep LORR_STEP_LEAD_TICKS=1,2 \
  --steps 10000 --parallel 1 --threads 30 --build-jobs 32
```
Сырьё: `bench_results/modex_sweep_2026-07-20/iron_lead/`. STEP-якоря новой модели:
22249/22300 (mean 22274.5, campaign_results.md).

| iron | LEAD X1 | LEAD X2 | STEP-якоря (mean) |
|---|--:|--:|--:|
| finished | 2558 | **22313** | 22274.5 |
| dead_frac | 0.0009 | 0.0007 | 0.0012 |

**X=period−1-коллапс на iron НЕ воспроизвёлся** — X2=22313 здоров и в точности равен
old-model «золоту» (22314) и STEP-якорям (+0.2%, глубоко в шуме iron 1-3%). Т.е. коллапс
X=period−1 НЕ универсален для тяжёлых ac3-карт (fulfill-B/bos да, iron нет — механизм
зависит от чего-то ещё, предположительно от длительности solve vs окно; не копал, у
X=period−1 нет use-case). X1=2558 = структурный low-X-коллапс, побайтово повторяет
old-model X1=2551 (dead здоров — это congestion, не freeze; iron'у критичен forward-roll).
**Вердикт iron: флагман STEP остаётся (X2 — лишь паритет, override не нужен).** SYNC-контроль
добьём вместе с orz-якорями (см. 6).

### 6. orz (ac3, p1×t30 серийно) — LEAD X{1,2} ✅ + SYNC/STEP-якоря (идёт)
Команда как §5 с `--scenarios orz`. Сырьё: `bench_results/modex_sweep_2026-07-20/orz_lead/`.

| orz | LEAD X1 | LEAD X2 |
|---|--:|--:|
| finished | 7360 | **529 ❌** |
| dead_frac | 0.0004 | 0.3336 |

**orz X=period−1 (X2) — тотальный коллапс** (529, dead=1/3): orz в «коллапс-классе»
fulfill-B/bos, iron — исключение. Old-model X2=8326 был лучшей ячейкой orz — на
deadline-модели эта опция мертва. X1=7360 здоров; сравнение с SYNC/STEP — после якорей
(шум orz 7-10%, значимо только >10%).

Якоря (та же серийная команда, `--scenarios iron orz --env-sweep
LORR_PLANNER_MODE=SYNC_STEP,STEP`): `bench_results/modex_sweep_2026-07-20/iron_orz_anchors/`.

| finished | SYNC | STEP | LEAD X1 | LEAD X2 |
|---|--:|--:|--:|--:|
| iron | 19452 (dead 0.035) | **22300** (3-й сэмпл; ×3: 22249/22300/22300) | 2558 | 22313 |
| orz | 8117 | **8270** | 7360 | 529 ❌ |

**iron: STEP остаётся** (SYNC −12.8%; примечательно: на deadline-модели SYNC=19.5k, а не
2.1k как в old-model свипе — sync-solve теперь time-boxed deadline-чеками, но всё равно
проигрывает; dead=0.035 у SYNC — sync-solve регулярно переливает move_tl).
**orz: override LEAD X=1 (87a08c00) НЕ ПОДТВЕРДИЛСЯ — ОТКАЧЕН на флагман STEP** (внесено
в config.hpp): STEP=8270 здоров (freeze вылечен deadline-моделью), SYNC=8117 (паритет,
в шуме), X1=7360 (−11% vs STEP — худший из здоровых, на грани значимости при шуме orz).
Кампания прямо разрешала откат неподтверждённых оверрайдов.
