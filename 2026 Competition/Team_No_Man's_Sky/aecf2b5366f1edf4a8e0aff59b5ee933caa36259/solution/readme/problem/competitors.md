# Конкуренты и SOTA: что они делают на наших проблемных картах

Документ собран из первичных источников: статьи WPPL/EPIBT, presentations LoRR Expo
2024 и 2025, Code Archive команд, репозитории WPPL/Guided-PIBT/LaCAM3, статьи по
guidance graph (GGO offline/online, MGGO, LTM, traffic flow), GRAND, CMPP, SILLM,
MAPF-GPT, Real-Time LaCAM. Цель — найти, что отличает submission'ы лидеров на
warehouse / sortation / iron / bos / rand-A и что из этого мы можем перенять, чтобы
закрыть gap с конкурентом (наш sub#20 = 7.344 vs конкурент 9.507, разрыв -2.163).

> ⚠ **Снимок 2026-05-10 (эпоха сабмита #20).** Цифры «нашего состояния» ниже
> (sub#20=7.344, `EPIBTX_MICRO`, гипотезы про GG) устарели — актуальный flagship
> и журнал сабмитов см. [`../README.md`](../README.md) и [`submission.md`](submission.md).
> Ценность документа — **внешний обзор** конкурентов/SOTA, он вневременной.

## TL;DR

1. Мы стоим на правильной семье решений: PIBT-derivative + LNS + Graph Guidance —
   именно эта связка выигрывала LoRR-2023 (WPPL, Pikachu/CMU, score 9.755) и
   LoRR-2024 (No Man's Sky / EPIBT, score 9.842, авторы Egor Yukhnevich + Anton
   Andreychuk — это «наша» же команда).
2. Главный gap — не в архитектуре, а в **operation length / multi-action lookahead**.
   EPIBT в submission'е использовал length 3-5 c специфичными tweaks per-instance,
   а general config с фиксированной длиной 4 даёт 9.494. Наш flagship-planner
   `EPIBTX` (depth 3, PIBT-derivative) на нашем бенче живёт, но gap к лидеру
   огромный — явно теряем именно на iron/warehouse/bos/rand-A,
   где multi-action operations длиной 4-5 заметно помогают резолвить congestion.
3. **Graph Guidance** — обязательное условие топ-результата. WPPL использует
   per-map manual highway (warehouse, sortation, city, game) + offline GGO для
   random-800 — без неё submission катастрофически теряет на warehouse / iron /
   bos. У нас есть `solution/guidance_graphs`, но судя по submission #20 = 7.344
   она либо не подключена правильно, либо суррогат.
4. **Window-and-horizon RHCR**: WPPL планирует w=10 и replan каждые h=3 шага на
   warehouse_8000 / sortation_10000, w=15 на game_4000, w=20 на random_100,
   neighborSize=8 для LNS, cutoffTime=0.95s. Это очень жёстко зашитые цифры,
   которые нам стоит примерять.
5. **Agent disabling**: на game (brc202d) WPPL отключает 1 500 / 4 000 агентов
   (max_agents_in_use=2500), это даёт громадный прирост на узких коридорах и
   вообще делает map тестируемой. На iron/bos если у нас узкие участки — это
   первый кандидат на копирование.
6. **Scheduler**: топ-команды LoRR-2024 (Verstand 2nd на scheduler track)
   используют congestion-based task assignment (CATAC / CIATAG / CATS / TSDTATD).
   Простой Hungarian/greedy на 10 000 агентов проигрывает в timeout. У нас
   `TOPK_HUNGARIAN_GREEDY (sw=5, k=100)` — это уже разумно, но если на iron/bos
   мы тонем в timeout, надо смотреть в сторону CATS (k×k square density).
7. **Recent papers (GRAND Dec-2025, MCMF flow scheduler, CMPP A-CMTS, SILLM)**
   не предлагают radical replacement EPIBT'у, но дают +5-15% throughput на
   warehouse через flow-based assignment / coarse-routing penalties.
8. **На iron** (~6.5M cells) задача — память и preprocessing heuristic. SILLM
   и Flow-Traffic явно её упоминают как таргет (Flow-Traffic +15.91% на
   sortation_large_20000, Iron Harvest 6.5M cells / 10-20k агентов). LaCAM3 и
   MAPF-GPT на ней практически не тестировались.

---

## LoRR-2023 winner: WPPL (Pikachu / DiligentPanda CMU, score 9.755)

### Алгоритм
**WPPL = Windowed Parallel PIBT-LNS**. Combines: (a) **PIBT** для быстрого
initial решения, (b) **MAPF-LNS** (parallel) для refinement, (c) **RHCR** (windowed
replanning), (d) **Graph Guidance** (manual highway + Auto GGO), (e) selective
**agent disabling**.

Основная идея: PIBT возвращает 1-shot решение для w шагов очень быстро (на
sortation_10000 — 250 ms, на random_800 — 20 ms). Оставшееся время (cutoff 0.95s)
— **parallel LNS** через несколько потоков, neighborhood replanning через
prioritized planning (PP). Каждые h=3 шага — replan.

Hardware: 32 vCPUs AMD EPYC 7R13, 128 GB RAM. Время — 1 секунда per step.

### Параметры per-map (из репозитория configs/, master branch DiligentPanda/MAPF-LRR2023)

| Map | Agents | Solver | window w | exec h | LNS neighborSize | Map weights | max_agents_in_use | tabu_locs |
|-----|---|---|---|---|---|---|---|---|
| Random-32-32 100 | 100 | LNS | 20 | 1 | 8 | none | -1 (all) | none |
| Random-32-32 200-400 | 200-400 | LNS | 15 | 1 | 8 | random_weight_040.w | -1 | random_600 |
| Random-32-32 600 | 600 | LNS | 15 | 1 | 8 | random_weight_050.w | -1 | random_600 |
| Random-32-32 800 | 800 | LaCAM2 | 1 | 1 | — | random_800_uncompressed_weights_with_wait_5000_steps.w | -1 | — |
| Warehouse_large 8000 | 8000 | LNS | 10 | 3 | 8 | warehouse_large_weight_008.w | -1 | none |
| Sortation_large 10000 | 10000 | LNS | 10 | 3 | 8 | sortation_large_weight_008.w | -1 | none |
| brc202d (game) 6500 | 6500 | LNS | 15 | 3 | 8 | brc202d_weight_002.w | **2500** | brc202d_tabu_locs.txt |
| Paris_1_256 (city) | 1500-3000 | LNS | 20 | 1 | 8 | manual GG | -1 | none |

LNS: `cutoffTime=0.95s`, `replanAlgo=PP` (prioritized planning), `destoryStrategy=Adaptive`,
`neighborSize=8`, `initAlgo=LaCAM2` (но фактически — PIBT). На warehouse/sortation
`order_strategy=short_dist` (а не early_time).

Запасной solver — **LaCAM2** для random_800 (1-step planning, 1-step exec). На
warehouse/sortation вторичный LaCAM2 не активен — LNS делает всю работу.

Ключевые env vars: `OMP_NUM_THREADS` (для precompute heuristic table),
`LNS_NUM_THREADS` (parallel LNS). Параллелизм — multiple potential solutions
asynchronously, sequential acceptance.

### Что на warehouse / sortation / iron

- **Warehouse_8000**: window 10, horizon 3, manual highway (criss-cross +
  warehouse_large_weight_008.w), order_strategy `short_dist`. Throughput +192.5%
  vs PIBT (без GG WPPL **проседает** ниже PIBT — это критично).
- **Sortation_10000**: те же 10/3, manual GG. +189.0% vs PIBT.
- **Game_4000 / brc202d**: w=15, h=3, **disable_agents 1500/4000**, tabu_locs
  для деадэндов. +185.0% vs PIBT.
- **City (Paris)**: w=20, h=1, manual highway. Менее agressive disabling.
- **Iron-Harvest**: WPPL не имеет прямой config, но Flow-Traffic-2025 paper
  репортит что на iron 6.5M cells работают только варианты без полного
  heuristic table — нужны коридорные / partitioned эвристики.

### Что мы можем позаимствовать (применительно к нашему submission)

1. **Window 10 + horizon 3** на warehouse/sortation как точка отсчёта. У нас
   собственный per-tick подход (EPIBTX_TICK), но реальные числа WPPL — это
   тот floor, ниже которого мы не должны проседать.
2. **`neighborSize=8`** для LNS — мы делаем `RANDOM 1` agent в SA, но надо
   проверить групповой replanning 8-tuple.
3. **`order_strategy=short_dist`** на warehouse/sortation вместо early_time
   (по умолчанию у нас early_time-аналог).
4. **disable_corner_target_agents=true** на random_800. У нас потенциально
   аналогичный mechanism может выявить deadlock-кандидатов на rand-A.
5. **Manual highway weights** — `warehouse_large_weight_008.w`,
   `sortation_large_weight_008.w` в формате весов рёбер. Файлы в репо WPPL,
   можно скачать и посмотреть формат / напрямую использовать как baseline GG.
6. **`max_agents_in_use=2500` на brc202d** — наша настоящая опция для bos и
   возможно iron, если у нас там corridor-deadlocks.

---

## LoRR-2024 winner: No Man's Sky / EPIBT (score 9.842)

### Алгоритм
**EPIBT (Enhanced PIBT)** — multi-action operations. Авторы Egor Yukhnevich
и Anton Andreychuk — это **наша** же команда. Это значит: submission #20 = 7.344
— это (а) либо мы регрессировали vs winning solution, (б) либо у нас другая ветка
кода без winning tweaks, (в) либо мы тестируем new idea которая ломает baseline.

### Технические детали EPIBT (paper arXiv 2511.09193)

- **Operation length**: 3, 4, 5. С length 1 = vanilla PIBT (2 cells reachable),
  с length 5 — 35 cells / 88 states / 136 unique cell sequences.
- **General config (после competition с дисабленными tricks)**: only length 4,
  достигает score 9.494 — выше любого участника. Это означает что **competition
  submission делал нечто более тонкое** (random length, per-instance tweaks).
- **Tie-breaking**: forward > rotation > wait. `wop = h(s,op,g)·α + βop`,
  α large так что β — only tie-break.
- **Revisit limit L**: agent можно re-visit / re-select operation в одном
  timestep. Лимит L — обычно =10. Без лимита runtime взрывается.
- **Inheritance**: после первого `solve()` повторно применяется prev-step
  operations через `try_apply_inherited()` (loose threshold). Этим мы
  перестаём planinging from scratch каждый tick.
- **Collision skip**: операция отбрасывается если предполагает >=2 collisions.

### LNS variant
**EPIBT+LNS = simulated annealing**. Метрика — `sum(wop × p_r)` где p_r — priority
agent'а от 0 до 1 (closer to goal = higher). Initial T=0.001, decay 0.999.
P(accept_worse) = exp(-(Score_old - Score_new)/(T·Score_old)). Probability skip
operation в recursion = 0.3 → diversity.

Параллелизм — **multiple independent EPIBT+LNS** в потоках, выбирается лучший.
Авторы отмечают что попытки sync-shared-improvement потоков не дали выигрыша.

### Graph Guidance
- Для **random-32-32** — handcrafted grid с predefined costs.
- Для остальных — простой rule-based highway.
- НЕ обучали GG, не использовали GGO — но опирались на «same weights as a previous
  competition winner» (т.е. чужие WPPL weights перепакованы).

### Scheduler
Простой greedy: для каждого agent r — heap с `(distance(r, task), task)` парами,
top из каждого heap идёт в global heap, разрешение конфликтов через priority
shortest distance. Hungarian не успевал по timeout.

### Disabling agents (только game / brc202d)
n=2500 ближайших к target агентов остаются active, остальные стоят. На game
существенно увеличивает throughput.

### Competition results per-map (Table 2 из paper, EPIBT+LNS+GG general config)

| Instance | Agents | Steps | Comp. score | PIBT | EPIBT (only) | EPIBT+LNS (general) |
|---|---|---|---|---|---|---|
| City-01 | 1500 | 3000 | 0.997 | 0.896 | 0.992 | 0.991 |
| City-02 | 3000 | 3000 | 0.987 | 0.465 | 0.935 | 0.976 |
| Game (brc202d) | 6500 | 5000 | 1.000 | 0.530 | 0.932 | 1.001 |
| Random-01 | 100 | 600 | 0.920 | 0.789 | 0.915 | 0.940 |
| Random-02 | 200 | 600 | 0.977 | 0.591 | 0.846 | 0.948 |
| Random-03 | 400 | 800 | 1.000 | 0.315 | 0.684 | 0.940 |
| Random-04 | 700 | 1000 | 1.000 | 0.213 | 0.630 | 0.882 |
| Random-05 | 800 | 2000 | 1.000 | 0.050 | 0.541 | 0.875 |
| Sortation | 10000 | 5000 | 1.000 | 0.464 | 0.946 | 0.975 |
| Warehouse | 10000 | 5000 | 1.000 | 0.335 | 0.911 | 0.966 |
| **Total** | | | **9.881** | 4.648 | 8.332 | **9.494** |

### Что мы можем позаимствовать (или восстановить)

1. **Operation length tuning per-instance**: ключевое отличие 9.842 vs 9.494 —
   per-instance tweaks (random length, special tie-breaking). У нас в memory
   написано «default EPIBTX_MICRO depth 3» — на bench parity с EPIBT, но на
   submission рев выглядит как **раз за длину 4 или адаптивные**. Точно стоит
   проверить, что у нас включён хотя бы length 4 на warehouse / iron / bos.
2. **Random length** — рандомизация length в LNS / SA итерациях.
3. **Per-map specific tie-breaking** — paper упоминает что отключали разные
   tie-breaking для general config. Это значит что у winner'а tie-breaking
   подбирался per-map.
4. **Inheritance loose threshold** — у нас уже есть, но проверить параметр.
5. **Disabling agents n=2500** на bos (если bos = brc202d-like).

### Score gap analysis (наш sub#20 = 7.344 vs winner #20 = 9.842)
Почти все недополучаемые 2.5 балла — это вероятно warehouse / sortation /
random_03/04/05, потому что общий paper Table 2 показывает PIBT baseline на
этих картах = 0.05-0.47 vs EPIBT+LNS+GG = 0.875-1.0 — то есть **пропуск GG = ×3 по
throughput**. Если у нас в submission GG отключён или суррогатен — это объясняет
большую часть gap'а.

---

## ELTE / Pikachu-style highway warehouse trick (Márton Ambrus-Dobai, LoRR-2023)

### Алгоритм
Минималистичный solver. Базовый стек:
1. **Single-agent A* без учёта других агентов** + reservation table для
   следующего шага.
2. **Conflict resolution**: если action ведёт в collision — agent ждёт.
3. **Map limitation rule**: каждый чётный row → east, нечётный → west;
   чётный column → north, нечётный → south. Tarjan'а SCC чтоб не разорвать
   граф (dead-end fix через restoring edges).
4. **Multi-threading** (Boost thread pool, по числу cores).
5. **Path reuse** (cache shortest path).
6. **Move waiting robots** — если agent ждёт > limit, он движется в любую
   свободную клетку и сбрасывает план.
7. **Special handling**: для warehouse — alternating directions внутри grid;
   для random — long rectangular loops, минимум edges.

### Что важно для нас
- **Highway / one-way edge limitation** даёт **значительный выигрыш на
  warehouse**: из 38586 cells = grid-based map, alternating directions внутри
  rack-grid снижает waiting agents.
- На random map limitation помогает только при большом числе агентов —
  при малом она режет throughput.
- **Critical insight**: если SCC analysis на limited graph показывает
  disconnected components — добавить edges чтобы вернуть connectivity. Это
  гарантирует что highway всё ещё completable.

### Числа из ELTE table (Map limited vs Standard)
| Map | Standard tasks | Limited+rest | Speedup |
|---|---|---|---|
| Random 100 | 90 | 8737 (Special) | ~95× |
| Random 800 | 0 (timeout) | 1 | tractable |
| Sortation 10000 | 1.25 | 297.6 | 240× (но абсолютно мало) |
| Warehouse 10000 | 53.5 | 5311.2 | ~100× |
| Game 6500 | 17 | 94477 | ~5500× |

Это бросовая baseline (она в 10× ниже WPPL/EPIBT), но интересна **бесплатностью**:
никаких ML, чисто наблюдение что warehouse имеет grid structure которую можно
эксплуатировать.

### Применимость к нам
- Если наш `solution/guidance_graphs` для warehouse слабее даже наивного
  alternating-direction rule, то мы тратим бюджет улучшений впустую.
  **Конкретный action**: проверить что на warehouse_large naïve criss-cross
  alternating дает ≥ 5311.2 / 10000 = 0.53 score, и что наш `EPIBTX_MICRO` без
  GG ≥ ELTE baseline.

---

## GGO (Guidance Graph Optimization, IJCAI-24, Yulun Zhang et al.)

### Что это
**Offline CMA-ES** оптимизирует edge weights `ω ∈ R^|E|_>0` directed weighted
graph. На каждой итерации семплируется N=5 lifelong MAPF simulations, throughput
— objective. Фит CMA-ES distribution на лучшие сэмплы, повторить 100 раз =
50 000 simulations total.

**Альтернатива — PIU (Parameterized Iterative Update)**: CNN с 4231 параметрами
обучается обновлять edge weights по trajectory traffic; transferable между
картами разных размеров (tested up to 93×91, 3000 agents) без переобучения.

### Бенчмарки
| Map | Method | Throughput |
|---|---|---|
| Random 32×32, 400 agents | unweighted | 5.52 ± 0.01 |
| Random 32×32, 400 agents | CMA-ES | **7.78 ± 0.02** |
| Warehouse 33×36 | CMA-ES > Crisscross > HM Cost > unweighted | |
| Room 64×64, 1500 agents | PIU works, CMA-ES intractable | |

### Что это даёт нам
- **Random_800** — это ровно тот случай для которого WPPL использовала Auto GGO
  (`random_800_uncompressed_weights_with_wait_5000_steps.w`). Если у нас на
  rand-A не подключён GG → мы автоматически в худшем PIBT режиме (throughput
  ×3 ниже).
- **PIU transferability** — можно один раз обучить network на маленьком
  warehouse 33×36 и transfer'ить на наш warehouse_large 140×500.
- **Online GGO (AAAI-25, arXiv 2411.16506)** — adaptive, +30.75% над offline на
  dynamic task distribution. Updates каждые m=20 timesteps, 3119-параметрная CNN
  для on+PIBT либо 560-параметрный QNet для on+GPIBT. Полезно если в LoRR-2026
  task distribution меняется внутри episode.
- **MGGO (Mixed GG, arXiv 2602.23468, 2026)** — joint optimization weights +
  directions: edge может стать unidirectional (head-on collisions исключаются
  жёстче чем soft cost). Это ровно то что ELTE делал руками с alternating rows.
  QD Joint MGGO-PU достигает highest throughput на warehouse-33-36 + PIBT.

---

## Guided-PIBT (LoRR-2024 baseline, "Traffic Flow Optimisation" AAAI-24)

### Алгоритм
Реализация paper "Traffic Flow Optimisation for Lifelong MAPF" (Chen, Harabor, Li,
Stuckey AAAI-24). Это **default planner** в LoRR-2024 (т.е. baseline которым
обыгрывался submission).

Ключевые отличия от vanilla PIBT:
- **Guide paths** через A* (SP — shortest path или PP — progressive planning с
  congestion).
- **Traffic Cost Heuristic** (FLOW_GUIDANCE) — flow-based dynamic cost.
- **Focal Search** (>1.0 enables) — bounded suboptimal local search.
- **Six objective variants** — от constant cost до SUI-based.
- **LNS refinement** (`GUIDANCE_LNS`).

CLI flags из репо:
```
GUIDANCE ON/OFF
GUIDANCE_LNS <int>
FLOW_GUIDANCE ON/OFF
INIT_PP ON/OFF
RELAX <int>          # subset agents для guide computation
OBJECTIVE 0..5
FOCAL_SEARCH <float> # 1.0+ enables
```

### Что мы можем позаимствовать
- **GUIDANCE_LNS** — отдельный LNS-цикл для refinement guide paths а не path'ов.
  В нашем pipe можно периодически переоценивать GG online, не ждать batch GGO.
- **INIT_PP (progressive planning)** — congestion-aware initialisation. Когда мы
  стартуем `EPIBTX::solve()` — initial priorities берутся из distance-to-goal.
  Можно добавить congestion-aware shifting.
- **Traffic Cost Heuristic** — на iron / large maps динамически считать
  `flow_count[edge]` и penalize в h-value.

---

## GRAND (MIT, Dec-2025, arXiv 2512.03194)

### Что это
**Hierarchical hybrid scheduler**: GNN policy (RL) → minimum-cost flow rebalancing
→ local assignment.

1. **Guidance**: graph neural network (RL-trained) predicts desired distribution
   of free agents per region.
2. **Rebalancing**: convert to region-to-region movement через min-cost flow.
3. **Assignment**: small local assignment problems за O(локально).

### Результаты
- Tested on **LoRR congested warehouse benchmarks**.
- Scales to 500+ agents (это меньше чем у нас 10 000).
- **+10% throughput vs LoRR-2024 winning scheduler** (т.е. vs **наш own 9.842**).
- Real-time within 1-second compute budget.

### Применимость к нам
- GRAND решает scheduling (task assignment), не path planning. Если у нас
  scheduler proxy `TOPK_HUNGARIAN_GREEDY` уже даёт 0.97-0.99 — выигрыш от GRAND
  будет малый. Но если scheduler timeouts на iron — стоит exploring.
- RL training infrastructure — overhead. Сначала простой MCMF flow scheduler
  (см. ниже).

---

## CMPP / A-CMTS (arXiv 2508.05253v1, 2025)

### Что это
**Anytime Congestion Mitigation Tree Search** — branch-and-bound для path planning
с multiplicative congestion cost: `C(v) = (∏_{e∈δ-(v)} (f_e+1)) - 1`. Cost favorit
distributing flow across edges, а не конкуренцию на единственном incoming edge.

### Результаты
- 10 000 agents на 100-vertex grid (sparse abstractions 5-30% от grid).
- **+58% throughput vs PIBT на warehouse 1500 agents**.
- ORCA: success rate 400 agents 83.9% → 99.0%.
- Anytime: initial solution за 0.1s, iterative improvement.
- Suboptimality ω=1.0 (optimal) до 1.3 (faster).

### Применимость к нам
- CMPP даёт **time-independent** coarse routes, потом PIBT/EPIBT берёт их как
  guidance. Это альтернативный mode-of-use для GG: instead of static edge weights
  → дёшево пересчитываемые routes per timestep.
- Если у нас timeout на iron из-за heuristic preprocessing — sparse abstraction
  CMPP (10× меньше vertices) — конкретный путь.

---

## SILLM (CMU master thesis 2025, arXiv 2410.21415, ICRA-25)

### Что это
**Scalable Imitation Learning for LMAPF**. Imitation learning on top of LaCAM3
expert. GPU inference enables real-time. Three innovations:
1. **Communication module** (inter-agent coord).
2. **Single-step collision resolution** (systematic).
3. **Global guidance** techniques.

### Результаты
- **+137.7% vs best learning-based**.
- **+16.0% vs best search-based** (т.е. vs WPPL).
- Tested up to 10 000 agents, 6 large maps, 100 virtual robots, 10 real robots.
- **Beats WPPL** (LoRR-2023 winner).

### Применимость к нам
- SILLM требует GPU и dataset из LaCAM3 expert. Для submission #20 — overhead
  большой.
- Но: **single-step collision resolution** + **global guidance** — уроки которые
  переносятся в classical EPIBT без GPU.

---

## LaCAM3 (Kei18, AAMAS-24) и Real-Time LaCAM (arXiv 2504.06091, 2025)

### LaCAM3
DFS tree search для MAPF. Scales до 10k agents (paper "Pathfinding for 10k Agents").
C++17, CMake. Default hyperparameters считаются адекватными. На M2 Max — 409
agents за 30 секунд (32×32). Не оптимизирован для 1-second-per-step lifelong setting.

### Real-Time LaCAM
**Incremental DFS tree между tick'ами** через rerooting. Cumulative DFS persists
across ticks, edge reverse при executed action. Cutoff timesteps: 0.01-100 ms per
iter, 60 sec cumulative. Гарантия completeness в windowed setting (которой у
обычного LaCAM нет).

### Применимость
- **Real-Time LaCAM rerooting** — уроки для нашего inheritance механизма
  (`try_apply_inherited()`). Они также сохраняют DFS state across ticks. Если
  мы сейчас loose threshold (≥0) — можно перепроверить strict + reroot semantic.
- LaCAM3 в 1-sec budget на 10 000 agents — не работает (paper честно заявляет).

---

## MAPF-GPT (arXiv 2409.00134v4)

### Что это
Decoder-only transformer (2M / 6M / 85M params), обучен imitation learning на 1B
observation-action pairs из LaCAM expert. Каждый agent работает локально (11×11
field of view, 256 tokens, 5 actions). Throughput 1.087-2.994 goals/agent/tick.

### Применимость
- Не масштабируется за 256 agents в paper. Не релевантен для 10 000.
- Локальное мышление (11×11) — фундаментально шорт-сайтед на iron / warehouse_large.
- Игнорировать для submission, но интересно как baseline на маленьких maps.

---

## LTM (Lightweight Traffic Map, arXiv 2603.07891, 2026)

### Что это
Online weighted graph constructed во время LaCAM* search. Записывает committed
+ blocked PIBT actions, обновляет edge weights iter, restart from configurations.
Без offline pretraining, без NN.

Maps tested: empty 32×32 / 48×48, random_32-32-20 / 64-64-20, room 64×64,
warehouse 10-20-10-2-{1,2}. Agents 32-2000. Weight bounds [0, 10], traffic update
+1 per action.

### Применимость
- LTM = online adaptive GG в простейшей форме. Если у нас на iron/bos
  static GG underperforms — LTM-style обновление каждые N тиков, увеличивая weight
  в hot-cells, может помочь.

---

## MCMF Flow Scheduler (arXiv 2508.05890v1, 2025)

### Что это
Min-cost flow для **task assignment**: agents и tasks embedded в flow network на
map graph. Дополнительные dummy source/sink. Flow → assignments + guide paths.

### Результаты
- Random 64×64 (3270 cells, 400-2000 agents): +0.6 to +11% throughput.
- Sortation Large 140×500 (54320 cells, 4000-20000 agents): +15.91% **на 20 000
  agents**.
- Tested on **Iron Harvest 6.5M cells / 10-20k agents** (специально упомянут).

### Применимость
- Это прямой upgrade нашего `TOPK_HUNGARIAN_GREEDY`. На warehouse / iron / bos
  с десятками тысяч agents — flow assignment генерирует guide paths которые
  наш EPIBT может потреблять как initial direction.

---

## CongestionBased schedulers (Verstand, LoRR-2024 2nd place scheduler track)

### Что это
4 metric-based scheduler'a (paper Verstand, LoRR-2024 commit). Все они расширяют
greedy: к минимальному `taskDist` добавляется penalty `Δ = γ · Congestion`, где
γ — adaptive coefficient (totalActualDuration - totalMinDuration) /
numTaskFinished.

| Method | Congestion metric | Best for |
|---|---|---|
| **CATAC** | # agents в круге радиуса agent-task distance | small/medium |
| **CIATAG** | # пересечений agent-task vector с occupied agent-goal vectors | **GAME** (best) |
| **CATS** | # agents в k×k task square (k=12) | **SORTATION** (best, 93597 tasks) |
| **TSDTATD** | Density (agents/blank cells) × distance | **WAREHOUSE** (best, 75475 tasks) |

NMS (наш own) был best на CITY-02 (14030 tasks). Greedy faltered на 2562 на game.
CENTRAL (Hungarian) **timeout** на sortation/warehouse.

### Применимость
- На warehouse / sortation / iron текущий `TOPK_HUNGARIAN_GREEDY (sw=5, k=100)` —
  если он timeouts → переключиться на **TSDTATD** (для warehouse) или **CATS** (для
  sortation) который O(map_cells / k² + agents × tasks) и не зависит от
  Hungarian-specific computational explosion.
- **CIATAG** — нестандартная метрика geometric intersection — особенно сильна на
  game (brc202d) с длинными коридорами. Если bos похож на brc202d — стоит
  смотреть.

---

## Code Archive — что искать (https://github.com/MAPF-Competition/Code-Archive)

### LoRR-2023 (Code-Archive/2023 Competition/)
Top-3 подтверждены:
- **Team_Pikachu** (= DiligentPanda CMU = WPPL): **9.755** (overall best).
- **Team_Shadoks**: **9.502** (sub-leader). 8 commits.
- (3rd место) — Potassco / Márton_Ambrus-Dobai (~8.5 на лучших инстансах).

Все папки видны на github. README.md в каждой обычно содержит build instructions.

### LoRR-2024 (Code-Archive/2024 Competition/)
Топ Combined track:
- **Team_No_Man's_Sky**: **9.842** (combined) / 9.5 planner / 6.876 scheduler.
  9 entries. Это **наша own** команда.
- **Team_SYSU-LCIS**: **8.527** / 7.514 planner. CUDA-based.
- **Team_RAPID**: **7.946** / 7.15 planner.
- **Team_AIRLAB**: 5.05 combined.
- **Team_Hipparcos**: 2.648 combined / 3.053 на Test Round.

`Team_No_Man's_Sky/{commit_hash}/` содержат C++ source. Можно diff с нашим
текущим master чтобы найти где регрессировали.

**Strong candidate to study**: `Team_SYSU-LCIS` (CUDA-based pathfinding) — paper
из expo «Scaling Multi-Agent Path Planning with CUDA: From Competition Success to
Future Vision». Если у нас на iron CPU bottleneck — SYSU-LCIS показывает что
CUDA реализуема в LoRR setting.

**Чему ещё посмотреть**: `Team_ausdroid-unimelb` (online CBS), `Team_verstand`
(Congestion-based schedulers), `Team_Kitty_Knight` (RL preliminary).

---

## Конкретные takeaways по картам

### Warehouse
- **Manual GG обязательна**. WPPL: `warehouse_large_weight_008.w`, alternating
  rows/columns внутри grid. Без GG WPPL **проседает ниже PIBT** (paper Table 3).
- **Window 10 + horizon 3** для LNS.
- **order_strategy=short_dist**.
- **TSDTATD scheduler** для assignment (Verstand, best на warehouse 75475 tasks).
- **EPIBT operation length 4** (general config 9.494 показывает что это работает).
- Hungarian / CENTRAL **timeout** на 10 000 agents.

### Iron Harvest (6.5M cells, 10-20k agents)
- Heuristic table preprocessing — **bottleneck**. ALT / partitioned heuristics.
- **Flow-Traffic** (MCMF scheduler) — единственный paper явно её targeting,
  +15.91% throughput.
- **CMPP A-CMTS** sparse abstraction (5-30% vertices) — снижает memory.
- **Guided-PIBT focal_search > 1.7** — bounded suboptimal помогает на больших maps.
- **Subgraph Partitioning** (Ausdroid): Voronoi регионы + Max-Min sampling
  centroids (k≈100 для game-like). Низкоуровневый WCA* идёт от border-to-border.

### Bos (если bos = brc202d-like, 530×481, 6500 agents)
- **disable_agents 2500/4000** (как WPPL brc202d.json).
- **tabu_locs.txt** для деадэндов.
- **CIATAG scheduler** (Verstand best на game).
- **Window 15 + horizon 3**.
- EPIBT не optimised для длинных коридоров — нужна global guidance / highway.

### Random-A (rand-A = random_32-32-20-like)
- **Auto GGO** (offline CMA-ES weights) — WPPL для random_800 использует
  `random_800_uncompressed_weights_with_wait_5000_steps.w`. Без неё throughput ×3 ниже.
- **disable_corner_target_agents=true** (random_800).
- **LaCAM2 single-step** на 800 agents (а не LNS).
- **PIU transferable network** — обучить network на random_32-32-20, transfer на
  rand-A.

---

## Roadmap технологий (от простого к сложному)

### Уровень 0: проверка sanity (1-2 часа)
1. **Diff Team_No_Man's_Sky/<latest_commit>/ vs наш master** — найти дивергенцию.
2. **Проверить что GG подключена** в submission #20 на warehouse / sortation /
   iron / bos / rand-A. Без GG — это самая большая просадка.
3. **Проверить window+horizon**: warehouse=10/3, sortation=10/3, brc202d=15/3,
   random_100=20/1.
4. **Проверить operation_length 4** в EPIBTX_MICRO. Default 3 — недо-длина.

### Уровень 1: cheap wins (1-2 дня)
5. **Скачать WPPL weights** (`*_weight_008.w`) и использовать как baseline GG.
6. **Включить disable_corner_target_agents** на random_800-like.
7. **Включить max_agents_in_use=2500** на bos (если brc202d-like).
8. **Tie-breaking forward > rotation > wait** (paper EPIBT) — проверить.
9. **order_strategy=short_dist** на warehouse / sortation.

### Уровень 2: scheduler upgrade (3-5 дней)
10. **TSDTATD/CATS scheduler** в `solution/src/scheduler` (LoRR-2024 Verstand).
    Это бесплатный +5-15% на warehouse / sortation если current Hungarian timeouts.
11. **MCMF flow scheduler** для iron (Flow-Traffic 2025 paper).

### Уровень 3: GG сильнее (1-2 недели)
12. **Auto GGO** (offline CMA-ES) для random_800-like. Code:
    https://github.com/lunjohnzhang/ggo_public.
13. **PIU transferable network** для warehouse_large (transfer от warehouse-33-36).
14. **Online GGO** (CNN updates каждые m=20 ticks).

### Уровень 4: алгоритмические эксперименты (1+ месяц)
15. **MGGO** (mixed weights+directions) для warehouse — replace soft GG → strict
    one-way edges на bridges.
16. **CMPP A-CMTS** sparse routes как guide для EPIBT на iron.
17. **GRAND-like RL scheduler** (если на warehouse scheduler timeouts блокируют).
18. **SILLM-style imitation learning** (нужна GPU инфраструктура).

---

## Summary metric: где именно теряем 2.163 балла

Гипотезы (ordered by likelihood):

1. **GG отключена / суррогатна** на warehouse / sortation / iron → ×3 throughput
   loss. Paper EPIBT показывает что warehouse без GG = 0.911, с GG = 0.966
   (т.е. потеря 0.055 на одну карту, на 4 проблемных = ~0.22 баллa). Это часть.
2. **Operation length default 3 вместо 4** → -0.1 to -0.5 балла на random / iron
   (где multi-step моделирование критично).
3. **Scheduler timeout** на iron / warehouse при 10 000 agents → 0.5+ балла
   (если scheduler не успевает, agents простаивают).
4. **Window/horizon mismatch**: если у нас w=1 / h=1 вместо 10/3 — на
   warehouse_8000 это серьёзная регрессия.
5. **Disabling agents отсутствует** на bos/brc202d-like → тяжёлый corridor
   congestion.

Сумма: 2.0+ балла потенциально объяснимы списком 1-5. Это укладывается в наблюдаемый
gap 7.344 vs 9.507 (или 9.842).

---

## Источники (полные ссылки)

### Папки и репозитории
- LoRR Code Archive: https://github.com/MAPF-Competition/Code-Archive
- LoRR Benchmark Archive: https://github.com/MAPF-Competition/Benchmark-Archive
- WPPL (DiligentPanda CMU, LoRR-2023 winner):
  https://github.com/DiligentPanda/MAPF-LRR2023
  - configs: https://github.com/DiligentPanda/MAPF-LRR2023/tree/master/configs
- Guided-PIBT (LoRR-2024 baseline planner):
  https://github.com/nobodyczcz/guided-pibt
- LaCAM3: https://github.com/Kei18/lacam3
- GGO (offline CMA-ES): https://github.com/lunjohnzhang/ggo_public
- Verstand (LoRR-2024 2nd scheduler): https://github.com/ssfc/LoRR2024-verstand

### Papers
- WPPL paper: https://arxiv.org/abs/2404.16162 (HTML https://arxiv.org/html/2404.16162v1)
- EPIBT paper: https://arxiv.org/abs/2511.09193 (HTML https://arxiv.org/html/2511.09193v2)
- GGO paper (IJCAI-24): https://arxiv.org/html/2402.01446v1
- Online GGO (AAAI-25): https://arxiv.org/html/2411.16506
- MGGO (Mixed GG, 2026): https://arxiv.org/html/2602.23468
- Traffic Flow Optimisation (AAAI-24, Guided-PIBT paper): Chen et al.
- LaCAM3 paper (AAMAS-24): https://www.ifaamas.org/Proceedings/aamas2024/pdfs/p1501.pdf
- Real-Time LaCAM: https://arxiv.org/html/2504.06091
- LTM (Lightweight Traffic Map): https://arxiv.org/html/2603.07891
- SILLM: https://arxiv.org/abs/2410.21415
- MAPF-GPT: https://arxiv.org/html/2409.00134v4
- GRAND (MIT Dec-2025): https://arxiv.org/abs/2512.03194
- CMPP / A-CMTS (2025): https://arxiv.org/html/2508.05253v1
- MCMF Flow scheduler (2025): https://arxiv.org/html/2508.05890v1

### LoRR Expo
- LoRR Expo 2024: https://expo24.leagueofrobotrunners.org/
  - ELTE/Pikachu Highway: https://expo24.leagueofrobotrunners.org/resources/M%C3%A1rton_Ambrus-Dobai.pdf
- LoRR Expo 2025: https://expo25.leagueofrobotrunners.org/
  - No-Man-Sky (EPIBT): https://expo25.leagueofrobotrunners.org/resources/No-Man-Sky.pdf
  - Verstand: https://expo25.leagueofrobotrunners.org/resources/Verstand.pdf
  - Ausdroid-unimelb: https://expo25.leagueofrobotrunners.org/resources/Ausdroid-unimelb.pdf
- ICAPS-24 LoRR design paper: https://idm-lab.org/bib/abstracts/papers/icaps24e.pdf
- CMU master thesis (SILLM/scaling LMAPF):
  https://publications.ri.cmu.edu/resolve/2025/08/Master_Thesis.pdf

### Дополнительно
- Highways in Warehouse MAPF (Rybář):
  https://www.scitepress.org/Papers/2022/108452/108452.pdf
- Lifelong MAPF in Large-Scale Warehouses (Li et al., AAMAS-21):
  https://cdn.aaai.org/ojs/17344/17344-13-20838-1-2-20210518.pdf
- Coordination of Large Robot Teams (Jiaoyang Li):
  https://jiaoyangli.me/research/warehouse/
