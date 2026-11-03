# Эвристики / DHM — результаты замеров

Канонические результаты экспериментов с congestion-эвристикой (DHM, movement_heatmap, anticipatory
TrafficFlow, static-HM). Iron BlockPDB/ClusterPDB-свип (block/cluster-size, повороты) вынесен в
[`iron_hm.md`](iron_hm.md). Обзор подсистемы — [`README.md`](README.md). Детальная итерационная история —
`loop_ideas/{heatmap,dynamic_hm,anticipatory_congestion,static_congestion_hm}/` в корне репо. Реестр
флагман-baseline — [`../../../BENCHMARK_BASELINES.md`](../../../BENCHMARK_BASELINES.md).

## 0e. ★ Precomputed half-nodes — orz возвращён на полный direction-aware HM, 37.3 ГБ < 64, +3.6% (2026-07-21, planning-57)

**Мотивация:** #83 перевёл orz с Precomputed (74.7 ГБ, не влезает в 64 ГБ eval) на
GoalRows-directed — orz просел −10.2% eval / −4..7% dev. Разбор по коду: строки GoalRows
на orz И ТАК полностью direction-aware (per-node build_row), цена — **покрытие**:
scheduler-поток жёстко выведен в Manhattan (guard `hm_scheduler_thread()`), неактивные
цели и ramp-up тоже Manhattan.

**Механика (`precomputed_half_nodes`, env `LORR_HM_PRECOMPUTED_HALF`, default TRUE, гейт GAME):**
полный Precomputed, но matrix_flat_ хранит только узлы клеток с чётным (r+c) — 74.7 → 37.4 ГБ.
Нечётный узел (u,d) восстанавливается ТОЧНО: min по 4 целевым ориентациям (кратчайшая из двух
дуг поворотов 4-цикла клетки, веса ROTATE/COUNTER_ROTATE как в build_row + вес FORWARD +
хранимая дистанция чётного FW-соседа). Статика шага предвычислена (~9 МБ) → lookup нечётного =
4 сложения+min. Матрица иммутабельна → scheduler читает без guard'а = точные дистанции.
Debug: `verify_precomputed_half_row` (ASSERT) + env-форс `LORR_HM_PRECOMPUTED_HALF_FORCE=1`.

**Команды (2026-07-21):** смок `--scenario rand-A --steps 1000 --planners EPIBTX
--env-sweep LORR_HM_PRECOMPUTED_HALF_FORCE=0,1 --parallel 2 --threads 1` (1514/1485, exit 0,
ASSERT 0 срабатываний); A/B `--scenario orz --steps 10000 --planners EPIBTX
--env-sweep LORR_HM_PRECOMPUTED_HALF=0,1 --parallel 1 --threads 30`.

| orz 10k, EPIBTX(3) CONFIG | finished | RSS пик | wall |
|---|--:|--:|--:|
| half=0 (GoalRows-directed, #83) | 7929 | 5.7 ГБ | 398s |
| **half=1 (Precomputed half-nodes)** | **8217 (+3.6%)** | 37.3 ГБ | 467s |

**Вердикт: работает, новый default для orz.** RAM ровно по расчёту (37.3 ГБ, запас ~26 до 64);
+3.6% согласуется с возвратом GoalRows-цены (−4..7% dev), хотя orz 1-run шумит до ~7-12% —
вне-шумовое подтверждение ждём с eval. wall +69s = Precomputed-build на препроцессе (как до #83).
Логи: `bench_results/2026-07-21_precomputed_half/`. Для iron per-node НЕ применим: 177 ГБ → half
88.5 > 64, и ориентация в h ломает жадный EPIBT-ранкер (см. §0/iron_hm.md — rot-добавка −72%).

## 0d. ★ GoalRows half-решётка — iron RSS 77.8 → 39.3 ГБ пик, качество в шуме (2026-07-21, planning-56)

**Мотивация:** сабмит `87a08c00` (2026-07-20) упал OOM на 9-м eval-инстансе = iron
(eval-RAM ужат до 64 ГБ, замеренный пик iron 77.8 ГБ). **Механика:** per-cell строка
GoalRows хранит дистанции только клеток с чётным (r+c); сетка двудольна → у нечётной
клетки все FW-соседи чётные, и её дистанция восстанавливается в `get()` ТОЧНО
(Беллман-min по ≤4 рёбрам, цены из `goal_rows_edge_cost_` при GG-weights). Память
строк ×2; значения идентичны полным строкам. Дизайн/гейты — `iron_hm_goal_rows.md` §9.

**Команды (2026-07-21):**
`run_remote.sh --scenario rand-A --steps 1000 --planners EPIBTX --env-sweep LORR_HM_GOAL_ROWS_FORCE=1 --env-sweep LORR_HM_GOAL_ROWS_HALF=0,1 --parallel 2 --threads 1` (смок+ASSERT);
`run_remote.sh --scenario iron --steps 10000 --planners EPIBTX --parallel 1 --threads 30` (замер).

| стенд | half=0 | half=1 | вердикт |
|---|--:|--:|---|
| rand-A 1000 (FORCE, ASSERT-сборка) | 1462 | 1484 | Беллман-сверка каждой строки — 0 срабатываний; дельта = шум |
| iron 10k EPIBTX(3) STEP p1×t30 | (якорь 21837, p1×t16) | **21952** | +0.5% = шум; **RSS 39.3/35.4 ГБ** vs 77.8/67.8 → −38.5 ГБ пика, ≪ 64 ГБ eval |

**Вердикт: работает.** Память решена с запасом ~25 ГБ, качество не тронуто (значения HM
байт-в-байт, цена — ≤4 загрузки вместо 1 на нечётных клетках, в throughput не видна).
Default `goal_rows_half=1` (эффект только iron: orz-directed и малые карты не затронуты).
Логи: `bench_results/2026-07-21_goal_rows_half/`; baselines — секция «GoalRows half-решётка».

## 0c. ★ GoalRows HM (точный направленный per-goal cell-BFS) — ДЕФОЛТ iron: DISABLE +15.7%, user-GG +19.2%, one-way ×28 (2026-07-10, planning-40)

**Идея (решение задачи 40 после трёх тупиков §0/§0a/§0b):** не приближать и не ограничивать
покрытие — хранить на каждую РАЗЛИЧНУЮ активную цель агентов ПОЛНУЮ per-cell строку точных
НАПРАВЛЕННЫХ move-дистанций: backward-BFS от цели по FW-рёбрам Graph (GG one-way уважается по
построению — Graph дропает BLOCKED-рёбра), ориентация отброшена (планер на iron хочет чистые
ходы, повороты в HM вредят). Ключ к памяти: строка per-CELL (не per-node, ×4 меньше Lazy) +
целей ≤ агентов (10k) + evict закрытых целей → **41.8 ГБ строк, RSS ~59 ГБ** (лимит юзера
100 ГБ). Ключ к консистентности: строка покрывает ВСЮ карту → нет mixing точное/rough (стена
§0b). Ключ к бюджету: строка ключуется ЦЕЛЬЮ (статична) → build один раз, НЕ каждый boundary
(стена §0a): ~18 мс/строка, ramp 10k целей за ~40 boundary (~240 строк/270 мс, 16 потоков),
steady 2-11 строк / 20-26 мс/sync. Ключ к гонкам: scheduler → Manhattan (thread-guard
`hm_scheduler_thread`, директива юзера), мутации строк только при idle worker
(`AsyncStepPlanner::launch`) + retire-free на следующий sync (стена-SEGV §0a): 4/4 exit 0.
Код: `Kind::GoalRows`, env `LORR_HM_GOAL_ROWS` (+`_MAX`, `_BUILD_MS`, `_FORCE`), default-off.

**★ ФИНАЛЬНАЯ матрица (iron 10k, EPIBTX(3) STEP, p1×t16, real delay) — ПОСЛЕ dead-tick
фикса `27cd346c` (builds на worker; прежние числа 18413/15061 были занижены 900-1200
dead-тиками, см. iron_hm_goal_rows.md §7):**

| GG \ HM | ClusterPDB c10 | **GoalRows (fix)** | Δ |
|---|--:|--:|--:|
| DISABLE | 18312 | **21181** | **+15.7%** |
| user-GG (90 точечных one-way блоков) | — | **21837** (2 репа: 21817/21857, разброс 0.18%) | **+19.2%**; +3.1% сверх GoalRows-DISABLE |
| one-way hard lanes (ковровые) | 628 (zero_task **93.9%**) | **17857** (zero_task 4.05%) | **×28**; −2.5% vs baseline-DISABLE |

- One-way GG = регенерированный `scene_mp_2p_01_oneway_scc_gg.txt` (ручной файл юзера утерян —
  gg_viz gitignored): lane_gg2→lane_dirs→lane_gg_dump `--w-against 0 --w-rotate-against 1` +
  **SCC-repair** (`scripts/repair_iron_gg_scc.py`: под полным one-way главная компонента была НЕ
  сильно связна — 116k клеток-ловушек; hard-блоки с концом вне гигантской SCC смягчены в вес 8,
  95% one-way сохранено; проверка `scripts/check_iron_gg_connectivity.py`).
- **Болезнь задачи 40 воспроизведена в полный рост и вылечена:** walls-only HM на one-way GG =
  93.9% агентов с 0 задач (танцы у запрещённых проходов), GoalRows тем же GG ходит уверенно
  (stuck_500t=0, zero_task 5.35% — ниже baseline-DISABLE 6.01%).
- 15061 < 18312 — остаток = цена САМОГО полного hard-GG (детуры полос), не HM: HM перестал
  быть блокером направленного guidance на iron.
- DISABLE: +0.55% в шуме («не хуже» доказано); planner solve 50 vs 69 мс (плоский lookup
  быстрее cluster-пути); wait_share 4.5%→15.3% — открытый вопрос (Manhattan-scheduler?).
- rand-A smoke (FORCE, 1000 тиков): 1529 vs 1466 Precomputed (+4.3%), без крашей/gridlock.

Полный research-лог: [`iron_hm_goal_rows.md`](iron_hm_goal_rows.md); baselines —
[`baselines.md`](baselines.md) §iron-GoalRows; сырьё `bench_results/2026-07-10_iron_goal_rows/`.

## 0a. AgentBall HM (backward-Dijkstra ШАР окрестности агента) — работает на dense (−4.6%), ДИЗАЙН-ТУПИК на iron (SEGV+budget+gridlock), env default-off (2026-07-08)

> **★ РЕТРО-КОРРЕКЦИЯ 2026-07-10 (из §0c/GoalRows):** «неуловимый resilient SEGV» ниже —
> с высокой вероятностью НЕ гонка, а **dead-tick overflow**: пересчёт шаров 8-11 с ≫
> move_time_limit на main-пути → Simulator::move штампует dead-тики → на последнем тике
> переполнение `chunked_planner_movements` (assert вырезан в Release) → SIGSEGV в
> `std::list::_M_hook`. Тот же механизм пойман и починен в GoalRows (environment.calls
> 8790 vs 9994; фикс = builds на worker, `27cd346c`). Диагностический маркер класса:
> `environment.calls` заметно < steps. См. iron_hm_goal_rows.md §7.

**Идея (эволюция §0b):** тот же per-agent local-exact HM, но лечим корень провала
TargetAStar — узкий A*-коридор не покрывал op-end планировщика → смесь точное/Manhattan →
неконсистентный градиент → −96%. Отличия `Kind::AgentBall` (env `LORR_HM_AGENT_BALL=1`):
1. **backward-DIJKSTRA шар** вместо A*-коридора: `build_row_ball` с `h = max(0, Manhattan−R)`
   → внутри R-шара агента h=0 (полный фронт, покрывает ВСЕ op-end глубины depth), вне —
   A*-коридор к шару. Радиус `LORR_HM_AGENT_BALL_RADIUS` (default 16 ≫ depth=3).
2. **Пересчёт в препроцессинге планировщика** (`AsyncStepPlanner::launch`, main-поток,
   async-worker idle) вместо bridge — детерминизм, нет гонки с planner-worker.
3. **Перестройка** строки цели, когда horizon-окрестность агента вышла за шар (движущийся агент).
4. **Гарантия покрытия**: считаем непокрытых агентов (backward-недостижимых на one-way) → лог +
   Manhattan-degrade в `get()` (без падения). На rand-A непокрытых 0 → консистентность есть.
5. **Хранилище — flat open-addressing hash** (`BallRow`, node=0 sentinel), не `unordered_map`:
   scheduler бьёт `get()` миллионы раз почти всегда мимо шара → нужен ДЕШЁВЫЙ промах.
6. **N-поколенный отложенный reclaim** вытесненных строк (never-free не масштабируется — iron OOM).

**rand-A (10k тиков, флагман CONFIG, p64/t1), baseline = Precomputed (точный):**

| вариант | finished | vs baseline | scheduler.solve_ms | lns.sweeps |
|---|--:|--:|--:|--:|
| baseline Precomputed (`=0`) | **16096** | — | 9.9 | 39 |
| AgentBall `unordered_map` | 12001 | −25% | 114 | 14 |
| AgentBall **flat hash** (`=1`) | 14965 | **−7%** | 47 | 25 |

**Вывод rand-A:** консистентность восстановлена (ASSERT-покрытие 0 промахов, корень −96%
устранён), flat hash срезал перф-регресс с −25% до −7%. Остаток −7% — `get()` (flat hash) всё же
дороже плоского Precomputed-массива в hot-path scheduler'а. **rand-A — тестбед, где baseline=
Precomputed непобедим по скорости**; настоящий тест — iron (baseline=ClusterPDB, тоже не плоский,
wall/one-way-blind).

### ★ Iron (2026-07-08): ДИЗАЙН-ТУПИК — три стены разом. Гоняли EPIBTX(3) STEP, guidance ENABLE, manual one-way GG (`scene_mp_2p_01_sides_manual_gg.txt`), 10k, p1×t16. Baseline ClusterPDB=17821 (exit 0).

Перебрали 4 варианта хранилища/конкурентности — **все крашат iron одинаково** (SEGV exit 139,
backtrace `Simulator::move` → `std::list::_M_hook`, heap corruption):

| вариант AgentBall | iron |
|---|---|
| rebuild + N-gen reclaim | SEGV |
| + проброс scheduler-guard в `launch_threads` (вложенные rebuild_dp-потоки) | SEGV |
| **persistent never-free поле** (BallRow: build-once→append-only, atomic u64 write-once слоты, БЕЗ rehash/reclaim) | SEGV |
| + atomic write-once слоты | SEGV |

Три независимые стены:
1. **Краш = гонка, локализовать нечем.** ASAN — **чист** (значит НЕ heap-OOB → data race). TSan —
   **не стартует на iron** (SIGSEGV на init: большие mmap карты конфликтуют с shadow-памятью).
   Гонка iron-масштабная (на dense/rand её нет) → на мелкой карте под TSan не воспроизвести.
   Ровно §0b: «latent-порча краш'ем `std::list` в `Simulator::move`; never-free убрал UAF на
   большинстве, но краш на крупных остался». Persistent never-free (atomic) это переподтвердил.
2. **Budget-стена.** `extend` = **8–11s ≫ 3s step-budget** (≈9600–10000 A*-шаров/boundary; агенты
   каждый тик уходят в новые клетки → «переиспользование» не спасает). Мой extend — упрощённый
   (перезапуск `build_row_ball`, НЕ инкрементальная дельта); истинный инкрементал сбил бы время,
   но НЕ трогает краш.
3. **Gridlock.** EXEC_DIAG t=8000: **97.8% агентов stuck≥2000 тиков, ~3 хода/агента, forward=0.3%**
   (и у чистого AgentBall, и у +PDB). Mixing точное(в шаре)/rough(вне) ломает жадный EPIBTX — тот
   же провал #1 §0b, но на iron ВЕЗДЕ (цель за тысячи клеток → шар покрывает каплю).

**Dense (2026-07-08, EPIBTX(3), guidance DISABLE, p64/t1):** persistent AgentBall −4.6% (82155 vs
86131), **0 крашей, 50 карт** — на мелких картах backend КОРРЕКТЕН (цели близко → шар покрывает
почти весь путь → rough почти не дёргается). Iron-провал = масштаб (10000 агентов + далёкие цели),
не баг хранилища.

**Вердикт: ДИЗАЙН-ТУПИК на iron, повтор §0b/§0.** Апсайд был ≤ вернуть DISABLE (18262 ≈ уже есть),
даунсайд — resilient SEGV + budget death. Флаг `LORR_HM_AGENT_BALL[_PDB]` default-off, iron-гейт
warning в `init_hm`. Открытая задача (может, когда-нибудь) — `readme/todo.md`. Не окупается для +2.2%.

## 0b. TargetAStar HM (точная dist только у агента + Manhattan-fallback) — ДИЗАЙН-ТУПИК, env default-off (2026-07-06)

**Идея (продолжение поиска one-way-aware HM для iron):** не хранить полную матрицу, а
для каждой активной цели гнать **bounded backward-A* из цели К агенту** по НАПРАВЛЕННОМУ
графу (уважает GG one-way, как `build_row`), хранить ТОЛЬКО пройденные узлы в
`unordered_map`. `get()`: узел покрыт → точная dist; промах (кандидат шедулера / клетка вне
окрестности) → `Manhattan × max_weight`. Реализовано полностью: `Kind::TargetAStar`,
`build_row_astar`, `sync_targets_astar`, bridge собирает пары agent_pos→target, env
`LORR_HM_TARGET_ASTAR`.

**Два независимых фатальных провала (room 10k A/B, EPIBTX d3):**
1. **Throughput коллапс −96%** (room-1: 1 агент, finished **0** за 10000 тиков). Причина —
   **неконсистентная эвристика**: смешивание точных дистанций (в покрытой A*-зоне,
   wall-aware) и Manhattan (вне, wall-blind) ломает жадный PIBT/EPIBTX. Скоринг операций
   глубины-3 идёт через `get(op_end, target)`; большинство op-end-кандидатов ВНЕ покрытой
   зоны → Manhattan доминирует → на стенах room агент видит ложный градиент (covered dist=50
   → uncovered-сосед Manhattan=30 → шаг → реальная 60) → локальный минимум, никогда не
   доходит. Bounded-точность + Manhattan **непригодны для жадного планировщика на карте со
   стенами** — эвристика обязана быть глобально консистентной.
2. **Остаточный memory-краш** на крупных сценариях (room-500/600/800, exit 139) даже после
   never-free-хранилища (см. ниже).

**Путь отладки конкурентности (тоже поучителен):** EPIBTX solve читает HM через `get()`
АСИНХРОННО (persistent round внутри `Executor::next_command`) КОНКУРЕНТНО с `sync_targets_astar`,
плюс sync зовётся из нескольких потоков. `unordered_map::emplace` рехешит (free+realloc узлов)
→ solve читает освобождённое → **heap-use-after-free** (ASAN ловит; Lazy не падает — пишет в
pre-sized `vector<uint16>` без realloc). Прошли через: RCU atomic-publish + 2-поколенная
отсрочка (мало — sync тикает по вызову, не по solve-раунду) → reader-counted epoch reclamation
(гонка осталась, latent-порча всплывала краш'ем `std::list` в `Simulator::move`; ASAN ГОНКИ не
ловит, нужен TSan) → **never-free** (строки в рантайме не освобождаются, только деструктор →
UAF невозможен by construction). Never-free убрал UAF на большинстве, но краш на крупных
остался + throughput всё равно мёртв (провал #1).

**Вердикт: дизайн-тупик, env default-off** (`LORR_HM_TARGET_ASTAR`, флагман байт-в-байт —
код в `Kind::TargetAStar`-путях, не активен без env). Тот же корень, что directed-BlockPDB
(§0): **приближённую HM iron нельзя дёшево сделать одновременно направленной, точной-у-агента
и глобально консистентной**. Bounded-точность создаёт разрыв с fallback'ом, который убивает
жадную навигацию. Единственный консистентный вариант — ПОЛНАЯ точная матрица (память iron,
37 TB — недоступно). Открытые направления вычёркиваем: local-exact HM для greedy PIBT.

## 0. Directed BlockPDB на iron (one-way-aware эвристика) — РЕГРЕССИЯ −63%, откачено в env default-off (2026-07-06)

**Проблема (запрос юзера, iron + ручной directional GG):** на iron HM = `Kind::BlockPDB` —
walls-only BFS между блоками, **слепой к направленным GG-блокам**. Движение (`Graph`) one-way
уважает (`graph.cpp` дропает ребро при `BLOCKED_WEIGHT`), эвристика — нет → агент прёт в danger-`<`
проход, заблокированный в его направлении, FW invalid → танцует у устья, не обходит (обходного
градиента в wall-blind эвристике нет). Диагноз подтверждён по коду.

**Фикс (реализован, `heuristic_matrix.{hpp,cpp}`):** directed BlockPDB — BFS обходит только
незаблокированные FW-рёбра (зеркалит `graph.cpp`), block_dist становится асимметричным (полная
N² матрица `block_dist[A·N+B]` = dist ИЗ A В B вместо симметричного треугольника). Env
`LORR_HM_BLOCKPDB_DIRECTED=1`.

**Затык (по данным, iron 10k, EPIBTX d3, manual-GG, p2×t16):**

| block-режим directed | finished | vs symmetric |
|---|--:|--:|
| symmetric cluster-10 (флагман-стиль) | **17826** | — |
| directed геометрия 16×16 (~13.5K блоков) | 3300 | **−81%** |
| directed cluster-128 (~19K кластеров, walls-respecting) | 6573 | **−63%** |

**Причина — конфликт памяти и точности, неустраним дёшево:** асимметричная N² при ТОЧНЫХ
кластерах (size=10, ~234K на iron) = **104 GB и ~час билда** — не влезает. Directed вынужден брать
крупные кластеры/блоки, а iron **экстремально чувствителен к их размеру** (дефолт size=10 не
случаен: кластеры уважают стены и тесны по ПУТИ). Грубые блоки/кластеры роняют эвристику сильнее
(−63…−81%), чем выигрывает направленность (она касается лишь ~33 one-way клеток из 2.2M — тонет в
потере точности). Геометрия дополнительно режет через стены (−81% vs cluster −63%).

**Вердикт: отрицательный, откачено в env default-off** (`LORR_HM_BLOCKPDB_DIRECTED` default 0 →
symmetric build байт-в-байт; авто-детект убран — иначе ЛЮБОЙ one-way GG на iron давал бы −63%).
Код оставлен как каркас. **Практический вывод для юзера:** на iron hard one-way ('x'/danger)
контрпродуктивен — приближённый HM его не видит, агенты залипают у прохода. На открытой harvest-карте
направленные полосы не окупаются (весь manual-GG на iron был −2.2% ещё до этого, см.
[`../guidance/results.md`](../guidance/results.md)); если нужен directional bias — только SOFT-веса
(against=8, не блок), которые оставляют движению escape-клапан. Будущие идеи (не тестированы):
partition-directed HM (направленность на графе партиций, дёшево по памяти), soft-one-way вместо hard.

## Методология

- Бенч через `./scripts/run_remote.sh` (rsync→build→run→pull). Флагман CONFIG: planner EPIBTX·STEP,
  scheduler TOPK_HUNGARIAN_GREEDY·BACKGROUND, executor PRIORITY_TPG, guidance GG ENABLE. 10000 ticks,
  реальный pDelay.
- **Threading по размеру карты:** maze-A/B+room-A/B+rand-A/B/C/D (maze/room/rand, ≤1500 агентов) — `--parallel 16 --threads 1`;
  fulfill (warehouse 5000-10000) — `--parallel 1 --threads 16` (или `--parallel 2` по запросу).
- Метрика — `finished` (= `numTaskFinished`). Шум: maze-A/B+room-A/B+rand-A/B/C/D rand-C ~0.5% within / ~2.5% between-run;
  warehouse 1-run ~1-3%.
- Главная ось эксперимента — `dijkstra_lambda` (reactive DHM) и `dijkstra_anticipatory_lambda`
  (anticipatory). λ=0 на обоих → чистый HM (без congestion).

---

## 1. Reactive DHM ablation (главный результат — DHM это драйвер warehouse)

Чистый A/B `dijkstra_lambda` 0 (off) vs 6 (on), флагман. Источник: `loop_ideas/heatmap/dhm_ablation.md`.

| карта | DHM off | DHM on | Δ |
|---|---|---|---|
| fulfill-B (warehouse 5000) | 24082 | 29652 | **+23.1%** |
| fulfill-A (warehouse 10000) | 17169 | 19597 | **+14.1%** |
| simple | — | — | +5.7% |
| maze-A/B+room-A/B+rand-A/B/C/D Σ8 | — | — | +1.8% (rand-A +5.1%, room-B +7.1%) |
| tunnel-16 (узкий коридор) | 460 | 84 | **−81.7%** ⚠ REPLACE инфлирует единственный коридор |

**Вывод:** reactive DHM — главный драйвер на warehouse (+14…23%), скромный плюс на maze-A/B+room-A/B+rand-A/B/C/D, опасен на
узких single-corridor (REPLACE без обхода загоняет в detour-stuck). Shipped: λ6 на всех картах кроме
iron (hard-off, OOM).

## 2. movement_heatmap tuning — ФОРМА важнее магнитуды

Источник: `loop_ideas/heatmap/`, `loop_ideas/dynamic_hm/iter10_post_compress_breakthrough.md`.

- **Магнитудные рычаги** (cap × scale, scale=12) на maze-A/B+room-A/B+rand-A/B/C/D — **0%** (всё в шуме). Поднятие силы поля
  не помогает.
- **Spatial-spread** (форма: point-spike → холм с градиентом, chebyshev r2) на maze-A/B+room-A/B+rand-A/B/C/D — **+4.2%**
  (3-rep median). DHM прорезает ШИРОКИЙ объезд, когда у поля есть градиент. На fulfill spread нейтрален.
- **POST-COMPRESS аддитивный штраф** (stuck, iter10): maze-A/B+room-A/B+rand-A/B/C/D **+9.6%** total — драйвер TIGHT-budget
  random (rand-A 250ms +8.5%, rand-C 900ms +25.9%); LOOSE-budget (rand-B/D) слегка минусуют. Вывод:
  heatmap-сигнал ценен когда планер compute-starved (pre-compress log1p раздавливал штраф → потолок +1.4%).

## 3. Anticipatory congestion (TrafficFlow «будущее»)

Идея: штрафовать клетки предсказанного будущего пути (guide-русла TrafficFlow), а не накопленного
прошлого. Источник: `loop_ideas/anticipatory_congestion/`. Реализация — penalty из `traffic_at(cell)`,
суммируется/заменяет reactive в DHM (развязка по lambda).

- **Фаза 1 (anticipatory ПОВЕРХ reactive)** — maze-A/B+room-A/B+rand-A/B/C/D нейтрально (в пределах шума). Сумма коррелированных
  сигналов = двойной счёт.
- **Фаза 2 (изоляция, развязка reactive/anticipatory)** — maze-A/B+room-A/B+rand-A/B/C/D 2D `dijkstra×anticipatory`. ant-only(0,4)
  **+0.56%** над чистым HM ≈ reactive-only(6,0) +0.53% (изолированно работают одинаково). НО стэк
  both(6,ant) деградирует МОНОТОННО (−0.39 → −0.50 → −1.18% с ростом anticipatory) — двойной счёт: на
  стабильной загрузке будущее≈прошлому, штрафуют одни зоны.
- **Фаза 3 (anticipatory-only, прошлое выключено)** — maze-A/B+room-A/B+rand-A/B/C/D 3D `dijkstra×anticipatory×radius`:

| режим (dj, ant, r) | maze-A/B+room-A/B+rand-A/B/C/D Σ8 | Δ vs flagship | Δ vs HM |
|---|---|---|---|
| pure HM (0,0,0) | 62592 | +0.11% | — |
| flagship reactive (6,0,0) | 62525 | baseline | −0.11% |
| **ant-only (0,6,0)** | **63043** | **+0.83%** | **+0.72%** |
| ant-only + radius2 (0,6,2) | 62469 | −0.09% | — |
| both (6,6,0) | 62802 | +0.44% | — |

**Выводы:** (1) ant-only(0,6,0) бьёт и reactive, и HM (+0.83%), per-map согласованно (все random
+0.3…+1.0%, room-B +3.7%, maze-A +7.8%; теряет maze-B −2.0%). (2) **radius ВРЕДИТ** anticipatory (r2
хуже) — ПРОТИВОПОЛОЖНО heatmap (где spread +4.2%): guide-русло уже линейно-распределено, доп. spread
размывает. radius=0 оптимален. (3) both хуже ant-only — добавление прошлого мешает (двойной счёт).

## 4. 3-way: без DHM / reactive DHM / anticipatory-only — maze-A/B+room-A/B+rand-A/B/C/D + fulfill (MAP-SPLIT)

Главный итог: congestion-сигнал нужен РАЗНЫЙ по типу карты. `loop_ideas/anticipatory_congestion/iter4_3way_dense_fulfill.md`.

| режим (dj, ant) | maze-A/B+room-A/B+rand-A/B/C/D Σ8 | fulfill-B (5000) | fulfill-A (10000) |
|---|---|---|---|
| без DHM (0,0) | 62592 | 28011 | 18253 |
| **обычный DHM (6,0)** | 62525 | **34539** | **21033** |
| **ant-only (0,6)** | **63043** | 29876 | 17792 |
| both (6,6) | 62802 | 31816 | 19144 |
| reactive-DHM прирост vs без | −0.1% | **+23.3%** | **+15.2%** |
| ant-only vs reactive-DHM | **+0.83%** | **−13.5%** | **−15.4%** |

**Вывод:**
- **warehouse: reactive DHM ДОМИНИРУЕТ** (+23%/+15%, вне шума). anticipatory сильно хуже (−13…−15%),
  both хуже чистого reactive. Reactive heatmap точно ловит реальные bottleneck-заторы (узкие проходы
  между стеллажами); guide-русла TrafficFlow идеализированы (кратчайшие пути без конфликтов).
- **maze-A/B+room-A/B+rand-A/B/C/D/random: ant-only лучший** (+0.83%, per-map согласованно). На open-картах reactive heatmap
  шумный, guide-русла чище.
- Текущий flagship (reactive λ6 на всех) ОПТИМАЛЕН для warehouse, чуть subopt на maze-A/B+room-A/B+rand-A/B/C/D. ant-only имеет
  смысл только под `*_RANDOM_ONLY`-гейтом (random/maze-A/B+room-A/B+rand-A/B/C/D), reactive на warehouse.

## 5. Static congestion-HM (heatmap → GG → один build HM, без DHM) — РЕГРЕССИЯ

Идея: накопить heatmap, вшить congestion в GG-веса, построить HM один раз → убрать рантайм-DHM.
Реализация two-pass (профиль в /tmp; bake в preprocess). Источник: `loop_ideas/static_congestion_hm/iter1_results.md`.

| режим (rand-C) | finished | Δ vs adaptive DHM |
|---|---|---|
| adaptive DHM (flagship) | 24611 | baseline |
| static congestion-HM, cap=8 | 24394 | −0.88% |
| static congestion-HM, cap=0 (градиент) | 24328 | −1.15% |

**Вывод:** механика работает (bake чистый, congestion в HM, без DHM/concurrency/uint16-overflow), но
**регрессирует** — статический HM теряет темпоральную адаптивность (заторы движутся, DHM пересчитывается
— в этом выигрыш; статика проверена косвенно: магнитуда статичного поля = 0% на maze-A/B+room-A/B+rand-A/B/C/D). Градиент не спас.
Подтверждает: ценность congestion-эвристики — в АДАПТИВНОМ поле, не в статическом backbone. Фича default-off.

## 6. DHM λ-curve на fulfill — λ насыщена, магнитуда не рычаг (iter1A, 2026-06-26)

EPIBTX(3) STEP, TOPK_HUNGARIAN_GREEDY, GG=ENABLE, 10k, реальный pDelay, p4×t16. Источник out_*.json.
`--env-sweep LORR_EPIBTX_DIJKSTRA_LAMBDA=0,3,6,9,12`. (scheduler mode=BACKGROUND, недетерминирован →
мелкие дельты шумят, но λ-эффект сильно выше шума.)

| λ | fulfill-A (10000) | fulfill-B (5000) |
|---|---|---|
| 0 (DHM off) | 16942 | 25653 |
| 3 | 19870 | **30248** |
| 6 (default) | **20038** | 30017 |
| 9 | 19955 | 29994 |
| 12 | 19671 | 29515 |

DHM = **+18.3%** (A) / **+17.0%** (B) над off (подтверждает раздел 1 ablation). λ-оптимум — широкое
плато [3,6] (±0.8%); λ12 пере-штрафует (−1.8% A / −2.4% B) и заметно медленнее (congestion-detours).
**Магнитуда штрафа насыщена — λ НЕ рычаг.** → улучшение искать в содержании heatmap (signal_mode),
форме затухания, нормализации (threshold/cap) и reward (obj_path_progress / tflow). iter1B свипает
это. Детали: `loop_ideas/dhm_fulfill/`.

## 7. WAIT signal — DHM-рычаг на warehouse; магнитуда/decay/reward — нет (planning-10, 2026-06-26)

Кампания на fulfill (EPIBTX d3, GG ENABLE) систематически прощупала DHM. Вклад DHM огромен (+17-18%,
разделы 1/6), но его ТЮНИНГ-knobs в основном насыщены — единственный рычаг = ЧТО heatmap измеряет:
- **λ (dijkstra_lambda): насыщена** — плато [3,6] ±0.8%, λ12 пере-штраф (iter1A).
- **decay (stuck_decay): насыщена** — 0.99 (дефолт) оптимум на обеих; быстрее ВРЕДИТ разрежённому
  WAIT-сигналу (iter1B-decay).
- **reward (obj_path_progress): НЕГАТИВ** — монотонно −4..−16%; награда за прямоту к цели бьётся с
  congestion-detour назначением DHM (iter2). tflow_reward — вероятно тот же антагонизм.
- **signal_mode (ЧТО штрафовать): РЫЧАГ.** WAIT(0) > PRESENCE(1) > MOVEMENT(2), чистый порядок на обеих.
  WAIT = штрафовать реальные заторы (агент застрял), не присутствие (все агенты) и не поток (движущиеся).

| signal_mode | fulfill-A | fulfill-B | maze-A/B+room-A/B+rand-A/B/C/D/random Σ |
|---|---|---|---|
| 2 MOVEMENT | 18916 (−6.0%) | 29747 (−1.3%) | — |
| 1 PRESENCE (старый дефолт) | 20122 | 30129 | 57852 |
| **0 WAIT (НОВЫЙ дефолт)** | **~20570 (+2.4%)** | **~30520 (+1.5%)** | 57750 (−0.2%, нейтр.) |

**Флагман-валидация (iter7+8, 2 репа):** EPIBTX_LNS(4) — fulfill-B +1.3% (стабильно), fulfill-A +0.8%
(в пределах шума; rep1 −1.2% был шум, rep2 +2.7%), net положительный, БЕЗ регресса. WAIT помогает И
research-vehicle EPIBTX(3), И сабмит-планеру LNS.

**SHIP:** компилируемый дефолт `stuck_signal_mode` 1→0 (config.hpp). Warehouse: EPIBTX(3) +1.5-2.4% /
LNS +0.8-1.3%, random нейтрально, инертно везде ещё (DHM off). Откат `LORR_EPIBTX_STUCK_SIGNAL_MODE=1`.
Детали: `loop_ideas/dhm_fulfill/`.

## Сводка по направлениям
- **reactive DHM** — драйвер warehouse (+14…23%), shipped λ6. Узкие single-corridor опасны (REPLACE).
- **anticipatory-only** — лучший на maze-A/B+room-A/B+rand-A/B/C/D/random (+0.83%), но проваливается на warehouse (−13…−15%). Map-split.
- **static-HM** — не работает (теряет адаптивность).
- **heatmap форма** (spread +4.2%, post-compress +9.6%) — рабочие рычаги, важнее магнитуды.
- **signal_mode = WAIT** (что копить в heatmap) — warehouse +1.5-2.4%, ШИПНУТ дефолтом (planning-10);
  магнитуда (λ, decay) насыщена, reward (goal-directness) антагонистичен DHM.
