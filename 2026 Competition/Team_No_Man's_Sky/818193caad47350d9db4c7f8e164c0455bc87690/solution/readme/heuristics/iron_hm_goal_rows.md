# Iron HM v2: GoalRows — точный направленный per-goal HM (planning-40)

Research-лог задачи [todo/40](../todo/40_iron_directional_hm.md): HM на iron должен
уважать направленные GG-блоки (one-way), влезать в ≤100 ГБ и давать планировщику
ТОЧНЫЕ расстояния. Ведётся инкрементально по ходу сессии 2026-07-10.
Логи прогонов: `bench_results/2026-07-10_iron_goal_rows/`.

## 1. Диагноз (по коду, подтверждён)

- Движение уважает one-way: `graph.cpp:47` дропает ребро при `BLOCKED_WEIGHT` —
  планер физически не может ехать против.
- HM на iron = `Kind::BlockPDB/ClusterPDB` — **walls-only BFS, слеп к направлению**
  (`heuristic_matrix.cpp`, build кластеров игнорирует GG). EPIBTX ранжирует op'ы по
  `get_hm().get(op_end, target)` → градиент тянет агента в проход, запрещённый в его
  направлении → танец у устья, обходного градиента нет.
- Manual-GG файл прошлых сессий (`scene_mp_2p_01_sides_manual_gg.txt`) **утерян**
  (не был закоммичен; на сервере тоже нет). Регенерирую программно пайплайном
  `lane_gg2.py → lane_dirs.py → lane_gg_dump.py` (стадия 3 пишет формат LORR_LOAD_GG,
  `--w-against 0` = hard one-way 'x'). Это допущение: не байт-в-байт GG юзера, но
  воспроизводит класс проблемы (hard one-way в узких проходах).

## 2. Почему прошлые попытки провалились (уроки, results.md §0/§0a/§0b)

| попытка | причина смерти |
|---|---|
| Directed BlockPDB | направленная N²-матрица не влезает при точных кластерах (104 ГБ) → грубые кластеры → потеря точности ≫ выигрыш направленности (−63…−81%) |
| TargetAStar (коридор) | **неконсистентность**: смесь точного (покрытая зона) и Manhattan (вне) ломает жадный PIBT (−96%) + UAF-гонки |
| AgentBall (шар вокруг агента) | шар привязан к АГЕНТУ (движется) → пересборка КАЖДЫЙ boundary (8-11s ≫ 3s budget) + вне шара rough → gridlock 97.8% + resilient SEGV (гонка iron-масштаба, TSan не стартует) |

Инварианты, которые обязан соблюсти новый дизайн:
1. **Глобальная консистентность** эвристики per-target (никакого mixing точное/rough
   внутри одной цели).
2. **Ключевать строки по ЦЕЛИ, не по агенту** — цель статична, строка считается один
   раз; нет пересборки каждый boundary.
3. **Никаких конкурентных читателей мутируемых строк**: scheduler → Manhattan
   (thread-guard `hm_scheduler_thread()`, уже есть); мутации только в
   `AsyncStepPlanner::launch()` (worker idle, main-поток).
4. Память ≤100 ГБ.

## 3. Дизайн GoalRows (новый Kind)

**Строка на активную цель агента, per-CELL (не per-node), точный направленный BFS.**

- Ключевая арифметика: строка = `(F+1) × uint16` = 2.2M × 2B ≈ **4.44 МБ** (per-cell,
  ориентация отброшена — iron-планер и так хочет чистые move-дистанции, повороты в HM
  вредят, см. iron_hm.md). Активных целей ≤ 10k агентов → **≤ 44.4 ГБ** + сим ~30 ГБ
  = ~75 ГБ пик. Жёсткий cap `goal_rows_max` (default 16384 → 72.7 ГБ потолок строк).
- **Направленный** backward-BFS от цели по FW-рёбрам Graph (они уже уважают
  BLOCKED_WEIGHT): pred_mask[pos] (1 байт/клетка, бит d = есть FW-ребро из соседа
  v=pos−delta(d) лицом d в pos) строится в ctor за один проход. BFS unit-cost
  (=ходы, семантика ClusterPDB) — O(F) ≈ 5-15 мс/строка.
- Точность: **exact** (в отличие от рыхлого min-over-pairs кластеров) — это предел
  тренда «тоньше = выше» (bs6→bs4 +36%, cluster10 +4.2%, cluster8 ещё +3%): ожидаю
  плюс даже на GG DISABLE, не только починку one-way.
- `get(source_node, target_pos)`:
  - scheduler-поток (`hm_scheduler_thread()`) → **Manhattan** (директива юзера:
    scheduler'у хватает грубой метрики; заодно scheduler не трогает строки → нет
    гонок класса AgentBall).
  - есть строка → `row[pos_to_row_[source_cell]]` (kInvalidDist = недостижимо
    направленно — планер видит «туда нельзя»).
  - строки нет (ramp-up / поздние waypoint'ы) → Manhattan. Консистентно per-target.
- **Жизненный цикл**: `sync_goal_rows(pairs, deadline)` из `AsyncStepPlanner::launch`
  (worker idle) и из bridge `sync_hm_targets` (не-STEP): retire-список (free строк —
  на СЛЕДУЮЩЕМ sync, страховка от отставших читателей), evict неактивных целей,
  параллельный build новых (launch_threads, work-stealing, deadline-bounded
  `goal_rows_build_ms`). Пары = (agent_cell, robot.target) + `targets[1]` для агентов,
  СТОЯЩИХ на своей цели (at-goal promotion в `get_smart_dist_IMPL` при
  hit_tail_mode≥4 скорит ко ВТОРОМУ waypoint'у — без этого его запросы падали бы в
  Manhattan-fallback ровно в момент смены errand'а).
- Непокрытые запросы (осознанно Manhattan): цепочка поздних waypoint'ов в
  robot.priority (`bridge_state_convert.cpp:225`, main-поток) — грубый ordering,
  не навигация.

Почему это обходит все три стены: строка ключуется целью (не агентом) → build один
раз, budget-стены нет; строка покрывает ВСЮ карту → неконсистентности нет; scheduler
выведен в Manhattan, мутации только при idle worker + retire-отсрочка → гонок нет.
Память решена per-cell строками (×4 меньше node-строк Lazy) + evict + cap.

## 4. Конфиг

- `heuristic_matrix.goal_rows` — **ДЕФОЛТ TRUE с 2026-07-10** (решение юзера по финальной
  матрице): Kind::GoalRows на IRON_HARVEST. Откат: `LORR_HM_GOAL_ROWS=0` → ClusterPDB c10.
- `LORR_HM_GOAL_ROWS_MAX` (default 16384) — cap строк.
- `LORR_HM_GOAL_ROWS_BUILD_MS` (default 1500) — бюджет build'а на один sync.
- `LORR_HM_GOAL_ROWS_FORCE=1` — форс на любой карте (отладка/валидация на random).

## 5. План эксперимента

Стенд (тест-протокол todo/40): EPIBTX(3), `LORR_PLANNER_MODE=STEP`, iron 10k тиков,
p1×t16 (серийно — RAM), реальный delay. Матрица:

| GG | HM baseline (ClusterPDB c10) | HM GoalRows |
|---|---|---|
| DISABLE | якорь 18262 (todo) / 17821 (§0a, ENABLE+manual) | ? |
| MANUAL one-way (регенерированный) | ~17857 (todo, −2.2%) | ? |

Критерии успеха: (1) GoalRows-MANUAL ≥ DISABLE-baseline (возврат −2.2%);
(2) GoalRows-DISABLE ≥ ClusterPDB-DISABLE (точность окупается сама по себе);
(3) пик RAM ≤ 100 ГБ (ssh-мониторинг); (4) exit 0, без SEGV.

## ★ РЕЗУЛЬТАТ: матрица 2×2 (2026-07-10, 1 запуск на ячейку)

iron 10k тиков, EPIBTX(3) STEP, scheduler TOPK_HUNGARIAN·BACKGROUND (CONFIG),
p1×t16, real delay. One-way GG = `scene_mp_2p_01_oneway_scc_gg.txt` (полные hard-полосы,
95% one-way, сильно связный). CSV: `bench_results/2026-07-10_iron_goal_rows/run{1,2}*/`.

| GG \ HM | ClusterPDB c10 (старый) | **GoalRows (новый)** | Δ |
|---|--:|--:|--:|
| DISABLE | 18312 | **18413** | +0.55% (в шуме) |
| one-way lanes hard | 628 (zero_task **93.9%**) | **15061** (zero_task 5.35%) | **×24.0** |

Диагностика:
- **Болезнь воспроизведена в полный рост**: walls-only ClusterPDB на one-way GG =
  93.9% агентов не завершили ни одной задачи (танец у запрещённых проходов),
  628 finished. GoalRows на том же GG: **15061**, stuck_500t = 0, zero_task 5.35% —
  даже ниже, чем у baseline на DISABLE (6.01%). Направленный HM снимает gridlock
  полностью.
- 15061 < 18312 (DISABLE): остаток — цена САМОГО GG (полные hard-полосы удлиняют
  пути), не HM. Т.е. полный hard-lanes рисунок на iron не окупается throughput'ом,
  но HM больше не является блокером направленного guidance.
- DISABLE-пара: GoalRows +0.55% (шум 1-3%) — «не хуже» доказано, «лучше» нет.
  Бонус: planner solve_avg 50 vs 69 мс (плоский lookup быстрее ClusterPDB-пути);
  wait_share вырос 4.5%→15.3% (см. открытые вопросы).
- **Память**: строки 9 873-9 883 × 4.23 МБ ≈ 41.8 ГБ, RSS процесса ~57-59 ГБ ≪ 100 ГБ.
  Билд: ~18 мс/строка (1 поток), ramp ~40 boundary по ~240 строк/270 мс (режется
  boundary-deadline'ом), steady 2-11 строк / 20-26 мс на sync. Крашей нет (4/4 exit 0).

Открытые вопросы / следующие шаги:
1. wait_share ×3.4 на GoalRows-DISABLE — понять природу (подозрение: Manhattan-
   scheduler даёт назначения дальше/кучнее, либо точные ничьи создают очереди).
2. Второй запуск ключевых ячеек (протокол «2 запуска + разброс»).
3. Компактация строк по главной компоненте (готова, коммит `1cee32eb`) — прогнать.

## 7. Ручной GG юзера (90 блоков) + SIGSEGV-инцидент компактизации (2026-07-10)

Юзер нарисовал в gg-редакторе свой one-way GG:
`solution/guidance_graphs/iron_empty.txt` (нейтральный фон + 90 hard-блоков FW:
25×E r1019-1060/c1607-1621 + 65×N r994-1018/c1622-1624 — один узел проходов;
.gz закоммичен). Проверка связности — сильно связна ✓.

**Результат (EPIBTX(3) STEP, GoalRows, 10k, p1×t16): finished 18113, exit 0,
zero_task 1.25% (лучшая доезжаемость всех прогонов), wait_share 0.175.**
С направленным HM ручной GG стоит всего −1.1% vs DISABLE 18312 (исторический
manual-GG на слепом ClusterPDB стоил −2.2%, а полный hard-lanes ронял слепой HM
на −96.6%).

**SIGSEGV-инцидент — КОРЕНЬ НАЙДЕН (dead-tick overflow, НЕ гонка и НЕ компактизация):**
прогоны юзер-GG падали exit 139 на t≈9936/9951/9951 (3 из 6), backtrace
`std::list::_M_hook` в `Simulator::record_planned_movements`. Путь расследования:
- НЕ OOM (сэмплер: 57-64 ГБ из 193, dmesg чист).
- Бисект «компактизация виновна» дал ложноположительный результат (1 чистый прогон);
  затем упал и откаченный код с МОЛЧАЩИМИ канарейками → строки ни при чём.
  (Компактизация `1cee32eb` реабилитирована, но осталась откачена — 2.1 ГБ не критичны;
  re-land отдельно.)
- **Смокинг-ган — `environment.calls`:** baseline-ячейки 9994-9995 из 10000,
  GoalRows-ячейки **8790-9076** — т.е. 900-1200 «мёртвых тиков» за прогон.
  Механика (`src/Simulator.cpp:130-157`, unmodifiable): если `next_command`
  превышает `move_time_limit`, eval штампует dead-тики (`while (diff>0)
  record_planned_movements(NA)...`) БЕЗ проверки выхода за `max_simulation`;
  `chunked_planner_movements` нарезан ровно на 10000 записей; `assert` границы
  вырезан в Release → на ПОСЛЕДНЕМ тике overrun индексирует за вектор →
  `push_back` в мусорный list → SIGSEGV. Виновник overrun'ов — builds
  sync_goal_rows на main-потоке внутри launch() (18 мс/строка, бёрсты до 280 мс
  при per-tick лимите ~100 мс). Краш = лотерея «пришёлся ли overrun на последний
  тик» (~50%) — потому «плавал» и не зависел от кода компактизации.
  **Ретроспективно этим же объясняется «неуловимый resilient SEGV» AgentBall
  (§0a, пересчёт 8-11 с ≫ бюджета каждый boundary) — это не была гонка.**
- **Фикс (`27cd346c`):** builds сняты с boundary-пути — `sync_goal_rows_prepare`
  (launch: канарейки+free+evict+pending, ~1-3 мс) + `build_pending_goal_rows`
  (worker, начало solve-окна, 40% остатка, cap `goal_rows_build_ms`).
- Бонус-следствие: 900-1200 dead-тиков = 9-12% прогона, в которых ВСЕ агенты
  принудительно ждали — это объясняет wait_share ×3.4 и, вероятно, съедало
  реальный выигрыш GoalRows в опубликованной матрице. Числа матрицы будут
  пересняты после фикса.

**★ Прогон с фиксом (run7, user-GG × GoalRows):** finished **21817 (+20.4% над
DISABLE-baseline 18312!)**, environment.calls 9997 (dead-тики убиты), zero_task
0.19%, wait_share 0.040 (аномалия исчезла — была следствием dead-тиков), exit 0.
Worker-builds в бюджете: ~100 строк / 108-118 мс на boundary в ramp (10k строк
за ~100 boundary), prepare на main ~мс.

## ★★ ФИНАЛЬНАЯ МАТРИЦА (после dead-tick фикса, runs 7-10, все exit 0, calls 9997)

| GG \ HM | ClusterPDB (старый) | **GoalRows (fix)** | Δ |
|---|--:|--:|--:|
| DISABLE | 18312 | **21181** | **+15.7%** |
| user-GG (90 one-way блоков) | — | **21817 / 21857** (ср. 21837) | **+19.2%**; +3.1% сверх GoalRows-DISABLE |
| oneway_scc (полные hard-полосы) | 628 | 17857 | ×28 vs слепой HM; −2.5% vs baseline-DISABLE |

Выводы:
1. **Задача 40 решена с запасом**: направленный точный HM не только чинит one-way
   (628→17857 на полных полосах), но и сам по себе (+15.7% на DISABLE) — крупнейший
   одиночный HM-выигрыш на iron со времён bs6→bs4 (+36% от куда более низкой базы).
   Прежний вывод «+0.55% в шуме» был артефактом dead-тиков.
2. **Точечный ручной one-way (90 блоков в узле проходов) = лучший конфиг: 21837**
   (стабильно, разброс репов 0.18%) — направленный guidance теперь ПОМОГАЕТ (+3.1%),
   когда HM его видит.
3. Полные hard-полосы работоспособны, но не окупаются (−15.7% vs GoalRows-DISABLE) —
   детуры съедают больше, чем даёт упорядочение. Рычаг — точечные блоки, не ковровые.
4. Память 41.8 ГБ строк / RSS ~59 ГБ ≪ 100 ГБ; крашей нет; scheduler на Manhattan
   (по директиве; отдельный вопрос — вернуть ему точность дешёвым способом).

Открытое (следующие итерации): re-land компактизации (реабилитирована,
−2.1 ГБ), scheduler-метрика лучше Manhattan, EPIBTX_LNS/PEPIBTX_LNS поверх
GoalRows, ramp-прогрев на preprocess, эвал-подтверждение (128 ГБ бокс).

## 8. Дополнения 2026-07-10 (вечер): ресурсные метрики + GoalRows-DHM

**metrics.resources (задача юзера №1, коммит `0d904d91`):** фоновый сэмплер
(~1 Гц, `LORR_RESOURCE_SERIES_MS`, LORR_STATS-gated, `utils/resource_series.hpp`)
пишет RSS (ГБ) / CPU-«ядра» (Δcpu/Δwall) / число потоков процесса → 
`out.json["metrics"]["resources"]{,"series"}`; кривые в viewer.html default-on.
Проверено на iron: 966 сэмплов, RAM 4.6→**77.8 ГБ пик** (avg 67.8), CPU до
17.8 ядер (avg 7.6), потоков ≤22.

**GoalRows-DHM (задача юзера №2, коммит `52af18d6`):** congestion-режим ВНУТРИ
GoalRows — единственная матрица, отдельный DynamicHeuristicMatrix на iron не
включается, лишней HM нет. λ>0 → строки строятся Dial-Дейкстрой
(cost FW-входа = 1 + round(λ·norm(heatmap)·scale)) на worker'е; refresh батчами
по активным целям. Heatmap-коллектор/publish включены на iron под этим гейтом.
**Вердикт (см. baselines): refresh=64 → −60% (dead-тики: сим не спит, main ждёт
хвост worker-builds каждый boundary — класс sparse-idle LNS); refresh=0 →
−0.57% (шум).** Default λ=0. Рычаги на будущее: adaptive-бюджет worker'а
(готовая механика async_step_lns_adaptive) или выделенный builder-поток.

**GG юзера = ДЕФОЛТ iron (2026-07-10):** файл перемещён на авто-путь
`solution/guidance_graphs/scene_mp_2p_01.txt` (raw untracked 113MB, tracked
.gz рядом) — bridge авто-грузит его при guidance ENABLE/FILE (дефолт флагмана =
ENABLE), явный `LORR_LOAD_GG` больше не нужен; `--guidances DISABLE` файл
по-прежнему НЕ читает (честный off). Ожидание дефолтного iron: ~21829.

**Dev-фикс класса dead-tick SIGSEGV (коммит `cca705df`):** bounds-clamp в
`src/Simulator.cpp::record_{planned,actual}_movements` (unmodifiable на eval —
чисто dev-страховка): запись за max_simulation дропается вместо OOB push_back.
DHM-краш run12 (t=9936) был последним проявлением класса; после clamp'а
exit 0 при любых dead-тиках. + canary-скан амортизирован (1/16 prepare),
build-бюджет worker'а получил solve-резерв 150 мс.
4. Мягкий рисунок GG (soft-полосы + hard только в узких проходах, как было у юзера)
   должен стоить много меньше −17.8% полного hard — тогда GoalRows(one-way GG) может
   побить DISABLE. Требует ручного/умного рисунка, вне скоупа этой итерации.

## 9. Half-решётка строк (2026-07-21, фикс eval-OOM 64 ГБ)

**Мотивация.** Сабмит `87a08c00` (2026-07-20) упал OOM на 9-м eval-инстансе =
iron: замеренный пик RSS iron 77.8 ГБ (§8) > eval-RAM 64 ГБ (ужат со 128,
обнаружено при подготовке #83). Доминируют строки GoalRows: ~10k активных
целей × 4.44 МБ ≈ 44 ГБ.

**Механика (`goal_rows_half`, env `LORR_HM_GOAL_ROWS_HALF`, default TRUE).**
Идея юзера «проредить хранимые состояния + до-вычислить при lookup» в
вырожденно-оптимальной форме: 4-связная сетка двудольна по чётности (r+c) —
у нечётной клетки ВСЕ FW-соседи чётные. Строка хранит дистанции только чётных
клеток (`pos_to_half_row_`, payload H+1 ≈ (F+1)/2); дистанция нечётной
восстанавливается в `get()` **точно** уравнением Беллмана
`dist(u) = min по FW-рёбрам u→v (cost(u→v) + dist(v))` — «мини-Дейкстра»
вырождается в min из ≤4 слагаемых (соседи хранятся). Не приближение: любой
кратчайший путь начинается с исходящего ребра. Цена — ≤4 загрузки вместо 1
на нечётных клетках (~50% запросов планировщика).

- **Память строк ×2: 44 → 22 ГБ; ожидаемый пик RSS ~78 → ~56 ГБ < 64.**
- Build заполняет полное поле в поток-локальный скретч (BFS/Дейкстре нужны
  все клетки), в строку идёт компакт-копия по `goal_rows_half_source_row_`.
- Гейты корректности: только per-cell режим (orz-directed индексирует
  source_node — не затронут) и только `goal_rows_dhm_lambda == 0`
  (DHM-penalty-снапшот build'а недоступен lookup'у); GG-weights совместим —
  lookup берёт те же статические цены из `goal_rows_edge_cost_`.
- Debug-страховка `verify_goal_row_half` (LORR_ENABLE_ASSERT): сэмпл нечётных
  клеток сверяется с полным build-полем на каждой строке.
- Откат/A/B: `LORR_HM_GOAL_ROWS_HALF=0` → прежние полные строки байт-в-байт.

**★ Результат (2026-07-21).** Смок rand-A 1000 тиков (GoalRows FORCE, ASSERT-сборка):
half=0 → 1462, half=1 → 1484, exit 0 оба, Беллман-сверка ни разу не сработала.
**iron 10k тиков** (EPIBTX(3) STEP флагман-обвязка, p1×t30, real delay):
**finished 21952** (+0.5% к user-GG якорю 21837 = шум), exit 0, calls 9996,
zero_task 0.15%, **RSS пик 39.3 ГБ / avg 35.4** (было 77.8 / 67.8, §8) —
**−38.5 ГБ пика, запас до 64 ГБ eval ≈ 25 ГБ**. Логи:
`bench_results/2026-07-21_goal_rows_half/`.

## 10. BG-билдер строк (2026-07-21, planning-58)

**Мотивация (запрос юзера):** строки GoalRows должны строиться в отдельном фоновом
пуле многопоточно, а не в solve-окне worker'а. До этого `build_pending_goal_rows`
съедал начало окна (iron ramp-up: ~112 мс/период — ровно из-за этого существует
«+arm»-добавка aux-окна, см. §исторический инцидент −50%).

**Механика (`goal_rows_bg_builder`, env `LORR_HM_GOAL_ROWS_BG`, default TRUE;
`goal_rows_bg_threads`, env `LORR_HM_GOAL_ROWS_BG_THREADS`, default 0 = auto =
config.threads — в ramp-up солвер всё равно на Manhattan-заглушках, ядра
выгоднее отдать стройке; в steady state пул спит):**
- Пул потоков внутри HeuristicMatrix; спят на condvar при пустой очереди.
- Очередь = `goal_rows_pending_build_`; в BG-режиме все обращения к
  pending/built/retired — под `goal_rows_bg_mutex_` (prepare заполняет и будит,
  билдеры разбирают по одной цели).
- Публикация строки — тот же atomic-exchange: читатели lock-free; вытесненные
  указатели через retire-цикл prepare (грация ≥ 1 boundary).
- Дубликаты (цель пере-добавлена prepare'ом в окне стройки) — skip по non-null
  слоту + дедуп built_ при публикации.
- Гейт: `dhm_lambda == 0` (penalty-снапшот heatmap'а публикуется при idle worker,
  фоновая стройка читала бы его конкурентно); directed/half/GG-static совместимы.
- `build_pending_goal_rows` на worker'е в BG-режиме — no-op; общий код постройки
  одной строки вынесен в `build_goal_row_payload`.

**★ Результат A/B (2026-07-21, iron 10k флагман p1×t30,
`--env-sweep LORR_HM_GOAL_ROWS_BG=0,1`):** bg=0 → 22278, RSS 38.9 ГБ, cpu avg 14.6,
lns_time 96.6 мс; **bg=1 → 22224 (шум), RSS 29.6 ГБ (−9.3!), cpu avg 18.0,
lns_time 134.2 мс (+39%)**. Механика работает: solve-окно вернуло себе build-время,
ramp-up-пик RSS сгладился. Throughput в шуме — дополнительное LNS-время не
конвертируется, пока итерации пустые (noop_share=1.0, задача 64) — BG-билдер =
инфраструктура под её фикс + прямой RAM-выигрыш. Логи:
`bench_results/2026-07-21_goal_rows_bg/`.

## 6. Журнал

- **2026-07-10, старт.** Прочитан код HM/GG/bridge/async_step_planner; уроки §0/0a/0b
  учтены в дизайне. Ветка `planning-40/iron-goal-rows-hm`. Дальше: реализация
  Kind::GoalRows → регенерация iron one-way GG → компиляция на сервере → матрица
  прогонов.
- **2026-07-10, реализация + smoke.** Kind::GoalRows реализован (коммит `43fc6315`):
  get()-ветка (scheduler→Manhattan guard), sync_goal_rows (retire-free, evict, cap,
  build-бюджет), build_goal_row (unit-BFS по pred_mask), интеграция в
  AsyncStepPlanner::launch (worker idle) + bridge sync_hm_targets (не-STEP), пары
  дополнены targets[1] для at-goal promotion (hit_tail_mode=4). Компиляция на
  сервере чистая. **Smoke rand-A 1000 тиков, EPIBTX(3) STEP, p1×t4:**
  baseline Precomputed = 1466, GoalRows FORCE = **1529 (+4.3%)**, exit 0 оба.
  Не краш, не gridlock (AgentBall на том же стенде давал −25%, TargetAStar −96%) —
  подтверждает: полные консистентные строки не ломают жадный EPIBTX. Дельта на
  1000 тиков в пределах шума — важен факт «не хуже». CSV:
  `bench_results/2026-07-10_iron_goal_rows/smoke_rand-A/`.
- **2026-07-10, iron GG.** Стадия 1 lane_gg2 на scene_mp_2p_01: полосы 50.8/49.2,
  40 зажатых клеток. Стадии 2-3 (dirs → GG-дамп `--w-against 0` = hard one-way)
  идут; дамп будет закоммичен (урок: файл юзера был утерян именно из-за
  не-коммита).
