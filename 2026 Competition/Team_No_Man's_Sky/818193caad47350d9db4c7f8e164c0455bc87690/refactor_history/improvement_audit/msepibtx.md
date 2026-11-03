# Improvement audit — planner/msepibtx

Область: `solution/src/planner/msepibtx/` (база MSEPIBTX + LNS/LNS2/LNS3/ALLSTEPS,
TICK + TICK_LNS, PMSEPIBTX_LNS9 портфолио, TrafficCounter).

Контекст (verified по коду): флагман сабмита — **EPIBTX_LNS** (`config.hpp:1280
.type = PlannerType::EPIBTX_LNS`), а MSEPIBTX — параллельная research-линия,
которая БЫЛА в сабмитах #9..#12 (`improve.md:72`) и заявлена как highest-ROI
кандидат на per-tick перенос. Поэтому severity калибрую как «research-risk»
(не живой сабмит), но баги корректности всё равно ценны — они блокируют
возврат MSEPIBTX в строй.

Дубли с известным помечены «(расширение известного)». Чистоту/dead-code не
трогаю (покрыто refactor_audit). Default-знач. конфигов проверены: GG/traffic/
tflow-лямбды по умолчанию 0 → многие находки латентны (бьют только при
включённых экспериментальных knobs MSEPIBTX-линии).

---

## BUG / CORRECTNESS

### [HIGH] Early-target shortcut в base `get_smart_dist_IMPL` загрязняется addend'ами (расходится с EPIBTX-эталоном)
- **Файл:** `msepibtx.cpp:200-365` (shortcut на 201-206; addends 208-362; финал 364).
- **Что:** при достижении цели на глубине d ставится `dist = d` (строка 203,
  `break`), НО затем op_weight (214-286), traffic (291-318) и tflow-alignment
  (329-362) ПРИБАВЛЯЮТСЯ поверх `d`, и только потом `dist = dist*ops.size()-desired`.
- **Эталон EPIBTX (`epibtx.cpp:788-801`):** early-hit применяется **ПОСЛЕДНИМ**,
  ПЕРЕЗАПИСЫВАЯ результат (`dist = d - bonus·(depth-d)` в самом конце, после
  compression и всех post-penalty). То есть «я доезжаю до цели на depth d» —
  это терминальный сигнал, который НЕ должен зашумляться congestion-штрафами.
- **Why (при каком входе):** срабатывает когда любая из `op_weight_lambda`,
  `traffic_lambda`, `tflow_lambda`, `tflow_off_path_lambda` > 0 (а MSEPIBTX-линия
  использует именно GG-weighted flow — `op_weight_lambda`). Тогда op, доезжающий
  до цели за 1 шаг, но через горячую клетку, получает `dist = 1 + λ·traffic`
  вместо `1` → может проиграть в ранжировании op'у, который НЕ доезжает. Прямой
  урон throughput: агенты «промахиваются» мимо своей цели на финальном шаге.
  При дефолтных λ=0 — байт-в-байт, латентно.
- **Suggestion:** перенести early-target цикл в самый конец (после всех addend'ов),
  как в EPIBTX `epibtx.cpp:794`. Уверенность 8/10 (ordering точно расходится;
  «вредит» — по аналогии с тем, зачем EPIBTX вынес early-hit в конец).

### [MEDIUM] Base `run_tail_phase` task-done: окно снимается БЕЗ `update_score` → утечка score-вклада (расхождение с TICK)
- **Файл:** `msepibtx.cpp:913-975` (task_done_at_next ветка). Head-shelf снят на
  916-918/927-929, inner-shelves [step+1..] — на 947-972, `agent_active_step=-1`
  на 974. **Ни одного `update_score(-1)`** на этом пути.
- **Контраст:** TICK-вариант на том же кейсе зовёт `remove_path(r,step)`
  (`msepibtx_tick.cpp:992-995`), который корректно делает `update_score(-1)`.
  База же руками зачищает таблицы и оставляет `cur_score` с устаревшим `+diff`
  завершившего задачу агента.
- **Why:** `cur_score` используется (а) в LNS `consider()` как порог принятия,
  (б) в `PMSEPIBTX_LNS9::solve` для выбора best-of-N (`get_score()`,
  `pmsepibtx_lns9.cpp:95-101`), (в) MSEPIBTX_LNS2/3 WORST-pick читает
  `smart_dist_dp` (не score) — этот путь ок. Для (а)/(б): утечка — константный
  сдвиг, одинаковый во всех клонах портфеля → относительное сравнение НЕ
  ломается. Поэтому не high. НО это нарушение инварианта «cur_score = сумма
  активных окон»: любой будущий LNS, который пере-destroy'ит уже-завершившего
  агента или сравнит score между разными tail-историями, получит мусор.
- **Suggestion:** на task-done пути звать `remove_path` (как TICK) либо явно
  `update_score(r, op_used, -1)` перед ручной зачисткой. Уверенность 8/10.

### [MEDIUM] `get_hm().get(path.back(), target)` при `target == 0` (cell+1 sentinel) — OOB/мусор в release
- **Файл:** `msepibtx.cpp:174` (и `msepibtx_tick.cpp:293`). `target =
  concept_target[r][step]`.
- **Why:** `concept_target` для агента с ПУСТЫМ `targets` инициализируется
  `robots[r].target` (`msepibtx.cpp:658`), а у task-done агента ставится `0`
  (`msepibtx.cpp:905`). Non-disabled агент с `target==0` (cell+1 формат: 0 =
  «нет клетки») попадёт в `HM::get(node, 0)`. В debug — `ASSERT(target_pos…,196)`
  (`heuristic_matrix.hpp:151`); в submission-сборке (asserts стрипнуты) —
  индексация row[0] = мусорный/sentinel слот → искажённый smart_dist.
  `prepare_step` (step>0) пропускает task-done агентов, так что главный путь —
  это non-disabled агент с пустым `targets` И `target==0`; на практике редко
  (у активного агента обычно есть цель != 0), отсюда medium/низкая уверенность
  (6/10 что реально достижимо на eval-входе).
- **Suggestion:** guard `if (target == 0) return desired;` (как disable-ветка)
  в начале `get_smart_dist_IMPL`, либо ASSERT(target != 0) для fail-loud в debug.

### [LOW] `MSEPIBTX_LNS::clone_state_from_lns` НЕ копирует `lns_iters_*`/счётчики, но это ок; РЕАЛЬНО — `PMSEPIBTX_LNS9` зовёт base `clone_state_from` для ALLSTEPS-объекта
- **Файл:** `pmsepibtx_lns9.cpp:81` `solvers[thr]->clone_state_from(*solvers[0])`.
  `MSEPIBTX_LNS_ALLSTEPS` НЕ override-ит `clone_state_from` → резолвится base
  `MSEPIBTX::clone_state_from` (`msepibtx.cpp:1020`), который НЕ копирует
  allsteps-поля `cursor_step`, `active_robot_indices`, `old_score`,
  `destroy_entries`, `in_current_iteration`, `lns_iters/accepted`.
- **Why:** проверил — НЕ баг по факту: `cursor_step` чинится явным
  `init_cursor()` (строка 82), `active_robot_indices`/`in_current_iteration`
  перестраиваются в начале `run_post_lns` (`msepibtx_lns_allsteps.cpp:349-360`),
  `old_score`/`destroy_entries` — per-iteration scratch. Хрупкость:
  безмолвный slice опирается на то, что КАЖДОЕ непокрытое поле переинициализируется
  до чтения. Любой будущий stateful-field в ALLSTEPS, добавленный без апдейта
  этого контракта, тихо унаследует мусор клона. Тех-долг/риск.
- **Suggestion:** добавить `MSEPIBTX_LNS_ALLSTEPS::clone_state_from` override
  (или хотя бы коммент-инвариант «непокрытые поля ОБЯЗАНЫ переинициализироваться
  в run_post_lns»). Уверенность факта 9/10, риска — оценочно.

---

## PERF

### [MEDIUM] `prepare_step` — per-(robot,step) heap-аллокация `sorted_desires` + полный пересчёт smart_dist_dp по ВСЕМ op (расширение известного A/B)
- **Файл:** `msepibtx.cpp:787-824` (база), `msepibtx_tick.cpp:813-850` (tick).
  На каждом step (0..min_plan_steps-1) для каждого non-finished робота:
  фрешевый `std::vector<std::pair<int64_t,uint32_t>> sorted_desires` (802), полный
  цикл по `get_operations().size()` дважды (smart_dist recompute 793-800 + sort
  804-815), `robot_desires[r].clear()+push_back`.
- **Why:** это per-plan hot-path. N=10000 × min_plan_steps≈20 × ~50 ops →
  ~200K alloc/free + ~10M HM-lookup'ов на ОДИН plan-call. `sorted_desires` —
  локальный, аллоцируется/освобождается каждую итерацию (reserve есть, но сам
  vector new/delete остаётся). `smart_dist_dp` recompute неизбежен (concept_node
  меняется каждый шаг), но контейнер можно переиспользовать.
- **Suggestion:** (1) поднять `sorted_desires` в member-scratch (resize, не
  realloc); (2) известная идея «incremental robot_desires» (improve.md A/B,
  1.5-2× speedup) — пересортировывать только при изменении ranking, а не
  безусловно каждый шаг. Расширение известного.

### [LOW] `get_action_horizon()` / `get_desires()` возвращают по значению (копия `[N][min_plan_steps]` ActionType)
- **Файл:** `msepibtx.cpp:1119-1121` (`return agent_horizon;` by value),
  `1111-1117` (`get_desires`), аналог в tick `msepibtx_tick.cpp:1247-1249`,
  и в `PMSEPIBTX_LNS9::get_action_horizon` (`pmsepibtx_lns9.cpp:112`).
- **Why:** копия всего horizon-матрикса (N×min_plan_steps) на каждый plan-call
  при извлечении результата. Для N=10000, min_plan_steps=20 — 200K ActionType
  копий + аллокация vector-of-vectors. Не катастрофа (раз на plan), но лишняя
  копия; bridge всё равно копирует в Plan. Можно отдавать `const&` и читать
  напрямую, либо move.
- **Suggestion:** добавить `const std::vector<...>& action_horizon_ref() const`
  для bridge-консумера, или возвращать через move в портфеле.

### [LOW] TICK `run_tail_phase` conflict-skip: «raw cleanup» дублирует обход op-пути уже посчитанного выше
- **Файл:** `msepibtx_tick.cpp:1094-1141` (conflict ветка). При конфликте
  tail-shelf делается отдельный ручной обход depths 1..op_len-1 старого op
  (`for_each_reservation_at_depth` в цикле, 1110-1136), при том что head-snip
  выше (1009-1028) и conflict-проба (1076-1092) уже прошли по тем же структурам.
- **Why:** редкий путь (только при tail-конфликте), но дублирующая логика
  очистки = риск рассинхрона при будущих правках reservation-модели (один обход
  поправят, другой забудут). Не perf-критично (cold path), скорее тех-долг
  с риском корректности.
- **Suggestion:** вынести «снять окно агента начиная с depth d0» в один
  raw-cleanup helper и звать из обоих мест.

---

## FEATURE / IMPROVEMENT (throughput)

### [HIGH] MSEPIBTX-семейство `get_smart_dist_IMPL` лишено dense-драйверов EPIBTX (concave-compression, DynamicHM/Dijkstra, stuck-heatmap, congestion-EMA)
- **Файл:** `msepibtx.cpp:159-366` vs эталон `epibtx.cpp:565-807`.
  MSEPIBTX имеет: tflow_replace_hm, op_weight, traffic, tflow-alignment.
  EPIBTX дополнительно имеет: **concave-компрессию backbone** (`dist_compress_mode`,
  `epibtx.cpp:742-777`), **Dijkstra DynamicHM/partition** (601-645), **stuck
  movement-heatmap penalty** (661-728), **congestion-EMA lift** (654-660),
  **early_hit_bonus** (793). TICK-вариант (`msepibtx_tick.cpp:284-303`) — вообще
  голый HM+depth+shortcut, без единого congestion-терма.
- **Why:** заметки прямо называют concave-компрессию «единственным driver'ом
  dense-выигрыша EPIBT26/27/29» (epibtx.cpp:737) и stuck/dijkstra — «+7.6% / +5.9%
  finished на random» (todo.md:295,346). Скор соревнования на ~90% — dense/rand.
  MSEPIBTX/TICK, не имея этих термов, структурно уступают EPIBTX на ровно тех
  картах, что решают исход. Это объясняет, почему линия не флагман.
- **Suggestion:** портировать `dist_compress_mode` (мин. усилие, тот же `int64_t
  raw → log1p → scale`) + stuck-слой в MSEPIBTX/TICK smart_dist, под теми же
  флагами `EpibtxConfig` (default-off → байт-в-байт). Если MSEPIBTX_TICK
  планируется возвращать (improve.md highest-ROI), это предусловие, чтобы он
  обгонял EPIBTX_LNS, а не отставал. Связь: improve.md §«Расширить per-tick на
  MSEPIBTX».

### [MEDIUM] LNS `consider()` — pure-hill-climbing (accept только при `old_score - 1e-6 <= cur_score`); нет аннилинга/плато-принятия
- **Файл:** `msepibtx_lns.cpp:14-16`, `msepibtx_lns2.cpp:122-124`,
  `msepibtx_lns3.cpp:118-120`, `msepibtx_lns_allsteps.cpp:130-132`,
  `msepibtx_tick_lns.cpp:14-16` — все идентичны.
- **Why:** все destroy/repair фазы принимают только не-ухудшающие ходы.
  Классический LNS/ALNS для MAPF (RMCA, MAPF-LNS2) использует sideways/SA-приём
  для выхода из локальных оптимумов в плотном заторе. На dense (где notes
  фиксируют «priority-PIBT у локального оптимума», todo.md:598) чистый
  hill-climb застревает. Окно `[old_score-1e-6, …]` допускает лишь равные, не
  ухудшающие.
- **Suggestion:** добавить опц. (флаг, default-off) приём с порогом
  `cur_score >= old_score - τ` (τ убывает по бюджету) или min-conflict tabu.
  Замерять только на dense/rand (где hill-climb доказанно стопорится).

### [MEDIUM] WORST-pick в LNS2/LNS3 оценивает агента ТОЛЬКО на `last_step` desired, игнорируя всё окно
- **Файл:** `msepibtx_lns2.cpp:70-92`, `msepibtx_lns3.cpp:62-96`. Метрика
  «насколько агент плох» = `smart_dist_dp[r][desired_op[r][last_step]]` — дист
  ОДНОГО (последнего) шага окна.
- **Why:** агент может быть хорош на last_step, но застрять (WWW) на
  step 0..last_step-1 — именно его и надо destroy'ить, а WORST его не выберет.
  LNS2/LNS3 destroy только last_step (по дизайну), так что метрика согласована
  с тем, что разрушается, НО выбор «худшего» по одному шагу слаб как сигнал
  «кто блокирует throughput». Это снижает эффективность WORST vs UNIFORM
  (возможно поэтому default = UNIFORM).
- **Suggestion:** агрегировать badness по всему окну (Σ smart_dist по step или
  доля WAIT в agent_horizon[r]) как pick-метрику. Или приоритизировать агентов
  с наибольшей долей W в горизонте (= кандидаты на разблок).

### [LOW] `compute_deadlock_force_rotate` форсит РОВНО одного агента за solve, на `agent_horizon[r][0]`
- **Файл:** `msepibtx.cpp:1088-1104`, `msepibtx_tick.cpp:1216-1232`.
  `decision.forced_agent` — единственный; переписывает только первый шаг.
- **Why:** на больших картах одновременных deadlock-кластеров может быть много;
  разблокировка одного агента/тик медленно рассасывает множественные клинчи.
  Это унаследованный EPIBT-механизм, но в multi-step контексте MSEPIBTX
  форс применяется лишь к step 0 (остальное окно не трогается) — лаг разблокировки
  = 1 решение на кластер. Низкий приоритет (механизм консервативен намеренно).
- **Suggestion:** рассмотреть K форс-ротаций/solve на разные deadlock-кластеры,
  под флагом; либо применять форс глубже в окно. Замерять на maze/tunnel.

---

## RISK / ТЕХ-ДОЛГ

### [MEDIUM] Девять PMSEPIBTX_LNS{1..9} вариантов + LNS/LNS2/LNS3/ALLSTEPS/TICK_LNS — огромная untested поверхность, env-driven конфиг (race-prone)
- **Файл:** вся папка; конфиг через `std::getenv` в ctor каждого варианта
  (`msepibtx_lns2.cpp:17-58`, `msepibtx_lns3.cpp:17-58`). pmsepibtx_lns1..8 —
  May-18, не трогались; в сабмите (по improve.md) только PMSEPIBTX_LNS — 1 шт.
- **Why:** (1) `getenv` в конструкторе solver'а — если несколько solver-объектов
  создаются в разных потоках портфеля, чтение env само по себе ок (read-only),
  но смешение env-defaults с программными сеттерами (`set_neighborhood_size`)
  создаёт два источника правды → легко получить разный K в разных потоках.
  (2) 9 вариантов = 9× поверхность багов корректности отката (two-phase rollback
  в каждом), при том что тестируется 1. Заметки сами просят «cleanup, оставить
  2-3, удалить мёртвые» (improve.md:107-109).
- **Suggestion:** прогнать sweep, оставить победителя(ей), удалить остальные;
  убрать env-парсинг из ctor в пользу программной конфигурации (как уже частично
  сделано через `set_neighborhood_size`). Снижает race-риск и maintenance.

### [LOW] `kMaxLnsIterations = 1000000` хардкод-кап + `lns_iterations` — `uint32_t` (нет переполнения, но скрытый стоп-кран)
- **Файл:** `msepibtx_lns2.cpp:410-412`, `msepibtx_lns3.cpp:298-300`,
  `msepibtx_lns_allsteps.cpp:363-365`.
- **Why:** цикл `while (get_now() < end_time && iters < 1e6)`. На очень быстрых
  итерациях (мелкая карта, мало агентов, жирный бюджет) кап 1e6 может сработать
  РАНЬШЕ дедлайна → LNS останавливается, не дожав бюджет (тихая потеря качества).
  uint32_t вмещает 1e6 с запасом — переполнения нет. Но кап как «магическое
  число» без обоснования.
- **Suggestion:** либо убрать кап (дедлайн — единственный стоп), либо поднять
  до значения, заведомо недостижимого за бюджет, либо вынести в config с
  комментом-обоснованием.

### [LOW] `TrafficCounter` lazy-decay: `read()` при `now_ < c.last_tick` возвращает сырое `c.value` без decay (рассинхрон now)
- **Файл:** `traffic_counter.cpp:83-90`. Если `now_ < last_tick` (now откатился
  назад — напр. новый сценарий без `reset_state`, или rerun) — возвращает
  `c.value` как есть.
- **Why:** контракт (hpp:24-26) — `set_now(env.timestep)` монотонно растёт, и
  `reset_state` зовётся на новом сценарии. Если этот контракт нарушится (или
  на multi-scenario bench без reset), `read` отдаст устаревшее не-decay'нутое
  значение → искажённый traffic-штраф. Защита есть (early-return), но молчаливая.
  Низкая уверенность что реально триггерится (зависит от bridge lifecycle).
- **Suggestion:** в `set_now` — `ASSERT(now >= now_)` либо авто-reset при
  откате now. Только если traffic_lambda реально включают.

---

## Проверено и НЕ баг (для следующих агентов — не копать заново)

- `infer_action_cost` (`msepibtx_tick.cpp:234-245`) `int16_t mx` — НЕ overflow:
  `primitive_duration` (robot.hpp:35) int16, типично 3..10, action_cost≤10.
- `available_operation_depth = -1` (UINT32_MAX) в MSEPIBTX-линии НИКОГДА не
  меняется (только EPIBTX это делает) → гейт `get_operation_depth(d) > available`
  всегда false = no-op. Не баг, унаследованный мёртвый гейт.
- `desired==0` = WWW (all-WAIT) op: подтверждено `operations.cpp:108-116`
  (WWW вставлен в `pool.begin()`) → `update_score` baseline `get_smart_dist(r,0)`
  корректен.
- `agent_horizon` размер `min_plan_steps+op_len`, bridge читает только первые
  `min_plan_steps` (`bridge_action_convert.cpp:144-150`) → хвостовые tail-слоты =
  безопасный scratch. Не OOB.
- Параллельный portfolio (`PMSEPIBTX_LNS9`): N клонов Robots + N solver-объектов,
  все мутируемые поля — per-instance (cloned). `get_traffic_flow()`/`TrafficCounter`
  читаются read-only конкурентно (документировано safe). Нет shared-write race
  в post-LNS фазе.
- `rewind_to` (allsteps) full-reset used_pos/edge + re-add по order: внутренне
  консистентно, slots ниже cursor_step остаются -1 но не читаются (движение
  только вперёд через replay_forward_to).
