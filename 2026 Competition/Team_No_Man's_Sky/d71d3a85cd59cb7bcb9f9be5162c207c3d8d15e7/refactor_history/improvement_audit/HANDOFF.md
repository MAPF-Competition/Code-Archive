# HANDOFF — аудит улучшений solution/ (для следующей сессии)

Дата: 2026-06-15. Самодостаточный отчёт мультиагентного аудита `solution/src`
(LORR26_Straple — MAPF-солвер для соревнования). Цель: найти баги, недочёты,
перф-узкие места и идеи фич под throughput. 11 областей, ~115 находок,
верифицированных по коду (file:line + при каком входе срабатывает).

## Контекст проекта
- Флагман (`config.hpp` kDefaults): planner `EPIBTX_LNS` в режиме `STEP`, scheduler
  `TOPK_HUNGARIAN_GREEDY`, executor `PRIORITY_TPG`, guidance `ENABLE`. Скор
  соревнования ~90% на dense/random картах.
- Сборка/прогон ТОЛЬКО через `scripts/run_remote.sh` (локальная компиляция запрещена).
  Все находки НЕ скомпилированы — это предложения, проверять по коду перед фиксом.
- Источник истины — КОД, не комментарии/доки (могут лгать). Перепроверять каждую
  находку по коду (file:line даны) прежде чем чинить.

## Как пользоваться
- **Часть 1 (SUMMARY)** — приоритеты. Начинать с 🔴 P0-багов; особенно #1 (LNS2
  default no-op) и #2 (P95 desync) — бьют по ТЕКУЩЕЙ дефолтной конфигурации, могут
  уже стоить throughput.
- **Часть 2** — полные находки по 11 областям (как записали агенты): title, severity,
  category, file:line, описание, why (вход/причина), suggestion. Где уверенность в
  баге не полная — это помечено в тексте ("уверенность N/10").

## Рекомендованный порядок
1. Перепроверить по коду P0-баги #1–#8 (Часть 1). Подтверждённые чинить по одному,
   с прогоном `run_remote.sh` + smoke.
2. Дефолт-затрагивающие (#1, #2, и краши #3/#4 на warehouse) — наивысший приоритет.
3. Перф hot-path и фичи throughput — отдельными итерациями с замером vs baseline.

Связанное: `refactor_history/refactor_audit/` — отдельный прошлый аудит ЧИСТОТЫ
(dead-code/dedup/includes), не путать с этим (баги/перф/фичи). Сквозная тема №1
этого аудита: `default: return 0` и стрипнутые ASSERT'ы маскируют баги (так #1
дожил до дефолта) — нужен fail-loud + валидация входов.


---

# Часть 1 — приоритеты (SUMMARY)

# Аудит улучшений solution/ — сводка с приоритетами

Дата: 2026-06-15. Мультиагентный широкий ревью (11 областей, ~115 находок).
Детали по областям — соседние `<area>.md`. Каждая находка верифицирована по коду
(file:line + при каком входе срабатывает). Сортировка: **баги/корректность вперёд**
(соревнование — цена бага высокая), затем perf, затем фичи throughput.

severity = влияние на корректность или throughput. ⭐ = затрагивает дефолтную/флагман-конфигурацию.

---

## 🔴 P0 — БАГИ И КОРРЕКТНОСТЬ (чинить первыми)

| # | sev | что | файл | при каком входе |
|---|-----|-----|------|-----------------|
| 1 ⭐ | high | **LNS2-дефолт (SINGLE+SOFT_MAKESPAN) — LNS-фаза полный no-op**: `default: return 0` в delta-лямбдах → ни один ход не принимается, LNS2 = просто Hungarian-initial без рефайнмента | `scheduler/lns/lns2_scheduler.cpp:1005-1052,357-369` | всегда при дефолтном LNS2 (config l2o=5) |
| 2 ⭐ | high | **P95_SUM (дефолт LNS) рассинхрон метрик**: `pair_contribution`=raw `d`, а `obj_delta`=`d−thr` → `cur_score` смешивает два функционала, неверный acceptance в parallel-LNS | `scheduler/lns/lns_scheduler.cpp:84-96 vs 1374-1393,711` | `LORR_LNS_OBJECTIVE=2` (default), parallel |
| 3 | high | **flow-A* `exit(1)` при re-expansion**: flow-стоимость неконсистентна (накапливается по пути) → закрытый узел достижим дешевле → краш процесса | `causal_pibt/search.cpp:136-143` | ненулевой flow (после traj) на карте с альт-маршрутами (warehouse/rand) |
| 4 | high | **int overflow в op_flow/contraflow flow-A***: произведение flow-счётчиков ~1e11 > INT_MAX → UB, отрицательный flow → ломает порядок A* / провоцирует #3 | `causal_pibt/search.cpp:93,102,111; tfog_pibt/search.cpp:54-64` | ~10k агентов в коридоре (warehouse/iron) |
| 5 | high | **PEPIBTX: `available_op_depth_per_thread_` не инициализирован в ctor** (0 вместо −1) → гейт скипает все движущиеся ops → каждый агент WAIT → throughput 0 | `epibtx/pepibtx.hpp:45; pepibtx.cpp:350,629` | выбор `PlannerType::PEPIBTX` (standalone) |
| 6 | high | **MSEPIBTX early-target shortcut загрязнён addend'ами**: `dist=d` затем +op_weight/traffic/tflow (в EPIBTX-эталоне early-hit применяется ПОСЛЕДНИМ) → агент промахивается мимо цели на финальном шаге | `msepibtx/msepibtx.cpp:200-365` (vs `epibtx.cpp:788-801`) | любой `*_lambda > 0` в MSEPIBTX-линии |
| 7 | high | **TOPK lookahead joint-mode крадёт задачу**: занятый робот выигрывает `t` (`task_to_robot[t]=r`), но restore возвращает ему старую задачу → `t` ни в чьём desires → теряется на тик | `hungarian/topk_hungarian_greedy_scheduler.cpp:884-905` | `LORR_TOPK_HUNGARIAN_LOOKAHEAD_K>0` |
| 8 | high | **`recompute_counter` (function-local static) общий на инстансы** → фаза `dhm_recompute_every` рассинхронизируется при mixed DEFAULT/BACKGROUND | `topk_hungarian_greedy_scheduler.cpp:236-239` | `dhm_lambda>0` |

**Medium-корректность (следующая волна):** column-wrap FW на границе карты в PRIORITY_TPG MCP (искажает predicted_states, `executor_priority_tpg_policy.cpp:1070,1381`); `get_hm(.., target)` без валидации `target` → OOB/мусор в release-сборке (asserts стрипнуты) — **bridge** `bridge_state_convert.cpp:213`, **msepibtx** `msepibtx.cpp:174`; `run_tail_phase` task-done без `update_score` → утечка `cur_score` (`msepibtx.cpp:913`); EPIBTX_TICK double-`solve()` → deadlock-счётчики 2×/шаг (`planner_dispatch.cpp:896`); DynamicHM `reset()` не сбрасывает `graph_max_weight_` (`dynamic_heuristic_matrix.cpp:41`); LNS `destroy_repair` revert может уронить задачу (`lns_scheduler.cpp:1145`); causalPIBT без потолка рекурсии → stack overflow (`causal_pibt/pibt.cpp:91`).

---

## 🟠 P1 — производительность (hot-path / preprocess)

- **executor `predict_resolve`** — ~12 векторов + unordered_map на вызов, ×action_cost за boundary на флагмане (STEP). Scratch в член-класс/thread_local pool. `executor_priority_tpg_policy.cpp:621-710`. (high)
- **PIBT `get_paths`** — пересчитывает 3 пути и аллоцирует vector на каждый `get_*_path`; в sort-компараторе на каждое сравнение. `pibt/pibt.cpp:11-63`. (high)
- **HM `verify_all_reachable`** — полный walls-BFS на КАЖДУЮ из F строк даже в release (ASSERT стрипнут, но BFS исполняется) → O(F²) в preprocess. Обернуть в `#ifdef`. `heuristic_matrix.cpp:1389`. (high — проверить, реально ли DCE убирает)
- **`taken_cell(map_size)`** зануляется заново на каждом MCP subtick / next_command (iron 3.4M) → timestamp-схема. `executor_priority_tpg_policy.cpp:954,1311`. (med)
- **`temp_grid_from_shared_env`** пишет .map на диск + парсит обратно на КАЖДЫЙ plan-call (DEFAULT/TFOG/causal) → построить Grid один раз. `bridge_action_convert.cpp:54`. (med)
- **fresh-instance scheduler + sized-by-max-task_id** — буферы `task_metric/task_target` re-grow до max_task_id каждый тик (fulfill/iron). Remap task_id→компактный индекс. `topk_…:567`, все шедулеры. (med)
- Прочее (med): busy-wait spin-loop жжёт ядро у MT-worker (`executor_dispatch.cpp:4480`); `Randomizer::get(l,r)` строит distribution на вызов в LNS-цикле; `Matrix::fill` ручной цикл вместо `std::fill_n` (iron preprocess); DHM `penalty_by_cell(map_size)` realloc/recompute; parallel-LNS 30 полных копий состояния; `prepare_robots_and_task_pool` двойной O(N) проход.

---

## 🟢 P1 — фичи / идеи throughput (главный апсайд для соревнования)

- **MSEPIBTX/TICK smart_dist лишён dense-драйверов EPIBTX** (concave-compression, Dijkstra-DynamicHM, stuck-heatmap, congestion-EMA) — структурно уступает на dense/rand (90% скора). Портировать под флагами. Предусловие возврата MSEPIBTX_TICK. `msepibtx.cpp:159-366`. (high)
- **Tie-break-ы** (несколько мест, gate `*_RANDOM_ONLY`): PRIORITY_TPG `random_tie_break`/по прогрессу (реализован, default-off); EPIBT priority-ties (целочисленный HM-dist) блокируют взаимное вытеснение равноудалённых; EPIBTX op-tie по суммарному прогрессу на warehouse.
- **LNS: sideways/SA-приём** вместо чистого hill-climb (выход из локального оптимума на dense) — все 5 `consider()`. **WORST-pick по всему окну**, не по последнему шагу.
- **Scheduler: look-ahead кандидаты** (занятые роботы с remaining-dist) в пул LNS/Hungarian — беден матчинг на warehouse (~40 free/10k); **congestion-DHM в LNS** (готовая инфра, default-off); **per-mode `greedy_source_weight`** (w=1/2 лучше на orz/fulfill, флагман форсит 5); **warm-start Hungarian-потенциалов** (cold-start greedy-добивка на rand-A — регрессия #14).
- **executor predict**: `LORR_PREDICT_DELAY_PREFIX=-3` (E[remaining|age], готов, default-off) на delay-heavy картах; STEP→SYNC per-test gate расширить data-driven (fulfill-C SYNC +135%).
- **iron**: snake-flow GG невидим для scheduler/HM (BlockPDB walls-only) → встроить direction в BlockPDB-build либо partition-congestion-DHM.

---

## Сквозные темы (повторяются в нескольких областях)
1. **`default: return 0` / стрипнутый ASSERT маскируют баги** — LNS2 no-op (#1) дожил до дефолта именно так; `get_hm(target)` без проверки даёт OOB в release. Нужно fail-loud + валидация на входе.
2. **Hot-path аллокации** — scratch-векторы пересоздаются per-tick/per-agent/per-subtick почти везде (executor, scheduler, msepibtx, environment). Системно: член-буферы + reuse.
3. **int в flow/score-счётчиках** при ~10k агентов → overflow/потеря точности (causal flow-A*, EPIBT double-score epsilon). → int64.
4. **fresh-instance scheduler каждый тик** — теряет переиспользование буферов; sized-by-max-task_id вместо sized-by-count.
5. **Docstring'и ↔ config-дефолты разошлись** (LNS hpp vs config) — занижает восприятие severity багов выше.

## Покрытие
Все 11 областей. `epibt_core` — агент упал на socket-баге при machine-возврате, но `.md` записан (см. `epibt_core.md`, своя сводная таблица). `causal_family` в этот раз отработал (в прошлом refactor-audit падал).


---

# Часть 2 — полные находки по областям (как записали агенты-ревьюеры)



---

## ▼ Область: scheduler_lns

# Improvement audit — scheduler/lns

Область: `solution/src/scheduler/lns/` (`lns_scheduler.{hpp,cpp}`, `lns2_scheduler.{hpp,cpp}`).
Ревью на суть (баги/перф/фичи/риски), не чистота. Все находки верифицированы по коду.

Контекст, важный для severity:
- LNS scheduler default objective = **P95_SUM** (`config.hpp:1658` `objective_kind=2`).
- LNS2 scheduler default = **SINGLE + SOFT_MAKESPAN** (`config.hpp` l2m=0, l2o=5).
- `get_score()`/`cur_score` НЕ читается bridge'ем на выход — это **внутренняя метрика
  acceptance** для LNS-ходов (destroy_repair: `cur_score<old_score`; parallel push/pull:
  `local_score<best.cur_score`). Значит порча `cur_score` влияет на КАЧЕСТВО назначения
  (какие ходы принимаются), а в parallel-режиме и P95 — напрямую на accept/reject.
- Scheduler гоняется либо синхронно (planner-поток), либо на одном BACKGROUND worker-потоке
  (`scheduler_dispatch.cpp` AsyncScheduler, единственный поток, инстанс свежий на вызов) —
  гонок на static persistent-мапах НЕТ (один поток-владелец в любой момент). Не баг.

---

## BUGS / CORRECTNESS

### [HIGH] LNS2 default (SINGLE+SOFT_MAKESPAN): LNS-фаза — полный no-op
- **file:** `lns2_scheduler.cpp:1005-1052` (`delta_repl`/`delta_swap` в `lns_loop_single`),
  плюс `lns2_scheduler.cpp:357-369` (`compute_objective` SINGLE fallthrough),
  плюс `lns2_scheduler.cpp:149-167` (`single_score_contribution`).
- **что:** в `lns_loop_single` оба лямбда-delta (`delta_repl`, `delta_swap`) НЕ имеют ветки
  `case Lns2Objective::SOFT_MAKESPAN` → попадают в `default: return 0`. Acceptance требует
  `delta < best_delta`, а `best_delta` стартует с 0 → **ни один ход никогда не принимается**.
  После первого pass `!any_improvement` → `break`. То есть для дефолтного LNS2
  (SINGLE+SOFT_MAKESPAN) весь LNS local-search вырождается: остаётся только
  warm_start + initial_fill (Hungarian min-sum). Дополнительно `compute_objective()` в SINGLE
  не имеет SOFT_MAKESPAN-ветки → считает **P95-значение** (строки 357-369), а
  `single_score_contribution` для SOFT_MAKESPAN возвращает 0 → `cur_score` дезинформативен.
- **why:** SOFT_MAKESPAN = Σ_r L_r²; в SINGLE mode L_r = d(r,t) (K_r=1), т.е. эквивалент
  SUM_SQ. Но код не отображает это ни в delta, ни в compute_objective. Verified: enum
  `Lns2Objective` (hpp:66-78) содержит SOFT_MAKESPAN=5, config l2o=5 (дефолт), а switch'и его
  не покрывают. Это объясняет, почему «LNS2 SINGLE SOFT_MAKESPAN ~24496 vs LNS 24644» —
  LNS2 по сути Hungarian-initial без рефайнмента.
- **suggestion:** в SINGLE для SOFT_MAKESPAN считать как SUM_SQ: добавить
  `case SOFT_MAKESPAN:` рядом с `SUM_SQ` в обоих delta-лямбдах и в `compute_objective`
  (SINGLE-ветка) + в `single_score_contribution`. Либо явно запретить SOFT_MAKESPAN в SINGLE
  и форсить SUM_SQ. После фикса перемерить дефолт LNS2 (его текущий «победный» результат
  получен с inert LNS).

### [HIGH] P95_SUM: `pair_contribution` (raw d) рассинхронен с obj_delta (d−thr) → порча cur_score
- **file:** `lns_scheduler.cpp:84-96` (`pair_contribution`) vs `lns_scheduler.cpp:1374-1377`
  и `:1390-1393` (`obj_delta_swap`/`obj_delta_repl`); тот же рассинхрон в parallel:
  `:711` (`recompute_local_score`, raw d) vs `:760-765`/`:781-784` (`local_obj_delta_*`, d−thr).
- **что:** для P95_SUM `pair_contribution(d) = (d>thr)?d:0` (полное d), а delta-функции
  считают `contrib(d)=(d>thr)?d−thr:0`. `add/remove/recompute_cur_score` (и parallel
  `recompute_local_score`) живут в конвенции «raw d», а инкрементальные дельты ходов — в
  конвенции «d−thr». В пределах pass'а `recompute_cur_score()` (`:489`) сбрасывает score в
  raw-d, затем ходы добавляют (d−thr)-дельты → cur_score = смесь двух разных функционалов.
- **why:** P95_SUM — **дефолт LNS** (`config.hpp:1658`). В parallel-режиме (документированный
  win-конфиг LNS, threads>1) acceptance push/pull сравнивает `local_score < best.cur_score`
  (`:918`, `:931`, `:957`) → решения о принятии берутся по испорченной величине. В
  sequential-режиме при `destroy_max_iters>0` тот же `cur_score<old_score` (`:1138`).
  Сами per-move accept в loop'е используют корректную `best_delta<0`, поэтому output остаётся
  валидным, но island-сходимость и destroy_repair работают по мусорной метрике.
- **suggestion:** привести к одной конвенции. Проще всего — в `pair_contribution`/
  `recompute_local_score` для P95 тоже использовать `(d>thr)?d−thr:0` (как в delta). Тогда
  raw-d-recompute и delta согласованы, и `cur_score` = Σ(d−thr)+ по хвосту, монотонно
  сравнимо между воркерами.

### [MEDIUM] LNS2 MULTI MAKESPAN: cur_score используется и как «текущий max», и не поддерживается
- **file:** `lns2_scheduler.cpp:214-219` (`multi_score_delta_for_append` MAKESPAN читает
  `cur_score` как текущий max), `:276-282` (`multi_recompute_queue` НЕ обновляет cur_score
  для MAKESPAN), `:1193-1196` (recompute в начале `lns_loop_multi`).
- **что:** для MAKESPAN MULTI `cur_score` трактуется как «текущий максимум L_r». Но:
  (а) `warm_start_multi`/`initial_fill_multi` зовут `multi_append` ДО recompute (`:1195`),
  когда cur_score=0 (из update) → `max(0, L_new−0)=L_new` копится как сумма, а не max;
  (б) внутри `lns_loop_multi` ходы зовут `multi_remove_at`→`multi_recompute_queue`, который
  для MAKESPAN cur_score НЕ трогает, и `multi_append`, который через
  `multi_score_delta_for_append` добавляет `max(0,L_new−cur_score)`. Acceptance ходов —
  `cur_score < snap_score` (`:1335`) → сравнение частично-обновлённых величин.
- **why:** MAKESPAN не tracking-friendly (нужен max-heap/мультисет L_r), а код делает вид, что
  O(1) delta существует. При remove max может только упасть, но cur_score не уменьшается;
  при append берётся max от устаревшего cur_score. → accept/revert MAKESPAN MULTI неверны.
  MAKESPAN не дефолт, поэтому MEDIUM, но при включении (`LORR_LNS2_OBJECTIVE`) поведение
  некорректно.
- **suggestion:** для MAKESPAN держать явный мультисет/счётчик L_r (или просто
  `cur_score = compute_objective()` после каждого принятого хода — дорого, но корректно для
  отладки), либо задокументировать MAKESPAN MULTI как нерабочий и убрать из доступных.

### [LOW] LNS2 SINGLE: cur_score обновляется raw SUM-дельтой при не-SUM objective («approx»)
- **file:** `lns2_scheduler.cpp:1119` и `:1134` (помечено `// approx`).
- **что:** ход выбирается корректной `delta_repl`/`delta_swap` (по objective), но `cur_score`
  инкрементится `d_new−d_cur` (replacement) и `d12+d21−d_cur−d22` (swap) — это SUM-дельта,
  не дельта текущего objective (SUM_SQ/P95/MAKESPAN/SCT).
- **why:** в SINGLE acceptance внутри loop'а = `best_delta<0` (корректно), а `cur_score`
  не читается для accept (нет destroy_repair в LNS2) → влияет только на `stats.score_final`
  (репортинг). Поэтому LOW. Для P95 score_final ещё и в другой конвенции (см. HIGH выше).
- **suggestion:** инкрементить `cur_score += best_delta` (уже посчитанная objective-дельта),
  как сделано в `lns_scheduler.cpp:550`/`:564`. Тривиальный фикс, убирает «approx».

### [LOW] LNS sequential: stale dist в assigned_dist у swap-партнёра в пределах pass'а
- **file:** `lns_scheduler.cpp:563-573` (swap обновляет `assigned_dist[k]` для r, но не для r2);
  аналогично `lns2_scheduler.cpp:1129-1141`.
- **что:** при swap меняется `desires[r2]`, но если r2 присутствует в текущем top-K списке
  на позиции k'≠k, его `assigned_dist[k'].first` остаётся старым. Ранжирование/выбор worst
  в этом pass'е использует устаревший dist для r2.
- **why:** корректность сохранена — `t_cur=desires[r2]` читается свежим при обработке k'
  (`:507`/`:1079`), а task_to_robot/desires консистентны. Это только субоптимальный выбор
  worst-pair (качество поиска), не баг состояния. LOW.
- **suggestion:** при swap обновлять и `assigned_dist` партнёра (найти k' или пометить
  dirty). Эффект на throughput, вероятно, мал — мерить.

---

## PERF

### [MEDIUM] LNS2 MULTI: пересборка `edges` (все рёбра) каждый pass + `candidates` (все free_robots) на каждый worst edge
- **file:** `lns2_scheduler.cpp:1206-1212` (edges каждый pass), `:1259-1267` (candidates на
  каждый worst edge: цикл по всем free_robots + `partial_sort`).
- **что:** на каждом pass'е аллоцируется и заполняется `edges` (Σ|queue[r]| элементов), затем
  для каждого из `take` worst рёбер строится `candidates` размера |free_robots| с
  `partial_sort`. Итог за pass: O(M + take·N·log N) с аллокацией vector внутри inner-loop.
- **why:** N до 10000 (warehouse/iron), passes до max_iters=100000, take=swap_fraction(20).
  Это hot-path solve. Аллокация `candidates` (reserve(free_robots.size())) на КАЖДЫЙ worst
  edge = take аллокаций/pass. MULTI не дефолт, но при экспериментах душит бюджет.
- **suggestion:** вынести буферы `edges`/`candidates` из цикла (reuse, `clear()` вместо
  reallocation); кандидатов брать из заранее построенного per-tail kNN (как dp[r]), а не
  полным проходом по free_robots каждый раз.

### [MEDIUM] Parallel LNS: 30 полных копий desires/task_to_robot (N=robots) на воркер + копия на каждый push
- **file:** `lns_scheduler.cpp:686-687` (per-worker local copy), `:919-920` (push копирует
  оба вектора под мьютексом), `:932-934`/`:958-960` (pull копирует обратно).
- **что:** `lns_loop_parallel` поднимает `config.threads` (дефолт 30) воркеров, каждый держит
  `local_desires`/`local_task_to_robot` размера robots.size(); каждый успешный push копирует
  ОБА вектора в shared best под мьютексом, каждый pull — обратно. Для N=10000 это 30×
  20000-элементных копий в воркерах + копии на каждый accept-pass.
- **why:** на больших N (где LNS и так fallback'ит на greedy-initial) parallel-overhead
  огромен; readme уже фиксирует «#16 PARALLEL дал 6.389 (overhead 30 потоков на быстрых
  reschedule)». Корень — копирование полного состояния, а не дельт.
- **suggestion:** (а) гейтить число потоков по N (parallel только при малом N, где LNS реально
  включается); (б) пушить/пуллить ДЕЛЬТУ (список изменённых (r,t)) вместо полного вектора;
  (в) либо при N≥threshold форсить sequential `lns_loop`. Дёшево и снимает доказанный regress.

### [LOW] LNS sequential replacement: линейный `std::find` по unassigned_tasks на каждый accepted move
- **file:** `lns_scheduler.cpp:554` (и `lns2_scheduler.cpp:1123`).
- **что:** после accept replacement делается `std::find(unassigned_tasks…, best_t)` — O(U).
- **why:** U = |unassigned| может быть тысячи (warehouse: задач ≫ свободных роботов). На
  каждый accepted replacement — линейный проход. LNS гейтится на больших N, поэтому LOW, но
  при росте свободных роботов (reassign-режим) U растёт.
- **suggestion:** держать `task_pos_in_unassigned[t]` (индекс в векторе) для O(1)
  swap-remove, как в типичном LNS pool'е.

---

## FEATURES / IDEAS (throughput)

### [MEDIUM] Look-ahead кандидаты «скоро освободятся» в матрицу LNS (расширение пула)
- **file:** привязка — `lns_scheduler.cpp:402-421` (initial_fill_greedy: только free_robots),
  `update()` `:280-288` (free_robots = роботы без taken-задачи).
- **что:** пул назначения = только свободные роботы; занятые (almost-done) не участвуют. На
  warehouse свободных ~десятки на тысячи задач → матчинг беден. Идея уже есть в
  `readme/todo.md` («Look-ahead scheduling») — здесь конкретная привязка к LNS: добавить в
  `free_robots`/`dp` «виртуальных» кандидатов = занятые роботы с remaining-dist до их текущего
  таргета, со стоимостью `remaining + dist(end_node, task)`, выдавать им next-task в очередь.
- **why:** LNS — anytime, у него есть бюджет на больший пул; расширение домена напрямую
  улучшает min-sum/SCT. Это «расширение известного» (todo.md), новый угол — встроить как
  доп. строки dp с remaining-cost, а не отдельный второй проход.
- **suggestion:** прототип за флагом: top-K занятых по remaining-dist → строки в dp с
  source_node = task_end_node занятого и базовой стоимостью = remaining. Мерить на fulfill/orz.

### [LOW] Congestion-aware dist в LNS через готовый scheduler-DynamicHM
- **file:** `lns_scheduler.cpp:74-81` / `lns2_scheduler.cpp:78-88` (`get_dist` = sw·hm + metric,
  congestion-blind).
- **что:** оба LNS используют чистую `get_hm().get` — те же congestion-слепые метрики, что и
  у флагман-TOPK (см. todo.md «Large-map scheduler dispersion»). В проекте уже есть
  `get_scheduler_dynamic_hm()` (todo.md, реализован, default-off) — подключить `dyn_or_hm()`
  в `get_dist`/`get_dist_from` LNS аналогично TOPK.
- **why:** LNS на больших картах всё равно стартует с greedy-initial (как TOPK heap), значит
  страдает тем же чокпойнт-сгоном. Переиспользование готовой инфраструктуры — дёшево.
- **suggestion:** за флагом `LORR_LNS_DHM_LAMBDA` (default 0 → байт-в-байт), gate
  `*_RANDOM_ONLY`. Это extension известной DHM-линии на LNS.

---

## RISKS / TECH-DEBT

### [MEDIUM] Документация заголовков LNS противоречит дефолтам и поведению
- **file:** `lns_scheduler.hpp:46-47` («SWAP_FRACTION default 70») vs `config.hpp:1655`
  (`swap_fraction=10`); `lns_scheduler.hpp:144` (`source_weight=1` в коде поля, но docstring
  `:45` говорит «default 3»); `lns2_scheduler.hpp:52` («SWAP_FRACTION default 20» — совпадает,
  но `:50` MAX_ITERS и пр. — проверить). Также `lns_scheduler.hpp:158-160` про destroy_repair
  «-0.7%… отключаем», но это лишь часть картины.
- **что:** комментарии-дефолты в hpp разошлись с фактическими `kDefaults`. Источник правды —
  код (`config.hpp`), docstring'и врут (CLAUDE.md: «комментарии могут лгать»).
- **why:** агенты/ревьюеры, читающие hpp, получат неверную модель (например, «P95 не дефолт»,
  хотя дефолт именно P95). Это и привело бы к недооценке severity багов выше.
- **suggestion:** синхронизировать docstring'и hpp с `config.hpp` (sw=1, lns sf=10,
  objective=P95_SUM; lns2 SINGLE+SOFT_MAKESPAN), либо убрать конкретные числа из комментариев
  и сослаться на config.hpp.

### [LOW] Бесшумная порча/неполнота objective при добавлении нового enum-значения
- **file:** `lns2_scheduler.cpp` — множество `switch(objective)` с `default: return 0`
  (`:1025`, `:1049`, `:163`, `:251`, `:1315`).
- **что:** `default: return 0` (а не assert/fail) маскирует именно баг C: новый/непокрытый
  objective молча даёт нулевую дельту/contribution вместо громкого падения.
- **why:** при расширении enum (как было с SOFT_MAKESPAN) код «компилируется и работает», но
  LNS становится no-op без единого сигнала. CLAUDE.md требует «fail loud», а не тихий обход.
- **suggestion:** заменить `default: return 0` на `FAILED_ASSERT(...)` в delta/contribution
  путях (в DEBUG), либо покрыть все enum-значения явно и убрать default. Минимум — для
  SOFT_MAKESPAN (см. баг C).


---

## ▼ Область: scheduler_core

# Scheduler core — improvement audit

Область: `solution/src/scheduler/{greedy,hungarian,ssp,lns}/` + `scheduler_dispatch.cpp`.
Ревью 2026-06-15. Фокус: баги/корректность/перф/фичи (НЕ стиль/dead-code).

Флагман (verified `config.hpp:1610-1633`): `TOPK_HUNGARIAN_GREEDY` с
`source_weight=5, threshold=2000, k=100, lookahead_k=0, lookahead_pct=0,
queue_depth=1, lookahead_offset_weight=1, stability_bonus=0, dhm_lambda=0`.
То есть lookahead / queue-mode / congestion-DHM / stability — **весь default-off**,
но код активен под флагами (юзер хочет их оценивать → баги в них всплывут при включении).

Подтверждено по коду: `task_id` в LoRR **монотонно растёт за весь прогон**
(`src/TaskManager.cpp:199` `task_id++`), не переиспользуется. На 10k-тиков fulfill/iron
макс. живой task_id → десятки тысяч. Это влияет на размеры `task_to_robot/task_metric/
task_target` (sized by `max_task_id+1`).

---

## BUGS / CORRECTNESS

### [HIGH] Lookahead joint-mode: задача «забирается», но никем не выполняется → потеря throughput (а не выигрыш)
`topk_hungarian_greedy_scheduler.cpp:895-905` (+ `:886-893`, `build_lookahead_pool`).
Joint-mode lookahead (`is_lookahead==1`, активен при `lookahead_k>0 && queue_depth<2`)
добавляет занятого робота `r` в `free_robots`, он выигрывает задачу `t` в Hungarian/heap
(`add(r,t)` → `task_to_robot[t]=r`, `desires[r]=t`). Затем финальный fallback (`:884-893`)
ПРОПУСКАЕТ lookahead-роботов (`if (is_lookahead[r]) continue;`), а в конце (`:900-905`)
им принудительно возвращается `desires[r]=robots[r].task_id` (текущая taken-задача). В
итоге `t` остаётся с `task_to_robot[t]=r`, но `desires[r]=current` → задача `t` НЕ попадает
в `proposed_schedule` НИ для кого И не доступна свободному роботу в этом тике (она
«claimed» занятым). Комментарий `:896-899` это оправдывает («достанется ему же, когда
освободится»), НО claim не персистентен между тиками (инстанс пересоздаётся, `task_to_robot`
сбрасывается каждый `update()`), и в ЭТОТ тик задача потеряна для свободного робота, который
мог бы её взять прямо сейчас. Чистый эффект: каждый joint-lookahead агент «крадёт» одну
задачу из текущего раунда без компенсации. Срабатывает при `LORR_TOPK_HUNGARIAN_LOOKAHEAD_K>0`.
**why:** фича задумана как расширение пула, но реализация лишь блокирует задачи для
свободных роботов внутри тика, не давая их claimer'у (он держит старую задачу). На
дефиците свободных (~40/10000) это прямой минус.
**suggestion:** не убирать выигранную задачу у свободных — joint-lookahead должен лишь
ВЛИЯТЬ на выбор (через cost), но финально отдавать задачу свободному роботу, если он был
вторым кандидатом. Либо: при restore `desires[r]=current` сразу пере-раздать освободившуюся
`t` ближайшему незанятому роботу (второй проход fallback ПОСЛЕ restore, не до). Замерить
A/B `lookahead_k∈{0,50}` именно на этот эффект (assigned-count за тик).

### [HIGH] BACKGROUND seed congestion-цепочка task_metric читается на не-владельце через get_scheduler_dynamic_hm() — но в seed congestion off; реальный риск: recompute_counter общий, и `dhm_recompute_every`-амортизация ломается при чередовании DEFAULT/seed
`topk_hungarian_greedy_scheduler.cpp:236-239`. `static uint64_t recompute_counter`
— функционально-локальный static, общий для ВСЕХ вызовов/инстансов. В чистом DEFAULT(sync)
он увеличивается каждый тик (владелец). Но при `mode=BACKGROUND` владельцем DHM является
ТОЛЬКО фоновый worker (`scheduler_dispatch.cpp:492` `congestion_owner=true`), а seed-путь
(`:677`) — НЕ владелец → `recompute_congestion` выходит на `:198` до счётчика. Это ОК для
гонки. Но если конфиг переключают DEFAULT↔BACKGROUND в одном процессе (бенч-цикл), счётчик
накапливает состояние от обоих режимов и фаза `% dhm_recompute_every` рассинхронизируется с
реальным числом владельческих вызовов. Низкая уверенность что это реально кусает на eval
(один режим за процесс), но логически счётчик должен жить НА владельце-синглтоне DHM, не в
TOPK-инстансе. Активно лишь при `dhm_lambda>0`.
**why:** амортизация пересчёта привязана к глобальному счётчику вызовов get_impl, а не к
числу владельческих recompute → при смешанных режимах "раз в N" считается неверно.
**suggestion:** перенести counter в `DynamicHeuristicMatrix` (инкремент при владельческом
recompute) либо сделать членом и сбрасывать. Перепроверить, что в чистом BACKGROUND seed
никогда не доходит до counter (доходит только worker) — тогда формально баг лишь в mixed-run.

### [MEDIUM] LNS P95_SUM: `cur_score` (pair_contribution=raw d) рассогласован с применяемыми дельтами (contrib=d−thr) → принимаются «ухудшающие» ходы
`lns_scheduler.cpp:95` vs `:1374-1377` и `:1390-1393`. `pair_contribution(d)` для P95_SUM
возвращает СЫРОЕ `d` (если `d>thr`), а `obj_delta_swap`/`obj_delta_repl` считают вклад как
`contrib(d)=d−thr`. `cur_score` поддерживается через `pair_contribution` (add/remove,
recompute_cur_score), а в lns_loop принятие хода и инкремент `cur_score += best_delta`
используют `obj_delta_*` (d−thr-базис). Две несовместимые метрики на одном `cur_score`:
после первого же P95-хода `cur_score` дрейфует. `recompute_cur_score()` (`:99`, на смене p95)
пере-считывает в raw-базисе, но дельты внутри pass'а — в (d−thr)-базисе. Срабатывает при
`LORR_LNS_OBJECTIVE=2` (default 0).
**why:** mismatch базисов → `best_delta<0` (в d−thr) может соответствовать росту raw-суммы
→ acceptance-критерий и финальный score некорректны для P95_SUM.
**suggestion:** привести `pair_contribution` к тому же базису, что `obj_delta_*` (вернуть
`d>thr ? d−thr : 0`), ИЛИ наоборот. Параллельный путь (`lns_loop_parallel`,
`recompute_local_score` `:711`) использует raw `d` для P95 — там тот же конфликт, синхронизировать.
То же в LNS2 SINGLE (`lns2_scheduler.cpp` `single_score_contribution` P95 → 0 default-branch
vs `delta_repl/swap` P95 → d−thr): `cur_score` для P95 пересчитывается `compute_objective()`
каждый pass (`:985-989`), но внутри pass инкрементится approx `d_new−d_cur` (`:1119`) — тоже
несогласованно (mitigated by per-pass recompute, риск ниже).

### [MEDIUM] LNS destroy_repair revert может НЕ восстановить исходное назначение (silent drop задачи)
`lns_scheduler.cpp:1145-1156`. При revert: сначала снимаются ВСЕ `snap_robots` с
текущих desires, затем восстанавливается `snap_desires_save[i]`, НО под условием
`if (task_to_robot[t_old] != kNoRobot) continue;` (`:1153`). Если задача `t_old` после
destroy/repair оказалась назначена ДРУГОМУ роботу (Hungarian repair мог отдать её
другому snap-роботу, который НЕ был снят, т.к. снимаются только `snap_robots` с
`desires!=kNoTask` — а если repair дал ему dummy, он уже kNoTask)... сценарий узкий, но
`continue` молча оставляет `snap_robots[i]` БЕЗ задачи, хотя before-DR у него была. Т.к.
revert вызывается только при НЕ-улучшении, итоговый score «не хуже», но кол-во assigned
может УПАСТЬ → меньше задач в этом тике. Активно лишь при `LORR_LNS_DESTROY_MAX_ITERS>0`
(default 0). Уверенность средняя — нужен trace на реальном кейсе.
**why:** revert не атомарен относительно candidate_tasks=snap_tasks; при K≥2 Hungarian-
permutation внутри snap-домена обычно безопасна (комментарий `:1096-1098`), но safety-`continue`
при коллизии теряет назначение вместо форс-восстановления.
**suggestion:** revert должен ГАРАНТИРОВАННО вернуть snapshot: снять всё в snap-домене
(robots И tasks), потом восстановить точные пары `(snap_robots[i], snap_desires_save[i])`
без условных `continue` (snap_tasks ⊆ snap-домен по построению → коллизий быть не должно;
если есть — это инвариант-баг, надо ASSERT, не молчать).

### [LOW] `solve_topk_hungarian` step-4 fallback и step-3 могут оставить `task_to_robot` несогласованным после lookahead restore (только косметика, инстанс сбрасывается)
`topk_hungarian_greedy_scheduler.cpp:900-905`. После `desires[r]=robots[r].task_id` для
lookahead_pool, `task_to_robot[grabbed_t]` остаётся `=r`, но `desires[r]!=grabbed_t` →
инвариант `task_to_robot[desires[r]]==r` нарушен для пары (r, grabbed_t). `validate()`
(`:881`) вызывается ДО этого restore, поэтому ASSERT не ловит. Инстанс уничтожается после
get_impl → не влияет на следующий тик. Косметика + потенциальная ловушка для будущего кода,
который захочет читать `task_to_robot` после solve.
**why:** restore-петля не чистит `task_to_robot[grabbed]`.
**suggestion:** в restore-петле перед `desires[r]=...` делать `task_to_robot[old_desire]=kNoRobot`
если `old_desire!=robots[r].task_id`.

---

## PERFORMANCE

### [MEDIUM] `task_to_robot`/`task_metric`/`task_target` растут до max-живого-task_id и пересоздаются каждый тик (свежий инстанс) — O(max_task_id) на тик на больших картах
Все шедулеры, напр. `topk_hungarian_greedy_scheduler.cpp:567-602`, `greedy_scheduler.cpp:266-307`.
`task_id` монотонен (`TaskManager.cpp:199`); на fulfill-B (≈20k finished за 10k тиков) /
iron живой max task_id → десятки тысяч. Инстанс шедулера СВЕЖИЙ на каждый вызов
(`scheduler.hpp:14-18`, `make_scheduler`), поэтому `task_metric/task_target/task_to_robot`
начинаются пустыми и re-grow через `resize(t+1, …)` до max_task_id КАЖДЫЙ тик. В BACKGROUND
worker зовёт get() непрерывно → ещё чаще. Аллокация+zero ~50-90k×(4..8B) = сотни КБ/вызов
+ кэш-промахи при разреженном доступе (живых задач ≪ max_id).
**why:** sized-by-id вместо sized-by-count; fresh-instance убивает межтиковое
переиспользование буферов.
**suggestion:** маппить task_id→компактный индекс (0..|free_tasks|) через `unordered_map`
или dense-remap раз за update, хранить метрики по компактному индексу. Либо разрешить
шедулеру переиспользовать буферы между вызовами (instance-reuse для метрик-кэшей, при этом
сбрасывая per-tick state) — но это противоречит текущему «fresh instance» контракту, нужен
аккуратный рефактор. Перф-выигрыш растёт с throughput (именно на fulfill/iron — целевые карты).

### [MEDIUM] `prepare_robots_and_task_pool` строит `roll` (N×State) + полный обход task_pool КАЖДЫЙ вызов шедулера; в BACKGROUND это per-worker-iteration на снапшоте
`scheduler_dispatch.cpp:204-291`. Каждый вызов: `roll` размером N (10k на fulfill/iron) с
`planning_state`+`clamp` на агента, `fill_robots_from_roll`, затем `build_straple_task_pool`
(полный обход `env->task_pool`), затем ВТОРОЙ полный обход агентов для reconciliation
(`:239-277`). В BACKGROUND worker крутит это в цикле без TL → доминирующая стоимость, если
сам матчинг дёшев (n<threshold). На больших картах два O(N) прохода + O(|task_pool|).
**why:** вся подготовка повторяется каждую итерацию воркера, хотя env-снапшот меняется
инкрементально (несколько финишей/появлений за тик).
**suggestion:** в BACKGROUND кэшировать `roll`/robots между итерациями воркера и
обновлять только дельту (агенты, сменившие state); вынести reconciliation в один проход
с build_straple_task_pool. Замерить долю prepare в `solve_ms` (метрик нет — добавить таймер).

### [LOW] `solve_topk_hungarian`: `task_to_col` и `cost` аллоцируются на каждый Hungarian-solve; `seen_tasks` unordered_set в hot-build
`topk_hungarian_greedy_scheduler.cpp:702-745`. `task_to_col` size = `task_to_robot.size()`
(=max_task_id+1, см. выше) — заполняется `numeric_limits::max()` целиком, хотя реально
используется `m_prime` колонок. `seen_tasks` (unordered_set) на построении union top-K —
хеш-аллокации в горячем пути. Hungarian-режим только n<2000 (мелкие карты, max_id меньше),
поэтому влияние ограниченное, но на rand-A (N=1500, k=100 → union до 150k вставок) заметно.
**why:** dense-vector по id + хеш-сет вместо compact-remap.
**suggestion:** `task_to_col` размером `m_prime` через локальный remap; `seen_tasks` →
отсортировать кандидатов или `std::vector<char>` маркер по компактному индексу.

### [LOW] Congestion-greedy: `path_zones_between` вызывает `pos_to_zone` пошагово (per-cell) + `std::vector tmp` аллокация на каждый (r,t) в `get_congestion_penalty` и `stamp_path`
`congestion_greedy_scheduler.cpp:103-113, 138-140, 172-174`. Линейная интерполяция
прохода с `pos_to_zone` на КАЖДОМ шаге (max(|dr|,|dc|) итераций), `tmp` vector
аллоцируется заново в `get_congestion_penalty` (зовётся в heap-revalidation цикле solve —
потенциально O(pushes·path_len)) и в `stamp_path`. На больших картах путь длинный →
дорого. CONGESTION_GREEDY не во флагмане, но это reference-impl для «congestion-aware на
больших картах» (todo §главный апсайд) — стоит ускорить перед сабмитом.
**why:** per-cell zone-walk + per-call alloc в горячем revalidation-цикле.
**suggestion:** прединкрементировать только при смене зоны (уже частично), reuse `tmp`
буфер (member, clear не free), либо считать пройденные зоны через шаг zone_size (а не 1).

---

## FEATURES / IDEAS (throughput)

### [MEDIUM] Anytime-обрыв Hungarian теряет глобальность ровно там, где Hungarian полезен (rand-A/room/maze) — добивка greedy искажает min-sum
`topk_hungarian_greedy_scheduler.cpp:632-639, 758-808`. JV прерывается на границе строки
по TL; строки i..n идут в greedy-fallback. На cold-start (все агенты free, N=1500 rand-A) JV
O(n²·m') может не успеть в половину sync-бюджета → большая доля назначений фактически greedy,
а не оптимальный матчинг. Это объясняет известную регрессию #14 rand-A/room-A vs HUN.
**suggestion:** (а) поднять долю бюджета под Hungarian (сейчас DHM ест треть остатка ДО
solve, `:248-250`); (б) кэшировать `u/v`-потенциалы между тиками как warm-start JV (на
стабильном наборе кандидатов матрица меняется мало) — даст почти-инкрементальный Hungarian
и снимет cold-start цену; (в) для n чуть выше threshold пробовать zone-decomposed Hungarian
(todo §3) вместо чистого greedy.

### [MEDIUM] `source_weight=5` для greedy-режима больших карт (orz/fulfill/iron) — против исторического оптимума
`config.hpp:1619` + `improve.md:90-95` (w=2 лучше на orz/fulfill-C/room/maze; w=1 на
fulfill-A/B). Флагман форсит sw=5 ВЕЗДЕ, а именно большие карты идут через `solve_greedy_heap`
(`:876-879`), где sw напрямую правит порядок. Известно (todo §4 "дёшево, A/B"), но не закрыто:
стоит ввести отдельный `greedy_source_weight` для fallback-ветки (≠ Hungarian-ветка),
default тот же → reversible. Гейт по типу карты запрещён, но РЕЖИМНОЕ разделение
(Hungarian-ветка sw=5 / heap-ветка sw=1) — это один scheduler-класс с двумя cost-режимами,
не диспатч по map_type.
**why:** sw — это режимный параметр (improve.md «меняет режим, не интерполирует»); единое
значение проигрывает на обеих группах.
**suggestion:** добавить `TopkHungarianGreedyConfig::greedy_source_weight` (default = source_weight
→ байт-в-байт), использовать в `get_dist` когда `solve_greedy_heap`-режим. A/B {1,2,5} на orz+fulfill.

### [LOW] Greedy heap fallback не учитывает task_metric-хвост при тай-брейке — близкие задачи с длинным dropoff-плечом предпочитаются коротким
`*_scheduler.cpp get_dist`: `dist = sw·hm(r→wp0) + task_metric[t]`. На warehouse задача =
pickup→dropoff; `task_metric` (Σ wp_i→wp_{i+1}) добавляется линейно. Но при sw=5 первый
сегмент доминирует, и робот хватает близкий pickup с далёким dropoff вместо чуть дальнего
pickup с близким dropoff (меньшее суммарное время до ОСВОБОЖДЕНИЯ → выше throughput).
**suggestion:** эксперимент: для greedy-режима больших карт взвесить `task_metric` сильнее
(или sw=1, что то же относительно). Связано с предыдущим пунктом.

---

## RISKS / TECH DEBT

### [LOW] `kUnreachablePenalty=1e6` может быть МЕНЬШЕ реального dist на больших картах (orz/iron HM до миллионов) → «нет задачи» дешевле реальной задачи
`*_scheduler.cpp` (все), напр. `greedy_scheduler.cpp:35`, `topk:37`. Penalty за `t==kNoTask`
= 1'000'000. На iron/orz `hm` (клеток миллионы) × `source_weight` легко > 1e6. Тогда в
heap/Hungarian «оставить робота без задачи» (penalty 1e6) дешевле, чем дальняя реальная
задача (dist>1e6) → робот может остаться БЕЗ задачи, хотя задача есть. В greedy-heap это
менее критично (heap всё равно раздаёт по возрастанию реальных dist, penalty не в heap), НО
в Hungarian `kNoTask`-штраф напрямую конкурирует с реальными cost'ами через cur_score, а в
LNS `pair_contribution(kUnreachablePenalty)` задаёт «стоимость пустоты». При dist>1e6 LNS
будет считать назначение ХУЖЕ пустоты → может оставить незаназначенным.
**why:** магическая константа не масштабируется к диаметру карты; на больших HM пробивается.
**suggestion:** сделать penalty = функция от max-возможного dist (напр. `2·UINT32_MAX`-clamp
или `kUnreachablePenalty = большой относительно clamp'а`). Сейчас clamp реальных dist =
UINT32_MAX (≈4.3e9) ≫ 1e6 → реальная дальняя задача в greedy-heap всё равно обрабатывается,
но проверить LNS/Hungarian acceptance на orz (где это решает, назначать ли дальнюю задачу).

### [LOW] BACKGROUND apply: задача, которую worker назначил, но которую main-thread за это время «открыл» у ДРУГОГО владельца — about-to-open guard ловит по Manhattan, но guard=0 default → при reassign=ON возможны "task opened by other" ошибки
`scheduler_dispatch.cpp:587-634`. `bg_reassign_guard` default (config) и его влияние:
при `reassign_active && guard>0` не двигаем почти-открытые. Но guard основан на Manhattan по
ЖИВЫМ позициям на момент apply, а validate в main-thread происходит ПОЗЖЕ (после
нескольких simulator.move). Известный механизм (todo §E), guard=6 в combined-track config.
Риск: на S-track (reassign=0 по todo §1) не активно; при будущем включении reassign на больших
картах — проверить, что guard достаточен (lag-errors). Не баг, но хрупкое место с реальным
риском регрессии при смене дефолтов.
**suggestion:** добавить метрику counters "reassign applied / reassign rejected by validate"
в SchedulerDispatchMetrics для наблюдаемости перед включением reassign дефолтом.


---

## ▼ Область: causal_family

# Improvement audit — causal_pibt + pibt + tfog_pibt

Область: `solution/src/planner/causal_pibt/`, `pibt/`, `tfog_pibt/`.
Ревью 2026-06-15. Анализ только, код не менялся.

Контекст по диспетчеризации (verified):
- `pibt/PIBT` — `PlannerType::PIBT` (`planner_dispatch.cpp:1079`), single-step actions.
- `causal_pibt/CausalPIBT` — `PlannerType::CAUSAL_PIBT` и `PIBT_TF` (общий
  `g_causal_pibt`, ветка PIBT_TF включает Frank-Wolfe; `planner_dispatch.cpp:164,476`).
- `tfog_pibt/TfogPibtPlanner` — `TFOG_PIBT` (multi-step rollout,
  `planner_dispatch.cpp:218`); FW-фаза также используется `TFOG_EPIBT[X]`
  (`refresh_traffic_flow`, :338).

Все три семейства — **НЕ flagship** (флагман — EPIBTX/MSEPIBTX). Это
research/baseline планеры. Severity ниже выставлена с поправкой на это:
high = реальный crash/UB или грубая некорректность в коде, который РЕАЛЬНО
исполняется при выборе соответствующего planner'а.

---

## BUG / CORRECTNESS

### [HIGH] Гарантированный `exit(1)` при re-expansion закрытого узла в flow-A* (PIBT_TF / TFOG_*)
- **Файл:** `causal_pibt/search.cpp:136-143` (зеркало в `tfog_pibt/search.cpp` —
  там без exit, см. ниже).
- **Что:** `astar()` упорядочивает open по `cmp_less_of` =
  `op_flow + all_vertex_flow + (g+h)` (`search_node.cpp:94-109`). При попадании
  на УЖЕ ЗАКРЫТЫЙ узел с лучшим `re_of`-значением код печатает
  `"error in astar: re-expansion"` и делает `exit(1)`.
- **Why (по коду):** `op_flow` и `all_vertex_flow` накапливаются ПО ПУТИ
  (`search.cpp:102,104,111-112`): `op_flow += (flow[curr].d[d]+1)*flow[next].d[opp]`,
  `all_vertex_flow += (Σflow[next].d)/2`. Это НЕ consistent-эвристика: два разных
  пути в один и тот же узел дают разный накопленный flow-штраф. Узел может быть
  извлечён (закрыт) по «дорогому» по flow пути P1, а позже достижим по «дешёвому»
  P2 с меньшим total → `re(temp_node,*existing)` истинно на закрытом узле →
  `exit(1)`. Классический failure порядка с path-dependent (неконсистентной)
  стоимостью в open. `g` монотонна и `h` (HM/манхэттен) консистентна, но СУММА с
  flow-термами — нет.
- **Когда срабатывает:** при ненулевом `flow[]` (т.е. после того как несколько
  агентов добавили траектории), на карте с альтернативными маршрутами разной
  загрузки (warehouse-аисли, rand). Стартовый такт (flow=0) безопасен — отсюда
  не ловится в smoke на пустом flow.
- **Suggestion:** убрать `exit(1)`; разрешить re-expansion закрытого узла
  (re-open: снять `closed`, пересчитать, `open.push`) — стандартная обработка
  неконсистентной эвристики в weighted/flow-A*. Либо хранить `best_total` и
  пропускать, если хуже, без падения. Минимум — заменить `exit(1)` на re-open.

### [HIGH] Потенциальное переполнение `int` в накоплении `op_flow` flow-A* (PIBT_TF / TFOG_*)
- **Файл:** `causal_pibt/search.cpp:93,102,111`; то же `tfog_pibt/search.cpp:54-55,64`,
  поле `int contraflow`/`vertex_load` в `tfog_pibt/search_node.hpp:15-16`,
  `op_flow`/`all_vertex_flow` — `int` в `causal_pibt/search_node.hpp:14-15`.
- **Что:** `temp_op = (flow[curr].d[d]+1) * flow[next].d[opp]` — произведение двух
  счётчиков потока; `op_flow` суммирует это по всему пути (длина до диаметра карты).
- **Why (по коду):** `flow[cell].d[dir]` инкрементится по +1 за каждого агента,
  чья traj использует это ребро (`flow.cpp:add_traj`/`tfog flow.cpp:add_flow_for_path`).
  На warehouse/iron с ~10000 агентов, сходящихся в коридор, один счётчик ребра
  достигает тысяч. Произведение ~10^7..10^8 на ребро, сумма по пути длиной
  сотни-тысячи клеток → ~10^11, что **превышает INT_MAX (~2.1·10^9)**. Знаковое
  переполнение `int` — UB; на практике даёт отрицательный `op_flow` → ломается
  упорядочивание open и срабатывает re-expansion guard (см. находку выше) или
  выдаётся бессмысленный guide-path.
- **Suggestion:** `op_flow`/`all_vertex_flow`/`contraflow`/`vertex_load` и
  промежуточные `temp_op`/`total` сделать `int64_t`. Дешёвый фикс, снимает и UB,
  и часть re-expansion-падений.

### [MEDIUM] TFOG multi-step rollout игнорирует межагентные коллизии при симуляции (TFOG_PIBT)
- **Файл:** `tfog_pibt/planner.cpp:189-220` (`rollout_state`), вызывается из
  `simulate_one_step` (:292-299) внутри цикла `plan_multi_step` (:369-385).
- **Что:** между PIBT-итерациями rollout двигает КАЖДОГО агента по его действию
  через `rollout_state`, который проверяет ТОЛЬКО стену (`map[next]!=0`), но НЕ
  занятость клетки другими агентами. PIBT-проход (`run_pibt_step`) на step==0
  бесконфликтен, но реальный исполнитель добавляет delay'и/turning-задержки —
  агенты НЕ продвигаются синхронно как в rollout.
- **Why:** на step>0 предсказанное состояние расходится с реальным (та же
  природа divergence, что задокументирована для STEP-режима EPIBTX в `todo.md`
  §«STEP↔SYNC»). Для TFOG это усугубляется тем, что guide-path и priority
  фиксируются ОДИН раз в начале `plan_multi_step` (:357-361) и НЕ обновляются
  между rollout-шагами. Чем длиннее `min_plan_steps`, тем более stale хвост
  горизонта.
- **Suggestion:** либо ограничить горизонт TFOG (использовать только первые
  1-2 шага, остальное wait — как раньше делал `fill_plan_with_waits_after_first`),
  либо мерить деградацию throughput при больших `min_plan_steps` на dense.
  Это объясняет, почему TFOG проигрывает EPIBTX на warehouse. Низкий приоритет
  для самого TFOG (не flagship), но важно если кто-то возьмёт TFOG-guide в EPIBTX.

### [MEDIUM] `derive_action` для разворота на 180° крутит всегда CW; нет выбора кратчайшего поворота (TFOG_PIBT, CAUSAL_PIBT)
- **Файл:** `tfog_pibt/pibt.cpp:119-140` (`derive_action`), `causal_pibt/pibt.cpp:105-136`
  (`getAction`).
- **Что:** при `direction == (orientation+2)%4` (разворот на 180°) обе функции
  безусловно возвращают `ROTATE` (CW). За 2 такта агент развернётся (ROTATE,
  ROTATE) — корректно по числу тиков, но направление поворота фиксировано CW и
  не выбирается с учётом того, кому агент мешает / куда выгоднее повернуться.
- **Why:** для 180° CW и CCW эквивалентны по стоимости (2 поворота), так что это
  НЕ баг корректности. Но: `getAction`/`derive_action` вызываются ОДИН раз за
  такт и определяют только первый поворот; между тиками `next_loc` может
  пересчитаться, и агент может «передумать» на полпути разворота — это уже
  существующее поведение DCR-машины. Помечаю как риск/мелочь, не как баг.
- **Suggestion:** опционально выбирать сторону разворота так, чтобы освободить
  клетку позади (анти-deadlock эвристика). Низкий приоритет.

### [LOW] `get_d` возвращает 3 (NORTH) для `diff` вне {±1, ±cols} (включая diff==0)
- **Файл:** `causal_pibt/utils.cpp:8-13`.
- **Что:** `get_d(diff)` = `diff==1?0 : diff==-1?2 : diff==cols?1 : 3`. Для любого
  другого `diff` (в т.ч. `diff==0` — wait/self, или невалидный диагональный
  переход) молча возвращает 3.
- **Why (по коду):** в `add_traj`/`remove_traj` (`flow.cpp:26-29,46-49`) `d` берётся
  от `loc-prev_loc` соседних точек траектории — там diff всегда валиден (соседи).
  В `astar` (`search.cpp:81`) — тоже валидные соседи. Так что в текущих
  вызовах diff∈{±1,±cols} гарантирован соседством, и баг латентен. Но функция
  хрупкая: нет assert/обработки diff==0, любой будущий вызов на не-соседней паре
  тихо испортит flow-индекс (запишет в d=3/NORTH).
- **Suggestion:** добавить `assert` на валидность diff или явный возврат
  sentinel (-1) для невалидного diff, как сделано в `tfog grid.cpp:direction_of`
  (он корректно возвращает -1). Привести `causal get_d` к тому же контракту.

---

## PERF

### [HIGH] PIBT (pibt/): `get_paths` пересчитывается и аллоцирует вектор на каждый вызов get_nodes/poses/edges; в hot-path вызывается многократно
- **Файл:** `pibt/pibt.cpp:11-63`. `get_paths` строит 3 `std::array` (rotation-walk
  + forward) и возвращает их в `std::vector<std::array<uint32_t,3>>` (heap-аллок).
  `get_nodes_path`/`get_poses_path`/`get_edges_path` (:53-63) каждый зовёт
  `get_paths(...)[k]` — т.е. **считают все 3 пути и аллоцируют вектор, отдают один**.
- **Why (по коду):**
  - `add_path` (:65-85) зовёт `get_poses_path` + `get_edges_path` → **2 полных
    `get_paths`** (2 rotation-walk + 2 vector-аллока) на каждый add.
  - `remove_path` (:87-106) — то же, 2 `get_paths`.
  - `get_used` (:108-135) — `get_poses_path` + `get_edges_path` → ещё 2.
  - `build` (:152-154) внутри `std::sort`-компаратора зовёт `get_nodes_path(r,lhs)`
    и `get_nodes_path(r,rhs)` — **по 2 `get_paths` на каждое сравнение** (хоть и
    на 4 элементах).
  - Конструктор (:212-214) делает `add_path` для ВСЕХ роботов на старте каждого
    PIBT-инстанса, а инстанс создаётся заново каждый planning-call
    (`planner_dispatch.cpp:1079`).
  Итого на один `build` шаг — десятки `get_paths`, каждый с heap-аллокацией
  3-элементного вектора. На 10k агентов это сотни тысяч аллокаций/такт.
- **Suggestion:** (1) `get_paths` возвращать через out-параметры/`std::tuple` без
  вектора, либо `struct { array nodes, poses, edges; }` (без heap). (2) Кешировать
  результат на `(r, desired)` в рамках одного `solve()` — desired меняется редко.
  (3) Не пересчитывать все 3 массива, когда нужен один. Ожидаемо кратное ускорение
  PIBT-планера. (Этот planner не flagship, но дёшево и чисто.)

### [MEDIUM] causal/tfog PIBT: аллокация `std::vector` кандидатов на каждый (рекурсивный) вызов
- **Файл:** `causal_pibt/pibt.cpp:39-40` (`std::vector<int> neighbors;
  std::vector<PIBT_C> successors;` в `causalPIBT`), `tfog_pibt/pibt.cpp:85`
  (`std::vector<PibtCandidate> candidates;` в `run_causal_pibt`,
  `enumerate_candidates` делает `candidates.clear()` но вектор всё равно создаётся
  заново у caller'а на каждый вызов).
- **Why:** `causalPIBT`/`run_causal_pibt` вызывается на каждого агента и
  РЕКУРСИВНО по swap-цепи (до `kPibtMaxRecursionDepth=4096`). Каждый вызов
  аллоцирует 1-2 маленьких вектора (≤5 элементов) + сортирует. На 10k агентов ×
  rollout-шаги (tfog) — заметный аллокационный трафик в hot-path.
- **Suggestion:** переиспользовать thread-local/scratch-буфер фиксированного
  размера 5 (`std::array<PIBT_C,5>` + count), либо передавать reusable-вектор
  через контекст (`PibtContext` уже есть в tfog — добавить туда scratch). Соседей
  максимум 4 + wait = 5, размер известен статически.

### [MEDIUM] tfog `get_nodes_path`-эквивалент отсутствует, но `PathDistanceTable::probe` лениво BFS-ит на каждый guide-heuristic; повторные probe при росте deviation
- **Файл:** `tfog_pibt/path_distance.cpp:33-63` (`probe`), вызывается из
  `compute_guide_heuristic` (`tfog_pibt/pibt.cpp:14-24`) для КАЖДОГО кандидата
  каждого агента каждого rollout-шага.
- **Why (по коду):** `probe` инкрементально расширяет BFS от точек guide-path до
  тех пор, пока `source` не покрыт. Если агент далеко от своего русла, BFS-фронт
  большой; кеш (`label_`) сбрасывается при каждом `rebuild_from_path`
  (:14-31, `label_++`). После Frank-Wolfe (который перестраивает trajs) все
  path_dist-таблицы инвалидируются → первые probe каждого агента на новом такте
  заново разворачивают BFS. На dense это значимая доля времени PIBT-фазы.
- **Suggestion:** замерить долю времени в `probe` (счётчик расширений). Если
  велика — ограничить радиус BFS (cap dist_to_path) с fallback на HM, либо считать
  guide-heuristic только когда агент близко к руслу, иначе сразу HM. Гипотеза,
  нужен профиль.

### [LOW] `frank_wolfe` (causal): крутит фикс-цикл по `replan_order` без проверки бюджета внутри itera-тяжёлого `update_traj`
- **Файл:** `causal_pibt/flow.cpp:88-100`. Цикл `while (now < timelimit)` берёт
  `index = count % num_agents`, зовёт `remove_traj` + `update_traj` (полный A*).
  Бюджет проверяется только МЕЖДУ агентами.
- **Why:** один `update_traj` = полный flow-A* до цели (`search.cpp astar`), на
  большой карте это миллисекунды; проверка `now<timelimit` стоит на входе в
  итерацию, так что можно перебрать дедлайн на стоимость одного A*. Плюс
  `count % num_agents` после полного прохода начинает реплан тех же агентов в том
  же порядке (deviation не пересчитывается внутри FW) — поздние итерации реплэнят
  уже хорошо лежащих агентов. Не баг, но бюджет тратится неоптимально.
- **Suggestion:** периодически (раз в N) пересчитывать `update_fw_metrics` для
  свежего порядка, либо рандомизировать индекс. Низкий приоритет (PIBT_TF
  отключён дефолтом).

---

## FEATURE / IDEA (throughput)

### [LOW] tfog flow-A*: tie-break только по смене направления; нет HM-tie-break как в EPIBTX
- **Файл:** `tfog_pibt/search_node.hpp:45-62` (`SearchNodeOrdering`),
  `tfog_pibt/search.cpp:51` (`tie_score`).
- **Идея:** guide-path A* при равном total ломает ничью по `g` (длиннее путь
  вперёд) и `tie_score` (смена направления). Можно добавить лёгкий congestion-/
  HM-tie-break, чтобы guide-path заранее обходил исторически забитые клетки
  (есть `movement_heatmap`, см. `todo.md` DynamicHM). Это локально для TFOG.
- Расширение известного (DynamicHM/tflow) под новым углом: применить heatmap
  не как REPLACE-дистанцию, а как tie-break в flow-A*. Низкий риск, default-off.

### [LOW] Объединить три семейства PIBT в одно ядро (техдолг → меньше расхождений)
- **Файл:** `causal_pibt/pibt.cpp` (`causalPIBT`) и `tfog_pibt/pibt.cpp`
  (`run_causal_pibt`) — почти идентичная логика causal-PIBT с backtracking,
  но разные мелкие контракты: tfog добавил явный `depth`-limit
  (`kPibtMaxRecursionDepth`, `tfog pibt.hpp:31`), а `causal causalPIBT` рекурсию
  НЕ ограничивает (`causal_pibt/pibt.cpp:91`) → теоретический stack-overflow на
  патологической swap-цепи в CAUSAL_PIBT/PIBT_TF (на 10k агентов цепь обычно <50,
  но гарантии нет). 
- **Why:** расхождение контрактов — источник будущих багов; tfog уже исправил
  то, что в causal осталось как риск.
- **Suggestion:** портировать depth-limit из tfog в `causal causalPIBT` (дешёвый
  анти-overflow guard), либо объединить реализации. Помечено как risk ниже тоже.

---

## RISK / техдолг

### [MEDIUM] `causal causalPIBT` без потолка глубины рекурсии — риск stack overflow (CAUSAL_PIBT / PIBT_TF)
- **Файл:** `causal_pibt/pibt.cpp:91` — `causalPIBT(lower_id, curr_id, ...)`
  рекурсия по swap-цепи без depth-параметра/лимита (в отличие от tfog-версии,
  где `kPibtMaxRecursionDepth=4096`, `tfog pibt.cpp:73-77`).
- **Why:** длина цепи = число вытесняемых агентов; в худшем случае ~num_agents
  (10k) кадров стека рекурсии. Каждый кадр держит локальные `std::vector neighbors,
  successors`. Глубокая цепь на dense → переполнение стека/большой расход.
- **Suggestion:** добавить `int depth` и потолок, как в tfog. Дёшево, снимает
  worst-case crash.

### [LOW] `init_dist_2_path` assert на дубликаты клеток в guide-path может падать (DEBUG)
- **Файл:** `causal_pibt/heuristics.cpp:100` —
  `assert(dp.dist2path[p].label != dp.label || dp.dist2path[p].cost == MAX_TIMESTEP)`.
- **Why:** guide-path из flow-A* теоретически не должен содержать повторов
  (A* по closed-set не возвращается в узел), так что assert обычно держится.
  Но если когда-нибудь path построится с дублем клетки (напр. из-за re-open после
  фикса re-expansion выше), assert упадёт в DEBUG. Связка с фиксом #1 — учесть.
- **Suggestion:** при фиксе re-expansion проверить, что traj не получает дублей;
  либо смягчить assert.

### [LOW] Неиспользуемый тип `Int2` и поле `count` в causal — мелкий шум (не для этого аудита, но рядом с логикой)
- **Файл:** `causal_pibt/types.hpp:28-30` (`struct Int2` нигде не используется),
  `causal_pibt/planner.cpp:86,94` (`count` инкрементится, не читается).
- Помечено как наблюдение; чистота — зона refactor_audit, не дублирую подробно.

---

## Сводка приоритетов
1. **search.cpp re-expansion `exit(1)` + int-overflow op_flow** (HIGH, crash/UB на
   PIBT_TF/TFOG_* при ненулевом flow на больших картах) — оба чинятся вместе:
   int64 + re-open вместо exit.
2. **PIBT get_paths аллокации** (HIGH perf, дёшево) — out-param/struct + кеш.
3. **causal causalPIBT depth-limit** (MEDIUM risk) — портировать из tfog.
4. **TFOG rollout без коллизий** (MEDIUM) — объясняет TFOG-проигрыш на warehouse;
   ограничить горизонт/мерить.


---

## ▼ Область: epibtx

# EPIBTX improvement audit — area `planner/epibtx`

> Ревью senior C++ (2026-06-15). Фокус: баги/корректность, perf hot-path, throughput-идеи,
> риски. НЕ стиль/dead-code (покрыто refactor_audit). Каждая находка верифицирована по коду.
> Флагман (verified config.hpp:1280..1524): `EPIBTX_LNS`, mode=STEP, depth=3, revisit=10,
> dijkstra_lambda=6 (REPLACE, random_only=false → ВСЕ карты кроме IRON), robot_power_exp=3.0,
> op_inherit=true, multi_conflict=false, bargaining=false, solve_passes=4 (читается в executor,
> НЕ в epibtx.cpp). Живые hot-path файлы: epibtx.cpp (EPIBTX::solve + build/build_impl +
> get_smart_dist_IMPL), epibtx_lns.cpp (LNS-цикл). PEPIBTX_LNS2 — недавний сабмит-вариант.

---

## BUG / CORRECTNESS

### [HIGH] PEPIBTX standalone: `available_op_depth_per_thread_` не инициализирован в ctor → все агенты WAIT
- **Файлы:** `pepibtx.hpp:45`, `pepibtx.cpp:629-676` (ctor), `pepibtx.cpp:350` (gate), `pepibtx.cpp:870-896` (solve), `planner_dispatch.cpp:916-918` (dispatch).
- **Что:** `std::array<uint32_t, kMaxThreads> available_op_depth_per_thread_{}` zero-init'ится в 0.
  Конструктор PEPIBTX (pepibtx.cpp:629) НЕ выставляет это поле в `-1` (unlimited). Только `clear()`
  (pepibtx.cpp:794) делает это. `build_impl` (pepibtx.cpp:350) гейтит:
  `if (get_operation_depth(desired) > available_op_depth_per_thread_[thread_idx]) continue;`.
  При значении 0 это `depth > 0` → пропускает ЛЮБУЮ операцию с движением (depth≥1), остаётся
  только WWW (op 0, depth=0).
- **Почему/при каком входе:** `PlannerType::PEPIBTX` диспатчится в planner_dispatch.cpp:916 как
  `straple::PEPIBTX solver(...); solver.solve_parallel(...)` — **свежий ctor → solve_parallel
  БЕЗ clear()**. Внутри solve_parallel оба пути (`solve_one_cluster→build→build_impl` и fallback
  `solve()→build→build_impl`) видят `available_op_depth==0` → все ops с движением скипаются →
  каждый агент получает WAIT → throughput 0. Sanity-check «>50% без F-ops» (pepibtx.cpp:1239)
  смотрит `enabled_ops_` (DSU), не available_op_depth → НЕ ловит это. Асимметрия: EPIBTX корректен,
  т.к. `available_operation_depth = -1` в дефолте поля (epibtx.hpp:67).
- **Уверенность:** высокая (код прослежен end-to-end, поле zero-init, ctor не трогает, gate
  безусловный). PEPIBTX — реальный selectable planner (info.cpp:62,104: parse "PEPIBTX").
  Не флагман, но при выборе/свипе даёт молчаливый 0-throughput.
- **Fix:** в ctor PEPIBTX (после init или в инициализаторе) выставить
  `available_op_depth_per_thread_.fill(static_cast<uint32_t>(-1));` (как делает clear()). Либо
  заинициализировать массив дефолтом `-1` в объявлении (pepibtx.hpp:45):
  `available_op_depth_per_thread_{} → инициализатор всех элементов -1` (через ctor `.fill()` надёжнее).

### [LOW] PEPIBTX_LNS2: read-set не валидируется на commit (optimistic-concurrency gap)
- **Файлы:** `pepibtx_lns2.cpp:464-498` (commit_chain), `:88-114` (ChainOverlay::touch), `:319-324` (chain_consider).
- **Что:** `commit_chain` валидирует ТОЛЬКО слоты write-set (где `cur_value != base_value`,
  :469 `continue`), проверяя что shared==base. Слоты, которые цепочка лишь ЧИТАЛА (cur==base,
  pure read), в `touched_indices` присутствуют (touch добавляет каждый ключ, :111), но в
  валидации пропускаются. Решение accept/reject (`chain_consider`, score_delta) могло быть
  принято на устаревшем чтении слота, изменённого параллельным worker'ом после probe.
- **Почему:** при concurrent commit worker A читает slot X (база), решает skip-op или
  push-decision, тем временем worker C коммитит X. A коммитит цепочку, чей accept-вывод опирался
  на stale X. **НЕ корраптит таблицу резерваций** (все фактические записи валидируются под
  mutex против текущего shared → структурный инвариант «один владелец на слот» держится), но
  committed score / выбор цепочки может быть субоптимален относительно believed.
- **Уверенность:** низкая что это *корректностный* баг (таблица консистентна; score — эвристика,
  не инвариант). Активно только в PEPIBTX_LNS2 (SYNC/MT-сабмит), не в single-thread флагмане.
- **Fix (если шипить MT):** добавить в commit_chain валидацию read-only слотов
  (`cur==base` → тоже проверить `shared==base`, иначе abort). Стоимость — лишний проход по
  touched, но снимает stale-accept.

### [LOW/RISK] `get_smart_dist_IMPL` читает `get_dynamic_hm().get()` из параллельного init-воркера — потенциальная гонка с recompute
- **Файлы:** `epibtx.cpp:628-642` (read dyn), `epibtx.cpp:2456-2477` (init_smart_dist_dp параллельный worker), recompute живёт в `environment/dynamic_heuristic_matrix` + `async_step_planner`.
- **Что:** init_smart_dist_dp запускает N-агентов чанками по `config.threads` потокам; каждый
  зовёт `get_smart_dist_IMPL` → `get_dynamic_hm().get(path.back(), target)` (чтение `rows_`).
  Если dijkstra-recompute (на worker'е) пишет `rows_` конкурентно с этими чтениями — data race.
- **Почему:** TODO.md (dynamic_hm) сам отмечает «benign-гонка … private snapshot при ship».
  Синхронизация (ready()-gate, double-buffer) реализована в dynamic_heuristic_matrix (вне области
  epibtx) — нужно проверить там, что recompute и эти чтения не пересекаются по времени.
  В области epibtx read-сайт корректен при условии корректного gate в dynamic_hm.
- **Уверенность:** низкая (синхронизация — в смежном модуле; помечено в TODO как known). Привожу
  как cross-boundary риск read-сайта, требует проверки dynamic_hm thread-model.

---

## PERF

### [LOW] `init_smart_dist_dp` пересчитывает всю N×|ops| матрицу каждый boundary (расширение известного)
- **Файлы:** `epibtx.cpp:2437-2478` (вызов в clear() :2622, ctor :2387).
- **Что:** clear() безусловно зовёт `init_smart_dist_dp` → O(N×|ops|×depth) для всех агентов
  каждый тик-boundary, хотя у большинства агентов pos/target не сменились между boundary.
- **Почему:** для tick-stable агентов (тот же node + тот же target + та же congestion-эпоха)
  `smart_dist_dp[r]` идентична прошлой. На iron/fulfill (N=10k, |ops|~tens) это доминирующая
  init-стоимость каждый boundary.
- **Угол (не дубликат backlog agent-7 #3 «кэш предпосчёта»):** инвалидировать строку
  `smart_dist_dp[r]` только при смене (robots[r].node, robots[r].target) И bump congestion/dyn-
  эпохи; иначе reuse прошлой. Ключ дешёвый (пара uint + epoch counter). dijkstra REPLACE
  усложняет (dyn меняется при recompute) → гейтить reuse флагом «dyn не пересчитан с прошлого clear».
- **Уверенность:** средняя (стоимость реальна и видна в phase_init_smart_dist_us_ диагностике);
  выигрыш зависит от доли tick-stable агентов. Под флагом, default-off.

### [LOW] `recompute_order_and_power`: per-boundary alloc + 2-3 stable_sort на N
- **Файлы:** `epibtx.cpp:1991-2065` (вызов в clear() :2619).
- **Что:** каждый clear() аллоцирует свежий `std::vector<int32_t> weight(N)` (:1998) и делает
  до 3× `std::stable_sort` по N (:1994 order-by-priority, :2030 order-by-power, опц. :2053 stuck).
  Для iron N=10k — ~3×10k·log сравнений + 40KB alloc/free на тик.
- **Почему:** `weight` можно держать членом-вектором (resize, capacity retained). Две сортировки
  по priority и по power: первая (:1994) нужна лишь для вычисления weight[r]; можно совместить
  (отсортировать один раз, заполнить power, затем финальная сортировка по power) — экономит одну
  N-сортировку. stuck-сортировка env-gated.
- **Уверенность:** средняя (микро, но per-tick на больших картах). Читаемость не страдает.

---

## RISK / FRAGILITY

### [MEDIUM] Жёсткая связка `validate_path` (только `poses_path[0]>0`) с all-or-nothing занулением пути
- **Файлы:** `epibtx.cpp:511-516` (validate_path), `operations_map.cpp:8-35` (get_paths).
- **Что:** validate_path проверяет ТОЛЬКО первый шаг (`get_poses_path(node,desired)[0] > 0`).
  Это корректно ровно потому, что `get_paths` при off-grid на ЛЮБОЙ глубине зануляет ВЕСЬ путь
  (operations_map.cpp:22-24 `return {Path(0)...}`). Т.е. валидность по [0] эквивалентна
  валидности всего пути ТОЛЬКО при этом инварианте.
- **Почему риск:** если кто-то изменит get_paths на per-step зануление (частичный путь до off-grid),
  validate_path начнёт пропускать ops с валидным [0], но off-grid позже → add_path/get_used
  пройдут по нулевым slot'ам (their `to_pos==0` skip это маскирует, но `path.back()` в
  get_smart_dist_IMPL станет 0 → `get_hm().get(0, target)` = мусорная дистанция). Хрупкий
  неявный контракт между двумя файлами без явной защиты.
- **Fix:** добавить комментарий-инвариант в validate_path ИЛИ проверять `poses_path.back()>0`
  тоже (дёшево, делает корректность локальной, не зависящей от get_paths).

### [LOW] `stuck_f_in_delay_` / cleanup зависит от порядка «cleanup ДО desires=initial_seed_» и от того что skipped-F desires не переписан
- **Файлы:** `epibtx.cpp:2547-2650` (clear), `:2098-2122` (cleanup stuck-F branch), `:2287-2300` (init Pass1 stuck-F).
- **Что:** cleanup_used_via_prev_paths (clear :2554, ДО `desires=initial_seed_` :2611) для stuck-F
  агента выводит next_cell из `get_poses_path(prev_node, desires[r])` где desires[r] = финальный
  прошлого тика. Корректно сейчас (skipped-F агент держит F-op в desires, build его не трогает),
  но три невидимо-связанных факта (порядок строк в clear; stuck_f флаг живёт между тиками и
  ресетится только в init_seed_desires; skipped build-skip) должны совпасть, иначе утечка/
  ASSERT в used_pos/used_edge.
- **Уверенность:** низкая что это активный баг (прослежено — консистентно). Это техдолг-хрупкость:
  любой рефактор порядка в clear() или ресета stuck_f_in_delay_ ломает cleanup молча.

---

## FEATURE / THROUGHPUT (привязка к коду; новые углы, не из backlog)

### [MEDIUM] Tie-break по длине op при равном compressed-dist — «двинуть дальше» в заторе
- **Файл:** `epibtx.cpp:1075-1077` (финальный `dist = dist*ops_size - desired`).
- **Идея:** сейчас под-tie-break = `-desired` (детерминизм по индексу op). На WAREHOUSE
  компрессия OFF (dist_compress_random_only=true) → много op-ничьих по raw dist на длинных
  коридорах. Добавить мягкий бонус за число F в op в пределах одного dist-уровня (как gait_tiebreak
  делает для походки, но проще: предпочесть op, продвигающий агента ДАЛЬШЕ к цели за горизонт)
  → меньше «недо-шагов» в очереди. Отличается от gait_tiebreak (тот про leading-F vs rotate/wait,
  не про суммарный прогресс). Под флагом, gate `*_RANDOM_ONLY` инверсно (warehouse/open).
- **Уверенность:** гипотеза (нужен A/B). Дёшево, reversible.

### [LOW] `block_penalty` / congestion-в-scoring уже есть, но dijkstra REPLACE их дублирует на open-картах — консолидировать сигнал
- **Файлы:** `epibtx.cpp:601-645` (dijkstra), `:918-1019` (block_penalty, env-only), `:646-728` (congestion/stuck).
- **Наблюдение:** четыре разных congestion-механизма (dijkstra REPLACE, congestion_lambda EMA,
  stuck movement-heatmap, block_penalty) живут в одном get_smart_dist_IMPL, каждый со своим
  λ/gate. dijkstra REPLACE (live, λ=6) уже даёт route-aware congestion на всех картах кроме iron.
  block_penalty (env-only, default off) и congestion_lambda (off) теперь во многом перекрываются
  с dyn. Риск двойного учёта при их включении поверх dijkstra. Идея: при `dijkstra_lambda>0`
  авто-приглушать перекрывающиеся аддитивы (или явно задокументировать несовместимость) —
  снимает грабли будущих свипов и упрощает hot-path (меньше веток в самой горячей функции).
- **Уверенность:** низкая (наблюдение по структуре, не замер). Перф-плюс от меньшего числа веток
  в get_smart_dist_IMPL — маргинален.


---

## ▼ Область: msepibtx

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


---

## ▼ Область: executor

# Improvement audit — executor (dispatch + policies)

Область: `solution/src/executor/`. Ревью 2026-06-15. Флагман: `ExecutorType::PRIORITY_TPG`
(`config.hpp kDefaults.executor.type`) + planner EPIBTX в `PlannerMode::STEP` (async worker).
Все находки верифицированы по коду (тело функции + вызовы). Severity — по влиянию на
корректность / throughput. Внутри секций — по убыванию severity.

NB: чистота (dead-code/стиль/дубликаты) НЕ рассматривается — покрыта refactor_audit.

---

## BUGS / CORRECTNESS

### [correctness][medium] Column-wrap при FW на правой/левой границе карты не отсекается до финализатора (PRIORITY_TPG)
`executor_priority_tpg_policy.cpp:1381` (next_command) и `:1070` (MCP в process_new_plan):
`next_loc = curr_loc + moves[curr_ori]`, после чего проверяется ТОЛЬКО `next_loc>=0 &&
next_loc<map_size` и obstacle (`env->map[next_loc]!=0`).
- На НЕ-тороидальной сетке движение East (`+1`) у агента в правом столбце даёт
  `next_loc = loc+1`, который физически = первая клетка СЛЕДУЮЩЕЙ строки. Reference
  `default_planner/utils.cpp:15 validateMove` это отсекает (`abs(dx)+abs(dy)>1`), а здешний
  guard — нет (target in-bounds + может быть open).
- **next_command**: финализатор `predict_resolve` (line 1441) ловит это через
  `motion_swept_bounds_valid` (max_x = cols+size > cols → requested_valid=0 → STOP), так что
  pErr не растёт. НО лишний agent зря STOP'ится через дорогой sweep вместо дешёвого guard'а.
- **MCP process_new_plan**: `predict_resolve` по умолчанию ВЫКЛ (`mcp_sweep_check` default off),
  поэтому wrap-move "применяется" → `curr_states[i].location` = неправильная клетка соседней
  строки → `predicted_states` искажается → planner следующего раунда планирует от ложной
  позиции. Карты без obstacle-бордюра (`src/Grid.cpp:60` ставит `1` только для `@`/`T`) —
  random/warehouse часто открыты по краям → триггер реален.
- Условие срабатывания: агент в крайнем столбце, ориентация East/West, FW в staged, целевая
  wrap-клетка не obstacle.
Fix: заменить bounds-guard на column-aware (как `forward_dest_cell` line 2586, который УЖЕ
делает `(col+1<cols)?...:-1`) — он есть в проекте, просто не используется в priority_tpg
move-вычислении. Применить его в обоих местах (1070, 1381) и в MCP committed-in-flight (984).

### [correctness][low] Формирование reference на `*(const ::State*)nullptr` — UB (multitick predict prep)
`executor_dispatch.cpp:2631-2634` в `predict_states_after_action_cost`:
```cpp
const ::State &src = (ui < env->system_states.size()) ? env->system_states[ui]
                                                       : *(const ::State*)nullptr;
if (ui >= env->system_states.size()) continue;
```
Когда `ui >= size`, тернарник биндит ссылку на разыменованный nullptr — это UB В МОМЕНТ
биндинга ссылки (до `continue`), даже что `src` дальше не читается. Компилятор вправе
оптимизировать ветку агрессивно. Практически не стреляет (`n == system_states.size()` всегда),
поэтому low. Fix: `if (ui >= env->system_states.size()) continue;` ПЕРЕД взятием `src`
(как уже сделано в `:2664` ниже, где используется `::State{}`-fallback, а не nullptr).

### [correctness][low] ROLLING.process_new_plan стейджит ВЕСЬ план без window_size-cap
`executor_rolling_policy_common.cpp:295`: `for (timestep < plan[0].size())` — БЕЗ
`&& timestep < executor->window_size`, в отличие от SMART (`:304`) и PRIORITY_TPG (`:862`).
ROLLING аппендит весь горизонт планера (EPIBTX depth-3+) в staged → reservation-очереди tpg
переполняются на много шагов вперёд → это и есть документированная −50% катастрофа ROLLING с
multi-step планами (improve.md). ROLLING не флагман → medium-low, но это конкретная корневая
причина, а не "структурная проблема". Fix: добавить `&& timestep < executor->window_size`.

### [risk][low] ROLLING seed TPG без bounds-check location
`executor_rolling_policy_common.cpp:284`: `executor->tpg[env->curr_states[i].location].push_back(i)`
на ts==0 — `curr_states[i].location` НЕ проверяется на `[0, tpg.size())`. SMART (`:256-258`) и
PRIORITY_TPG seed'ят с guard'ом. Если location < 0 (агент без валидной стартовой позиции) →
OOB write. В DEFAULT pipeline стартовые позиции валидны, поэтому latent. Fix: обернуть в
`if (loc>=0 && loc<tpg.size())`.

---

## PERF

### [perf][high] `predict_resolve` аллоцирует ~12 векторов + unordered_map на КАЖДЫЙ вызов; в multitick — ×action_cost за boundary
`executor_priority_tpg_policy.cpp:621-710` (`predict_resolve`): на каждый вызов свежо
аллоцирует `wait_actions, requested_states, wait_states, requested_motions, wait_motions,
requested_valid, wait_valid` (7×n), `status, has_decision, chose_requested, decided_motions,
seen` (+5×n) и `current_bins` (unordered_map, reserve n*4) + per-recursion `neighbors`
(reserve 16, аллок на каждый `predict_resolve_recursive`).
- В PRIORITY_TPG `next_command` (`:1441`) — 1 вызов/тик.
- В STEP-флагмане `predict_states_after_action_cost_multitick` (`executor_dispatch.cpp:2898`)
  `predict_resolve_external` зовётся `action_cost` раз НА КАЖДЫЙ boundary (ac=5..10).
- На fulfill-A (N=10000, ac=5): 5 × (12 векторов по 10000 + map ~40k entries) на boundary,
  плюс куча мелких `neighbors`-аллоков в рекурсии. Это measurable heap-churn на hot-path,
  особенно учитывая documented glibc-fragmentation-проблему на длинных run'ах (worker
  persistent_solver именно из-за неё, async_step_planner.cpp:161-176).
Fix: вынести scratch-буферы в член класса / thread_local pool (reuse между вызовами,
`clear()` вместо реаллокации), `current_bins` → плоский `vector<vector<int>>` по cell или
reuse. `neighbors` поднять из рекурсии в ctx (как `seen`/`seen_token` уже сделано). O(N)
аллокаций → O(1) амортизированно.

### [perf][medium] `taken_cell` (= map_size, до миллионов клеток) аллоцируется заново на КАЖДЫЙ MCP subtick и каждый next_command
PRIORITY_TPG: `executor_priority_tpg_policy.cpp:954` (`std::vector<int> taken_cell(tpg.size(),-1)`
ВНУТРИ цикла `for (t=0; t<window_size; t++)`) и `:1311` (next_command). На больших картах
map_size огромен (iron 3.4M, fulfill ~70k, orz ~1M). В MCP это `window_size` аллокаций+зануление
по map_size за один process_new_plan; в next_command — 1/тик. Зануление вектора на 1M+ элементов
каждый subtick — это O(map_size × window_size) лишней работы на planning round.
Fix: одна персистентная `taken_cell` (член класса), очистка только тронутых клеток (по списку
agent-locations: O(n), не O(map_size)) — pattern «timestamp-вектор» (taken_cell[c]=tick вместо
fill -1). Аналогично `taken_edge` (unordered_set, фрешевый каждый subtick) → reuse + clear.

### [perf][medium] Busy-wait spin-loop жжёт целое ядро на boundary-тике (STEP)
`executor_dispatch.cpp:4480-4484`:
```cpp
while (std::chrono::steady_clock::now() < tick_deadline) {
    if (!async_step_planner_singleton().is_running()) break;
}
```
Голый spin без `std::this_thread::yield()` / `_mm_pause()` / CV-ожидания. `is_running()` берёт
mutex-lock на каждой итерации (async_step_planner.cpp:151-154) → spin = бесконечный lock/unlock
+ steady_clock syscall. На boundary крутится до `action_time-5` мс (до ~3000ms на fulfill-C).
При parallel-bench / `--threads 16` это краденое ядро у worker'а (который и так MT). На eval с
ограниченными ядрами — прямая потеря solver-бюджета.
Замечание: spin намеренный (документирован: «никаких sleep — всё wall worker'у»), НО можно
`wait_until` на cv_main_ с таймаутом вместо busy-poll — worker всё равно notify'ит main по
завершении (cv_main_.notify_all, async_step_planner.cpp:613). CV-wait отдаёт ядро worker'у,
будит main точно по DONE. Это та же семантика без burn. Fix: заменить spin на bounded
`cv_main_.wait_until` (добавить публичный `wait_running_done(deadline)` в AsyncStepPlanner).

### [perf][low] `unordered_set<uint64_t> taken_edge` для swap-check, хотя swap_check по умолчанию OFF
`executor_priority_tpg_policy.cpp:955, 1312`: `taken_edge` insert'ится на КАЖДОМ accepted move
(`:1101, :1407`) безусловно, но читается только при `cfg.enable_swap_check` (default false,
config.hpp:1729). На флагмане (swap_check=off) edge-вставки — чистый overhead (хеш + аллок узлов
set) без пользы. Fix: гейтить `taken_edge.insert(...)` за `cfg.enable_swap_check`.

---

## FEATURES / IDEAS (throughput)

### [feature][medium] PRIORITY_TPG: priority НЕ учитывает remaining-distance прогресс при равенстве — random_tie_break выключен, dense-симметрия
`compute_priorities` (`:223-289`): при равных priority порядок = id (`:950` stable_sort fallback
`lhs<rhs`), `random_tie_break` default false (config.hpp:1739). На densely-packed open maps
(rand 37% — задокументированный потолок) много агентов с одинаковым (dist,staged,blocked) →
low-id систематически выигрывают reservation → асимметрия трафика. improve.md фиксирует
priority-PIBT в локальном оптимуме на open rand. Идея (привязка): A/B `random_tie_break=true`
ИЛИ tie-break по `progress = initial_dist - curr_dist` (агент, реально продвигающийся к цели,
важнее статичного) — данные есть в blocked_counters + HM. Дёшево, reversible (флаг уже есть,
не тестился sweep'ом per config.hpp комментарий).

### [feature][medium] STEP predict: delay моделируется как "весь интервал W" (default param=-1) → systematic pred_loc bias на delay-heavy картах
`executor_dispatch.cpp:2841-2842`: при `delay_prefix_param==-1` (default) агент в delay
предсказан стоящим ВСЕ `action_cost+1` тиков. Реально delay = minDelay..maxDelay (1-8), потом
агент движется. Уже реализован data-driven режим `-3` (E[remaining|age], `:2785-2793`) и
трекинг age (`step_delay_age`, обновляется каждый тик), но НЕ включён дефолтом. На eval-картах
с delay (iron/fulfill — большой delay rate) это systematic отставание predicted позиций →
worker планирует от устаревшей картины → stale staged. Идея: замерить `LORR_PREDICT_DELAY_PREFIX=-3`
на fulfill/iron (S/E-track). Низкий риск (детерминированный фикс для УЖЕ-в-delay, phantom-delay
отвергнут как −40%). Это расширение известного (todo.md fulfill-C divergence), новый угол —
дефолтный flip `-1 → -3` именно на warehouse, не глобально.

### [feature][low] PRIORITY_TPG `max_passes=2` фиксирован; multi-pass fixpoint мог бы быть adaptive по congestion
`config.hpp:1730` max_passes=2 (комментарий: maze регрессирует при >2, rand выигрывает).
Это per-map конфликт, но gate через `*_RANDOM_ONLY` паттерн (как dijkstra/stuck) позволил бы
поднять passes на RANDOM (где fixpoint распутывает локальные блоки) без вреда maze. Идея:
`max_passes_random` отдельным полем + gate по MapType::RANDOM. Reversible. Привязка:
`executor_priority_tpg_policy.cpp:1001, 1348` читают `cfg.max_passes` — добавить map-gate там.

---

## RISKS / техдолг

### [risk][medium] STEP_STALE_FLUSH использует function-local `static` vectors — корректно только при ОДНОМ Executor на процесс
`executor_dispatch.cpp:4197-4198` (`static std::vector<int> prev_loc/prev_ori`) и `:2197` (sync_step
`last_boundary_ts`), `:3333-3335` (`static int total/boundary/non_boundary_calls_in_run`),
`g_step_async_warm`/`g_step_async_last_boundary_ts`. Все — process-global state, переживающий
между симуляциями. Если в одном процессе прогоняется >1 сценария подряд (или Executor
пересоздаётся) — счётчики/prev_loc НЕ сбрасываются → first-tick STALE_FLUSH сравнивает с prev_loc
ПРЕДЫДУЩЕЙ симуляции (мусор) → ложный flush W в front корректного staged на ts=0 нового run'а.
В bench/eval — один процесс = один сценарий, поэтому не стреляет СЕЙЧАС, но хрупко (любой
multi-run-in-process harness ломает). Замечание: guard `prev_loc.size()==n_now` частично спасает
если N разный, но при одинаковом N — нет. Fix: привязать к Executor* / сбрасывать при ts==0.

### [risk][low] `enable_diag_asserts` (EXEC_DIAG) может убить процесс на eval при легитимной плотности
`executor_dispatch.cpp:2529-2556`: при `enable_diag_asserts` (env LORR_EXEC_DIAG_ASSERTS=1)
ASSERT'ы 70-75 (never_moved>70%, stuck>=4000>80%, empty>95%, moved<1%) АБОРТЯТ процесс. На
тяжёлых dense/delay картах (orz N=4000 узкий, iron) эти пороги достижимы легитимно (deadlock-fazы,
warmup) → exit code на eval = потеря всего сценария. Default OFF (config.hpp:1102) — поэтому low,
НО комментарий сам признаёт false-positive на room-A/simple-7/8. Риск: кто-то включит для
"диагностики на сервере" (ровно сценарий из комментария §2562) и потеряет карту. Замечание: не
включать на eval; если нужно — только soft-log без ASSERT.

### [risk][low] Финализатор predict_resolve в next_command STOP'ит агента, но НЕ откатывает reservation в taken_cell
`executor_priority_tpg_policy.cpp:1442-1446`: после fixpoint некоторые GO-агенты получают STOP
от predict_resolve (sweep-collision). Но их клетка осталась в `taken_cell` занятой (move был
"accepted" в fixpoint). Поскольку taken_cell локальна и больше не используется после финализатора
— функционально безвредно В ЭТОМ тике. Риск проявится, если кто-то добавит второй проход
fixpoint ПОСЛЕ predict_resolve (логичное улучшение — retry STOP'нутых): он увидит занятой клетку
агента, которого только что STOP'нули → ложный block. Техдолг-ловушка для будущего рефакторинга
(taken_cell и реальное GO/STOP рассинхронизированы после финализатора).


---

## ▼ Область: environment

# Improvement audit — environment (HM / guidance / graph)

Область: `solution/src/environment/`. Ревью на баги/корректность/перф/фичи/риски
(чистоту покрывает refactor_audit). Каждая находка верифицирована по коду.
Заметки `readme/guidance/improve.md` и `readme/todo.md` прочитаны — известные
направления (DynamicHM, congestion-cost, set_game bottleneck, TrafficFlow,
look-ahead) не дублирую; ниже — новые/уточнённые по углу.

Контекст: бенч форкает процесс на сценарий → синглтоны (`get_hm`, `get_dynamic_hm`,
`get_movement_heatmap`, `get_gg`, `get_map`) живут per-process; eval тоже 1 процесс
на задачу. Поэтому cross-scenario static-state в `--parallel`-бенче безопасен;
в пределах одного процесса (snapshot-replay `init_hm` дважды) — нет.

---

## BUG / CORRECTNESS

### [medium] DynamicHeuristicMatrix::reset() не сбрасывает graph_max_weight_ — устаревший Dial-ring bound при смене карты в одном процессе
`dynamic_heuristic_matrix.cpp:41-46` (reset) + `:206-219` (кэш) + `.hpp:110`.
`graph_max_weight_` кэшируется раз (`if (graph_max_weight_ < 0)`) и НЕ сбрасывается
в `reset()`. В пределах одного процесса с двумя разными графами (snapshot-replay:
`epibtx_snapshot.cpp:298` зовёт `init_hm(get_graph())` повторно; либо любой re-init
графа) первая карта зафиксирует свой max edge-weight, вторая будет строить Dial's
bucket-ring с `bucket_count = stale_max_weight + max_penalty + 1`. Если у новой
карты max edge-weight БОЛЬШЕ старого — ring окажется слишком мал, и инвариант
Dial's «релаксируемый узел лежит в [cur_dist, cur_dist+max_edge_weight]» нарушится:
`new_dist % bucket_count` столкнётся со stale-узлом в том же слоте → выдача неверных
(заниженных) дистанций, тихо. Если меньше — лишь перерасход слотов (безопасно).
WHY: единственный live-путь сейчас — replay-харнесс (HM-only, флагман его не
триггерит в бою), потому medium а не high; но это тихая порча congestion-поля,
не loud-fail. SUGGEST: сбрасывать `graph_max_weight_ = -1` в `reset()` (как
`pass_`/`ready_`), либо пересчитывать когда `get_graph().get_nodes_size()`
изменился. Дёшево, reversible.

### [low] DHM/PartitionDHM: max_penalty считается round(λ·norm·scale), а build_row добавляет ту же величину — но Dial-ring инвариант держится только если penalty_cap согласован
`dynamic_heuristic_matrix.cpp:226-249`. `max_edge_weight = graph_max_weight + max_penalty`,
где `max_penalty` = максимум по `penalty_by_cell`. В `build_row` к FORWARD-rev ребру
добавляется `extra = cur_penalty` (penalty целевой клетки node). Инвариант Dial's:
любое ребро ≤ `max_edge_weight`. Ребро = `weight + extra` ≤ `graph_max_weight +
max_penalty` — держится ТОЧНО (extra ≤ max_penalty, weight ≤ graph_max_weight).
Корректно. НО `penalty_cap` применяется ПОСЛЕ вычисления `pen_i` и ДО обновления
`max_penalty` — значит cap уже учтён в max_penalty (`:238-244` cap, потом `:242`
max). Верно. Это НЕ баг — задокументировал как подтверждённо-корректное (проверял
по коду, инвариант ring сохраняется при любом penalty_cap). Оставляю как low-note,
чтобы будущие правки `penalty_by_cell` не сломали порядок cap→max.

### [low] verify_agents_connected/verify_new_tasks_connected: pos = loc+1 без верхней границы перед mask.reachable[pos] (защищено, но хрупко)
`heuristic_matrix.cpp:1826-1827, 1862-1863`. `pos = static_cast<uint32_t>(loc)+1`;
далее `if (pos >= mask.reachable.size() || !mask.reachable[pos])`. Граница
проверяется ДО индексации (short-circuit `||`) → OOB нет. Но `loc` приходит из
`env.curr_states[i].location` (int, из SharedEnv) — если eval подаст `location`
== rows*cols (=map_size-1 в 0-based, т.е. ровно sentinel-граница), `pos = map_size`,
`pos >= reachable.size()` (==map_size) → true → loud-fail ASSERT 200 «not in
largest component». Это корректное поведение (агент вне карты — реальная ошибка),
но сообщение вводит в заблуждение (скажет «чужая компонента», а на деле OOB-
координата). WHY: маловероятный вход (валидный сценарий не даёт OOB loc), потому
low. SUGGEST: отдельная проверка `loc < rows*cols` с понятным сообщением до
component-check. Необязательно.

### [low] MovementHeatmap::publish() читает badness_ без гарантии, что main-writer не пишет одновременно (документированная benign-гонка, но без явного барьера)
`movement_heatmap.cpp:70-83` + `.hpp:18-23`. Дизайн: `publish()` зовётся когда
worker idle (STEP: из `AsyncStepPlanner::launch` под локом). Но коллектор
(`collect_movement_heatmap_from_execution`) пишет `badness_` на main-потоке КАЖДЫЙ
тик через `accumulate`/`begin_commit`. Если `publish()` (тоже main в STEP, см.
заметку) и коллектор оба на main — последовательны, ОК. НО заметка todo.md прямо
помечает: «Heatmap читается с не-main владельца → формальная benign-гонка» для
scheduler-DHM (`recompute_congestion` читает `get_movement_heatmap()` с
congestion_owner потока, который может быть BACKGROUND-worker, НЕ main). Тогда
`heatmap.get(cell)`/`read_max()` читают `published_`/`published_max_` пока main
мог вызвать `publish()` → torn read float (aligned, скорее benign) + рассинхрон
`published_max_` с `published_` (max обновляется отдельной строкой `:82` после
цикла). WHY: aligned-float race на x86 практически benign, размер стабилен после
warmup — потому low, не high. SUGGEST (как уже отмечено в todo): private snapshot
heatmap на момент recompute, либо atomic published_max_. Дешёвый hardening при ship.

---

## PERF

### [medium] HM build_row: bucket_count = max_weight+1 включает вес WAIT (action 3), который в обходе НИКОГДА не используется
`heuristic_matrix.cpp:1267-1278` (compute_max_weight сканит ACTIONS_NUM=4, вкл.
WAIT) vs `:1314-1371` (relax_neighbours делает ТОЛЬКО action 0/1/2 — FW/ROTATE/CR;
WAIT не релаксируется). Если GG поднял WAIT-вес выше любого FW/ROTATE/CR
(`set_random` add(...,3,bump_wait) до ~12 default, env может выше; `set_grid`
ставит OK/PENALTY только на FW=action0), `max_weight` раздувается WAIT-весом →
bucket-ring больше нужного → `thread_local buckets.resize(bucket_count)` лишняя
память + внутренний `while (buckets[idx].empty()) cur_dist++` сканит больше пустых
слотов. WHY: на картах где WAIT-bump применяется (RANDOM), FW-penalty (200) обычно
доминирует → ring сейчас НЕ раздут (WAIT 12 ≪ 200), эффект скрыт. Но это латентно:
любой профиль с высоким `*_WAIT` и низким FW (или GG, где FW=1, а WAIT bump>1)
получит лишний ring. SUGGEST: `compute_max_weight` сканить только action 0/1/2
(FW/ROTATE/CR), т.к. WAIT-ребро в HM-Dijkstra не существует. Корректнее семантически
(WAIT-вес — no-op для HM, см. improve.md «W игнорируется потребителями») и tighter
ring. Reversible, без изменения результата (только размер кольца).

### [medium] DynamicHeuristicMatrix::recompute: penalty_by_cell строится заново (map_size float→u32 vector) на КАЖДОМ пересчёте, даже когда heatmap почти не изменился
`dynamic_heuristic_matrix.cpp:224-247`. `std::vector<uint32_t> penalty_by_cell(map_size, 0u)`
аллоцируется и заполняется полным проходом по map_size клеткам каждый вызов
`recompute` (раз в `dijkstra_recompute_every` boundary). На fulfill/orz map_size ~
сотни тысяч — сотни тысяч float-чтений + division-free MAXNORM на каждый recompute.
heatmap плавный (decay-EMA) → penalty_by_cell меняется мало между пересчётами. WHY:
не баг, но per-recompute аллокация+полный скан в hot amortized-пути; на больших
картах с recompute_every небольшим — заметно. SUGGEST: держать penalty_by_cell как
член (reuse буфер, `assign` вместо нового vector — убирает malloc/free), либо
пересчитывать только при существенном изменении field_max. Дёшево (буфер-член, как
уже сделано для `desired_scratch_` в HM::sync_targets). Партиционная версия
(`partition_dynamic_heuristic_matrix.cpp:269-289`) имеет тот же паттерн (sum_heat +
penalty_by_partition заново каждый recompute) — но там размер = num_partitions ≪
map_size, потому только cell-DHM критичен.

### [low] Graph ctor: std::map<pair,uint32_t> для edges/directed_edges — O(E log E) построение + node-аллокации, на iron (F=2.2M) заметный preprocess
`graph.cpp:30-90`. `std::map<std::pair<uint32_t,uint32_t>, uint32_t> edges,
directed_edges` — красно-чёрное дерево, O(log E) на вставку + cache-unfriendly
(каждый узел — отдельная аллокация). На iron 2.2M free cells × 4 dir × 3 actions ≈
26M edge-проб, каждая с map-lookup. WHY: одноразовый preprocess (не per-tick), но на
iron/orz это секунды wall-time, видимые в budget. SUGGEST: `std::unordered_map` с
reserve (edges_size ≈ 2×F для 4-связной карты), либо хеш по упакованному
`(uint64_t)a<<32|b`. Меняет только preprocess-скорость, не результат. Reversible.
Примечание: directed_edge id присваивается по порядку обхода — переход на
unordered_map изменит НУМЕРАЦИЮ id (порядок итерации иной), но id используются как
непрозрачные ключи резерваций (epibtx), не сравниваются на <, потому семантика
сохранится. Проверить, что нигде нет зависимости от монотонности edge-id.

### [low] HM::build_row physical_bfs_reachable_cells вызывается ВНУТРИ каждого build_row (verify_all_reachable) — полный walls-BFS на каждую из F строк в Debug
`heuristic_matrix.cpp:1389-1419` (verify_all_reachable) → `:1390`
physical_bfs_reachable_cells (полный BFS O(F)) на КАЖДЫЙ build_row. На Precomputed
строится F строк → O(F²) walls-BFS суммарно только на верификацию. WHY: ASSERT'ы
стрипаются в release (`ASSERT(false,...)` no-op), НО сам `physical =
physical_bfs_reachable_cells(...)` и цикл по pos выполняются ВСЕГДА (не под
`#ifdef`), результат лишь не проверяется — т.е. в release это чистая трата O(F) на
строку. На orz F=96K → 96K×96K BFS-операций впустую в release-preprocess. SUGGEST:
обернуть verify_all_reachable вызов в debug-гейт (как BlockPDB-диагностика под
`LORR_HM_BLOCKPDB_VALIDATE`), либо `if constexpr`/NDEBUG. Существенное ускорение
preprocess на Precomputed-картах (orz/random/warehouse) без потери поведения.
ВЕРИФИЦИРОВАТЬ по факту: возможно компилятор DCE-ит при стрипнутом ASSERT, если
on_relaxed-побочек нет — но `physical` вектор + цикл имеют видимый побочный эффект
только через ASSERT, так что DCE вероятен ТОЛЬКО если ASSERT полностью пуст. Стоит
проверить ассемблер/замер; при подтверждении — high-value preprocess win.

---

## RISK / ROBUSTNESS

### [medium] HM-construction launch_threads(get_config().threads, ...) без max(1,...) — threads==0 даёт пустую матрицу (тихо)
`heuristic_matrix.cpp:206, 246, 465, 1239`. Все параллельные фазы HM зовут
`launch_threads(get_config().threads, ...)`. `launch_threads` (`tools.hpp:13`)
создаёт ровно `threads_num` потоков — при 0 НИ ОДНОГО, работа не выполняется,
матрица остаётся вся `kInvalidDist`. DynamicHeuristicMatrix защищается
`std::max<uint32_t>(1u, get_config().threads)` (`dynamic_heuristic_matrix.cpp:297`),
а HM — нет (несогласованность). WHY: `LORR_THREADS` парсится `parse_positive_uint_env`
(требует `parsed > 0`, `config.cpp:426`), дефолт 30/8 → 0 НЕ достижим штатно →
потому medium, не high. Но это робастность-дыра: любой будущий путь, выставляющий
`config.threads` напрямую (тест/харнесс/новый CLI), молча сломает HM. SUGGEST:
выровнять с DHM — `launch_threads(std::max(1u, get_config().threads), ...)` во всех
4 точках HM. Тривиально, устраняет тихий catastrophic-failure mode.

### [low] GraphGuidance::set: int32_t pos = x*cols+y+1 + сравнение `pos < graph.size()` (signed/unsigned mix)
`graph_guidance.cpp:36-37, 48-49`. `int32_t pos = x*(int32_t)cols+y+1`, затем
`ASSERT(0 < pos && pos < graph.size(), ...)`. `graph.size()` — `size_t` (unsigned);
сравнение `pos < graph.size()` промотит `pos` к unsigned. Защита `0 < pos` ловит
отрицательный pos (если бы был overflow). На максимальной карте iron 1912×1800:
max `x*cols` = 1911×1800 = 3.44M < INT32_MAX (2.1B) → overflow нет. WHY: реальные
карты не переполняют int32 → потому low. Но signed-индекс-арифметика +
signed/unsigned сравнение — хрупкий паттерн (на гипотетической карте >46000×46000
overflow). SUGGEST: считать pos в `uint32_t`/`int64_t`, убрать signed/unsigned mix.
Косметика-робастность.

### [low] set_grid / set_iron / set_game snake-flow: `(x & 1) ^ flip` при row_sections>1 может дать соседние строки с ОДИНАКОВЫМ направлением на границе секции
`graph_guidance.cpp:71-92` (set_grid с row/col_sections). `flip = ((x*row_sections/rows)&1)`,
`x_odd = (x&1)^flip`. На границе секции (где `x*row_sections/rows` инкрементится)
`flip` переключается, и если на этой границе `x&1` НЕ меняет чётность синхронно —
две соседние строки получают одинаковый penalty-direction (обе «east penalty»),
ломая чередование snake-flow локально (двойная полоса в одну сторону). WHY: это
ДИЗАЙН (секции = смена доминирующего направления потока), но на стыке создаётся
1-строчный артефакт встречного двойного потока → потенциальный micro-bottleneck.
Не баг (веса валидны, HM/planner отработают), но качество guidance на стыках секций
субоптимально. Эффект на throughput надо мерить (improve.md уже свипает
row/col_sections для warehouse — это уточнение МЕХАНИЗМА, почему чётное число
секций может быть лучше нечётного). SUGGEST: при свипе секций предпочитать значения,
где `rows % (2*row_sections) == 0` (границы попадают на чётную строку → нет
артефакта), либо сглаживать стык. Только для GG-tuning, не код-фикс.

---

## FEATURE / IDEA (throughput)

### [medium] set_iron() имеет snake-flow GG, но HM на iron — BlockPDB/ClusterPDB (walls-only, GG-blind) → GG на iron влияет ТОЛЬКО через op_weight, не через scheduler-дистанцию
`graph_guidance.cpp:99-131` (set_iron snake-flow) + `heuristic_matrix.cpp:1687-1716`
(iron → BlockPDB/ClusterPDB, build = walls-only BFS, GG НЕ участвует). Комментарий
в set_iron это признаёт («GG-penalty/ok действует только через op_weight в MSEPIBTX
op_select»). Значит на iron scheduler (TOPK_HUN) и HM-cost видят ЧИСТО walls-
дистанцию — snake-flow iron невидим для назначения задач и для smart_dist-базы.
WHY: iron — наша дыра (todo.md gap −0.035, zero_task был 18.8%). Текущий set_iron
snake-flow тратится почти впустую (только op_weight tie-break). IDEA: либо
(a) подключить partition-DHM congestion НА iron (todo.md уже отметил feasibility —
граф партиций ≪ 4F, `recompute_congestion` сейчас iron hard-off `:205`), снять
hard-off для PARTITION-режима (cell-DHM оставить off — OOM); либо (b) встроить
GG-snake в BlockPDB-build как направленный коарс-граф блоков (block↔block edge cost
учитывает snake-direction) — тогда scheduler увидит «против полосы дороже». Привязка:
`heuristic_matrix.cpp` BlockPDB build (`:465-544`) + `topk_hungarian_greedy_scheduler.cpp:205`
(снять iron-guard для partition). Default-off, мерить vs baseline iron (BlockPDB).

### [low] DynamicHeuristicMatrix importance = число агентов на цель, но scheduler-DHM importance = число waypoint-вхождений — разная семантика «людности», не выровнена
`dynamic_heuristic_matrix.cpp:178-184` (EPIBTX-DHM: counts[t] = агентов с целью t)
vs `topk_hungarian_greedy_scheduler.cpp:216-228` (scheduler-DHM: targets = ВСЕ
waypoint'ы всех незанятых задач с дублями → importance = частота клетки среди
waypoint'ов). На warehouse один pickup/dropoff обслуживает много задач → его
waypoint-частота высока → строится первым. Это разумно. Но EPIBTX-importance (число
АГЕНТОВ, реально едущих туда) и scheduler-importance (число ЗАДАЧ с waypoint там,
включая неназначенные) — разные сигналы загрузки. WHY: не баг (оба валидны для
своего consumer'а), но scheduler-DHM может приоритезировать строку для waypoint'а,
куда сейчас НИКТО не едет (задача не назначена) → строит «холодную» строку раньше
«горячей». IDEA: для scheduler-DHM взвешивать waypoint'ы по близости/вероятности
назначения (напр. только task'и в top-K кандидатов), а не равномерно по пулу.
Привязка: `recompute_congestion` сбор targets (`:216-228`). Идея, не код-фикс;
мерить на S-track orz/fulfill (`LORR_SCHEDULER_MODE=DEFAULT`). Расширение известного
(todo.md «DynamicHM для scheduler») с новым углом — importance-веса waypoint'ов.


---

## ▼ Область: tick

# Improvement audit — tick planners (tick_dijkstra / tick_oppool) + traffic_flow

Область: `solution/src/planner/tick_dijkstra/`, `tick_oppool/`, `traffic_flow/`.
Анализ только (код не менялся). Верификация — по коду; где уверенность ниже 8/10,
явно помечено. Эти планеры (`TICK_DIJKSTRA` / `TICK_OPPOOL`) дёргаются
single-thread в `executor_dispatch.cpp:1176-1193` (один solver-instance на тик,
persistent state через static singletons). `seed` игнорируется в обоих.

Дубли с `readme/planners/improve.md` / `todo.md` исключены: per-tick reservation
model там описана как фича (EPIBTX_TICK), а не как баг; здесь — конкретные
дефекты реализации tick_dijkstra/tick_oppool/traffic_flow.

---

## BUG / CORRECTNESS

### [HIGH] tick_oppool: deadlock force-rotate не синхронизирует `paths_[forced]` — TD-фикс не портирован
- **file:** `tick_oppool/tick_oppool.cpp:1985-2018` (особенно :2002)
- tick_dijkstra после выбора force-rotate делает `remove_path(forced)` +
  `add_path(forced, [rot_step])` (`tick_dijkstra.cpp:2362-2381`) с явным
  комментарием: «КРИТИЧНО: sync paths_[forced] чтобы Idea 9 reuse на след тике
  подхватил R-primitive вместо stale WAIT-плана. Без этого … agent застревает
  (ag3 на v0: 14 stuck agents)».
- tick_oppool в идентичном месте ставит **только** `first_action_[forced] =
  chosen_action` (:2002) и НЕ трогает `paths_[forced]`. В итоге `prev.paths[forced]`
  сохраняется как stale all-WAIT plan (Pass-2 placeholder / wait_fallback).
- **why:** executor выполняет `first_action` (=R) корректно на тике T, но
  на тик T+1 stale paths_ может пере-применяться через reuse-пути (TD-авторы
  это эмпирически зафиксировали как реальный stuck-баг и пофиксили). Это прямой
  рассинхрон инварианта «paths_[r] == issued plan», который TD держит, а oppool — нет.
- **уверенность 7/10:** точный путь реактивации stale-плана в oppool зависит от
  того, попадёт ли агент в in-primitive-ветку или free-reuse (free-reuse скипает
  W-first планы, :1635). Но TD-фикс существует ровно против этого класса, и
  oppool его не имеет — как минимум симметрию надо восстановить.
- **suggestion:** портировать TD-fix: в oppool после force-rotate сделать
  `remove_path(forced); add_path(forced, {rot_step})` (single Step, без pad), как
  в `tick_dijkstra.cpp:2372-2381`.

### [MEDIUM] tick_oppool: операции с ≥3 непоследовательными W молча отбрасываются (depth≥5)
- **file:** `tick_oppool/tick_oppool.cpp:875-906` (ветки `num_W==0/1/2`; нет `else`)
- Enumeration k-назначений покрывает только `num_W ∈ {0,1,2}`. Для `num_W ≥ 3`
  (возможно при `depth ≥ 5`: напр. `W F W F W` — 3 W без WW) кандидат НЕ
  добавляется в `candidates_list` вообще → операция теряется.
- **why:** `get_op_pool` (:382-421) генерит ВСЕ no-WW последовательности любой
  длины `depth`, а constructor берёт `tick_depth_ = max(1, config.depth)` без
  cap (`tick_oppool.cpp:489`). При `LORR_..._DEPTH≥5` часть валидных операций
  тихо выпадает → планер видит урезанный op-pool → хуже coverage, возможно
  лишние WAIT/тупики.
- **уверенность 9/10** (логика ветвления однозначна). Default `depth=3`
  (`config.hpp:1308`) → `num_W ≤ 2` → сейчас безопасно (latent, config-gated).
- **suggestion:** либо обобщить enumeration на произвольное `num_W` (рекурсия по
  W-слотам), либо явный `ASSERT(num_W <= 2)` / cap `tick_depth_` для oppool с
  комментарием, чтобы баг не всплыл молча при тюнинге depth.

### [LOW] traffic_flow: off_path_cache_ игнорирует `lookahead_cells`/`cap` в ключе
- **file:** `traffic_flow/traffic_flow.cpp:674-722` (кэш keyed только по `end_cell`)
- Кэш `off_path_cache_[r][end_cell] = best` не учитывает аргументы
  `lookahead_cells` и `cap`, с которыми `best` посчитан (:701 `best=cap`, скан до
  `min(lookahead, p.size())`). Два вызова с разными `cap`/`lookahead` для одного
  `(r,end_cell)` вернут значение первого вызова.
- **why:** сейчас единственный caller (`msepibtx.cpp:356`) передаёт фиксированные
  `lookahead` и `cfg.tflow_off_path_cap` → в пределах solve params константны →
  баг не проявляется. Но это хрупкость: будущий второй caller / варьируемый cap
  получит stale-значение без всякого предупреждения.
- **suggestion:** либо включить `cap`/`lookahead` в ключ (или закодировать в
  value+invalidate при смене), либо `ASSERT`/документировать инвариант
  «параметры константны в пределах compute-цикла».

---

## PERF

### [MEDIUM] tick_oppool Pass-2 строит per-agent placeholder-path O(n×T_max) — TD-оптимизация (owner_initial_) не портирована
- **file:** `tick_oppool/tick_oppool.cpp:1730-1751`
- Для КАЖДОГО free-not-planned агента каждый тик строится `placeholder` вектор до
  `time_slots_` Step'ов, пишется в `used_pos_` и хранится в `paths_[r]`; затем
  Pass-3 для каждого делает `remove_path(r)` (ещё один проход по T_max слотам).
- tick_dijkstra ровно этот паттерн заменил cell-level маркером
  `owner_initial_[cell]=r` за O(1) на агента (`tick_dijkstra.cpp:2092-2100`,
  комментарий S1: «O(n) вместо O(n × T_max)»), а `accumulate_pos*` применяют
  маркер лениво.
- **why:** на dense maze/random (n до сотен, T_max до 30-50) это
  O(n·T_max) аллокаций+записей+откатов на тик в hot-path solve — десятки тысяч
  лишних slot-операций vs O(n) у TD. Прямой documented-в-TD выигрыш, не перенесён.
- **suggestion:** портировать `owner_initial_` механизм из tick_dijkstra
  (поле + Pass-2 marker + accumulate-применение + clear в Pass-3 перед
  try_plan_agent).

### [LOW] tick_oppool: `candidates_list.reserve(pool.size()*16)` сильно недооценивает при num_W=2
- **file:** `tick_oppool/tick_oppool.cpp:826`
- Для `num_W==2` число кандидатов на одну op = `O(max_k_total²/2)`
  (двойной цикл k1,k2, :891-903). При ac=10, depth=3 → T_max=30, для op с одной
  non-W (FWW): non_W_total=10, max_k_total=20 → ~190 кандидатов на ОДНУ op.
  Суммарно `candidates_list` растёт до тысяч, а reserve = `~40*16 = 640`.
- **why:** недо-reserve → повторные реаллокации `std::vector<OpCand>` каждый
  A*-run каждого агента каждый тик (hot-path). Дёшево исправить.
- **suggestion:** поднять reserve (напр. `pool.size() * time_slots_`) либо
  считать точную верхнюю границу; OpCand мелкий (≤16B) — память не проблема.

### [MEDIUM] tick планеры: full-map `used_pos_`/`used_edge_` аллоцируются и инициализируются КАЖДЫЙ solve
- **file:** `tick_dijkstra/tick_dijkstra.cpp:510-513`, `tick_oppool/tick_oppool.cpp:532-534`
- `init_state()` (зовётся из конструктора каждый тик) делает
  `used_pos_.assign(map.get_size(), vector<uint32_t>(time_slots_, kNoOwner))` —
  это `map_size × time_slots_ × 4B`, плюс `used_edge_` по
  `directed_edges_size × time_slots_`. Вектор-векторов → ещё и плохая
  кэш-локальность + map_size отдельных аллокаций внутренних строк.
- **why:** на любой нетривиальной карте это сотни МБ инициализации в тик. Сейчас
  планеры таргетятся на мелкие maze/random (constructor adaptive по `n>=20`,
  `tick_dijkstra.cpp:453`), так что фактический map_size мал — но дизайн не
  масштабируется и блокирует применение на больших картах. Также `vector<vector>>`
  vs плоский `[cell*T + t]` массив — лишняя индирекция в hot-path
  `reservation_owner_pos`.
- **suggestion:** (1) плоский `std::vector<uint32_t>` размером `map_size*T_max` с
  индексацией `cell*T_max+t` (cache-friendly, одна аллокация); (2) переиспользовать
  буфер между тиками (persistent member + `std::fill` только тронутых слотов или
  generation-stamp как в `compute_one_path`), а не assign заново.

### [LOW] TICK add_path/remove_path: per-Step `get_to_node`/`get_forward_edges6` пересчёт + copy пути
- **file:** `tick_dijkstra/tick_dijkstra.cpp:1428-1525` / `tick_oppool/tick_oppool.cpp:1071-1168`
- `add_path` делает `paths_[r] = path` (копия вектора Step) и для каждого F-Step
  заново зовёт `get_to_node(node, FORWARD)` + `get_forward_edges6(node)`, хотя
  next_node/edges уже были известны при построении пути (в A* expand / op-walk).
  В chain push add/remove вызываются многократно за один try_plan_agent.
- **why:** не критично (пути короткие, ≤ depth+pad), но в глубоких chain push на
  dense это повторный graph-lookup на каждый коммит/откат. Низкий приоритет.
- **suggestion:** при желании кэшировать next_node в Step (есть `node_after`, но
  для F это node ДО forward; можно хранить и after-forward), либо оставить как есть.

---

## RISK / FRAGILITY

### [MEDIUM] `get_op_pool` static `unordered_map` cache — не thread-safe (latent при портфельном запуске)
- **file:** `tick_oppool/tick_oppool.cpp:382-421`
- Кэш `static std::unordered_map<uint32_t, ...> cache` заполняется лениво без
  синхронизации. Сейчас TICK_OPPOOL зовётся single-thread
  (`executor_dispatch.cpp:1187`), так что безопасно. Но если планер когда-нибудь
  попадёт в parallel-портфель (как PMSEPIBTX_LNS гоняет несколько solver'ов в
  потоках), конкурентная вставка в `cache` — data race / UB.
- **why:** аналогичные tick-структуры (`get_prev_state`, `td_stats`,
  `get_sim_tick_ref`) — тоже process-wide static singletons; они rely на
  single-thread контракт. Контракт нигде не закреплён ASSERT'ом/комментарием →
  легко нарушить будущим рефактором (напр. PTICK_OPPOOL_LNS).
- **suggestion:** либо инициализировать pool заранее (eager, до многопоточности),
  либо `static std::once_flag` / `thread_local`, либо явный комментарий
  «SINGLE-THREAD ONLY» рядом с этими static'ами.

### [LOW] traffic_flow REPLACE: stale-guard есть для смены цели, но НЕ для drift за пределы префикса
- **file:** `traffic_flow/traffic_flow.cpp:773-814` (`get_dist_via_path`)
- Guard `last_targets_[r] != target_pos → kInvalidDist` (:788) ловит смену цели.
  Но clean-агент, дрейфанувший с кэшированного префикса (его path не
  перестраивается — `compute()` :596-606 DRIFT не делает dirty), всё ещё
  возвращает дистанцию «через ближайшую клетку старого префикса» (:803-812 min по
  всем `p[i]`). Если агент ушёл далеко от своего префикса, эта метрика ведёт его
  обратно к устаревшему руслу.
- **why:** комментарий (:556-564) утверждает, что get_dist_via_path «толерантен»
  и при сильном дрейфе вернёт kInvalidDist — но фактически в коде НЕТ проверки
  расстояния start↔path; пока хоть одна path-cell HM-достижима, вернётся конечный
  cost (возможно крюк). Документация описывает желаемое поведение, не реализацию.
- **уверенность 7/10** (логику прочёл; «вернёт kInvalidDist при дрейфе» в коде не
  нашёл — only target-mismatch и empty-path guards). Влияние ограничено: tflow_guide
  default-off (`config.hpp:1372`), фича экспериментальная.
- **suggestion:** либо реально проверять, что start-cell агента ∈ префикс (или в
  пределах k от него) и иначе возвращать kInvalidDist, либо поправить комментарий
  :556-564, чтобы он не противоречил коду.

### [LOW] tick планеры: `init_targets` берёт next waypoint линейным сканом `robots_[r].targets`
- **file:** `tick_dijkstra/tick_dijkstra.cpp:548-567` / `tick_oppool/tick_oppool.cpp:569-588`
- Когда `tgt == cur_cell` (агент на текущем waypoint, bridge-cache отстаёт), код
  сканит `seq` в поисках `seq[i]==tgt` и берёт `seq[i+1]`. Если waypoint
  встречается в seq НЕ первым (повтор клетки в задаче) или `tgt` отсутствует в
  `seq` — поведение тихое: берётся либо неверный next, либо остаётся `tgt==cur`
  (агент будет планировать «на месте» → WAIT).
- **why:** граничный случай задач с повторяющимися/совпадающими waypoint-клетками.
  Влияние локальное (один агент, один тик), но это безмолвная деградация в WAIT.
- **уверенность 6/10** (зависит от того, гарантирует ли bridge `targets.front()==target`
  и уникальность — header robot.hpp:18-23 говорит «targets.front()==target», но
  про дубликаты внутри не гарантирует).
- **suggestion:** при `tgt==cur` брать `seq[1]` если `seq[0]==tgt` (т.е. next
  после front), а не искать первое вхождение; либо явно обработать «tgt не найден
  в seq» (оставить как есть с пометкой).

---

## FEATURE / IDEAS (throughput)

### [LOW] tick_dijkstra adaptive T_max/expansions — magic-числа только под maze; нет гейта по типу карты
- **file:** `tick_dijkstra/tick_dijkstra.cpp:453-471`
- Эвристика `n_>=20 → target_tmax=50/40, max_visits=10, max_expansions=2500`
  захардкожена и завязана на эмпирику maze-A/B (комментарии). На random/room с
  `n>=20` те же числа применяются вслепую (другая топология).
- **suggestion (idea):** вынести в `config.hpp` (env-tunable, как остальные tick-параметры)
  и/или гейтить по `MapType` паттерном `*_RANDOM_ONLY` (как принято в проекте),
  чтобы можно было свипать T_max/expansions под random отдельно от maze. Сейчас
  tick планеры не флагман, но если их выводить в combined-track — это первый рычаг.

### [LOW] traffic_flow multiplicative-cost (`tflow_multiplicative_cost=true` default) — потенциальное переполнение/раздувание edge_cost
- **file:** `traffic_flow/traffic_flow.cpp:288-300`
- В multiplicative-режиме (default true, `config.hpp:1358`):
  `edge_cost += (out_from_curr+1)*into_next_opp + vertex_flow/2`. На сильно
  загруженной клетке (out/into/vertex_flow по десяткам-сотням агентов) член
  растёт квадратично — edge_cost может стать огромным относительно base (граф-вес
  ~1-3), фактически делая клетку непроходимой для A* и искажая prefix-cap.
- **why:** не overflow в uint32 (значения малы), но дисбаланс масштаба
  congestion vs base ломает баланс h/g (heuristic — чистая HM без congestion, :187,
  → admissibility теряется, A* может уводить далеко). Это объясняет, почему tflow
  REPLACE «слишком жёсткий» (todo.md). Под флагом, фича экспериментальная.
- **suggestion (idea):** нормировать congestion-член (cap или /N_agents), либо
  сделать additive-режим default'ом для экспериментов (как советует todo.md
  «начать с мягких mode 0/2/3»).


---

## ▼ Область: utils

# Improvement audit — область `utils` (`solution/src/utils/`)

Ревью на СУТЬ (баги/корректность/перф/throughput-фичи/риски), НЕ стиль/dead-code
(их покрывает `refactor_history/refactor_audit/utils.md`). Каждая находка
верифицирована по коду (открыто тело, прослежены вызовы грепом по `solution/src`).

Просмотрены целиком: `config.{hpp,cpp}`, `matrix.hpp`, `randomizer.{hpp,cpp}`,
`time.{hpp,cpp}`, `tools.{hpp,cpp}`, `dsu.{hpp,cpp}`, `assert.{hpp,cpp}`,
`log.hpp`, `debug_log.hpp`, `head_conflict_guard.hpp`, `head_on_f_deadlock.hpp`.

Контекст: флагман (kDefaults) = `EPIBTX_LNS` planner, STEP mode, scheduler
TOPK_HUNGARIAN_GREEDY BACKGROUND+reassign. Сортировка внутри секций: severity desc.

---

## BUG / CORRECTNESS

### [medium] `Randomizer::get(left,right)` конструирует `uniform_int_distribution` на каждый вызов — в LNS hot-loop
- **Category:** perf (с привкусом design-smell), но влияет на throughput флагмана.
- **Files:** `solution/src/utils/randomizer.cpp:18-22`; горячие вызовы:
  `solution/src/planner/epibtx/epibtx_lns.cpp:261`,
  `solution/src/planner/epibt/epibt_lns.cpp:113`,
  `solution/src/planner/epibtx/epibtx_micro_lns.cpp:142`,
  `solution/src/planner/epibtx/pepibtx_lns2.cpp:506`.
- **Описание:** `int64_t Randomizer::get(int64_t left, int64_t right)` создаёт
  локальный `std::uniform_int_distribution<int64_t> distrib(left, right)` КАЖДЫЙ
  вызов. В `EPIBTX_LNS::parallel_solve` (флагман) этот вызов стоит в `while`-цикле
  `lns_step < robots.size() * 10` → до `10·N` итераций за один solve. На dense/rand
  (N до 1500) и warehouse — десятки тысяч конструкций distribution-объекта за тик,
  плюс `get_now()` per-iteration.
- **Why (по коду):** `epibtx_lns.cpp:260-268` — тело цикла на каждой итерации зовёт
  `rnd.get(0, robots.size()-1)`; диапазон `[0, N-1]` фиксирован на весь solve, но
  distribution пересоздаётся. `uniform_int_distribution` сам по себе дёшев, но это
  лишняя работа в самом горячем месте anytime-LNS, где счёт идёт на «сколько
  try_build успеем за бюджет» — каждая сэкономленная нс = больше LNS-итераций =
  лучше план. Это прямой throughput-рычаг флагмана.
- **Suggestion:** добавить `Randomizer::get_below(uint64_t n)` через Lemire's
  bounded-multiply (`__uint128_t`-reduction) ИЛИ кэшировать диапазон. Минимально —
  заменить в hot-loop'ах `rnd.get(0, N-1)` на `rnd.get() % N` (один `% `вместо
  distribution; для перемешивания агентов bias от modulo пренебрежим). Замерить
  lns_steps/solve до/после (есть `get_lns_steps()`), throughput не должен упасть.

### [low] `parse_*_uint_env` молча усекает значения в (UINT32_MAX, LONG_MAX] (расширение известного)
- **Category:** correctness / валидация env.
- **Files:** `solution/src/utils/config.cpp:159-161` (`parse_positive_uint_env`),
  `config.cpp:216-218` (`parse_nonneg_uint_env`).
- **Описание:** `strtol` → `value = static_cast<uint32_t>(parsed)` без range-check
  и без проверки `errno==ERANGE`. `LORR_THREADS=5000000000` пройдёт `parsed > 0` и
  усечётся в мусор без warning.
- **Why:** слой существует РАДИ валидации env; тихое усечение — дыра именно в нём.
  Уже отмечено в `refactor_audit/utils.md` как low — фиксирую тут для полноты с
  тем же выводом (не дублирую effort/how).
- **Suggestion:** после `strtol` проверять `errno != ERANGE && parsed <=
  std::numeric_limits<uint32_t>::max()`, иначе warning+fallback. Лучше в общем
  numeric-helper'е (см. dedup-идею в refactor_audit).

### [low] `head_conflict_guard`: `plannedAction` читает stale `staged_actions.front()` без проверки delay — оверблок задокументирован, но шире чем кажется
- **Category:** correctness (риск-нейтральный, но стоит зафиксировать поведение).
- **Files:** `solution/src/utils/head_conflict_guard.hpp:98-117, 200-234`.
- **Описание:** Pass 2 включает ВСЕХ агентов с `counter==0 && staged.front()==FW`,
  в т.ч. находящихся в `delay` (комментарий 98-109 объясняет: иначе race с
  `simulate_delay()`). В `case 2` (2+ free-F, нет mid-F) сортировка ставит
  non-delayed первыми и блокирует «хвост». Если ВСЕ кандидаты delayed → keep
  `candidates[0]` (delayed), блок остальных; но кип-агент всё равно сделает W
  (delay) → клетка остаётся свободной ЭТОТ тик, продуктивного хода нет ни у кого.
- **Why:** это не deadlock (guard ре-ранится каждый тик, на следующем delay может
  сняться), но в сценах с высоким delay_pct (room-A, warehouse) guard может лишний
  тик «придержать» клетку, отдав её агенту, который физически не двинется.
  Throughput-нейтрально в большинстве, но на delay-heavy — мелкая потеря пропускной.
- **Suggestion:** в `case 2` при выборе кип-агента предпочитать non-delayed; если
  ВСЕ delayed — никого не «держать» как winner (всё равно W), а блокировать всех
  одинаково (они не стартуют F в этот тик из-за delay). Проверить на room-A с
  высоким pDelay, что schedule-errors не растут.

---

## PERF

### [medium] `Matrix::fill` / copy-ctor — ручной поэлементный цикл вместо `std::fill_n` / `std::copy` (огромный init-fill на iron)
- **Category:** perf.
- **Files:** `solution/src/utils/matrix.hpp:153-158` (`fill`),
  `matrix.hpp:75-78` (copy-ctor loop), `matrix.hpp:36-39` (construct loop — ок,
  это placement-new). Горячий потребитель: `epibtx.cpp:2159-2160`
  (`used_pos/used_edge.assign_shape_fill`, iron ≈ 49M+ `uint32_t` writes, см.
  коммент 2154), и per-build `pepibtx.cpp:996-998`.
- **Описание:** `fill` пишет `data_[i] = value` в ручном `for` по `linear_size()`.
  Для trivially-copyable `T` (вся область — `Matrix<uint32_t>`) это идиома под
  `std::fill_n` (libstdc++ распознаёт и опускает в `memset`-класс рутину для
  1-байтовых паттернов / векторизованный store для 4-байтовых). Ручной цикл с
  `operator=` от `const T&` оптимизатор обязан САМ распознать — не гарантировано
  под `-O2` без `-march`. Copy-ctor аналогично пишет поэлементно вместо
  `std::copy`/`memcpy` для trivially-copyable.
- **Why:** `assign_shape_fill` в ctor EPIBTX на iron = десятки млн записей
  (документировано в самом коде, :2154 «≈49M cell writes»); хоть это one-time на
  карту, оно в preprocess-бюджете (30s лимит на eval) и на iron, где память/время
  и так на грани (OOM-история в kDefaults коммент). `std::fill_n(uint32_t)`
  типично 2-4× быстрее наивного цикла на не-`-march`-сборке. pepibtx-путь —
  per-build (Phase 1), но pepibtx не флагман.
- **Suggestion:** `fill` → `std::fill_n(data_, n, value)`; copy-ctor →
  `if constexpr (std::is_trivially_copyable_v<T>) std::memcpy(...) else std::copy(...)`
  (или просто `std::copy(other.data_, other.data_+n, data_)` — для POD компилятор
  сам опустит в memcpy). Поведение идентично, выигрыш на iron preprocess + любой
  per-build Matrix-аллокации. Низкий риск (чистая замена идиомы).

---

## RISK / HYGIENE

### [medium] `build_from_env()` печатает ~108 строк в `std::cerr` БЕЗУСЛОВНО — в т.ч. в submission-сборке
- **Category:** risk (нарушает silent-submission дисциплину проекта).
- **Files:** `solution/src/utils/config.cpp:45-48, 68-71, 169-172, 203-206,
  226-229, 245-252` (каждый `parse_*_env` + `parse_enum_env`), вызываются 108 раз
  из `build_from_env` (`config.cpp:255-428`).
- **Описание:** каждый `parse_*_env` делает `std::cerr << "[straple_config] " <<
  name << " resolved to " << value << " (source=...)\n"; std::cerr.flush();`
  БЕЗ всякого гейта по `LORR_DEBUG`/`LORR_LOG_*`. `dump_config()` (config.cpp:475)
  правильно гейтится через `LOG(GENERAL,INFO,...)` (no-op в submission), НО сырой
  per-field резолв-лог — нет. Итог: ~108 строк + 108 `flush()` на старте eval-
  бинарника даже в release.
- **Why:** весь `log.hpp` построен ради zero-overhead silence в submission
  («в submission разворачивается в no-op», debug_log.hpp:7-8; правило проекта в
  CLAUDE.md). Этот резолвер обходит дисциплину: 108 синхронных `flush()` на старте
  (мелкая, но реальная задержка инициализации), плюс если eval ограничивает/
  парсит stderr — это шум поверх легитимных `[straple_bridge]`-сообщений. Каждая
  строка ещё и зовёт `flush()` отдельно (worst-case для буферизации).
- **Suggestion:** гейтить резолв-лог одним флагом (env `LORR_CONFIG_VERBOSE` или
  тем же compile-гейтом, что `LOG`). Минимально — собрать резолв в один LOG-вызов
  в конце `build_from_env` вместо 108 сырых `cerr`+`flush`. Warning'и о невалидном
  env оставить безусловными (они важны). Снимает 108 flush из старта submission.

### [low] `Randomizer` default-seed = 42 (детерминизм по умолчанию — фиче-нюанс, не баг)
- **Category:** risk (потенциальная фича / source of correlated runs).
- **Files:** `solution/src/utils/randomizer.cpp:7` (`generator(42)`).
- **Описание:** дефолтный `Randomizer()` сидится константой 42. Все LNS-солверы
  ре-сидятся явно per-solve (`epibtx_lns.cpp:259` `rnd = Randomizer(seed)`), так
  что флагман детерминирован by-design (хорошо для воспроизводимости бенча). Но
  если где-то создаётся `Randomizer()` без ре-сида и используется напрямую —
  получит одинаковую последовательность во всех инстансах/потоках.
- **Why:** грепнул — все горячие пути ре-сидятся, так что это НЕ активный баг.
  Фиксирую как риск: при добавлении нового рандом-потребителя легко забыть ре-сид
  и получить скоррелированные «случайные» выборы (особенно в multi-thread
  portfolio, где разнообразие сидов — смысл параллелизма).
- **Suggestion:** ничего срочного. Опционально — в multi-thread контекстах
  по умолчанию мешать `thread-id`/`time` в сид (как уже делает `pepibtx_lns2.cpp:548`
  `0xC0FFEE ^ 0x9E3779B9...*(i+1)`), чтобы дефолт не давал идентичные потоки.

---

## FEATURE / THROUGHPUT (utils-scoped)

### [low] `tools.hpp::launch_threads` всегда спавнит `threads_num` std::thread — нет fast-path для 1 потока
- **Category:** feature/perf (мелкий).
- **Files:** `solution/src/utils/tools.hpp:12-21`.
- **Описание:** `launch_threads(n, foo)` безусловно создаёт `vector<std::thread>(n)`
  и join'ит. При `n==1` это всё равно отдельный поток (спавн+join overhead ~10-50µs)
  вместо инлайн-вызова `foo(0)`. Используется в multi-threaded preprocess/recompute
  (dijkstra recompute «launch_threads(config.threads)», HM build).
- **Why:** на прогонах `--threads 1` (стандарт для simple/tunel/dense, см.
  bench_run_convention) каждый `launch_threads(1, ...)` платит лишний спавн/join.
  Для частых вызовов (per-boundary dijkstra recompute) это набегает. Не критично,
  но бесплатно убирается.
- **Suggestion:** в начале `launch_threads` — `if (threads_num <= 1) { foo(0);
  return; }`. Семантика идентична (foo(0) на вызывающем потоке), убирает thread
  overhead на single-thread прогонах. Низкий риск.


---

## ▼ Область: epibt_core

# Improvement audit — EPIBT core + planner dispatch

Область: `solution/src/planner/epibt/` (epibt, epibt_lns, pepibt_lns, operations,
operations_map, deadlock_force_rotate, plan_stats), `planner_dispatch.cpp`,
`planner_metrics.hpp`. Анализ ТОЛЬКО — код не менялся. Верификация по коду
(тела функций, вызовы, default-значения config). Где уверенность < 8/10 — явно
помечено.

Контекст для приоритизации (verified по `config.hpp:1280-1303`): флагман =
`EPIBTX_LNS` + `PlannerMode::STEP`. В STEP-режиме `plan_paths_impl` выходит на
`planner_dispatch.cpp:1204` ДО `plan_paths_epibt_family` — планер дёргает
executor (`executor_dispatch.cpp`), а НЕ bridge-путь этого файла. Значит:
- Баги в `plan_paths_epibt_family` / `temp_grid` / `model.step` бьют только
  `PlannerMode::DEFAULT` (бенч-прогоны EPIBT/MSEPIBTX в sync, S-track форсит
  `planner=DEFAULT` но там наш солвер вообще не работает).
- Плейн `EPIBT`/`EPIBT_LNS`/`PEPIBT_LNS` — НЕ флагман (старая undirected-edge
  модель; флагман — EPIBTX directed-6-edge). Их находки ниже severity, но они
  диспатчатся и бенчатся.
- `EPIBTX_TICK(_MICRO)` / `MSEPIBTX*` используют общий
  `deadlock_force_rotate.hpp` и `operations.cpp` из этой области — баги там
  достают submission-семейство (#9..#12 на MSEPIBTX).

Дубли с `readme/planners/improve.md` / `todo.md` исключены: per-action (не
per-tick) reservation model EPIBT там описана как фича (EPIBTX_TICK fix), не
повторяю.

---

## BUG / CORRECTNESS

### [MEDIUM] EPIBTX_TICK: dispatch зовёт `solve()` дважды → deadlock-счётчики тикают 2× за планинг-шаг
- **file:** `planner_dispatch.cpp:896` и `:907` (`[](auto &s){ s.solve(); s.solve(); }`),
  тело — `epibtx/epibtx_tick.cpp:639-654` + `compute_deadlock_force_rotate`
  (`epibt/deadlock_force_rotate.hpp:64-80`).
- `EPIBTX_TICK::solve()` в КОНЦЕ КАЖДОГО вызова дёргает
  `compute_deadlock_force_rotate(robots, first_actions, epibtx_tick_deadlock_state())`.
  Внутри безусловно `state.consec_all_wait++` (или reset) и для каждого агента
  `state.consec_wait_per_agent[r]++` (или reset). `epibtx_tick_deadlock_state()`
  — process-static (`epibtx_tick.cpp:609-610`), persistent между планинг-шагами.
- Диспатч для `EPIBTX_TICK` и `EPIBTX_TICK_MICRO` вызывает `solve()` **дважды**
  подряд (двухпроходная доводка). Второй `solve()` снова инкрементит те же
  persistent-счётчики → за ОДИН планинг-шаг они продвигаются на 2 вместо 1.
- **why:** пороги `all_wait_threshold=5` / `per_agent_threshold=100`
  (`deadlock_force_rotate.hpp:47-48`) рассчитаны «N тиков подряд». При 2×-rate
  force-rotate срабатывает примерно вдвое раньше по реальным тикам (для all-wait:
  >5 → реально ~3 планинг-шага). Это меняет тайминг анти-deadlock эвристики
  относительно standalone-режима, где `solve()` зовётся один раз. Для
  per-agent-stuck ещё хуже: счётчик копится 2×, но сбрасывается только при
  не-WAIT first_action — на стабильном заторе порог 100 достигается за ~50
  планинг-шагов вместо 100.
- **уверенность 8/10:** двойной вызов и инкремент — verified по коду; «вдвое
  раньше» — прямое следствие. Что именно деградирует (раньше force-rotate
  обычно НЕ вредит) — не мерил, поэтому severity MEDIUM, не HIGH. EPIBTX_TICK
  не флагман (improve.md: «реализованы, не сабмичены»).
- **suggestion:** вынести `compute_deadlock_force_rotate` из `solve()` в
  отдельный метод (напр. `apply_deadlock_override()`), вызывать его РОВНО один
  раз после последнего `solve()` в диспатче; либо в диспатче для TICK-планеров
  звать `s.solve()` один раз + явный `s.finalize_deadlock()`. Так counters
  тикают ровно раз на планинг-шаг.

### [LOW] `compute_deadlock_force_rotate`: all-disabled флот даёт ложный all-wait и копит `consec_all_wait`
- **file:** `epibt/deadlock_force_rotate.hpp:56-68`.
- `all_wait` инициализируется `true`; цикл скипает disabled (`continue`) и
  ломается только на non-WAIT у НЕ-disabled. Если ВСЕ агенты disabled
  (priority==-1, бывает на старте/между задачами при пустом пуле), цикл ни разу
  не выставит `all_wait=false` → `state.consec_all_wait++` каждый тик.
- **why:** force-rotate потом не сработает (`agent_forceable` false для всех
  disabled, `forced` остаётся -1, ранний return на :116-118 НЕ сбрасывает
  `consec_all_wait` — сброс только на ветке выбора forced :158). Счётчик растёт
  безгранично; как только появится ≥1 active агент в WAIT — порог уже превышен,
  возможен немедленный «ложный» force-rotate первого подходящего агента.
- **уверенность 7/10:** логика verified; реальность «весь флот disabled
  несколько тиков подряд» зависит от сценария (редко, но на старте до раздачи
  задач возможно). Низкий impact.
- **suggestion:** считать all-wait только если есть хотя бы один не-disabled
  агент: добавить флаг `any_active`; при `!any_active` не инкрементить
  `consec_all_wait` (или сбрасывать).

### [LOW] EPIBT: мёртвая ветка `available_operation_depth` маскирует отсутствие depth-gate
- **file:** `epibt/epibt.cpp:191` (`if (get_operation_depth(desired) > available_operation_depth) continue;`),
  поле — `epibt/epibt.hpp:21` (`uint32_t available_operation_depth = -1;`).
- `available_operation_depth` инициализируется `-1` (UINT32_MAX) и НИКОГДА не
  присваивается заново в EPIBT (grep по area — только сравнение). Значит ветка
  всегда false (`get_operation_depth(...) <= UINT32_MAX`), т.е. depth-фильтр
  операций мёртв.
- **why:** не баг исполнения (поведение корректно — все ops рассматриваются),
  но это остаток механизма (в EPIBTX поле тоже есть и тоже не присваивается,
  `epibtx.cpp:1488`). Либо фича не дореализована (depth-ограничение по бюджету),
  либо ветку надо убрать. Сейчас это лишний branch в hot-loop build_impl на
  каждый desired (микро, но на 10k агентов × ~50 ops × backtracking — заметно
  предсказуемо-false).
- **уверенность 9/10.**
- **suggestion:** либо удалить мёртвую ветку и поле (если depth-gate не нужен),
  либо реализовать его (idea: anytime-сужение горизонта op при дефиците
  бюджета — рассматривать сначала короткие ops). Помечено как расширение
  «прунинг операций» из improve.md под новым углом (budget-aware op-gate).

---

## PERF

### [MEDIUM] DEFAULT-mode: `temp_grid_from_shared_env` пишет+читает temp-файл с диска НА КАЖДЫЙ планинг-шаг
- **file:** `planner_dispatch.cpp:593-594` (epibt_family), также `:248-249`
  (tfog_pibt), `:498-499` (causal); тело — `bridge/bridge_action_convert.cpp:54-81`.
- `temp_grid_from_shared_env` создаёт временный `.map`-файл в
  `temp_directory_path()`, построчно пишет всю карту (`rows×cols` символов),
  затем `Grid grid(path_str)` ПАРСИТ его с диска, затем `fs::remove`. Это
  делается на КАЖДОМ вызове `plan_paths_epibt_family` (раз на планинг-шаг в
  `PlannerMode::DEFAULT`).
- **why:** карта неизменна в пределах сценария. На fulfill/iron (rows×cols до
  ~3.4M клеток) это мегабайты записи+чтения+парсинга на диск каждый планинг-шаг.
  `Grid` нужен только для `ActionModelWithRotate model` (см. находку ниже —
  в horizon-пути его результат вообще отбрасывается). Чистый I/O-оверхед в
  планер-бюджете. Не на флагман-пути (STEP), но бьёт все DEFAULT-mode бенчи
  EPIBT/MSEPIBTX/causal и TFOG.
- **уверенность 9/10:** disk-I/O verified по коду; «каждый шаг» — из того, что
  это локальная переменная в теле функции, вызываемой раз на планинг-шаг.
- **suggestion:** построить `Grid` ОДИН раз (lazy-static / член bridge-state,
  ключ = (rows,cols,map-hash)) и переиспользовать; ещё лучше — конструктор
  `Grid` из in-memory `env->map` без файла (добавить overload `Grid(rows, cols,
  const vector<int>& map)`), чтобы вообще убрать filesystem из планер-пути.

### [LOW] DEFAULT-mode horizon-путь: `model.step()` гоняется ради санитайза, который потом отбрасывается
- **file:** `planner_dispatch.cpp:703` (`(void)model.step(roll, lo_actions, tick);`)
  → `:724-725` (`fill_plan_from_epibt_horizon(epibt_action_horizon, ...)`).
- `ActionModelWithRotate::step` модифицирует `lo_actions` in-place: заменяет
  коллизионные действия на W (`inc/ActionModel.h:23` non-const ref; тело
  `ActionModel.cpp:769-790` `actions[i] = decided_actions[i]`). В horizon-ветке
  план строится из `epibt_action_horizon` (raw EPIBT), а санитайзнутый
  `lo_actions` идёт ТОЛЬКО в `log_wait_replacements_if_enabled` (диагностика).
- **why:** для корректного EPIBT-плана first-primitives уже collision-free
  (reservation table), поэтому step-санитайз — no-op по результату; но сам
  `model.step` (рекурсивный resolve по всем N агентам + box-bins +
  `result_states`) гоняется ВСЕГДА. В DEFAULT-mode это лишняя O(N)-работа на
  планинг-шаг чисто ради лога. (В rolling-family ветке :721-723 результат
  step используется — там корректно.)
- **уверенность 8/10:** что результат step в horizon-ветке не используется для
  плана — verified; что санитайз там no-op для валидного EPIBT — следует из
  reservation-инварианта (но это допущение о корректности EPIBT, поэтому LOW,
  не «удалить безусловно»).
- **suggestion:** в horizon-ветке гонять `model.step` только при включённом
  wait-replacement-логе (`log_wait_replacements_if_enabled` уже env-gated —
  пробросить тот же гейт на сам step). Связано с находкой выше: уберёт и нужду
  в `Grid` на horizon-пути, если step выключен.

### [LOW] `OperationsMap` хранит 3 полных Path-вектора на (node × operation) — память O(nodes × ops × depth)
- **file:** `epibt/operations_map.hpp:13-20`, ctor `operations_map.cpp:50-58`.
- `map_nodes` / `map_edges` / `map_poses` — каждый
  `vector<vector<Path>>[node][op]`, Path = `vector<uint32_t>` длины depth.
  Итого 3 × nodes_size × ops_size × depth × 4B + per-vector overhead.
- **why:** на больших картах nodes_size = 4F (≈ 4×cells). iron F≈2.2M →
  nodes≈8.9M; ops_size (depth=3) ~40-50; depth=3 → 3×8.9M×45×3×4B ≈ 14 GB+
  только на это (плюс `vector<Path>` header'ы — ещё ×N). На сервере 125 GiB
  влезает, но это значимая статическая аллокация, дублирующая `Graph::to_node`/
  `to_edge` (через них всё это вычислимо). `get_*_path` — горячий путь
  (get_used / add_path / smart_dist), но он бьёт по `[node][op][depth]` —
  cache-miss-тяжёлый из-за вложенных vector'ов (двойная индирекция).
- **уверенность 7/10:** размерность verified; что это «слишком» — зависит от
  карты (на флагман-EPIBTX используется своя `forward_edges6`, не этот класс;
  плейн-EPIBT с этим классом на iron в DEFAULT — узкое место по RAM+cache).
- **suggestion:** (а) хранить как flat `vector<uint32_t>` с индексацией
  `[(node*ops + op)*depth + d]` (один аллок, cache-friendly, убирает per-Path
  header); (б) либо вычислять путь на лету из `Graph` (depth=3 — дёшево), сэкономив
  всю структуру. Под флагом/замер: плейн-EPIBT не флагман.

---

## RISK / FRAGILITY

### [MEDIUM] EPIBT_LNS::parallel_solve игнорирует приоритет старта (rnd-агент), теряет priority-inheritance гейт
- **file:** `epibt/epibt_lns.cpp:110-117` (`parallel_solve`), сравнить с
  `try_build` :43-67 (нет `robots[to_r].priority <= inheritance_priority` гейта,
  в отличие от EPIBT::build_impl :208).
- В `EPIBT_LNS::try_build` (LNS-вариант) push-гейт НЕ содержит проверку
  `priority <= inheritance_priority` (есть только curr_visited / revisit). То
  есть LNS-проход может вытеснять агента с ЛЮБЫМ приоритетом (включая более
  «достойного»), полагаясь только на `consider()` (score не упал). Это by-design
  для LNS (рандом-рестарты улучшают глобальный score), НО `parallel_solve`
  стартует с `rnd.get(0, robots.size()-1)` без учёта `order`/power — и работает
  на КОПИИ robots в каждом потоке (`pepibt_lns.cpp:29` `local_robots = robots`).
- **why:** для 1 агента (`robots.size()==1`) `rnd.get(0, 0)` ок;
  но потенциальный edge — `robots.size()==0`: `rnd.get(0, robots.size()-1)` =
  `rnd.get(0, UINT32_MAX)` (т.к. `robots.size()-1` для uint32 == 4294967295).
  Затем `try_build(r)` с r из [0, UINT32_MAX] → `remove_path(r)` →
  `ASSERT(0 <= r && r < robots.size())` (epibt.cpp:155) поймает (assert id 34),
  но это loud-crash на пустом флоте, а не graceful. `solve()` (не parallel)
  обёрнут циклом `while get_now()<end_time` и тоже звал бы build на пустом
  order (пустой цикл — ок). parallel_solve — НЕ защищён от N==0.
- **уверенность 7/10:** N==0 (ноль агентов) на eval вряд ли (есть
  verify_agents_connected), но это формально UB-граница uint-underflow →
  out-of-range rnd → assert. PEPIBT_LNS не флагман.
- **suggestion:** в начале `parallel_solve` / `PEPIBT_LNS::solve`
  `if (robots.size()==0) return;`. Аналогично проверить остальные `rnd.get(0,
  robots.size()-1)` на underflow при N==0 (grep по семейству).

### [LOW] EPIBT scoring может переполниться при суммировании по большому флоту — проверить headroom
- **file:** `epibt/epibt.cpp:124-127` (`update_score`), :116 (`dist*ops_size`).
- `cur_score` (double) аккумулирует `sign*diff*robot_power[r]`, где `diff` =
  `get_smart_dist(r,0) - get_smart_dist(r,desired)`, а smart_dist =
  `int64 dist * ops_size - desired`. На iron HM до ~2.2M, ops_size~45 →
  smart_dist до ~10^8, diff до ~10^8, × power (≤1.0) × 10k агентов → |cur_score|
  до ~10^12. Double mantissa 53 бита (~9×10^15) — пока headroom есть.
- **why:** не баг сейчас, но `cur_score` — double, а diff целочисленный
  большой; при росте ops_size (depth=4+) или карт больше iron возможна потеря
  точности в `consider()` (`old_score - 1e-6 <= cur_score`,
  `epibt_lns.cpp:11-16`): при |score|~10^12 epsilon 1e-6 теряется в floating
  noise (ULP при 10^12 ≈ 2×10^-4 >> 1e-6) → `consider()` фактически сравнивает
  с нулевым допуском, иногда принимает строго-равные/чуть-хуже планы как
  улучшение (или наоборот). Это не «корректность движения», а качество LNS-фильтра.
- **уверенность 6/10:** headroom-расчёт verified; реальный эффект на throughput
  — гипотеза (нужен замер epsilon-чувствительности). Помечено как «проверить».
- **suggestion:** держать score в `int64_t` (всё слагаемые целые, кроме
  robot_power — но power можно вынести как целочисленный вес/ранг) ИЛИ
  масштабировать epsilon относительно |score| (`old_score*(1-rel_eps)`). EPIBTX
  использует ту же схему (`epibtx_lns.cpp` — проверить там же).

### [LOW] `init_operations` shift-closure: молчаливая хрупкость при изменении `verify_operation`
- **file:** `epibt/operations.cpp:193-218` (`get_operation_next` лямбда +
  `FAILED_ASSERT(25)`).
- `get_operation_next(ABC)=BCW` ищет сдвинутую op в пуле; если её нет →
  `FAILED_ASSERT`. Пул должен быть замкнут под left-shift+WAIT-pad. Любое
  изменение `verify_operation` (фильтров) может это сломать → init-crash для
  ВСЕХ планеров, использующих `get_operation_next` (MSEPIBTX #9..#12,
  EPIBTX_MICRO/TICK — verified grep'ом).
- **why:** loud-fail (не silent), но связь «правка фильтра ops → краш
  submission-флагмана MSEPIBTX на старте» неочевидна из места правки.
- **уверенность 8/10.**
- **suggestion:** добавить unit-инвариант (или comment-ссылку прямо в
  `verify_operation`): «любой фильтр обязан сохранять shift-closure пула, иначе
  get_operation_next упадёт». Альтернатива — fallback в `get_operation_next`:
  при отсутствии точного shift искать ближайшую по trajectory op вместо краша.

---

## FEATURE / IDEA (throughput)

### [LOW→MED] EPIBT/EPIBTX: tie на priority (== HM-distance) блокирует взаимное вытеснение равноудалённых агентов
- **file:** `epibt/epibt.cpp:208` (гейт `robots[to_r].priority <=
  inheritance_priority`), priority задаётся как distance в
  `bridge/bridge_state_convert.cpp:213-223` (`robot.priority = d`, d = Σ HM по
  waypoint-цепочке).
- Priority = целочисленная HM-дистанция → у многих агентов она СОВПАДАЕТ
  (особенно на плотных open-rand, где толпа на одинаковом расстоянии от целей).
  Гейт `<=` запрещает вытеснять агента с РАВНЫМ приоритетом → равноудалённые
  агенты не могут уступить друг другу в build_impl, ход откатывается в WAIT
  (это согласуется с диагнозом improve.md «priority-gate queue-block», но там
  угол — inheritance ≤; здесь конкретно про массовые ties из-за целочисленной
  дистанции-приоритета).
- **why:** на open-rand 37% (потолок из autoresearch_iter1) много genuine
  queuing именно из-за неразрешимых ties; deadlock_force_rotate спасает только
  глобальный all-wait, не локальные ties.
- **уверенность 6/10:** механизм verified; что tie-break даст throughput —
  гипотеза (autoresearch уже пробовал inter-pass yield → flat). Новый угол:
  не yield, а tie-break САМОГО priority вторичным ключом (напр. дробная часть
  HM по реальному пути, или stuck-счётчик), чтобы ties стали строгим порядком
  и вытеснение разблокировалось.
- **suggestion:** ввести составной приоритет `(d, secondary)` где secondary
  детерминированно различает равноудалённых (agent_id уже есть в order-сорте,
  но НЕ в inheritance-гейте). Под флагом, default-off, гейт по типу карты
  `*_RANDOM_ONLY`. Замер на rand-C (самый чувствительный).

### [LOW] PEPIBT_LNS: первый поток дублирует main-результат, портфель не дедуплицирует seed
- **file:** `epibt/pepibt_lns.cpp:13-56`.
- `main` (EPIBT_LNS) решается на `best_desires`, кладётся в `results_pack[0]`,
  затем `launch_threads(threads)` — каждый поток с `rnd(seed*(thr+1)+const)`
  решает с НУЛЯ от того же `best_desires`. Поток thr=0 стартует с тем же seed-базисом,
  что main уже отработал → высокая вероятность повтора траектории поиска
  (трата одного worker'а на ~дубликат main).
- **why:** портфель из `threads` воркеров эффективно даёт `threads-1`
  независимых рестартов (один ~дублирует main). На малых budget/малых картах
  это заметная доля бюджета.
- **уверенность 6/10:** «дубликат» вероятностный (rnd-shuffle разный), но
  стартовая точка идентична. Низкий impact, PEPIBT_LNS не флагман.
- **suggestion:** не запускать main отдельно ИЛИ дать main другой seed-базис,
  чтобы все `threads` воркеров покрывали разные регионы. Дёшево.

---

## Сводка для оркестратора (severity desc)

| # | sev | cat | file | суть |
|---|-----|-----|------|------|
| 1 | MED | bug | epibtx_tick.cpp:639 ↔ dispatch:896 | double-solve → deadlock counters 2×/step |
| 2 | MED | perf | bridge_action_convert.cpp:54 (dispatch:593) | temp .map файл на диск каждый планинг-шаг (DEFAULT) |
| 3 | MED | risk | epibt_lns.cpp:110 | parallel_solve N==0 → uint underflow в rnd.get |
| 4 | MED→ | feat | epibt.cpp:208 | priority-ties (=HM dist) блокируют вытеснение |
| 5 | LOW | bug | deadlock_force_rotate.hpp:56 | all-disabled флот копит consec_all_wait |
| 6 | LOW | bug | epibt.cpp:191 | мёртвая ветка available_operation_depth |
| 7 | LOW | perf | dispatch:703 | model.step-санитайз отбрасывается в horizon-ветке |
| 8 | LOW | perf | operations_map.hpp:13 | 3× vector<vector<Path>> память/cache |
| 9 | LOW | risk | epibt.cpp:124 | double score epsilon при |score|~10^12 |
| 10| LOW | risk | operations.cpp:193 | shift-closure молчаливая хрупкость |
| 11| LOW | feat | pepibt_lns.cpp:13 | поток-0 портфеля дублирует main |


---

## ▼ Область: bridge

# Improvement audit — область `bridge` (`solution/src/bridge/`)

Ревью на СУТЬ (баги / корректность / perf / фичи / риски), НЕ стиль и не dead-code
(их покрыл `refactor_history/refactor_audit/bridge.md`). Каждая находка
верифицирована по коду: открыто тело функции, прослежены вызовы (греп по
`solution/src`, `inc/`), сверены типы (`State`, `Task`, `Position`, `HeuristicMatrix::get`,
`Graph::get_node`, `Map`), учтён release-режим сборки.

Файлы прочитаны целиком: `shared_env_bridge.{hpp,cpp}`, `shared_env_bridge_internal.hpp`,
`bridge_state_convert.cpp`, `bridge_action_convert.cpp`, `bridge_logging.cpp`,
`signal_backtrace.{hpp,cpp}`.

> **КЛЮЧЕВОЙ КОНТЕКСТ (определяет severity большинства находок).** Submission/eval
> собирается с `ENABLE_ASSERT` выкл → `ASSERT(...)` и `FAILED_ASSERT(...)`
> разворачиваются в `(false)` (полный no-op, `utils/assert.hpp:19-23`). Значит ВСЕ
> защитные `ASSERT` в `fill_robots_from_roll`, в `HeuristicMatrix::get`, в
> `Graph::get_node` на eval-сборке ОТСУТСТВУЮТ. Любой путь, который в debug «упал бы
> по ASSERT», на eval молча продолжает с garbage/OOB. Это переводит часть
> «assert защищает» в реальные latent-баги (хедж: для срабатывания нужен
> невалидный вход, который сервер-генератор задач обычно не даёт — отсюда low/medium,
> а не high).

---

## BUG / CORRECTNESS

### [correctness, medium] Несимметричная валидация цели в priority-цепочке `fill_robots_from_roll`: `tg` (следующий waypoint) НЕ проверяется перед `get_hm().get(node, tg)`
- **File:** `solution/src/bridge/bridge_state_convert.cpp:213-223`
- **Что:** при расчёте `robot.priority` цикл считает `d += get_hm().get(get_graph().get_node(ps), tg)`,
  где `s = t.locations[j]+1` (источник сегмента) проверяется через `Position ps(s,0); if (!ps.is_valid()) continue;`
  (строки 217-219), а вот **`tg = t.locations[j+1]+1` (цель сегмента) НЕ валидируется** —
  передаётся прямо в `get_hm().get(..., tg)`.
- **Why (по коду):** `HeuristicMatrix::get(source_node, target_pos)` (heuristic_matrix.hpp:266-307):
  для Precomputed читает `pos_to_row_[target_pos]`, для Lazy — то же. ASSERT
  `target_pos && target_pos < matrix_size_` (строки 274/282) на eval **стрипнут**.
  Если `tg` — клетка-стена: `pos_to_row_[tg]==0` → читается «фиктивная» нулевая строка →
  мусорный вклад в priority (не креш). Если `tg >= matrix_size_` (out-of-bounds) или
  `tg==0` (т.е. `t.locations[j+1]==-1`) → `pos_to_row_[tg]` это **OOB-чтение**, UB.
  Источник `s` от этого защищён (`is_valid()`), цель `tg` — нет. Дополнительно: `tg==0`
  невозможно отбраковать здесь, т.к. проверки на `locations[j+1]>=0` нет (а `Task.locations`
  — `vector<int>`, sentinel `-1` встречается в `get_next_loc`, Tasks.h:26).
- **При каком входе:** задача с waypoint'ом вне карты / на препятствии / `-1` в середине
  последовательности. На штатном eval-сервере waypoint'ы — валидные free-клетки, поэтому
  на практике не стреляет (хедж — отсюда medium, не high); но это единственная асимметрия:
  соседний цикл построения `targets_seq` (строки 197-211) КАЖДЫЙ waypoint валидирует
  (`wp<0 || >=map.size() || map[wp]!=0 → continue`), а priority-цикл — нет.
- **Suggestion:** в priority-цикле добавить такую же валидацию `tg` перед `get`:
  пропускать сегмент, если `t.locations[j+1] < 0`, либо `tg==0 || tg>=map.size() ||
  map[tg]!=0`. Или переиспользовать уже отфильтрованный `targets_seq` (он валиден) для
  расчёта priority вместо второго прохода по сырым `t.locations`. Заодно устранит
  double-walk по locations.

### [correctness, low] `clamp_cell_index` зажимает индекс, но НЕ избегает препятствия → агент может получить `node==0`, дальше EPIBT индексит граф нулевым узлом (assert стрипнут)
- **File:** `solution/src/bridge/bridge_state_convert.cpp:155-169` (+ `clamp_cell_index` :100-122)
- **Что:** `clamp_cell_index` делает `std::clamp(loc, 0, cap-1)` — гарантирует только
  in-bounds, НЕ free-cell. Дальше `robot.node = get_graph().get_node(robot.pos)`; для
  клетки-стены `Graph::get_node` (graph.cpp:174-180) вернёт `pos_to_node[pos][dir]` = 0
  (NONE), т.к. `pos.is_valid()`-ASSERT стрипнут.
- **Why (по коду):** строки 157 (`ASSERT map[cell]==0`) и 169 (`ASSERT robot.node!=0`) на
  eval = no-op. `assert_epibt_robots_graph_ok` (bridge_action_convert.cpp:83-87) — тоже
  ASSERT, тоже стрипнут. Робот с `node=0` уходит в EPIBT; `Graph::get_to_node(0, action)`
  (graph.cpp:188-191) с `ASSERT(0<node)` стрипнутым читает `to_node[0][action]` — формально
  в пределах массива (узел 0 существует), но семантически мусор → агент «телепортируется»/
  планирует от неверного узла.
- **При каком входе:** агент на клетке-препятствии (рассинхрон sim ↔ карта) ЛИБО
  `st.location` сильно OOB (clamp в `cap-1` — угловая клетка, может оказаться стеной).
  В норме симулятор такого не даёт → low. Но clamp здесь выступает «глушилкой», которая
  превращает явный краш (debug) в тихий мусор (release).
- **Suggestion:** при клампе/невалидной/obstacle-клетке — не просто bound index, а
  fallback на ближайшую free-клетку или на предыдущую валидную позицию агента; либо
  оставить агента в WAIT (target=self) и НЕ строить для него операции. Минимум — заменить
  стрипаемый `ASSERT(map[cell]==0)` на runtime-проверку с безопасной деградацией (как уже
  сделано в priority/targets-цикле через `continue`).

### [risk, low] `apply_step_sync_test_mode_gate` / `ensure_test_type_initialized` мутируют глобальный config (`set_planner_mode`) и `get_test_type()` без синхронизации
- **File:** `solution/src/bridge/shared_env_bridge.cpp:175-198` (gate),
  `:598-639` (`ensure_test_type_initialized`), `set_planner_mode` — `utils/config.cpp:447-449`
- **Что:** `set_planner_mode(SYNC_STEP)` пишет `mutable_config_instance().planner.mode`.
  Вызывается из `ensure_test_type_initialized`, который дёргается из `use_straple_planner(env)`,
  `use_straple_scheduler(env)` и `init_from_shared_env`. Идемпотентность держится на
  не-атомарном чтении/записи глобала `get_test_type()`.
- **Why (по коду):** в LoRR-харнессе `MAPFPlanner::initialize` и `TaskScheduler::initialize`
  — разные точки входа; если они инициализируются на разных потоках конкурентно, два потока
  могут одновременно увидеть `get_test_type()==UNDEFINED`, оба пройти gate, один писать
  `planner.mode` пока другой его читает в `plan_paths_impl`/executor. Гонка на enum —
  benign на x86 (выровненная запись), но формально UB и может задвоить cerr-баннер.
- **При каком входе:** только если harness реально стартует planner/scheduler-init
  параллельно (обычно последовательно → low). 
- **Suggestion:** защитить первую инициализацию `std::once_flag` / `std::call_once` (как уже
  сделано для `init_called` в `init_from_shared_env:577`), либо явно задокументировать
  single-thread-init контракт. `set_planner_mode` после старта планирования вообще опасен —
  он меняет режим «под ногами» у уже работающего executor'а.

### [risk, low] `EnvTaskRestorer` временно мутирует общий `exec_env` (move-out полей) — окно несогласованного состояния + потеря данных при исключении до конструирования restorer'а
- **File:** `solution/src/executor/executor_dispatch.cpp:3190-3231` (вызывает `bridge::fill_robots_from_roll`)
- **Что:** чтобы `fill_robots_from_roll` увидел task-данные (на executor-side `exec_env`
  они пусты), код `std::move`-ит `env->{goal_locations,curr_task_schedule,task_pool}` в
  локальные `saved_*`, кладёт туда копии из `bridge::TaskDataCache`, читает, и RAII-restorer
  возвращает назад. `fill_robots_from_roll` определён в bridge — поэтому это в зоне ревью
  bridge-контракта.
- **Why (по коду):** (1) между снятием lock (3206) и конструированием `EnvTaskRestorer`
  (3225) есть строки 3207-3227; если там бросит (маловероятно — только move'ы и `return`),
  оригиналы (в `saved_*`) уничтожатся при размотке, а `env` останется с cache-данными
  навсегда. (2) Восстановление полей — три отдельных move в `~EnvTaskRestorer`; если любой
  потребитель `exec_env` (другой исполнительный путь, коллектор heatmap) читает эти поля,
  пока они moved-out (пустые), увидит несогласованный снимок. Подтверждено, что worker
  получает `Robots` по value и `exec_env` не трогает (3245-3248), но другие executor-пути
  на том же потоке — под вопросом.
- **При каком входе:** конкурентный доступ к `exec_env->task_pool` во время окна swap.
  На одном executor-потоке безопасно (sequential), отсюда low; но конструкция хрупкая.
- **Suggestion:** не мутировать общий `env`. Дать `fill_robots_from_roll` перегрузку,
  принимающую task-данные явным аргументом (`const TaskDataCache&` или три `const&`-вектора),
  вместо чтения из `env`. Это уберёт и swap-окно, и зависимость bridge-хелпера от того,
  что вызывающий «подкрутил» поля env.

---

## PERF

### [perf, medium] `temp_grid_from_shared_env`: запись `.map`-файла на диск + чтение обратно НА КАЖДЫЙ plan-call (DEFAULT-mode и TFOG/causal планеры)
- **File:** `solution/src/bridge/bridge_action_convert.cpp:54-81` (определение),
  call-sites `solution/src/planner/planner_dispatch.cpp:248, 498, 593`
- **Что:** функция формирует временный путь (`std::mt19937` от `random_device`),
  пишет в него `std::ofstream` ВСЮ карту построчно (`rows×cols` символов), затем
  `Grid grid(path_str)` парсит файл с диска, и файл удаляется. Это полный disk round-trip
  на построение объекта `Grid`, который потом скармливается `ActionModelWithRotate`.
- **Why (по коду):** `plan_paths_epibt_family` (planner_dispatch.cpp:593) зовёт её на
  каждый planning-cycle EPIBT-семейства в **DEFAULT-режиме**. Карта статична весь прогон —
  файл идентичен от тика к тику. Для крупных карт (iron 1800×1912 ≈ 3.4M симв., fulfill
  ~70k) это десятки/сотни КБ I/O + повторный парсинг + аллокации `Grid` каждый тик.
  Смягчающий факт: флагман работает в STEP-режиме, где `plan_paths_impl` рано выходит
  (planner_dispatch.cpp:1204-1207) и эта ветка НЕ исполняется — реальный планинг идёт в
  executor, который temp-grid НЕ строит (грепнул executor_dispatch.cpp — ни одного
  `temp_grid_from_shared_env`). Отсюда medium: бьёт DEFAULT-mode прогоны (combined-track
  бенчи, TFOG/causal сравнения), не основной eval-путь.
- **Suggestion:** построить `Grid` / `ActionModelWithRotate` ОДИН раз (как backend-singleton,
  рядом с `get_map()/get_graph()` в `ensure_backend`) и переиспользовать. `Grid` строится из
  тех же `env->rows/cols/map`, что и `get_map()` — можно дать `Grid`-конструктор из
  in-memory grid (без файла) или закэшировать готовый объект. Убирает per-tick fs-операции и
  парсинг полностью.

### [perf, low] `plan_paths_tfog_pibt`: каждый plan-call строит temp-grid + ActionModel + `model.step`, результат которого ВЫБРАСЫВАЕТСЯ (мёртвая работа вне debug)
- **File:** `solution/src/planner/planner_dispatch.cpp:231-251`
- **Что:** в блоке 231-251 (НЕ под `#ifdef LORR_DEBUG`) строится `first_col`, копируется
  `prev = phy_snap`, зовётся `temp_grid_from_shared_env` + `ActionModelWithRotate model` +
  `model.step(prev, first_col, tick)`. `prev` — локальная и после 250 не используется;
  `model.step` лишь мутирует `prev` (для side-effect логов внутри model). План в executor
  отдаётся отдельно через `fill_plan_from_epibt_horizon` (строка 252).
- **Why (по коду):** единственный потребитель результата `model.step` — это `prev`, которая
  не читается. Полезный side-effect — только `log_geo_snapshot` (246, сам gated env-флагом).
  То есть в проде это disk round-trip + симуляция шага вхолостую на каждый TFOG_PIBT-тик.
- **При каком входе:** только при `planner.type==TFOG_PIBT` (не флагман) → low.
- **Suggestion:** перенести блок 247-250 под `#ifdef LORR_DEBUG` / `if (env_flag(geo))` —
  он нужен только для гео-валидации. В проде — сразу `fill_plan_from_epibt_horizon`.

### [perf, low] `fill_robots_from_roll`: двойной проход по `t.locations` (targets_seq + priority chain) на каждого агента каждый boundary
- **File:** `solution/src/bridge/bridge_state_convert.cpp:197-223`
- **Что:** сначала цикл 203-211 строит `targets_seq` (валидирует и пушит каждый waypoint),
  потом цикл 214-222 ОТДЕЛЬНО проходит те же `t.locations[idx_next_loc..]` ради priority.
  Два прохода + повторные `Position`-конструкции + `get_graph().get_node` на одних и тех же
  клетках.
- **Why (по коду):** `targets_seq` уже содержит валидные 1-based клетки той же
  последовательности (`next_cell+1`, затем валидные `wp+1`). Priority можно считать прямо в
  первом проходе, переиспользуя уже посчитанные узлы/клетки, без второго walk и без повторной
  валидации. Вызывается per-agent в `fill_robots_from_roll` (executor boundary + каждый
  scheduler-call) — на 10k агентов это 10k лишних проходов по waypoint-спискам за тик.
- **Suggestion:** слить в один проход: накапливать `d` (priority) по мере построения
  `targets_seq`, используя соседние валидные клетки. Бонус — автоматически чинит находку
  «несимметричная валидация `tg`» (priority пойдёт по уже-валидированным точкам).

---

## FEATURE / IDEA (throughput)

### [feature, low] `delay_prefix_ticks_from_state` всегда отдаёт фиксированную константу (env `LORR_..._DELAY_PREFIX_TICKS`, default 1) — игнорирует фактический горизонт делея агента
- **File:** `solution/src/bridge/bridge_state_convert.cpp:63-80` (используется в
  `fill_robots_from_roll:168` → `robot.delay_prefix_ticks`)
- **Что:** при `st.delay.inDelay` функция возвращает глобальную статик-константу `v`
  (читается раз из env, default 1) для ВСЕХ агентов, не глядя на `st.delay.minDelay/maxDelay`
  (они есть в `Delay`, печатаются в `operator<<`, States.h:64-65).
- **Why (по коду):** `robot.delay_prefix_ticks` — это сколько тиков EPIBT держит агента
  «закоммиченным в WAIT» из-за делея. Один и тот же префикс для агента, который «застрял на
  1 тик» и для «застрял надолго», — грубая аппроксимация. Если у `::Delay` есть
  оценка длительности (min/max), её можно прокинуть в префикс → точнее координация
  вокруг задержанных агентов (меньше зря зарезервированных клеток на флагмане в STEP, где
  delay включён).
- **Suggestion:** проба под флагом (default = текущая константа, reversible): вместо
  фикс-`v` брать функцию от `st.delay` (напр. `clamp(maxDelay, 0, cap)` или остаток
  предсказанного делея). Сначала проверить по коду семантику `Delay::min/maxDelay` (что они
  реально означают в sim) — НЕ доверять имени. Мерить на dense/fulfill (где delay-эффект
  заметен), гейт `*_RANDOM_ONLY` если эффект map-specific.

### [feature, low] STEP→SYNC_STEP per-test gate (`apply_step_sync_test_mode_gate`) захардкожен на 3 теста; механизм есть — расширить покрытие data-driven'ом, а не if-списком
- **File:** `solution/src/bridge/shared_env_bridge.cpp:175-198`
- **Что:** gate переключает только `FULFILL_C || RAND_A || MAZE_B` на SYNC_STEP. Это
  готовая, проверенная инфраструктура per-test выбора режима планера (kill-switch
  `LORR_STEP_SYNC_MAP_GATE=0`). todo.md (раздел «STEP↔SYNC_STEP») фиксирует, что STEP теряет
  ~половину throughput именно на warehouse×10k×ac=10, а механизм divergence известен.
- **Why (по коду / данным):** список тестов — литеральный `if`; fulfill-A / fulfill-C
  помечены «не валидированы → консервативно async». То есть покрытие неполно по дизайну, а не
  по факту замеров. Поскольку gate уже централизован, расширение — это правка одного
  предиката + замер, не новый код.
- **Suggestion (расширение известного, новый угол):** не плодить `if`, а вынести список
  sync-выигрышных тестов в config (`kDefaults.tests.*` уже есть машинерия per-test) и
  прогнать `run_remote.sh ... --planner-mode {STEP,SYNC_STEP}` по ВСЕМ 11 eval-картам
  отдельно (особенно невалидированные fulfill-A/maze-A), занести победителей. Это
  дешёвый, чисто-конфигурационный апсайд на warehouse (где gap, см. S-track раздел todo).

---

## Проверено и НЕ баг (для протокола, чтобы не открывали повторно)

- **`sync_hm_targets` off-by-one** (`shared_env_bridge.cpp:548`, `target_1based >= map_size`):
  `Map::get_size()==rows*cols+1` (map.cpp:17, 1-based, слот 0 не используется), проверка
  корректно оставляет диапазон `1..rows*cols`. НЕ баг (совпадает с выводом refactor_audit).
- **`signal_backtrace.cpp` enum `kOom*`**: определены в `signal_backtrace.hpp:15-20`
  (`OomSiteCode`), `classify_bad_alloc_site` их видит. Не undefined. Код
  async-signal-safe (ручной `write_dec`/`write_all`, без аллокаций в SIGSEGV-обработчике) —
  корректен.
- **`compute_min_plan_steps`** (`shared_env_bridge.cpp:327-333`): знаменатель защищён
  `std::max(1, action_time*max_counter)`, итог через `std::max(1, ...)`. Деления на ноль и
  нуля-шагов нет. `action_time*max_counter` (int) на eval не переполняется (ac≤10).
- **`robot.primitive_progress/duration = (int16_t)counter`**: на eval `max_counter≤10` ≪
  INT16_MAX, усечения нет.
- **`env_flag`** (`shared_env_bridge.cpp:82-88`): `p[0]!='0' || p[1]!='\0'` — корректно
  трактует "0"→false, "1"/""→… ("" уже отсеяно выше). Ок.
