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
