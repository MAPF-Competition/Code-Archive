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
