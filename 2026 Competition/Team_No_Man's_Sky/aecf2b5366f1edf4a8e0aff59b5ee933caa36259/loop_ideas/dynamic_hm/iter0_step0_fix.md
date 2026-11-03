# iter0 — Step 0: fix MovementHeatmap fill in STEP (execution-side collector)

Цель задачи: DynamicHeuristicMatrix через MovementHeatmap (штраф за вход в
«застойную» клетку в `EPIBTX::get_smart_dist_IMPL`), чтобы EPIBTX вёл агентов
в обход заторов. Критерий — неотрицательный прирост finished/throughput на
simple/tunel/dense vs baseline (`LORR_EPIBTX_STUCK_LAMBDA=0`).

## Критичный баг (подтверждён по коду)

Online-сбор heatmap жил в `EPIBTX::solve()` commit (epibtx.cpp ~2890) под
`begin_commit(g_epibtx_debug_tick, ...)` stamp-gate. На флагмане (PlannerMode
STEP) `solve()` крутится в async-воркере (`async_step_planner.cpp::worker_loop`,
line 294 `persistent_solver->EPIBTX::solve()`). `g_epibtx_debug_tick` там НЕ
продвигается — его ставит только main-поток (`executor_dispatch.cpp:510`
`run_micro_solver` SYNC-путь и `planner_dispatch.cpp:793`). Worker видит stale
tick → stamp-gate `begin_commit` пропускает все коммиты после первого → поле
пустое всю симуляцию → `stuck_lambda` фактически no-op в STEP.

Вывод: просто включить `LORR_EPIBTX_STUCK_LAMBDA=1` на флагмане ничего не меняет.

## Фикс: execution-side сбор на main-потоке (Вариант 1 из доки §3)

Новый источник наполнения поля — из РЕАЛЬНОГО состояния исполнения
(`env->system_states`) в `Executor::next_command` (executor_dispatch.cpp:3578),
единая main-thread точка на реальный тик (работает и в STEP, и в SYNC). Сигнал
тот же, что у офлайн-визуализации (`src/heatmap.cpp::append_movement_heatmap`):
клетка, где агент с задачей простоял тик не на цели.

- `collect_movement_heatmap_from_execution(env)` — вызывается в начале
  `next_command`, ДО runBackend/launch воркера.
- wait-вклад: агент с задачей, не на цели (`loc != goal`), не в delay
  (`!s.delay.inDelay`), не mid-primitive (`s.counter.count==0`), позиция И
  ориентация не изменились с прошлого тика (= исполнил WAIT) →
  `add(loc+1, wait_weight)`. Поворот на месте (ori сменилась) — прогресс, не
  штрафуем.
- noprogress-вклад (опц., weight default 0): агент сдвинулся, но HM до цели не
  уменьшилась → `add(loc+1, noprogress_weight)`.
- Цель агента (0-based) — `agent_goal_cell_0based` зеркалит
  `fill_robots_from_roll` (bridge): `curr_task_schedule[i]` →
  `task_pool[tid].locations[idx_next_loc]`.
- Конверсия: `system_states.location` 0-based, `pos = location+1` (подтверждено
  bridge_state_convert.cpp:203 / position.cpp get_pos).
- Decay/stamp — `begin_commit(env->system_timestep, get_map().get_size(), decay)`
  один раз на реальный тик.

### Взаимоисключение писателей
Новый флаг `stuck_collect_mode` (EpibtxConfig, env `LORR_EPIBTX_STUCK_COLLECT_MODE`):
- `0` = старый planner-side commit (SYNC-only).
- `1` = новый execution-side (main thread, работает в STEP). **default 1.**
Planner-side commit в epibtx.cpp погейчен на `stuck_collect_mode==0`, чтобы не
было двух писателей поля (двойной decay/учёт).

### Конкурентность
Поле — global singleton; apply-сторона (`get_smart_dist`) читает на воркере,
коллектор пишет на main. (а) На x86-64 выровненный 4-байтный float load/store
атомарен — значения не рвутся. (б) Размер поля фиксируется `begin_commit→
ensure_sized` на tick 0 (коллектор в начале next_command, ДО первого launch
воркера) → realloc'а во время чтения нет. Acceptable benign race для эвристики.

## Reversibility
`stuck_lambda<=0` (default) → коллектор и apply no-op, EPIBTX байт-в-байт
flagship. Поле не аллоцируется.

## Верификация наполнения
Временная инструментация под `LORR_EPIBTX_STUCK_DEBUG=1`: каждые 500 тиков в
stderr печатает `adds_this_tick / total_adds / max_field`. Снять после проверки.

Первый прогон (compile-check + fill-proof + λ-эффект):
```
./scripts/run_remote.sh --scenarios simple tunel dense --threads 1 --parallel 16 \
    --env-sweep LORR_EPIBTX_STUCK_DEBUG=1 \
    --env-sweep LORR_EPIBTX_STUCK_LAMBDA=0,1,2,4
```
Ожидаем: λ=0 == baseline; λ>0 → total_adds растёт, max_field>0 (поле непустое),
throughput меняется (хоть как-то, пусть в минус) → Step 0+1 закрыты.

## Acceptance / threshold
«Плюс» засчитываем только вне шума: 3-run median ИЛИ стабильный знак на
нескольких картах группы; ±1-2% на одной карте — шум. baseline λ=0 в каждом свипе.
