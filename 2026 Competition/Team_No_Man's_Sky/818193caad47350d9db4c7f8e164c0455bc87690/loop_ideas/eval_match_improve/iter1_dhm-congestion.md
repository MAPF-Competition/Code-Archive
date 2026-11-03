# iter1 — DHM / congestion-машинерия для maze/room (SYNC_STEP flagship)

**Фокус:** поднять finished на maze/room (plain EPIBTX, **SYNC_STEP** override, depth 3, eval-ticks).
Боль (BASELINE): maze 62-67% едет, **61-69% ожидания = congestion** (пробки/паровозики из PIBT-push),
reassign 49-62%. room едет 44-50%.

Все флаги проверены ПО КОДУ: `epibtx_score.cpp::get_smart_dist_IMPL`, `config.cpp` (env-парсинг),
`config.hpp` (дефолты + `dijkstra_lambda_for_map` + `test_config_override`), `async_step_planner.cpp`
(DHM-recompute), `executor_dispatch.cpp` (сбор heatmap + publish), `epibtx.cpp` (order/power).

---

## 🚨 ГЛАВНОЕ ОТКРЫТИЕ — DHM/dijkstra = NO-OP на maze/room (SYNC_STEP), НЕ просто гейт

maze/room в `test_config_override` (config.hpp:2617-2623) переводятся в **SYNC_STEP**.
В SYNC_STEP solve идёт **синхронно на main-потоке** через `micro_planner->get()`
(executor_dispatch.cpp:1080); **async STEP-воркера НЕТ** (executor_dispatch.cpp:806, 808).

`get_dynamic_hm().recompute(...)` вызывается **ЕДИНСТВЕННО** в `async_step_planner.cpp:682`
(лямбда `recompute_dijkstra`, дёргается на pre-solve line 754) — а этот воркер **работает
только в `PlannerMode::STEP`** (executor_dispatch.cpp:472-475: «STEP-only: … в остальных режимах
сбор был бы мёртвым расходом»).

→ В SYNC_STEP DHM-поле **никогда не пересчитывается** → `get_dynamic_hm().ready()==false` →
ветка чтения реактивного DHM в get_smart_dist (epibtx_score.cpp:198 `else if (get_dynamic_hm().ready())`)
**пропускается** → base остаётся HM.

**Вывод по `LORR_EPIBTX_DIJKSTRA_RANDOM_ONLY=0`:** снятие гейта откроет READ-сторону
(`dijkstra_lambda_for_map` вернёт 6.0 на maze/room, config.hpp:1553-1554) и включит СБОР heatmap
(executor_dispatch.cpp:452 `dijkstra_active`), НО recompute всё равно не запустится → **чистый no-op**.
Активировать DHM можно ТОЛЬКО переведя maze/room в async STEP (`LORR_PLANNER_MODE=STEP`) —
что теряет SYNC-выигрыш (+5-7%, task53 §2) → не окупается. **DHM-идею ОТКЛАДЫВАЕМ** (не тестировать
на SYNC-флагмане; это сэкономленный эксперимент). Λ уже настроены (6.0), но исполнителя нет.

**Дефолты DHM (проверено):** `dijkstra_lambda=6.0` (config.hpp:3268), `dijkstra_random_only=true`
(:3276), `dijkstra_recompute_every=5` (:3270), `dijkstra_budget_ms=40` (:3277). recompute —
многопоточный по `config.threads` (async_step_planner.cpp:718) — но всё это в STEP-воркере,
на SYNC не задействовано.

---

## Что РЕАЛЬНО срабатывает на maze/room SYNC_STEP (env-gated, default-off)

### Idea A (приоритет 1). Heat-priority congestion-ordering
Разгоняет ПОРЯДОК обработки PIBT: агент, СТОЯЩИЙ в горячей клетке, получает
`robot_power ×= 1 + λ·norm(heat)` (epibtx.cpp:1039-1056) → строится РАНЬШЕ «паровозика» →
его ход захватывает ресурс → пробка рассасывается **с головы**. Самый прямой удар по congestion-wait.

- **Флаги:** `LORR_EPIBTX_HEAT_PRIORITY_LAMBDA={2,4,8}` (деф 0.0, config.hpp:3329, env config.cpp:417)
  **И** `LORR_EPIBTX_HEAT_PRIORITY_RANDOM_ONLY=0` (деф true, config.hpp:3330, env config.cpp:418).
  Нужны ОБА: read-гейт epibtx.cpp:1040 = `λ>0 && (!random_only || map==RANDOM)`.
- **Fires на maze/room SYNC:** ✅ ДА. Movement-heatmap собирается execution-side
  (executor_dispatch.cpp:466 `heat_priority_active`, НЕ mode-гейчен) и публикуется в не-STEP
  (executor_dispatch.cpp:808-811, `heat_active` включает `heat_priority_active`, line 488-490).
  Чтение в recompute_order_and_power выполняется в solve на main-потоке (SYNC).
- **needs_rebuild:** нет (env-only).
- **Ожидание:** прямо бьёт 68% congestion-wait; клич из head → меньше паровозиков, ниже reassign-churn.

### Idea B (приоритет 2). Stuck-penalty (обход застойных клеток) + λ-свип
Штраф за вход в клетку, где агенты исторически буксуют → маршрут В ОБХОД hot-cell
(epibtx_score.cpp:275-333). Комплементарен A (A двигает порядок, B двигает маршрут).

- **Флаги:** `LORR_EPIBTX_STUCK_RANDOM_ONLY=0` (деф true, config.hpp:3236, env config.cpp:364)
  + свип `LORR_EPIBTX_STUCK_LAMBDA={6,10,20}` (деф 3.0, :3232, env config.cpp:360).
  Опц. `LORR_EPIBTX_STUCK_THRESHOLD={0.1,0.2}` (штраф только на h>thr, env config.cpp:366).
- **Fires на maze/room SYNC:** ✅ ДА. Read-гейт (epibtx_score.cpp:275-276) = `λ>0 && (!stuck_random_only
  || map==RANDOM)` — снимаем random_only. Сбор execution-side, `stuck_collect_mode=1` (config.hpp:3237),
  НЕ mode-гейчен (executor_dispatch.cpp:447-448) → работает в SYNC; publish подтверждён (808-811).
- **Почему λ-свип, а не голое снятие гейта:** норм MAXNORM (stuck_norm_mode=2, :3248) даёт
  `stuck_h ∈ [0,1]` → penalty = `λ·stuck_h ∈ [0,λ]` (epibtx_score.cpp:319-327). При λ=3 vs
  maze-HM ~30 сигнал слабый (макс +3 на ~30) → нужен λ≥6-10, иначе near-tie не сдвигается.
- **needs_rebuild:** нет.
- **Ожидание:** re-routing вокруг заторных клеток; риск — в узких maze коридор один, обходить
  некуда (потому исторически random_only=true) → эффект возможен слабый, но λ-свип это выявит.

### Idea C (приоритет 2). Congestion-EMA path-penalty (самый чистый — гейта нет вообще)
Кросс-тиковый EMA-счётчик проходов по клеткам; `base += λ·cong[end_cell]` до компрессии
(epibtx_score.cpp:224-229). Штрафует маршруты сквозь исторически загруженные клетки.

- **Флаги:** `LORR_EPIBTX_CONGESTION_LAMBDA={0.02,0.05,0.1,0.2}` (деф 0.0, config.hpp:3211,
  env config.cpp:358). Опц. `LORR_EPIBTX_CONGESTION_DECAY={0.9,0.95}` (деф 0.99, env config.cpp:359).
- **Fires на maze/room SYNC:** ✅ ДА, **гейта НЕТ вообще** (ни map, ни random_only). Read —
  `if congestion_lambda>0` (epibtx_score.cpp:224). Сбор — planner-side в solve()
  (epibtx_solve.cpp:326), гейт только `λ>0 && debug_tick advances`. В SYNC debug_tick двигается
  (persistent round, planner_dispatch.cpp:882) — это ровно «наполняет только в SYNC»-путь
  (epibtx_solve.cpp:360), а maze/room и есть SYNC.
- **⚠ Scale-caveat (выведено из кода):** `g_epibtx_congestion` — НЕ нормированный EMA-счётчик
  (`+1` за клетку за коммит, epibtx_solve.cpp:345; decay 0.99). Steady-state ≈ visits/(1−decay)
  = visits·100 → значения в сотнях, а maze-HM ~ десятки. Поэтому **λ маленькая** (0.02-0.2), иначе
  congestion полностью раздавит HM-градиент. decay↓ (0.9) уменьшит амплитуду и укоротит окно.
- **needs_rebuild:** нет.
- **Ожидание:** мягкий global-avoidance загруженных зон; чище stuck (real-EMA vs badness-эвристика),
  но требует аккуратной λ.

### Idea D (приоритет 3, дешёвый). robot_power_exponent свип
Крутизна rank-приоритета `power0^exp` (epibtx.cpp:962-970) рулит тем, КТО выигрывает PIBT-push
→ влияет на разбор пробок. Не congestion-поле, но congestion-relevant.

- **Флаги:** `LORR_EPIBTX_ROBOT_POWER_EXPONENT={2,4,5}` (деф 3.0, config.hpp:3344, env config.cpp:424).
- **Fires на maze/room SYNC:** ✅ ДА, активен (map-гейт `power_exp_target = SIMPLE|RANDOM|ROOM|MAZE`,
  epibtx.cpp:964-966 — maze/room ВКЛЮЧЕНЫ). obj_uniform_power на maze/room = деф 0 → exponent-ветка
  берётся (не затенён uniform=1, epibtx.cpp:947). Выполняется в solve на main (SYNC).
- **needs_rebuild:** нет.
- **Ожидание:** дешёвый одномерный свип; exp↑ = резче доминируют far/high-power агенты в push,
  exp↓ = ровнее. BASELINE И3 помечает как активный рычаг.

---

## Рекомендация по свипам (env-only, без пересборки; maze/room раздельно)

1. **A первым** — `HEAT_PRIORITY_LAMBDA×{2,4,8}` + `HEAT_PRIORITY_RANDOM_ONLY=0`. Самый
   congestion-targeted (clear-from-head), реально fires в SYNC.
2. **B** — `STUCK_RANDOM_ONLY=0` × `STUCK_LAMBDA{6,10,20}`.
3. **C** — `CONGESTION_LAMBDA{0.02,0.05,0.1,0.2}` (малая λ!), опц. `CONGESTION_DECAY{0.9,0.95}`.
4. **D** — `ROBOT_POWER_EXPONENT{2,4,5}` (дёшево, параллельно любому).
5. **НЕ тестировать** `DIJKSTRA_RANDOM_ONLY=0` на SYNC-флагмане — no-op (recompute только в
   STEP-воркере). Аналогично dijkstra_lambda/scale/recompute_every — все no-op в SYNC.

Прогон (BASELINE методология): maze `--scenario-group maze-ab --eval-ticks --delay-scale 20`,
room `--scenario-group room-ab --eval-ticks`; судить по Σ семейств + вариантам -1/-4, 2 прогона,
дельта вне шума (Σ20 between-run ~3.3%). Порядок оценки метрик: `congestion-wait%`↓ + `finished`↑
(+ `reassignment_rate`↓ для A).
