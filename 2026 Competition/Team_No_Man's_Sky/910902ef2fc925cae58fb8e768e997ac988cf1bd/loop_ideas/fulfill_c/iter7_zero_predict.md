# fulfill-C iter7 — zero-predict (планирование от actual-state + re-sync handoff)

Реализация идеи юзера из todo.md «★ ИДЕЯ (2026-06-12): EPIBTX планирует от РЕАЛЬНОГО
текущего состояния». Флаг `LORR_EPIBTX_ZERO_PREDICT` (default-off), всё в
`solution/src/executor/executor_dispatch.cpp`.

## Мотивация (почему это не тупик, в отличие от вывода iter5)
iter5 уткнулся: «дойти до SYNC (8689) можно ТОЛЬКО отказавшись от предсказания
(= SYNC_STEP)». Но goal-staleness (reassign+доезд за окно) ОДИНАКОВА у SYNC_STEP /
predict / zero-predict — все переплан каждый period. SYNC_STEP при этом даёт 8689 →
значит бутылочное горлышко = **position-prediction divergence (36%, из них 66%
mid-primitive)**, которую predict копит за period тиков вперёд. zero-predict её
убирает в корне (планируем от actual), оставаясь **async** (main не блокируется, в
отличие от SYNC_STEP) и сохраняя **полный budget** воркеру (в отличие от period=1,
который рискует на iron/orz/bos: 80ms < их solve).

## Две сложности (обе из todo.md) и как решены

### (1) In-flight action — launch от actual-state без forward-roll
`launch_async_step_solve_after_guard`: при флаге `roll` строится из
`env->system_states` напрямую (реальные `counter`/`current_action`), а не из
`predict_states_after_action_cost_multitick`. `fill_robots_from_roll` →
`lorr_state_to_move_phase` маппит реальный counter в `Robot.move_phase/
primitive_progress` → mid-primitive агенты входят в EPIBTX как in-flight.
`primitive_lock_allows` форсит op[0]=продолжение примитива, `init_seed_desires`
резервирует их ресурсы первыми. **Forward-roll НЕ нужен** — операция op[0]=FORWARD
сама проходит через in-flight-клетку (горизонт начинается с forced-continuation,
дальше — от post-primitive позиции). Снимок launch-state S_L кладётся в
`step_async_last_predicted()`.

### (2) Re-sync handoff — раздача готового плана по факту
`next_command_step_planner` блок (2.4): план готов через period тиков, агенты
продвинулись. Для каждого агента ищем `offset` = число завершённых примитивов с
launch: сравниваем «эффективную свободную позицию» с траекторией horizon от S_L.
- eff = actual, если агент свободен; = post-current-primitive(actual), если он
  сейчас mid-primitive (его staged.front() всё равно будет съеден).
- traj[k] = позиция после применения horizon[0..k-1] к S_L (через
  predict_next_loc/ori_helper). Ищем k: traj[k]==eff (k∈0..3).
- Нашли → staged = horizon[offset..]. Не нашли (план разошёлся, 3-я клетка) →
  divergent → staged=[] (W), ре-синхрон на следующем boundary.

### (3) Филлер для mid-primitive (тонкость, проверено по коду Simulator/ActionModel)
`ActionModel::result_state` (src/ActionModel.cpp:461): для counter>0 агента W
**замораживает** примитив (`return next`, counter не тикает), любой не-W → continue.
`Simulator::move` (src/Simulator.cpp:221): на завершении примитива (agent moved)
съедается ОДИН staged.front(). Значит для mid-primitive агента первый staged-элемент
будет съеден на завершении его текущего примитива. Чтобы `horizon[offset]` не
пропал — ставим **не-W филлер** (= текущий primitive action) placeholder'ом: он
съедается на завершении, horizon[offset] сохраняется. W-филлер НЕЛЬЗЯ (заморозит +
всё равно съест horizon[offset] → skip). Значение филлера не важно (executed_action
форсится в current_action), важно лишь != W.

## Отличие от существующих опций
- SYNC_STEP: синхронно блокирует main. zero-predict — async.
- LORR_STEP_PERIOD=1: предсказывает на 1 тик (lag 1) + переплан каждый тик (budget
  80ms, риск на больших). zero-predict — 0 предсказания, переплан раз в period
  (полный budget).
- LORR_ASYNC_STEP_RESYNC: патчит divergent→W поверх PREDICTED-плана. zero-predict —
  re-sync поверх ACTUAL-плана с offset-сдвигом (не теряет mid-primitive прогресс).

## Корректность (трассы)
- Свободный, прошёл 1 примитив: eff=actual==traj[1] → offset=1 → horizon[1..]. ✓
- Свободный, заблокирован (не двигался): eff==traj[0] → offset=0 → horizon[0..]. ✓
- mid-FORWARD: eff=post-FW(actual)==traj[1] → [филлер, horizon[1..]]; агент
  доигрывает FW, съедает филлер, делает horizon[1]. ✓
- План разошёлся (3-я клетка): нет match → W, ре-синхрон next boundary. ✓
- 2-boundary цикл: агент 100→101→102, по 1 клетке/boundary, без skip/redo. ✓
- Флаг off: всё под `if (zero_predict_on)` → байт-в-байт флагман. ✓

## Де-риск план / acceptance
- iter7a (regression guard, по запросу юзера): `simple tunel dense`, `--parallel 16
  --threads 1`, A/B `LORR_EPIBTX_ZERO_PREDICT=0,1`, 10000 тиков, real delay.
  Проверяем: compile, no-crash, zp=0==флагман, dense без регресса.
- iter7b (главный де-риск): fulfill-C, A/B. Порог: zp=1 должен побить
  `LORR_STEP_PERIOD=2` (6421, +44.7%), цель — SYNC (8689). Если не бьёт period=2/3
  (4490) — стоп и репорт (idea не окупается против дешёвого period).

## Результаты
(заполняется по факту бенчей — см. iter7_results.md)
