# iter12 — ПОЛНОЕ congestion-weighted перестроение дистанции (Дейкстра от целей)

Запрос юзера: не аддитивный штраф за клетку, а **перестроение матрицы
расстояний** с congestion-весами. Аддитивный +7.6% не *перепланирует* маршрут →
на узких maze/tunnel обход не находит (там 0). Цель: побить аддитивный, особенно
вытащить maze/tunnel.

## Дизайн (по коду, проверено)

**Где считать congestion-сигнал.** `MovementHeatmap` (PRESENCE/MAXNORM) уже
собирается execution-side на main, double-buffer `published_` (frozen во время
solve). Переиспользуем — НЕ заводим второй счётчик.

**Алгоритм.** Отдельная `DynamicHeuristicMatrix` (singleton `get_dynamic_hm()`,
new file `environment/dynamic_heuristic_matrix.{hpp,cpp}` — глобится
CONFIGURE_DEPENDS, CMake не трогаем). Для каждой УНИКАЛЬНОЙ активной цели
(дедуп set) — backward Дейкстра по reverse-графу от target-клетки (зеркало
`HM::build_row` reverse-expansion: FORWARD/ROTATE/CR rev-рёбра, rotation-aware),
edge-cost = `graph.get_weight(v,action) + penalty(node.cell)` ТОЛЬКО на FORWARD
(ROTATE/CR не меняют клетку). `penalty(cell) = round(λ · norm(heatmap[cell]) ·
scale)`, norm = MAXNORM (h/field_max ∈ [0,1]) — как apply-сторона. Бинарная куча
(robust к любым весам; Dial's позже если overhead-блок).

**Почему node-level (а не cell-level):** drop-in REPLACE для
`get_hm().get(path.back(), target)` (rotation-aware), и при **λ=0 поле == HM
ровно** (веса все 1 при GG DISABLE) → бесплатная валидация корректности.

**Single-source ОТ ЦЕЛЕЙ.** Одна Дейкстра от target покрывает все узлы → дистанция
для ВСЕХ агентов с этой целью. Целей << агентов на warehouse (реюз). На random
целей ~= агентов (плохой реюз) → амортизация:
  - `recompute_every` boundaries (heatmap плавный, decay-EMA);
  - round-robin cursor + `max_targets_per_pass` cap → per-boundary cost bounded;
  - deadline-guard (как tflow: skip если <50ms до worker-deadline);
  - НЕ построенная цель → `get()` отдаёт kInvalidDist → smart_dist fallback на HM
    (graceful, не коллапс).

**Где хукать.** worker_loop в async_step_planner.cpp ПЕРЕД solve (как
tflow compute). recompute→get строго последовательны на worker → race-free.
Читает `published_` snapshot (publish в launch когда worker idle).

**Apply.** `get_smart_dist_IMPL`: REPLACE `base = dyn` если row есть и валиден,
иначе HM. Под новым флагом `dijkstra_lambda > 0` (default 0). Идёт через ту же
concave-компрессию что и HM (это distance — корректно). На random компрессия ВКЛ
→ congestion сожмётся (как pre-compress аддитив); на narrow компрессия OFF →
полный эффект. Гипотеза: dijkstra-REPLACE дополняет аддитив (силён там, где тот
слаб — narrow).

**Флаги (EpibtxConfig, default-off → flagship байт-в-байт):**
  - `dijkstra_lambda` (LORR_EPIBTX_DIJKSTRA_LAMBDA, 0.0) — мастер-switch + λ.
  - `dijkstra_scale` (LORR_EPIBTX_DIJKSTRA_SCALE, 4.0) — penalty resolution.
  - `dijkstra_recompute_every` (..._RECOMPUTE_EVERY, 5) — амортизация.
  - `dijkstra_max_targets` (..._MAX_TARGETS, 0=unlimited) — cap per pass.
  - `dijkstra_random_only` (..._RANDOM_ONLY, false) — map-gate эффекта.
  - Heatmap-сбор гейтится на `stuck_lambda>0 || dijkstra_lambda>0`.

**Стоимость.** Дейкстра O(V log V)/цель × целей × (1/recompute_every). Мерить
overhead speed-логом (LORR_EPIBTX_STUCK_DEBUG расширить на dijkstra-таймер).

## Acceptance / threshold
- λ=0 == flagship байт-в-байт (поле не аллоцируется).
- Валидация: λ=0 dijkstra-поле == HM (внутренняя проверка / лог).
- Вердикт по медиане 6-8 реплик (STEP шумит ±15%); narrow карты почти
  детерминированы. «Плюс» вне шума vs аддитивный baseline (stuck_lambda=3).
- Если overhead съедает выигрыш на random — оставить аддитив там, dijkstra на narrow.

## Тест
```
./scripts/run_remote.sh --scenarios simple tunel dense --threads 1 --parallel 16 \
    --env-sweep LORR_EPIBTX_STUCK_LAMBDA=0 \
    --env-sweep LORR_EPIBTX_DIJKSTRA_LAMBDA=0,3,6
```
(stuck_lambda=0 чтобы изолировать dijkstra от аддитива; затем сравнить с
аддитивным baseline stuck_lambda=3.)

## STATUS (2026-06-11): РЕАЛИЗОВАНО, но БЛОКИРОВАН — сервер недоступен

Реализация завершена и прошла локальный compile-review (designated-init order
выверен, API-сигнатуры сверены по коду). **Собрать/протестировать НЕ удалось:**
`ssh <хост из .remote_host>` → `connect to host ... port 22: Operation timed out` (2
ретрая). Сервер выключен/недоступен. Прогон выше — НЕ запущен.

Файлы (default-off → flagship байт-в-байт при dijkstra_lambda=0):
- `environment/dynamic_heuristic_matrix.{hpp,cpp}` (новый модуль, глобится).
- `utils/config.{hpp,cpp}` — 5 полей dijkstra_* + env-парсинг + kDefaults (=0).
- `executor/async_step_planner.cpp` — recompute trigger в worker_loop + publish-гейт.
- `executor/executor_dispatch.cpp` — collector-гейт расширен на dijkstra_lambda>0.
- `planner/epibtx/epibtx.cpp` — REPLACE base=dyn в get_smart_dist_IMPL.

NB: dijkstra считается только в STEP (worker). В SYNC/DEFAULT recompute не зовётся
→ ready()=false → no-op (flagship). Флагман = STEP, так что для основного
эксперимента ок.

### Следующие шаги (когда сервер вернётся)
1. Run 1 (выше): compile-check + fill-proof + overhead (speed-лог [DIJKSTRA]) +
   сигнал на dense. Свериться: λ→0 (penalty=0) ⟹ dyn==HM ⟹ throughput==baseline.
2. Если overhead приемлем и сигнал есть → median 6-8 реплик + full simple+tunel+dense
   vs аддитивный baseline (stuck_lambda=3).
3. Свип dijkstra_scale {2,4,8}, recompute_every {1,5,10}, max_targets (cap на random).

### Идея в запас (если REPLACE слаб на random из-за компрессии)
REPLACE base=dyn идёт через log1p-компрессию (random) → congestion сожмётся (как
pre-compress аддитив). Вариант: ADDITIVE-EXCESS post-compress — `dist += λ·(dyn−HM)`
ПОСЛЕ компрессии (route-aware excess congestion-дистанции, не раздавлен). Сочетает
route-aware Дейкстру с post-compress находкой iter10. Добавить apply-mode при
необходимости — сначала измерить plain REPLACE.
