# Anticipatory congestion (TrafficFlow → DHM penalty) — Фаза 1, имплемент

**Статус:** код написан, НЕ протестирован (по запросу — «пока только код и идеи»).
Default-off, reversible. Master-switch `dijkstra_anticipatory_lambda=0` → flagship
байт-в-байт.

## Цель / гипотеза

Реактивный DHM (`DynamicHeuristicMatrix`) штрафует клетки по `movement_heatmap` —
сигналу «где агенты УЖЕ буксовали» (лаг: затор должен сперва случиться). Anticipatory-
слой добавляет штраф на клетки **предсказанного будущего пути** агентов, взятого из
уже существующего `TrafficFlow` (guide-русла), ещё **до** возникновения затора.
`traffic_at(cell)` = число guide-путей через клетку — это прокси «сколько агентов
собираются пройти здесь в ближайшем будущем». Штрафуем такие клетки → EPIBTX-эвристика
заранее уводит агентов на менее загруженные маршруты.

Гипотеза: выигрыш на open random/warehouse (есть параллельные маршруты для объезда),
нейтрально/за гейтом на узких (maze/tunnel — объезд невозможен, штраф навредит, как
реактивный `dijkstra_lambda` регрессит узкие).

## Что реализовано (5 правок + helper)

1. **Config-поля** (`utils/config.hpp` декл. 665-668, дефолты 1542-1545; `utils/config.cpp`
   env 339-342), в `EpibtxConfig` рядом с `dijkstra_*`:
   - `dijkstra_anticipatory_lambda` (double, **0.0** = master-switch) — env
     `LORR_EPIBTX_DIJKSTRA_ANTICIPATORY_LAMBDA`.
   - `dijkstra_anticipatory_scale` (double, **4.0**) — env `..._SCALE`.
   - `dijkstra_anticipatory_radius` (uint32, **0** = только клетки русла) — env `..._RADIUS`.
   - `dijkstra_anticipatory_random_only` (bool, **false**) — env `..._RANDOM_ONLY`.

2. **Построение penalty-вектора** — helper `build_anticipatory_penalty(...)` в anon-namespace
   `executor/async_step_planner.cpp` (≈75-158). MVP-формула: для каждой клетки
   `traffic = traffic_at(cell)`; `norm = traffic/max_traffic` (MAXNORM, как DHM);
   `pen = round(λ·norm·scale)`. `max_traffic` — одним проходом. radius>0 → geodesic
   ring-by-ring релаксация на свободные клетки (`is_free`-чек, per-step затухание
   `radius/(radius+1)`, аккумуляция через **max** — чтобы не множить один трафик).

3. **Гейт TF-compute расширен** (`async_step_planner.cpp:383`,
   `if (cfg_epibt.tflow_guide || anticipatory_dhm_enabled)`). Иначе `traffic_` пустой →
   нулевой сигнал. `anticipatory_dhm_enabled` (вычисляется ≈366-392) — gate-superset:
   реактивный cell-DHM активен на карте (тот же гейт, что `dijkstra_on`) И
   `anticipatory_lambda>0` И anticipatory `random_only`-гейт.
   **НЕ трогал** `epibtx.cpp:605` (`tflow_on = tflow_guide && is_ready()`) — guide-эффект
   (REPLACE/ALIGNMENT) остаётся выключенным при `tflow_guide=false`; anticipatory влияет
   ТОЛЬКО через DHM-penalty.

4. **`DynamicHeuristicMatrix::recompute`** — хвостовой опциональный аргумент
   `const std::vector<uint32_t>* anticipatory_penalty = nullptr` (`dynamic_heuristic_matrix.hpp`
   сигнатура+doc, `.cpp` сигнатура + precompute-блок 222-266). Внутри: `penalty_by_cell[cell]
   += (*anticipatory_penalty)[cell]` под null+size-чеком. **max_penalty трекается по
   СУММАРНОМУ штрафу** → `max_edge_weight = graph_max_weight + max_penalty` корректен
   (Dial's bucket-ring = max_edge_weight+1, иначе OOB/UB). DHM остаётся агностичным к
   источнику (получает готовый вектор, не знает про `traffic_flow`).

5. **Call-site** (`async_step_planner.cpp` ≈551-573, cell-ветка `recompute_dijkstra`):
   при `anticipatory_dhm_enabled` строим вектор и передаём `&anticipatory_penalty`, иначе
   `nullptr`. Partition-ветка (`get_partition_dynamic_hm()`) НЕ трогается (вне Фазы 1).

## Verified-по-коду карта (перепроверено, номера на момент правки)

- **Порядок на worker'е (критично, lag-0):** TF `compute()` (`async_step_planner.cpp:453`)
  идёт РАНЬШЕ `recompute_dijkstra` (pre-solve вызов ≈590; lambda определена ≈480). В
  момент построения anticipatory-вектора `traffic_` уже свежий за этот boundary. В
  post-solve режиме (`dijkstra_recompute_after_solve`, default-off) TF тоже раньше
  (compute в начале loop'а). ✔
- **Потребление в EPIBTX** (`epibtx.cpp:580` get_smart_dist_IMPL, gate 628-660): anticipatory
  «бесплатно» наследует REPLACE-путь — penalty уже внутри `dyn = get_dynamic_hm().get(...)`.
  Отдельный apply-код НЕ нужен. ✔
- **2 caller'а `recompute`:** EPIBTX worker (модифицирован) и scheduler
  (`topk_hungarian_greedy_scheduler.cpp:262`, передаёт 6 поз-арг → хвостовой defaulted-param
  не ломает компиляцию, scheduler-DHM не получает anticipatory). ✔
- **`get_traffic_flow()` ready→true не меняет flagship:** все читатели (`epibtx.cpp`
  605/609/856/861/866/869/874/887) под гейтом `tflow_on = tflow_guide && is_ready()`;
  `tflow_guide=false` → все блоки skip даже при `is_ready()==true`. Scheduler НЕ читает
  `get_traffic_flow()` (греп пуст). MSEPIBTX/planner_dispatch — другой planner-type, не
  flagship. ✔
- **Индексация** (`map.cpp`): `get_size()=rows·cols+1`, клетки 1-based `[1,rows·cols]`,
  `is_free(pos)` 1-based. `traffic_` и `penalty_by_cell` оба размера `map_size`. Арифметика
  spread корректна. ✔

## Байт-в-байт flagship (anticipatory off)

`anticipatory_lambda=0` → `anticipatory_dhm_enabled=false` → вектор не строится,
передаётся `nullptr` → `has_anticipatory=false`. Precompute-блок DHM при
`has_anticipatory=false`:
- guard `if (field_max>1e-6 || has_anticipatory)` = `if (field_max>1e-6)` (как было) → при
  холодном heatmap цикл пропускается, как раньше.
- при `field_max>1e-6`: inner-логика идентична (norm/threshold/pen/cap), без anticipatory-add.
  Запись `penalty_by_cell[cell]` и `max_penalty` дают тот же результат (проверено
  покейсно: norm≤0, pen округлился в 0, обычный pen). ✔

## Грабли / контр-эксперименты (как закрыты)

- **Bucket-overflow:** ✔ max_penalty по суммарному (reactive+anticipatory) штрафу →
  max_edge_weight bound верен. Это был главный edge-case.
- **Двойной счёт:** reactive+anticipatory одной клетки СУММИРУЮТСЯ (ожидаемо); внутри
  anticipatory radius-spread аккумулирует через **max**, не sum → один трафик не
  множится. ✔
- **iron:** anticipatory hard-off (gate `map != IRON_HARVEST`), cell-DHM на iron OOM.
  build НЕ вызывается на iron (нет 3.4M-аллокации). ✔
- **Стоимость (⚠ открытый риск, мерить):** при anticipatory TF-compute теперь жрёт бюджет
  worker'а (remaining/3) ПЕРЕД DHM-recompute (тоже remaining/3) → solve получает меньше.
  TF амортизирован `tflow_recompute_every` (**default=1, каждый boundary!**), но DHM
  читает `traffic_` только раз в `dijkstra_recompute_every` (=5) → 4/5 TF-перерасчётов
  «впустую». **Рекомендация для свипа:** ставить `LORR_MSEPIBTX_TFLOW_RECOMPUTE_EVERY=5`
  (=dijkstra) когда `tflow_guide=0`, чтобы TF не воровал бюджет зря. Иначе можно получить
  ложно-отрицательный вывод на warehouse (где DHM uncapped + TF дорогой). См. Фаза-1.5.
- **Узкие карты:** `anticipatory_random_only=1` гейтит на random(+warehouse). ✔

## Comment-vs-code баги (нашёл по пути, не чинил — вне scope)

1. `async_step_planner.cpp` TF-блок, комментарий «Гейты … 2. WAREHOUSE-only (как hook в
   epibtx.cpp)» — **враньё**: фактический код гейта = `if (cfg_epibt.tflow_guide || …)`,
   НИКАКОГО WAREHOUSE-only чека нет. Стале-коммент, был до моей правки. Предлагаю поправить.
2. `traffic_flow.hpp:150` «Walls-only A*» — **враньё** (как и предупреждала задача): тело
   `compute_one_path` — rotation-aware GG-aware A* (`graph.get_weight`/`get_to_node`/ROTATE/
   COUNTER_ROTATE). Подтверждаю.
   ( `config.hpp` tflow_guide_mode «default 0» — НЕ перепроверял по коду в этой итерации.)

## Тест-протокол (ПОСЛЕ разрешения тестов; через `scripts/run_remote.sh`, показать команду)

Baseline = текущий flagship (`dijkstra_anticipatory_lambda=0`). Сверять `finished`
(`numTaskFinished`) с `BENCHMARK_BASELINES.md`, дописать строки.

- **random/dense** (`--parallel 16 --threads 1`, 10000 ticks, real pDelay): свип
  `LORR_EPIBTX_DIJKSTRA_ANTICIPATORY_LAMBDA={2,4,6}` (× `_SCALE=4`, опц. `_RADIUS={0,1,2}`),
  `..._RANDOM_ONLY=1` + `LORR_MSEPIBTX_TFLOW_RECOMPUTE_EVERY=5`.
- **fulfill/warehouse** (`--parallel 1 --threads 16`, отдельной командой): тот же свип,
  `..._RANDOM_ONLY` оставляет warehouse активным (через `dijkstra_warehouse`). Особое
  внимание solve-time vs baseline (TF-overhead).
- Шум: rand-C ~0.5% within / ~2.5% between; fulfill 1-run ~1-3% → вывод об улучшении
  только вне шума (иначе 3-run median).
- **Критерий Фазы 1:** неотрицательный прирост на random/warehouse поверх reactive-DHM
  baseline; нейтрально (за гейтом) на узких. Overhead съедает выигрыш → задокументировать,
  оставить default-off.

## Фаза-1.5 / следующие итерации (чтобы не повторяться)

- **Cadence-align:** когда `tflow_guide=0` и anticipatory on — гонять TF-compute на
  cadence `dijkstra_recompute_every`, а не `tflow_recompute_every` (убрать 4/5 впустую).
  Сейчас обходится env'ом; код-фикс = отдельная ветка в TF-блоке.
- **Directed signal:** вместо `traffic_at` (vertex-load) пробовать `traffic_in_[cell*4+dir]`
  (directed flow) — штрафовать headon-направления тоньше.
- **scale/нормировка:** `traffic_at` растёт с числом агентов → fixed λ пере-штрафует
  плотные карты. Рассмотреть density-norm (как `tflow_guide_mode 4`, epibtx.cpp:876-887).
- **Фаза 2** (отдельным флагом, ПОСЛЕ валидации Фазы 1): обратная петля TF←DHM в
  `traffic_flow.cpp` node_heuristic под `tflow_use_dynamic_hm_heuristic` (lag-1).

## Откат

`dijkstra_anticipatory_lambda=0` (дефолт) — вектор не строится, `nullptr` в recompute,
поле байт-в-байт реактивного flagship. Полное удаление: revert 5 правок + helper.
