# iter1 — block / hindrance / admission / wait_retry на maze/room (plain EPIBTX SYNC d3)

Фокус: обход блокеров и узкие коридоры maze; бить congestion БЕЗ роста WAIT.
Все идеи проверены ПО КОДУ: точный флаг + дефолт + что реально срабатывает на
maze/room (не заблокирован map-гейтом / `*_random_only` / track-гейтом).

## Общая проверка гейтов (по коду)

- **Ни один из block/hindrance/admission блоков НЕ имеет `get_map_type()`-гейта и НЕ
  имеет `*_random_only`.** Они срабатывают на ЛЮБОЙ карте, как только `lambda>0`
  (epibtx_score.cpp:729, 801, 811). Контраст с `dist_compress`/`stuck`/`dijkstra`,
  которые задушены `*_random_only=true`.
- **Override maze/room (config.hpp:2617-2623) ставит ТОЛЬКО `planner_mode=SYNC_STEP`** —
  не трогает эти поля → env-значения применяются as-is (env сильнее override,
  `apply_test_config_overrides`).
- **`pos_to_robot_` (occupancy-снапшот, от которого зависят все три) строится
  БЕЗУСЛОВНО каждый solve** (epibtx.cpp:1669, `assign(map_size, -1)` + заполнение по
  всем агентам) — на maze/room с 50-200 агентами непустой → блоки исполняются.
- База = **plain EPIBTX** → `get_smart_dist_IMPL` и `init_robot_desires` — это именно
  тот код, что рулит (не MSEPIBTX/LNS-ветка).
- `robot.priority = HM-дистанция агент→цель` (сумма по errand-цепочке; bridge_state_
  convert.cpp:237). **Меньше значение = ближе к цели.** idle-агент = `-1` (UINT_MAX).

---

## Идея A. hindrance_tiebreak — ЧИСТЫЙ reorder PIBT-preference (без WAIT)

- **Флаг:** `LORR_EPIBTX_HINDRANCE_TIEBREAK=1` (bool, **default false**, config.hpp:3434;
  парс config.cpp:461).
- **Код:** `init_robot_desires`, epibtx.cpp:1740-1760. При `true` кандидаты сортируются
  лексикографически `⟨endpoint_HM(v,g), hindrance, smart_dist⟩` вместо `⟨smart_dist⟩`.
  `compute_hindrance` (epibtx_score.cpp:14) = сколько соседей j (агенты на смежных
  клетках) этот FORWARD-op «подрезает» (его первая клетка ближе к g_j, чем текущая).
- **Срабатывает на maze/room:** ДА. Нет map-гейта, нет random_only; init_robot_desires
  крутится для plain EPIBTX всегда. **Objective/score НЕ трогает** — меняет лишь
  ПОРЯДОК кандидатов, которые build_impl берёт первыми на HM-ничьях (greedy PIBT-push).
- **Бьёт:** maze congestion 68-97% (эмерджентная из PIBT-push). Это faithful-форма
  из статьи 2505.12623 (hindrance как вторичный ключ preference, НЕ как стоимость) —
  в отличие от аддитивного `hindrance_lambda` (−25..−46%, давит forward-прогресс).
- **WAIT-риск:** нулевой. Это reorder, а не штраф — ничего не добавляет к dist, не
  создаёт WAIT-предпочтения.
- **⚠ Нюанс (по коду):** первичный ключ меняется с полного `smart_dist` на
  `endpoint_HM` → depth/gait/momentum тай-брейки, зашитые в smart_dist, падают в
  третичные. early-hit сохраняется (endpoint_HM=0 для op, попадающего в target).
  На maze/room base это близко, но не байт-в-байт по вторичному упорядочиванию.
- **Свип:** boolean → `{0,1}`. Дёшево, 1 значение.

## Идея B. block_penalty — обход стоячих блокеров вбок (reroute-first)

- **Флаги:**
  - `LORR_EPIBTX_BLOCK_PENALTY_LAMBDA` (double, **default 0.0**, config.hpp:3430) —
    свип `{0.5, 1.0, 2.0}`.
  - `LORR_EPIBTX_BLOCK_PENALTY_MODE` (**default 0**=linear (depth−d)) — `{0, 2}`
    (2=front-only: штраф только за НЕПОСРЕДСТВЕННЫЙ шаг d=0 в блокера — чище всего для
    узких коридоров; 1=quadratic обычно перегибает).
  - `LORR_EPIBTX_BLOCK_PENALTY_MIN_MY_PRI` (uint, **default 0**=всегда) — `{0, 5, 10}`
    на лучшем LAMBDA×MODE. Гейт: пенальти только для агентов с HM-дист-до-цели ≥ порога
    (далёкие от цели side-step'ают; ближние держат flow → меньше WAIT-роста).
- **Код:** epibtx_score.cpp:726-791. Op, чей путь входит в клетку под агентом-блокером
  с `priority >= own` (равно/дальше от цели = «как минимум так же stuck»), штрафуется
  (`dist += lambda·Σ weight_d`, ×2 если блокер `disable`/`in_delay`). Skip блокера,
  который точно двинется (d=0 в forward-primitive), skip если сам у цели.
- **Срабатывает на maze/room:** ДА. `if (block_penalty_lambda>0 && depth>0 &&
  !pos_to_robot_.empty())` — нет map/random гейта.
- **Бьёт:** «паровозики» из PIBT-push (maze congestion) + committed-path thrash на room
  (reassign 64-66%): агент не лезет в очередь за stuck-блокером, а уходит вбок/ждёт →
  push-цепочка не формируется.
- **WAIT-риск:** WAIT-op получает 0 (клетка занята собой → skip), side-step-op в
  СВОБОДНУЮ клетку тоже 0 → механизм двигает выбор от «push в блокера» к side-step ИЛИ
  wait. В **1-широком коридоре maze** side-step'а нет → вырождается в WAIT (риск). В
  **room** (широко, есть side-step) → reroute без WAIT. Митигация: `MIN_MY_PRI>0`
  (ближние к цели не сходят с потока) + `MODE=2` (штраф только за прямой шаг).

## Идея C. admission — corridor queue-metering (maze-специфично, WAIT под гейтом)

- **Флаги:**
  - `LORR_EPIBTX_ADMISSION_LAMBDA` (double, **default 0.0**, config.hpp:3435) —
    `{1.0, 2.0, 4.0}`.
  - `LORR_EPIBTX_ADMISSION_STUCK_THR` (double, **default 0.0**=без гейта) —
    `{0.0, 0.3, 0.5}`. **Ключевой митигатор WAIT:** metering только для СТОЯЧИХ
    очередей (max stuck-heat клеток ≥ thr·field_max), не для движущихся конвоев.
  - `_ADMISSION_THR` (default 3), `_ADMISSION_WINDOW` (default 8) — оставить дефолт.
- **Код:** epibtx_score.cpp:806-864. Для FORWARD-op в 1-широком коридоре (оба
  перпендикуляра — стены: `!perp.move_forward().is_valid()`) считает длину СПЛОШНОЙ
  очереди занятых клеток впереди; если `queue>=thr` (и `stalled`) → `dist +=
  lambda·(queue−thr+1)` → агент предпочтёт WAIT/поворот вместо въезда в затор.
- **Срабатывает на maze/room:** maze — ДА (1-широкие коридоры → in_corridor=true).
  room — коридорный гейт почти НЕ пускает (широкие клетки → перпендикуляры свободны),
  срабатывает лишь у дверей/мостов → room фактически защищён.
- **Бьёт:** maze congestion 68-69% = паровозики в коридорах: metering у входа не даёт
  агентам набиться в уже забитый коридор → меньше deadlock/train.
- **WAIT-риск:** ⚠ ДОБАВЛЯЕТ WAIT ПО ДИЗАЙНУ (предупреждение из задачи). Но: (1)
  коридорный гейт держит его вне широких room-клеток → не бьёт по 17% planned_wait
  room широко; (2) `STUCK_THR>0` → только стоячие заторы, не здоровый flow. Локальный
  WAIT у входа ↑, но глобальный throughput может ↑ (train не формируется). Самый
  рискованный из трёх по критерию «без роста WAIT» → третий приоритет, maze-only.

## Идея D. wait_retry_stuck_sort — most-stuck-first разбор WAIT (снижает WAIT)

- **Флаг:** `LORR_EPIBTX_WAIT_RETRY_STUCK_SORT=1` (bool, **default false**,
  config.hpp:3420; парс config.cpp:453). Опц. `LORR_EPIBTX_WAIT_RETRY_PUSH={1,2}`
  (default 2=escalation) и `_WAIT_RETRY_PASSES` (default 10).
- **Код:** WAIT_RETRY post-pass (сам механизм ВКЛЮЧЁН в flagship: cap=INT_MAX,
  passes=10, push=2). `stuck_sort=true` → retry-target'ы в порядке убывания
  `consec_wait` (most-stuck first, через `epibtx_deadlock_state`); default false =
  tail-of-order. Sub-knob default-off → reversible env-тумблер.
- **Срабатывает на maze/room:** ДА — WAIT_RETRY крутится для всех карт как flagship
  post-pass; stuck_sort только меняет ПОРЯДОК разбора застрявших.
- **Бьёт:** maze congestion-wait напрямую — это stuck-resolution: повторный build для
  WAIT-агентов, самые залипшие первыми → раньше рассасываются кластеры.
- **WAIT-риск:** обратный — механизм СНИЖАЕТ WAIT (разбирает залипших), ничего не
  добавляет. Чистый reorder разбора. Дёшево, комплементарно A/B.
- **Свип:** `STUCK_SORT {0,1}` × `PUSH {1,2}`.

---

## Приоритет по критерию «бьёт congestion БЕЗ роста WAIT»

1. **A hindrance_tiebreak** — нулевой WAIT-рост (чистый reorder PIBT-preference), прямо
   в корень 97% congestion-wait maze. Дешевле всего (boolean).
2. **D wait_retry_stuck_sort** — СНИЖАЕТ WAIT (stuck-resolution reorder), комплемент.
3. **B block_penalty** — reroute-first; WAIT только в чистом 1-широком; силён на room
   (side-step есть). Митигируется MIN_MY_PRI + MODE=2.
4. **C admission** — точечно по maze-коридорам, но ДОБАВЛЯЕТ WAIT (митигация STUCK_THR);
   room защищён коридорным гейтом. Осторожно, maze-only.

**Все четыре — env-only (парсятся в config.cpp:447-465), default-off, reversible, без
правок кода.** Методология оценки — по BASELINE.md: средние семей + Σ, 2 прогона, вне
шума (Σ20 between-run ~3.3%); maze `--scenario-group maze-ab --eval-ticks --delay-scale 20`,
room `--scenario-group room-ab --eval-ticks`.
