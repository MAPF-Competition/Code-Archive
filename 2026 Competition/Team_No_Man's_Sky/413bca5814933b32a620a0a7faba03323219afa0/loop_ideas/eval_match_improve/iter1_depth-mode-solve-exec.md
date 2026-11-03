# iter1 — depth/mode/solve + executor knobs (maze/room, plain EPIBTX SYNC d3, eval-ticks)

Фокус: поднять `finished` на maze-A/B / room-A/B. Флагман = **plain EPIBTX (config.hpp:3031),
SYNC_STEP override maze/room (config.hpp:2623), depth 3 (config.hpp:3064)**, executor =
**PRIORITY_TPG** (Combined). Все идеи env-gated, default-off, reversible, БЕЗ code-change (пересборка
не нужна — раннер соберёт текущий код).

Каждая идея провалидирована ПО КОДУ на два условия: **(а)** точный флаг + дефолт; **(б)** реально
срабатывает на maze/room и НЕ заблокирован `*_random_only` / map-гейтом / track-гейтом.

---

## КЛЮЧЕВОЙ ФАКТ (проверено): executor PRIORITY_TPG knobs НЕ гейчены по карте/треку

`compute_priorities()` (executor_priority_tpg_policy.cpp:363-379) — общий шаблон, вызывается **и в
`process_new_plan` (mcp-симуляция), и в `next_command` (физический tick)** (коммент :363-364).
Executor `PRIORITY_TPG` — flagship-дефолт на Combined для ВСЕХ карт → функция крутится на maze/room
каждый тик. Все knob'ы применяются под чистым `cfg.X > 0` — **нет map-type гейта, нет track-гейта,
нет `*_random_only`**. Дефолт 0 → early-skip терма → байт-в-байт. Значит любой из них включается на
maze/room немедленно.

⚠ **Не путать с planner op-shape knobs (`LORR_EPIBTX_MOMENTUM_BONUS` и т.п.), которые уже
ПРОТЕСТИРОВАНЫ НЕГАТИВ** (iter1 planning-47, BASELINE §«Что НЕ делать»). Те живут в
`epibtx_score.cpp` (planner-tie-break на HM-ничьих). Здесь — **executor-уровень**: пересортировка
приоритетов в TPG-исполнении ПОСЛЕ плана. Другая подсистема, в негатив-список НЕ входят.

---

## И1 (ТОП). Executor flow-gate — размягчение приоритета в узких клетках при заторе

- **Флаги:** `LORR_PRIORITY_TPG_FLOW_GATE={20,40,60}` (сила %, деф **0**), при дефолтных
  `LORR_PRIORITY_TPG_FLOW_DEGREE=2`, `LORR_PRIORITY_TPG_FLOW_RADIUS=1`, `LORR_PRIORITY_TPG_FLOW_OCC_CAP=4`.
- **Дефолт по коду:** `flow_gate_strength = 0` (config.hpp:3812; парсинг config.cpp:621).
  `strength==0` → ранний `return` из `compute_dist_attenuation` (executor_priority_tpg_policy.cpp:594-598)
  → байт-в-байт.
- **Срабатывает на maze/room:** ДА. Применяется в клетках с `degree(cell) ≤ flow_gate_degree` (=2 →
  узкий проход), attenuation ∝ локальная occupancy в окне radius (:640-663). Одинокий агент в узкой
  клетке → att=0 (:661). Нет map/track/random-гейта. maze — сплошь коридоры degree≤2 → максимально
  адресно.
- **Механизм:** в загруженном chokepoint dist-приоритет (близкий-к-цели-первым) ослабляется на
  strength% → порядок сдвигается к plan/id-order → меньше «драки» за узкую клетку, ровнее продавливание
  очереди через коридор.
- **Боль:** maze congestion-wait **68-97%** (пробки/паровозики из PIBT-push в коридорах) — прямое
  попадание.
- **Ожидание:** снижение congestion-wait на maze → +finished. Самый таргетный executor-рычаг под
  главную боль maze. Свипать силу; при плюсе — уточнить degree {2,3} и radius {1,2}.

## И2. Executor jam-avoid + momentum — анти-паровозик на исполнении

- **Флаги:** `LORR_PRIORITY_TPG_JAM_AVOID={20,50,100}` + `LORR_PRIORITY_TPG_JAM_THRESH={3,5}`;
  и/или `LORR_PRIORITY_TPG_MOMENTUM_BONUS={10,30}`.
- **Дефолты по коду:** `jam_avoid_penalty=0` (config.hpp:3838; parse config.cpp:639),
  `jam_avoid_threshold=5` (:3839); `momentum_bonus=0` (:3836; parse :638). Оба 0 → терм пропущен.
- **Срабатывает на maze/room:** ДА.
  - jam_avoid: `if (cfg.jam_avoid_penalty>0 && front==FW)` и впереди (next_loc) агент с
    `blocked[leader] ≥ jam_avoid_threshold` → `p -= penalty` (:519-533). Строит `loc_to_agent` только
    когда on (:389-390). Без гейтов.
  - momentum: `if (cfg.momentum_bonus>0 && blocked_count==0 && front==FW)` → `p += bonus` (:513-516).
- **Механизм:** jam_avoid понижает приоритет тому, кто лезет за уже-застрявшим лидером (не подпитывать
  затор — дать рассосаться); momentum держит «едущих» (blocked==0, хотят FW) впереди → анти-stop-start.
- **Боль:** maze паровозики (reassign 49-62%, congestion 61-69%). Анти-stop-start + не-лезь-в-затор.
- **Ожидание:** разбор паровозиков → меньше wait. jam_avoid и momentum — РАЗНЫЕ механизмы (штраф за
  вход в затор vs бонус за непрерывность), тестировать по отдельности, лучшее — скомбинировать.

## И3. Executor near-goal bonus — резкий приоритет агентам у самой цели (room)

- **Флаги:** `LORR_PRIORITY_TPG_NEAR_GOAL_BONUS={50,100,200}` + `LORR_PRIORITY_TPG_NEAR_GOAL_DIST={3,5}`.
- **Дефолт по коду:** `near_goal_bonus=0` (config.hpp:3827; parse config.cpp:632), `near_goal_dist=3`
  (:3828). 0 → терм пропущен.
- **Срабатывает на maze/room:** ДА. `if (cfg.near_goal_bonus>0 && has_goal && dist≤near_goal_dist)`
  → `p += bonus` (:508-510). Без гейтов.
- **Механизм:** агент в `dist ≤ near_goal_dist` клетках от цели получает резкий boost приоритета →
  быстрее доезжает/сдаёт errand → быстрее освобождает слот и клетку.
- **Боль:** room reassign **64-66%** + едет лишь 44-50% (простой 50-56%) + plan_err десятки тысяч.
  Быстрое завершение near-goal задач снимает часть reassign-churn (задача завершилась — нечего
  переназначать) и разгружает потолок «недоезжающих».
- **Ожидание:** плюс в первую очередь на room (где reassign/completion — доминанта). На maze abs
  мелкий, но безвреден. Комплементарен И1/И2 (те — про поток, этот — про завершение).

## И4. f_edge_mask_dense — ослабить резервацию F-ребра на dense-картах (maze/room)

- **Флаг:** `LORR_EPIBTX_F_EDGE_MASK_DENSE={15,31}` (деф **51**).
- **Дефолт по коду:** `f_edge_mask_dense = 51u` (config.hpp:3410; parse config.cpp:445). `51 == базовый
  f_edge_mask` → в graph.cpp:114 условие `f_edge_mask_dense != f_edge_mask_cfg` ложно → байт-в-байт.
- **Срабатывает на maze/room:** ДА, причём **map-gated ИМЕННО на dense {SIMPLE,ROOM,MAZE,RANDOM}**
  (graph.cpp:106-115; `dense_map && f_edge_mask_dense != f_edge_mask` → применяется dense-маска).
  warehouse/game/city/iron не тронуты (там маска 15 танкает −21%, коммент :107-108).
- **Механизм:** F-ход резервирует подмножество из 6 рёбер вокруг перехода A→B. `15 = 0b001111` = drop
  перп-выезд из B (меньше зарезервировано → больше параллелизма встречных в узком коридоре, риск
  коллизий/livelock). Коммент :106: dense-LNS **+1.86%** на маске 15 (прежний замер на LNS-флагмане).
- **Боль:** maze congestion (резервационная модель прямо рулит, сколько места «занимает» F-ход в
  коридоре). Отдельный от executor-knobs механизм (planner-side reservation).
- **Ожидание:** +throughput на maze/room за счёт плотнее упакованного встречного трафика. ⚠ прежний
  +1.86% — на PEPIBTX_LNS и НЕ на eval-ticks; на plain EPIBTX SYNC перепроверить. Свип {15, 31} vs 51.

## И5. depth d4 на maze/room SYNC (eval-ticks) — закрыть открытый вопрос

- **Флаг:** `LORR_EPIBT_DEPTH=4` (деф **3**).
- **Дефолт по коду:** `depth = 3` (config.hpp:3064; parse config.cpp:283).
- **Срабатывает на maze/room:** ДА, чисто. maze/room `test_config_override` задаёт **ТОЛЬКО**
  `planner_mode = SYNC_STEP`, БЕЗ `epibt_depth` (config.hpp:2617-2623 → `epibt_depth = 0`). Значит
  depth-override блок в bridge (shared_env_bridge.cpp:214-226) пропускается (`test_override.epibt_depth
  == 0`), env `LORR_EPIBT_DEPTH` доживает до solve. SYNC_STEP при этом сохраняется (отдельный override
  на planner_mode, :175-186). Явный env к тому же сильнее таблицы (`depth_pinned`, :216-219).
- **Боль:** глубже lookahead → лучше разбор конфликтов на границе → меньше WAIT (maze planned_wait
  12-13%, room 17-30%).
- **Ожидание / статус:** ОТКРЫТО. Коммент config.hpp:2613-2614/2619-2621 предупреждает «d4 регрессит
  maze/room −7.4/−4.6%» — но это на **PEPIBTX_LNS**, а флагман сейчас **plain EPIBTX** (planner-
  зависимо, прямо сказано «на LNS»). task-53 §2 мерил plain EPIBTX (локально, 10k): нормир.
  эффективность **d4·SYNC 0.974 ≈ d3·SYNC 0.970** (d4 чуть выше), дельта SYNC−STEP на d4 +3.3%. На
  **eval-ticks depth НЕ перемеряли** → надо закрыть. Дёшево (env-sweep, без пересборки). Мерить
  ПОКАРТНО (maze-A ac10 и room могут разойтись). Слабее И1-И4 (риск нейтрала/минуса), но дешёвый и
  снимает неопределённость.

---

## Оценены и ОТБРОШЕНЫ / понижены (по коду)

- **`LORR_EPIBTX_SOLVE_PASSES` — понижен.** Читается ТОЛЬКО в non-LNS multi-pass persistent ветке
  (config.hpp:1023) → на plain EPIBTX активен, дефолт **4** (config.hpp:3355). НО 4 — уже пик свипа
  {2,4,6} (коммент :3350-3354: p6 не добавляет и роняет maze-B). Свип ВВЕРХ вряд ли поможет; вниз —
  регресс. Не headline. (Можно разово проверить {6} как контроль, но ожидание — нейтрал/минус.)
- **`LORR_EPIBTX_WAIT_RETRY_PASSES/_WAIT_RETRY/_WAIT_RETRY_PUSH` — понижены.** Уже ВКЛючены агрессивно
  (passes=10, cap=unlimited, push_mode=2 — config.hpp:3417-3419, «вшитый winning tunnel»). Это НЕ
  default-off рычаг, а текущий оптимум; headroom вверх нет. Трогать только как регресс-контроль (вниз).
- **DHM/congestion-гейты (И2 из task-53)** — НЕ в этом фокусе (depth/mode/solve/exec), но напоминание:
  `LORR_EPIBTX_STUCK_RANDOM_ONLY=0` / `_DIJKSTRA_RANDOM_ONLY=0` / `_CONGESTION_LAMBDA>0` — отдельная
  большая поляна под maze 97% congestion; риск средний (гейт стоял true из-за orz). Другой ideator.
- **`LORR_EPIBTX_MOMENTUM_BONUS` (planner)** — НЕ трогать: тестирован НЕГАТИВ (см. выше про op-shape).

## Приоритет прогонов
И1 (flow-gate, maze) → И2 (jam/momentum, maze) → И3 (near-goal, room) → И4 (f_edge_mask_dense) → И5
(depth). Методология BASELINE §«Методология»: судить по средним семей (5 ячеек) + Σ, 2 прогона,
дельта вне шума (Σ20 between-run ~3.3%). Прогон: maze `--scenario-group maze-ab --eval-ticks
--delay-scale 20`; room `--scenario-group room-ab --eval-ticks`. `SSH_OPTS="-p 2222"`.
