# Dynamic Graph Guidance + топологические GG-пассы

> **Статус: UNVERIFIED** — код написан 2026-07-02, ещё НЕ собирался и не гонялся
> (`run_remote.sh` прогон впереди). Все фичи default-off: без env-флагов флагман
> задуман byte-identical.

Реализация идей из [graph_guidance_research.md](graph_guidance_research.md):
GG-19 (anticipatory), GG-16/17 (LTM-style dynamic), GG-05 (contraflow static),
GG-03 (bridges), GG-09 (one-way + ERS), GG-26/25 (env-профили), GG-28
(offline bake — скрипт поверх уже существовавшего C++-двухпрохода) + два
«вне каталога»: направленный вклад в DHM и динамический heat-priority.

---

## 1. Динамический слой: `DynamicGraphGuidance`

[`environment/dynamic_graph_guidance.{hpp,cpp}`](../../src/environment/dynamic_graph_guidance.hpp)
— НАПРАВЛЕННЫЙ живой слой guidance (LTM, arXiv:2603.07891 + contraflow-принцип
TFOG). В отличие от скалярных movement_heatmap (плохость клетки) и DHM
(congestion-дистанция) хранит поток per (клетка, направление) и штрафует
НАПРАВЛЕНИЕ FORWARD-хода.

**Пайплайн (та же дисциплина, что movement_heatmap):**

1. **Сбор** — executor-коллектор
   ([`executor_dispatch.cpp::collect_movement_heatmap_from_execution`](../../src/executor/executor_dispatch.cpp)):
   агент сдвинулся на соседнюю клетку → `flow[from_cell][dir] += 1`, EMA-decay
   `dyn_gg_decay` за тик. Main-поток, WRITE-буфер.
2. **Publish** — `AsyncStepPlanner::launch` при idle-worker'е (STEP) или конец
   коллектора (не-STEP): WRITE→READ копия.
3. **Rebuild** — worker перед solve
   ([`async_step_planner.cpp::worker_loop`](../../src/executor/async_step_planner.cpp)):
   `penalty[c][d] = min(cap, round(scale · (λ_u·usage + λ_c·contra + λ_a·ant)))`,
   где `usage` — норм. поток по этому же ребру (LTM: растаскивать трафик),
   `contra` — норм. встречный поток ребра (не ехать в лоб руслу),
   `ant` — норм. ПРЕДСКАЗАННЫЙ встречный поток из `TrafficFlow::traffic_in_`
   (guide-русла; до материализации затора). Каденция `dyn_gg_recompute_every`.
4. **Потребители:**
   - **EPIBTX/MSEPIBTX score** ([`epibtx_score.cpp`](../../src/planner/epibtx/epibtx_score.cpp),
     [`msepibtx.cpp`](../../src/planner/msepibtx/msepibtx.cpp)): сумма
     `penalty(from_cell, move_dir)` по FORWARD-шагам op'а, добавляется к dist
     ПОСЛЕ компрессии (шкала op_weight).
   - **DHM-Дейкстра** (опция `dijkstra_use_dyn_gg`): штраф добавляется к
     FORWARD-rev рёбрам внутри `build_row` → congestion-поле становится
     direction-aware (Online-GGO-механика). Передаётся ТОЛЬКО из STEP-worker'а
     (scheduler-DHM получает nullptr — иначе гонка).

**Env-ручки** (`config.planner.epibtx`, все default-off):

| env | default | смысл |
|---|---|---|
| `LORR_EPIBTX_DYN_GG_USAGE_LAMBDA` | 0.0 | вес usage-члена (LTM) |
| `LORR_EPIBTX_DYN_GG_CONTRA_LAMBDA` | 0.0 | вес contraflow-члена (TFOG) |
| `LORR_EPIBTX_DYN_GG_ANTICIPATORY_LAMBDA` | 0.0 | вес предсказанного встречного (TrafficFlow) |
| `LORR_EPIBTX_DYN_GG_SCALE` | 8.0 | разрешение штрафа |
| `LORR_EPIBTX_DYN_GG_DECAY` | 0.98 | EMA-затухание потока за тик |
| `LORR_EPIBTX_DYN_GG_CAP` | 0 | потолок per-(cell,dir) штрафа (0 = нет) |
| `LORR_EPIBTX_DYN_GG_RECOMPUTE_EVERY` | 1 | каденция rebuild (boundaries) |
| `LORR_EPIBTX_DYN_GG_RANDOM_ONLY` | 1 | гейт: только RANDOM (Online-GGO: динамика тащит на open) |
| `LORR_EPIBTX_DYN_GG_WAREHOUSE` | 0 | дополнительно на WAREHOUSE |
| `LORR_EPIBTX_DIJKSTRA_USE_DYN_GG` | 0 | направленный вклад в DHM-Дейкстру |

IRON_HARVEST — hard-off (коллектор/rebuild/score-гейт). Сбор потока — только в
`PlannerMode::STEP` (rebuild живёт в worker_loop). Anticipatory-режим включает
TrafficFlow::compute на worker'е (тот же гейт, что anticipatory-DHM).
`dijkstra_use_dyn_gg` сам по себе no-op — работает только поверх активного DHM
(`dijkstra_lambda>0` / anticipatory) И активного dyn-GG (λ>0).

**Двойной учёт с DHM:** сигналы РАЗНЫЕ (dyn-GG = направленный executed/predicted
поток; DHM = скалярный wait/presence-heatmap), поэтому одновременное включение
корректно; при `dijkstra_use_dyn_gg=1` направленный штраф уже внутри
DHM-дистанции — комбинировать с score-потреблением осторожно (сигнал войдёт
дважды: через дистанцию и через op-штраф).

## 2. DHM-докрутка

- **Post-solve race закрыт**: `dijkstra_recompute_after_solve=1` теперь снимает
  приватный снапшот heatmap ДО публикации DONE — формальная гонка с publish
  следующего boundary (iter12 finding) устранена, режим можно свипать честно.
- **`dijkstra_use_dyn_gg`** — см. выше: direction-aware Дейкстра.

## 3. Heat-priority (динамический PriorityField)

[`epibtx.cpp::recompute_order_and_power`](../../src/planner/epibtx/epibtx.cpp):
агент, СТОЯЩИЙ в горячей клетке movement_heatmap, получает
`robot_power × (1 + λ·norm(heat))` — строится раньше «паровозика», пробка
рассасывается с головы. O(1)/агент, никаких Дейкстр. Дополняет статический
PriorityField (PRIORITY-блок / PROGRAM warehouse-перекрёстки).

| env | default |
|---|---|
| `LORR_EPIBTX_HEAT_PRIORITY_LAMBDA` | 0.0 |
| `LORR_EPIBTX_HEAT_PRIORITY_RANDOM_ONLY` | 1 |

Сбор heatmap гейтится и на этот λ (executor + publish в launch).

## 4. Статические топологические пассы

[`environment/gg_topology_passes.{hpp,cpp}`](../../src/environment/gg_topology_passes.hpp)
(+ [`environment/map_topology.{hpp,cpp}`](../../src/environment/map_topology.hpp) —
free-degree, Tarjan-мосты, ERS). Применяются в
[`shared_env_bridge.cpp::ensure_backend`](../../src/bridge/shared_env_bridge.cpp)
поверх ЛЮБОГО источника GG (программный/файловый), до `LORR_DUMP_GG` (видны в
визуализации) и до Graph-build; под `LORR_GUIDANCE=DISABLE` не применяются.

| env | default | пасс |
|---|---|---|
| `LORR_GG_CONTRAFLOW_BUMP` | 0 | GG-05: в строгих коридорах (2 противоположных свободных соседа) анти-потоковое FW (уже более дорогое) дорожает на bump; тай — пропуск |
| `LORR_GG_VERTEX_DELAY` | 0 | GG-05: FW-вход в junction (степень ≥3) дорожает на `delay·(deg−2)` (CMPP/TFOG p_v) |
| `LORR_GG_BRIDGE_BUMP` | 0 | GG-03: FW по мостам (Tarjan) дорожает в обе стороны, НЕ блокируется |
| `LORR_GG_ONEWAY_ENABLE` | 0 | GG-09: анти-потоковое направление строгих коридоров → `BLOCKED_WEIGHT`; набор фильтруется ERS до сильной связности каждой компоненты (мосты отбраковываются сами — нет обратного пути) |

## 5. Env-профили генераторов (GG-26 / GG-25)

Дефолты = прежние хардкоды → byte-identical без env.

- `set_game` (orz): `LORR_GG_GAME_PENALTY` (8), `LORR_GG_GAME_OK` (1),
  `LORR_GG_GAME_DENSITY_RADIUS` (3), `LORR_GG_GAME_NARROW_THRESHOLD10` (3),
  `LORR_GG_GAME_NARROW_ROT_BUMP` (16).
- `set_iron`: `LORR_GG_IRON_PENALTY` (10), `LORR_GG_IRON_OK` (1). ⚠ PENALTY>17
  рискует uint16-overflow HM.
- `set_city` (bos): `LORR_GG_CITY_PROFILE` 0=текущий snake 200/20 / 1=penalty 100 /
  2=penalty 60 / 3=no-snake (равномерно); + `LORR_GG_CITY_{PENALTY,OK,ROW_SECTIONS,COL_SECTIONS}`.
  Мотив: ablation 2026-06-30 — GG на bos −1.8%.

## 6. Offline bake (GG-28, Pikachu-style)

C++-двухпроход уже был: `LORR_HM_CONGESTION_DUMP=<tag>` (прогон 1, дампит
`/tmp/hmprof_<tag>.hmprof`) → `LORR_HM_CONGESTION_LOAD=<tag>` +
`LORR_HM_CONGESTION_LAMBDA>0` (прогон 2, вшивает в GG перед Graph-build).
Новый скрипт [`scripts/gg_bake_heatmap.py`](../../../scripts/gg_bake_heatmap.py)
закрывает ПОСТОЯННУЮ выпечку: `(LORR_DUMP_GG-дамп, .hmprof) → новый .txt` для
коммита в `solution/guidance_graphs/<map>.txt` (eval авто-подхватит без env).
Проверен на синтетике (2×3, walls/x/cap — совпало с ручным расчётом).

## 7. Как тестировать (когда дойдём до прогонов)

- Baseline: без env — ОБЯЗАТЕЛЬНО сначала smoke, что флагман byte-identical
  (те же finished на 1-2 сценариях).
- D1 sweep на random/dense: `LORR_EPIBTX_DYN_GG_CONTRA_LAMBDA={1,2,4}` ×
  `LORR_EPIBTX_DYN_GG_USAGE_LAMBDA={0,0.5,1}`, `SCALE=8`, `CAP={0,16}`.
- D2: `LORR_EPIBTX_DYN_GG_ANTICIPATORY_LAMBDA={1,2}` (отдельно и поверх D1).
- DHM-coupling: лучший D1-конфиг + `LORR_EPIBTX_DIJKSTRA_USE_DYN_GG=1` +
  `LORR_EPIBTX_DIJKSTRA_LAMBDA=6` (реактивный DHM on).
- Статика: warehouse/orz — `LORR_GG_VERTEX_DELAY={2,5,10}`,
  `LORR_GG_CONTRAFLOW_BUMP={4,8,16}`; orz — `LORR_GG_BRIDGE_BUMP={4,8}`;
  warehouse — `LORR_GG_ONEWAY_ENABLE=1` (ERS-лог в DEBUG: candidates/accepted).
- Heat-priority (random): `LORR_EPIBTX_HEAT_PRIORITY_LAMBDA={0.5,1,2}`
  (+ включённый сбор: требует любой из stuck/dijkstra/heat_priority λ>0 —
  heat_priority сам включает сбор).
- Threading/карты — по стандартному протоколу (`solution/CLAUDE.md`).
