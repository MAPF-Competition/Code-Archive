# iter1 — Graph Guidance (русло-гид) на maze/room, SYNC_STEP флагман

**Фокус:** какие GG-рычаги реально живут на плоском EPIBTX SYNC_STEP (override maze/room),
env-only, default-off. Всё ниже проверено ПО КОДУ (не по todo-тексту).

## Как GG выбирается на maze/room (проверено кодом)

`shared_env_bridge.cpp:545-665` — приоритет источника GG:
1. `LORR_LOAD_GG=<path>` (явный override);
2. авто-файл `solution/guidance_graphs/<map_basename>.txt` если существует;
3. программный `set_maze()` / `set_room()` — **только если файла нет**.

- **room** → `maps/room-64-64-16.map` → basename `room-64-64-16` → авто-файл
  `guidance_graphs/room-64-64-16.txt` **СУЩЕСТВУЕТ** (139 КБ) → грузится из файла,
  `build_programmatic=false` (`shared_env_bridge.cpp:594-596`) → **`set_room()` НЕ вызывается**.
  ⇒ **ВСЕ `LORR_GG_ROOM_*` knobs (PROFILE/GRID_PENALTY/DOOR_WEIGHT/FAR_PEAK, `graph_guidance.cpp:959-1132`)
  МЁРТВЫ на флагмане.** Оживают только под `LORR_GUIDANCE=PROGRAM` (но это выбрасывает тюненный
  файл — вероятно регресс; годится лишь как диагностика file-vs-program).
- **maze** → `maps/maze-32-32-2.map` → basename `maze-32-32-2` → авто-файла `maze-32-32-2.txt`
  **НЕТ** (есть только `_bad`/`_priority` суффиксы; `_priority` — это priority-field, грузится
  отдельно `shared_env_bridge.cpp:694`) → `build_programmatic=true` → **`set_maze()` вызывается**.
  Но `set_maze()` (`graph_guidance.cpp:1170-1199`) использует **constexpr SOFT_PENALTY=80/SOFT_OK=20**,
  env-knobs НЕТ (`grep LORR_GG_MAZE` = пусто). ⇒ **тюнить статический maze GG env'ом нельзя**, только
  топо-пассы поверх.

### Единственный env-only слой, живой на ОБЕИХ картах SYNC_STEP = топологические пассы

`apply_gg_topology_passes(get_gg(), get_map())` (`shared_env_bridge.cpp:663-665`) вызывается для
**любого** режима ≠ DISABLE (флагман = ENABLE), **независимо от planner.mode** (значит на SYNC_STEP
работает), поверх ЛЮБОГО источника GG (программный maze / файловый room), ДО Graph-build → веса
идут в HM (weighted Dijkstra). Флаги читаются `env_u32` = runtime `std::getenv` (`utils/env.hpp:15`)
⇒ **пересборка НЕ нужна** (флагман-бинарь уже умеет эти env). Реализация: `gg_topology_passes.cpp:67-220`.

| env-флаг | деф | что делает | fires на |
|---|---|---|---|
| `LORR_GG_CONTRAFLOW_BUMP` | 0 (`:68`) | в строгом коридоре (ровно 2 противоп. соседа) дорожает уже более дорогое (анти-потоковое) FW-направление | maze (snake=асимметричен); room — только где файл асимметричен |
| `LORR_GG_VERTEX_DELAY` | 0 (`:69`) | FW-вход в junction (deg≥3) дорожает ∝ vertex_delay·(deg−2) | **обе** (не зависит от асимметрии) |
| `LORR_GG_BRIDGE_BUMP` | 0 (`:70`) | FW по мостовым рёбрам (Tarjan) дороже в обе стороны, без блокировки | обе (maze — почти все коридоры = мосты) |
| `LORR_GG_ONEWAY_ENABLE` | 0 (`:71`) | БЛОКИРУЕТ анти-потоковое направление строгих коридоров (кандидаты по чистым весам), ERS-фильтр сохраняет сильную связность | maze (асимм.); room — только где файл асимм. |

## dyn_gg — ЗАБЛОКИРОВАН на SYNC_STEP флагмане (не только random_only!)

`LORR_EPIBTX_DYN_GG_*` (направленный live-contraflow, `config.cpp:407-416`, деф: все λ=0,
`dyn_gg_random_only=true`, `config.hpp:3317-3325`). Два гейта:
1. `dyn_gg_random_only=true` блокирует MAZE/ROOM (`epibtx_score.cpp:679`, MazeType≠RANDOM) — снимается `=0`.
2. **НО главный киллер:** сбор потока + rebuild_penalty гейтятся `planner.mode == PlannerMode::STEP`
   (`executor_dispatch.cpp:475`; rebuild живёт только в STEP-worker `async_step_planner.cpp:540-558`).
   **Флагман = SYNC_STEP ⇒ `dyn_gg_active=false`, add_flow не зовётся, rebuild не зовётся,
   `get_dynamic_gg().ready()` навсегда false ⇒ score-блок `epibtx_score.cpp:682` НИКОГДА не срабатывает.**

⇒ **`LORR_EPIBTX_DYN_GG_*` = no-op на SYNC_STEP независимо от random_only.** Оживить env-only нельзя:
надо либо мод STEP (регресс, SYNC>STEP +5.2% d3 по task53), либо код-фикс (rebuild в SYNC-пути) —
вне env-only скоупа. **Отброшено** для этой итерации.

## Предлагаемые идеи (env-only, default-off, БЕЗ пересборки, fires на SYNC_STEP maze/room)

### И1 (top). maze one-way коридоры — `LORR_GG_ONEWAY_ENABLE=1`
- **Бьёт:** maze congestion-доля ожидания **68-69%** (BASELINE), 97% wait эмерджентны из встречных
  PIBT-push в узких коридорах. one-way физически убирает head-on обмены/паровозики.
- set_maze snake задаёт 80/20 асимметрию по осям (`graph_guidance.cpp:1178-1198`) ⇒ каждый width-1
  коридор = строгий коридор с weight_a≠weight_b ⇒ кандидат one-way. ERS
  (`ers_filter_one_way`, `gg_topology_passes.cpp:211-218`) режет только связность-безопасные блоки.
- **Свип:** `=1` соло; затем `=1` + И3 (`VERTEX_DELAY`). Риск: детуры (WL↑) у агентов, кому цель по
  заблокированной стороне — на плотном maze обычно окупается (классика LMAPF one-way), но мерить Σ.
- room: сработает лишь если файл `room-64-64-16.txt` имеет направленную асимметрию (неизвестно без
  инспекции файла — прогнать и посмотреть touched в DEBUG_LOG).

### И2. maze soft lane-discipline — `LORR_GG_CONTRAFLOW_BUMP={20,40,80}`
- Безопасный сиблинг И1: не блок, а усиление snake-градиента (80/20 → напр. 120/20, 160/20) в строгих
  коридорах ⇒ Dijkstra/HM сильнее предпочитают вдоль-русла, но против-русла остаётся проходимым (нет
  disconnection-риска). Бьёт ту же maze-congestion мягче/тюнинг-градиентом.
- Против BLOCKED_WEIGHT защищён (`bumped_weight`, `:21-29`). Если И1 даёт детур-регресс — И2 промежуток.

### И3. junction metering — `LORR_GG_VERTEX_DELAY={4,8,16}`
- **Единственный топо-л九вер, гарантированно живой и на room** (не зависит от асимметрии). Бьёт room:
  едет лишь 44-50%, congestion 41-49% — открытые комнаты/двери = высокая степень узлов; штраф входа
  в junction ∝(deg−2) метрит поток в перекрёстки, разводит клубки. На maze — T/X-развязки коридоров.
- Осторожно с величиной на room (открытые зоны = высокий deg → большой штраф; начинать с 4).

### И4 (низкая уверенность). bridge bump — `LORR_GG_BRIDGE_BUMP={8,16,32}`
- Штраф однополосных cut-рёбер (места сборки паровозиков). На maze почти ВСЁ = мосты ⇒ близко к
  глобальному сдвигу (слабый сигнал, может лишь сместить FORWARD-vs-WAIT-баланс). На room мосты =
  двери/связки — штраф дверей в обе стороны вероятно ВРЕДЕН (двери обязательны). Держать низкие
  значения, ранг последний; включать в свип для полноты, ожидание слабое/смешанное.

### Фаза-2 (после соло-свипов). Комбо
- Лучший corridor-directional (И1 one-way ИЛИ И2 contraflow) × И3 vertex_delay — ортогональны
  (полосная дисциплина коридоров + метринг перекрёстков). 2-осевой env-sweep поверх победителей.

## Методология
- Судить по Σ семейств (maze-A/B, room-A/B, 5 ячеек) + вариантам -1..-4, НЕ по одиночным ячейкам
  (seed-шум; maze-эталоны ±22% between-run). 2 прогона, дельта вне шума (Σ20 ~3.3%).
- Прогон (env перед `run_remote.sh`, пересборка НЕ нужна — но раннер соберёт, ок):
  maze `--scenario-group maze-ab --eval-ticks --delay-scale 20`, `--parallel 16 --threads 1`;
  room `--scenario-group room-ab --eval-ticks`, `--parallel 16 --threads 1`. `SSH_OPTS="-p 2222"`.
- DEBUG_LOG топо-пассов (`gg_topology_passes.cpp:145/177/204/217`) печатает touched/accepted —
  подтвердить, что пасс реально что-то трогает на конкретной карте (особенно one-way/contraflow на room).
