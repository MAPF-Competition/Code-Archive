# Промпт для агента: ревью + визуализация + тюнинг 3-полевого TrafficFlow

Ты работаешь в проекте **LORR26_Straple** (League of Robot Runners 2026, lifelong MAPF, C++).
Планировщик — **EPIBTX** (PIBT-семейство). Недавно реализована подсистема **TrafficFlow** —
congestion-avoidance с тремя полями. Твои задачи: (1) заревьюить код, найти баги/улучшения;
(2) доделать визуализацию guide-путей; (3) подобрать качественные параметры для **fulfill-A**.

## ЖЁСТКИЕ ПРАВИЛА (не нарушать)
- **Сборка/прогоны ТОЛЬКО через `./scripts/run_remote.sh`** (он rsync→build→run→pull на удалённом
  сервере). Локальный `cmake`/`make`/бинарники — ЗАПРЕЩЕНЫ (даже «проверить компиляцию»).
- **Источник истины — КОД**, не комментарии/доки (они могут врать). Открывай тело функций.
- **10k тиков** всегда. **Реальный delay** (НЕ `--delay disable`) для fulfill-A финальных замеров.
- Изменения **default-off / reversible**. Не трогай `default_planner/*`, `src/Executor.cpp` (eval перезапишет).

---

## АРХИТЕКТУРА TrafficFlow (сверь с кодом — файлы ниже)

TrafficFlow для каждого агента строит **guide-путь** до цели через **A\*** (параллельно,
`config.threads` потоков). Edge-cost A\* складывается из **ТРЁХ полей-карт** по клеткам,
покрывающих время:

| Поле | Время | Смысл | Хранилище |
|---|---|---|---|
| **AgentField** | настоящее | плотность агентов (где стоят сейчас) | `presence_` |
| **BadField** | прошлое | где ходили плохо (не приближались к цели: стояли/крутились/обходили) | `bad_` |
| **TrafficField** | будущее | загрузка guide-путей (сколько путей через клетку) | `traffic_` |

**Обновление полей** (каждый boundary, bg-поток TrafficFlow):
- AgentField: `presence_ *= decay`, diamond-kernel(radius, falloff) deposit по позициям агентов.
- BadField: `bad_ *= decay`, deposit по клеткам агентов, где `HM(now,target) >= HM(prev,target)`
  (не приблизились к цели — walls-aware HM-детектор; ловит WAIT/spin/detour).
- TrafficField: агрегация свежих `paths_` (add_path_to_traffic: `traffic_[cell]++`).

**A\* edge-cost** (compute_one_path, FORWARD-ход):
```
edge_cost = 1 + round(w_agent·presence[next] + w_bad·bad[next] + w_traffic·(traffic[next] − own))
```
где `own` = self-exclusion (собственный старый путь агента вычитается — агент не избегает себя).

**Frank-Wolfe** (когда `tflow_frank_wolfe` + `tflow_build_traffic`): `iter_multiplier` итераций
параллельного best-response: снимок paths_ → все агенты параллельно A\* по traffic_ прошлой
итерации (self-exclusion своего пути) → барьер → пересобрать traffic_ → повтор до сходимости
(агенты расходятся по путям, не штурмуют один коридор). Многопоточно, race-free (traffic_ read-only
внутри итерации). Иначе (не FW) — 1 проход rolling-rebuild.

**Потребление в планере EPIBTX** (epibtx_score.cpp get_smart_dist_IMPL) — ДВА канала:
- **congestion-штраф** (работает): `dist += λ_pres·presence[end] + λ_bad·bad[end] + λ_traf·fleet_norm·traffic[end]`.
  Агент избегает загруженных/плохих клеток. fleet_norm=min(1,5000/N) только к traffic (разные единицы).
  Вне stale-guard. **Это то, что дало +3.4% на fulfill-A.**
- **follow** (`tflow_reward_lambda`): reward за движение ВДОЛЬ guide-пути (alignment). Гейтится
  stale-guard (last_targets[r]==target). **Исторически вреден на fulfill+GG** (конфликт с GG-потоком).

## ENV-ПАРАМЕТРЫ (все default-off; передавать через `--env-sweep NAME=v1,v2`)

**Включение полей / A\*-построение:**
- `LORR_EPIBTX_TFLOW_PRESENCE=1` — включить presence-режим (AgentField + guide-A\*).
- `LORR_EPIBTX_TFLOW_PRESENCE_{DECAY,RADIUS,FALLOFF,DEPOSIT,WEIGHT}` — AgentField (weight=A\*-вес).
- `LORR_EPIBTX_TFLOW_BAD=1` + `_BAD_{DECAY,RADIUS,FALLOFF,DEPOSIT,WEIGHT}` — BadField.
- `LORR_EPIBTX_TFLOW_BUILD_TRAFFIC=1` — оживить TrafficField (агрегация paths_).
- `LORR_EPIBTX_TFLOW_TRAFFIC_WEIGHT=<F>` — вес TrafficField в A\* edge-cost.
- `LORR_EPIBTX_TFLOW_FRANK_WOLFE=1` — iterated FW (иначе 1 проход).
- `LORR_MSEPIBTX_TFLOW_ITER_MULTIPLIER=<U>` — число FW-итераций.
- `LORR_MSEPIBTX_TFLOW_PREFIX=<U>` — длина guide-пути A\* (клеток).

**Потребление (congestion-штраф в планере):**
- `LORR_EPIBTX_TFLOW_CONGESTION_PENALTY_LAMBDA=<F>` — λ по AgentField (presence).
- `LORR_EPIBTX_TFLOW_BAD_PENALTY_LAMBDA=<F>` — λ по BadField.
- `LORR_EPIBTX_TFLOW_TRAFFIC_PENALTY_LAMBDA=<F>` — λ по TrafficField.
- `LORR_EPIBTX_TFLOW_CONGESTION_EXCLUDE_RANDOM=1` — не штрафовать на RANDOM-картах (там вредит).

**Follow (опционально, обычно вреден):**
- `LORR_EPIBTX_TFLOW_FOLLOW=1` + `_REWARD_LAMBDA=<F>` + `_PENALTY_LAMBDA` + `_FREE_RADIUS`.

## ФАЙЛЫ КОДА (читать тело)
- `solution/src/planner/traffic_flow/traffic_flow.{hpp,cpp}` — 3 поля, A\* (compute_one_path),
  update_presence/update_bad, compute_presence (FW-цикл ~1207+), add_path_to_traffic.
- `solution/src/planner/traffic_flow/epibtx_tflow_service.{hpp,cpp}` — bg-поток, TflowSnapshot
  (presence/bad/traffic + accessors presence_at/bad_at/traffic_at).
- `solution/src/planner/epibtx/epibtx_score.cpp:512+` — congestion-штраф суммой 3 полей + follow.
- `solution/src/utils/config.{hpp,cpp}` — поля `tflow_*` (struct ~379+, defaults ~3238+, env ~331+).
- Визуализация: `solution/src/heatmap.cpp` (append_guide_paths → out.json["guidePaths"]/["trafficFlow"]),
  `scripts/viewer.html` (рендер), `scripts/view.sh` (http-сервер).

---

## ЗАДАЧА 1 — Ревью кода + баги + улучшения
Прочитай ВСЕ файлы выше ЦЕЛИКОМ. Найди РЕАЛЬНЫЕ (verified по коду) баги/недочёты:
- корректность полей (bounds, decay/kernel, self-exclusion own_count, FW-барьеры/гонки, snapshot-копирование);
- edge cases (пустые пути, disabled-агенты, первый boundary, deadline-таймаут в FW);
- производительность (FW iterated × N путей на fulfill 5000 агентов — влезает ли в budget? стоимость
  `fw_old_paths = paths_` копии; unordered_map own_count — не дорого ли);
- нормализация/двойной учёт (presence+bad+traffic hot-клетки).
Каждый баг — file:line + почему баг + как проявляется + фикс. Улучшения предлагай с обоснованием.
Компилируй ТОЛЬКО через run_remote (compile-smoke на maze-A/B, p16 t1, --build-jobs 32).

## ЗАДАЧА 2 — Визуализация guide-путей (dev-default, submit-off)
Нужно: в out.json уходил **guide-путь, построенный A\* TrafficFlow** (голубым в вьюере) И **путь,
который спланировал планер EPIBTX** (жёлтым). Требования:
- Оба дампа **ВКЛЮЧЕНЫ ПО УМОЛЧАНИЮ в dev** (не требуют env-флага), чтобы viewer сразу показывал.
- В **submission-сборке НЕ включаются** (`compile.sh` собирает с `LORR_STATS=OFF` → дамп под
  `#ifdef LORR_STATS`, как уже сделано для plannerOps; проверь что guidePaths тоже gated и НЕ
  компилируется в submit). Убедись smoke: `LORR_STATS=OFF` собирается без дампа, `ON` — с дампом.
- `scripts/viewer.html`: guide-путь TrafficFlow (`guidePaths`) рендерить ГОЛУБЫМ, путь планера
  (`plannerOps`/actual) — ЖЁЛТЫМ; по умолчанию оба чекбокса включены.
- Проверь визуально через `scripts/view.sh logs/out/out_fulfill-A_*.json` (http, НЕ file://).
Сейчас guidePaths дампится под env `LORR_TFLOW_DUMP` — переведи на dev-default + LORR_STATS-гейт.

## ЗАДАЧА 3 — Качественные параметры для fulfill-A
Цель — максимизировать `numTaskFinished` на **fulfill-A** сверх baseline. **Baseline (флагман,
файловый GG, EPIBTX STEP, real delay, p2×t16, 10k) = 23893**; presence-congestion λ=4 даёт
**24700 (+3.4%)** — это текущий лучший, побей его двух-/трёх-полевым решением + Frank-Wolfe.

**КОМАНДА (строго так):**
```
./scripts/run_remote.sh --scenario fulfill-A --planners "EPIBTX(3)" --guidances ENABLE \
  --env-sweep LORR_PLANNER_MODE=STEP \
  --env-sweep LORR_GG_WAREHOUSE_FILE=1 \
  --env-sweep <ТЮНИНГ-ОСЬ>=<v1>,<v2>,<v3> \
  --steps 10000 --parallel 2 --threads 16 --build-jobs 32
```
- `EPIBTX(3)` + `LORR_PLANNER_MODE=STEP` (для fulfill-A/B флагман = STEP, НЕ SYNC_STEP).
- `LORR_GG_WAREHOUSE_FILE=1` ОБЯЗАТЕЛЬНО (файловый GG; программный v2 вдвое хуже — известный баг).
- **parallel 2, threads 16** (fulfill). Real delay (НЕ добавляй `--delay disable`).
- Одна ось = несколько значений через запятую → несколько ячеек за прогон. Серийно (один build-каталог).

**Оси для перебора (порядок по ожидаемому impact):**
1. presence-congestion λ вокруг 4 (`LORR_EPIBTX_TFLOW_PRESENCE=1` + `_CONGESTION_PENALTY_LAMBDA={2,4,6}`) — воспроизвести 24700.
2. Добавить TrafficField: `_BUILD_TRAFFIC=1 _TRAFFIC_PENALTY_LAMBDA={0.5,1,2}` поверх presence λ=4.
3. Frank-Wolfe: `_FRANK_WOLFE=1 _ITER_MULTIPLIER={1,2,4}` + `_TRAFFIC_WEIGHT={0.5,1}` (влияет на A\*-построение). ⚠ следи за budget (FW дорог на 5000 агентов — проверь по времени solve, не таймаутит ли guide).
4. BadField: `_BAD=1 _BAD_PENALTY_LAMBDA={0.5,1}` поверх лучшего.
5. presence-поле форма: `_PRESENCE_{RADIUS,DECAY,WEIGHT}` свипы.

**Методология:** 1 ось / прогон, сравнивай `finished` с 23893/24700. Шум fulfill 1-run 1-3% →
для уверенного плюса дельта >~700 + 2-й прогон (НЕ 3-run median, максимум 2 запуска + разброс).
Только ОДИН threading (p2×t16). Сохраняй лучшие out.json. Пиши разбор в
`solution/readme/planners/results.md` + `solution/loop_ideas/tflow_fulfill/` (таблица finished по
осям + вердикт: работает/не окупается + причина по данным).

**После fulfill-A** — прогони лучший конфиг на **fulfill-B** (тот же EPIBTX(3) STEP p2×t16 файловый GG)
для проверки переноса.

## Что вернуть
Отчёт: (1) баги/улучшения (file:line + фикс, что применил); (2) статус визуализации (dev-default +
submit-off + viewer голубой/жёлтый, скриншот-подтверждение); (3) таблица параметров fulfill-A
(ось × значение → finished, лучший конфиг, дельта vs 23893/24700, вердикт), и то же кратко для fulfill-B.
