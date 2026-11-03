# Промпт для агента: field-by-field λ-свип TrafficFlow на fulfill-A (10k)

Ты работаешь в проекте **LORR26_Straple** (League of Robot Runners 2026, lifelong MAPF, C++).
Планировщик — **EPIBTX** (PIBT-семейство). Подсистема **TrafficFlow** строит для каждого
агента guide-путь и штрафует загруженные клетки тремя полями. Твоя задача — **измерить вклад
КАЖДОГО поля по отдельности при разных λ-слежения планера на fulfill-A 10k**, свести в таблицу,
сохранить сырьё и guide-пути для визуализации.

---

## ЖЁСТКИЕ ПРАВИЛА (не нарушать)

- **Сборка/прогоны ТОЛЬКО через `./scripts/run_remote.sh`** (rsync→build→run→pull на удалённом
  сервере `84.201.171.69` из `.remote_host`). Локальный `cmake`/`make`/бинарники — ЗАПРЕЩЕНЫ.
- **Один build-каталог на сервере → run_remote СТРОГО СЕРИЙНО.** Никогда два прогона разом.
  Если сервер занят своим прогоном — добавляй `--kill-running` (убьёт предыдущий свой).
- **Источник истины — КОД**, не комментарии/доки. Открывай тело функций.
- **EPIBTX(3), fulfill-A, 10000 тиков, реальный delay** (НЕ `--delay disable`). Флагман fulfill-A:
  `LORR_PLANNER_MODE=STEP` + `LORR_GG_WAREHOUSE_FILE=1` (файловый GG; программный v2 вдвое хуже).
- **Threading fulfill: `--parallel 2 --threads 16`** (2 ячейки разом, 16 потоков внутри).
- **Логи — в отдельную папку, НЕ `logs/`** (её перезатирает `run_remote` pull mirror --delete
  на каждом прогоне). Складывай сырьё в **`bench_results/tflow_field_sweep/<test>/`** (внутри
  репо → viewer их откроет, но mirror не трогает).
- **Результаты выписывай ПО ХОДУ** (после каждой ячейки/волны), не в конце: инкрементально
  дополняй таблицу в `loop_ideas/tflow_field_sweep/results.md`.
- **Дамп guide-путей ВКЛ** (`LORR_TFLOW_DUMP=1` — default on; `LORR_TFLOW_DUMP_FIELD=1` — поле)
  чтобы out.json содержал `guidePaths`/`trafficFlow` — юзер хочет их видеть в viewer.

---

## АРХИТЕКТУРА TrafficFlow (verified по коду — сверь при сомнении)

**Где считается:** отдельный **background-поток** `EpibtxTrafficFlowService::service_loop`
(`solution/src/planner/traffic_flow/epibtx_tflow_service.cpp:139`), стартует лениво в
`ensure_running`. Планер НЕ блокируется: публикует позиции/цели (`publish_input`) и сразу идёт
дальше, читает готовый снапшот (`active()`). Асинхронно.

⚠️ **НО** внутри bg-потока `compute_presence` порождает `launch_threads(config.threads=16, …)`
(`traffic_flow.cpp:1207`) — 16 A\*-воркеров, а рейт-лимит `tflow_follow_bg_min_period_ms=0`
(непрерывно) → bg занимает все 16 ядер параллельно с планером = **CPU-oversubscription**.
Это причина оверхеда presence-инфраструктуры (λ0 = −3.1% на fulfill-A, см. якоря). Рычаги
снизить: `LORR_EPIBTX_TFLOW_FOLLOW_BG_MIN_PERIOD_MS`, `LORR_EPIBTX_TFLOW_PRESENCE_REBUILD_CAP`
(параметр числа bg-потоков `tflow_presence_threads` в текущем коде УДАЛЁН — жёстко = config.threads).

**Три поля** (каждое — float/uint карта по клеткам; наполняются в bg-потоке раз в цикл):

| Поле | Время | Смысл | Флаг | Наполнение |
|---|---|---|---|---|
| **AgentField** (`presence_`) | настоящее | плотность агентов (где стоят) | `TFLOW_PRESENCE=1` | decay×d + diamond-kernel по позициям |
| **BadField** (`bad_`) | прошлое | где ходили плохо (не приблизились к цели: WAIT/spin/detour) | `TFLOW_BAD=1` | deposit по клеткам где HM(now,tgt)≥HM(prev,tgt) |
| **TrafficField** (`traffic_`) | будущее | загрузка guide-путей (сколько путей через клетку) | `TFLOW_BUILD_TRAFFIC=1` | агрегация свежих `paths_` |

**Потребление в планере** (`epibtx_score.cpp` get_smart_dist_IMPL, ~512): congestion-штраф =
`dist += λ_pres·presence_at + λ_bad·bad_at + λ_traf·fleet_norm·traffic_at` при выборе op.
Планер ИЗБЕГАЕТ клеток с высоким полем. `fleet_norm=min(1,5000/N)` только к traffic (единицы
несопоставимы). Вне stale-guard. **Это главный канал — "λ-слежение планера" = эти три λ.**

**A\* guide-построение** (`compute_one_path`, ~316): edge_cost = 1 + round(Σ wᵢ·Fieldᵢ[next]),
веса `PRESENCE_WEIGHT/BAD_WEIGHT/TRAFFIC_WEIGHT`. Русло огибает поля. (Отдельно от congestion-λ.)

**Follow** (`TFLOW_FOLLOW=1` + `REWARD_LAMBDA`) — reward за движение ВДОЛЬ guide. Исторически
вреден на fulfill+GG. НО `TFLOW_FOLLOW=1` **ОБЯЗАТЕЛЕН** для активации сервиса+снапшота+consumer
(без него congestion-штраф = no-op, `tflow_follow_snap_` пуст). Держи `REWARD_LAMBDA=0`.

---

## ⚠️ ПОДВОДНЫЕ КАМНИ (verified — без них свип = no-op)

1. **Congestion работает ТОЛЬКО при `TFLOW_FOLLOW=1`.** Снапшот публикуется под `if(tflow_follow)`
   (`async_step_planner.cpp:335`), consumer читает `tflow_follow_snap_` который ставится при
   `tflow_follow` (`epibtx.cpp:1659`). Всегда задавай `PRESENCE=1 FOLLOW=1`.
2. **Env λ переопределяет per-map override.** fulfill-A override ставит λ4 через
   `set_epibtx_tflow_congestion` ТОЛЬКО если env `CONGESTION_PENALTY_LAMBDA` пуст
   (`shared_env_bridge.cpp:298`). Как только задаёшь λ через env — override пропускается, и
   `presence`/`follow` НЕ включатся сами → **задавай `PRESENCE=1 FOLLOW=1` явно** во всех ячейках.
3. **Поле наполняется только при своём флаге:** bad → `TFLOW_BAD=1`, traffic → `BUILD_TRAFFIC=1`.
   Presence-режим (guide-A\*) включается `TFLOW_PRESENCE=1`; поля bad/traffic строятся ВНУТРИ
   него при своих флагах.
4. **Снапшот копирует поле только при λ>0:** presence при `presence&λ_pres>0`; bad при
   `bad&λ_bad>0`; traffic — всегда. Если тестируешь ТОЛЬКО A\*-вес поля (weight>0) без congestion
   (λ=0) — поле не дойдёт до consumer, но повлияет на guide-построение. Для congestion-теста
   всегда λ>0.
5. **Дамп на 10k ОГРОМНЫЙ** (~3.8 ГБ каждый прогон: guide каждый тик × 10000 агентов). См.
   секцию «Дамп/viewer» — ужимай для просмотра, сырьё не дублируй бесконтрольно (27 ГБ диска
   на сервере).

---

## ENV-ПАРАМЕТРЫ (точные имена; передавать через `--env-sweep NAME=v1,v2,…`)

**Включение полей / сервиса (bool 0|1):**
- `LORR_EPIBTX_TFLOW_PRESENCE` — AgentField + presence-режим guide-A\* (обязателен).
- `LORR_EPIBTX_TFLOW_FOLLOW` — активировать bg-сервис + snapshot + consumer (обязателен).
- `LORR_EPIBTX_TFLOW_BAD` — BadField.
- `LORR_EPIBTX_TFLOW_BUILD_TRAFFIC` — TrafficField (агрегация paths_).
- `LORR_EPIBTX_TFLOW_FRANK_WOLFE` — iterated best-response (требует build_traffic).

**λ-слежение планера (congestion-штраф, double, ГЛАВНЫЙ РЫЧАГ):**
- `LORR_EPIBTX_TFLOW_CONGESTION_PENALTY_LAMBDA` — λ по AgentField (presence). Якорь: 4.
- `LORR_EPIBTX_TFLOW_BAD_PENALTY_LAMBDA` — λ по BadField.
- `LORR_EPIBTX_TFLOW_TRAFFIC_PENALTY_LAMBDA` — λ по TrafficField (fleet-norm).

**Веса полей в A\*-cost guide-построения (double):**
- `LORR_EPIBTX_TFLOW_PRESENCE_WEIGHT` (default 0.2), `..._BAD_WEIGHT` (0.0), `..._TRAFFIC_WEIGHT` (0.0).

**Форма полей presence/bad (double/uint):**
- `LORR_EPIBTX_TFLOW_PRESENCE_{DECAY(0.95),RADIUS(uint),FALLOFF(0.5),DEPOSIT(1.0)}`.
- `LORR_EPIBTX_TFLOW_BAD_{DECAY(0.95),RADIUS(2),FALLOFF(0.5),DEPOSIT(1.0)}`.

**BG-производительность (чтобы «не мешать» планеру):**
- `LORR_EPIBTX_TFLOW_FOLLOW_BG_MIN_PERIOD_MS` — пауза bg между циклами (0=непрерывно). Пробуй 50/100.
- `LORR_EPIBTX_TFLOW_PRESENCE_REBUILD_CAP` — кап перестроек/цикл (0=все). Пробуй 2000/5000.
- `LORR_MSEPIBTX_TFLOW_DEADLINE_MS` (default 2000), `LORR_MSEPIBTX_TFLOW_ITER_MULTIPLIER` (FW).

**Гейт / дамп:**
- `LORR_EPIBTX_TFLOW_CONGESTION_EXCLUDE_RANDOM=1` — не штрафовать на RANDOM-картах (fulfill не RANDOM).
- `LORR_TFLOW_DUMP=1` (default on) — guidePaths в out.json. `LORR_TFLOW_DUMP_FIELD=1` — поле trafficFlow.

**Фикс-оси fulfill-A (во ВСЕХ прогонах):**
`LORR_PLANNER_MODE=STEP`, `LORR_GG_WAREHOUSE_FILE=1`.

---

## БАЗОВАЯ КОМАНДА (10k, дамп on)

```
./scripts/run_remote.sh --scenario fulfill-A --planners "EPIBTX(3)" --guidances ENABLE \
  --kill-running \
  --env-sweep LORR_PLANNER_MODE=STEP \
  --env-sweep LORR_GG_WAREHOUSE_FILE=1 \
  --env-sweep LORR_EPIBTX_TFLOW_PRESENCE=1 \
  --env-sweep LORR_EPIBTX_TFLOW_FOLLOW=1 \
  --env-sweep <ФЛАГИ ПОЛЯ> \
  --env-sweep <λ-ОСЬ>=v1,v2,v3 \
  --steps 10000 --parallel 2 --threads 16 --build-jobs 32
```
Несколько `--env-sweep` = ДЕКАРТОВО произведение. Ось с несколькими значениями (через запятую) =
несколько ячеек за прогон. Один прогон fulfill-A p2×t16 10k с дампом ≈ **12–16 мин/ячейка**.

---

## ЯКОРЯ (fulfill-A, EPIBTX(3) STEP, файловый GG, real delay, 10k)

| Конфиг | finished | Δ vs TF-off |
|---|---|---|
| **TF-off** (baseline) | **23893** | — |
| presence λ0 (инфра, congestion off) | 23143 | −3.1% (bg-оверхед) |
| presence λ2 | 23480 | −1.7% |
| **presence λ4** (текущий дефолт) | **24700–24930** | **+3.4…+4.3%** |
| presence λ6 | ~23873 | нейтрал (iter6) |

Шум fulfill 1-run ~1-3% → для уверенного «плюса» дельта > ~700, макс 2 прогона + разброс.

---

## ПЛАН ТЕСТОВ (field-by-field, каждое поле изолированно)

**Тест A — AgentField (presence) λ-свип** (воспроизвести/уточнить пик):
`PRESENCE=1 FOLLOW=1 BAD=0 BUILD_TRAFFIC=0`, `CONGESTION_PENALTY_LAMBDA=0,2,4,6,8`.
λ0 = presence-инфра оверхед-контроль.

**Тест B — BadField λ-свип** (изолированно): `PRESENCE=1 FOLLOW=1 BAD=1 BUILD_TRAFFIC=0`,
`CONGESTION_PENALTY_LAMBDA=0` (presence-штраф off), `BAD_PENALTY_LAMBDA=0.5,1,2,4`.
Presence-режим нужен чтобы bg-поток строился; presence-штраф off → чистый вклад bad.

**Тест C — TrafficField λ-свип** (изолированно): `PRESENCE=1 FOLLOW=1 BAD=0 BUILD_TRAFFIC=1`,
`CONGESTION_PENALTY_LAMBDA=0`, `TRAFFIC_PENALTY_LAMBDA=0.5,1,2,4`.

**Тест D — комбинации** (после того как узнаешь оптимум каждого): presence(λ\*)+traffic(λ\*),
presence(λ\*)+bad(λ\*), all-three. Сравнивать с presence-only λ4.

**Тест E (опц.) — bg «не мешать»:** presence λ4 + `FOLLOW_BG_MIN_PERIOD_MS=50,100` и/или
`PRESENCE_REBUILD_CAP=2000,5000`. Цель: снизить λ0-оверхед (−3.1%) → поднять чистый выигрыш.
Смотреть метрики `compute_ms` / `lag` / `on_path_frac` (см. ниже).

Порядок: A → B → C → D → E. Каждую ось — отдельным прогоном (серийно). λ0-ячейку в A/B/C держи
как контроль.

---

## МЕТРИКИ TrafficFlow (в out.json — читай для оценки «здоровья» поля)

`metrics.trafficFlow.series` (per-cycle, ось X=тик): `compute_ms` (время цикла bg),
`rebuilt`/`candidates` (перестроено/кандидатов), `timed_out`, `lag_avg`/`lag_max` (отставание
guide от тика = релевантность), `on_path_frac` (доля агентов на своём guide = следование),
`path_len_avg`. Плюс агрегаты `compute_ms_avg/max`, `on_path_frac_avg`, `lag_max`. Плашка
`trafficFlow` в scripts/viewer.html (нижняя панель графиков). Якорь presence-λ4: compute_ms≈24мс,
on_path_frac≈0.98, lag≈0.

Извлекай per-ячейку: `python3 -c "import json;d=json.load(open(F));print(d['numTaskFinished'],
d.get('metrics',{}).get('trafficFlow',{}).get('on_path_frac_avg'))"`.

---

## ДАМП / VIEWER (юзер хочет видеть guide-пути)

Дамп на 10k ≈ 3.8 ГБ (guide каждый тик × 10000 агентов) — **браузер не откроет** (лимит ~536 МБ).
Для КАЖДОГО прогона, чей guide хочешь показать:
1. Сохрани полный out.json в `bench_results/tflow_field_sweep/<test>/` (mv из logs/out/).
2. Сделай **ужатую viewer-копию** (метрики trafficFlow.series ПОЛНЫЕ, guide-кадры прорежены):
   загрузи json (RAM 36 ГБ хватает), удали `errors`/`plannerPaths`, проредь `guidePaths.frames`
   и `trafficFlow.frames` каждый ~25-й, `plannerOps` тоже; сохрани `*_viewer.json` (~200 МБ).
3. Открой: `scripts/view.sh bench_results/tflow_field_sweep/<test>/<...>_viewer.json 8090`
   (http, НЕ file://; сам делает `open`). guide — ГОЛУБОЙ (`#00e5ff`), план EPIBTX — ЖЁЛТЫЙ
   (`#ffe000`); чекбоксы Guide/Planned вкл по умолчанию; выбери агента (Highlight ID) + продвинь
   tick чтобы увидеть русло.

Для замеров finished метрики дампа одинаковы на всех λ → относительное сравнение валидно; абсолют
чуть ниже TF-off-якоря (лог-оверхед) — сравнивай ВНУТРИ свипа, а к 23893/24700 относись как к
ориентиру.

---

## ЧТО ВЕРНУТЬ (инкрементально + финально)

Таблица `finished` (главная метрика = `numTaskFinished`) по каждой ячейке:

| Тест | Поле | λ | finished | Δ vs presence-λ4 (24700) | on_path_frac | compute_ms | вердикт |
|---|---|---|---|---|---|---|---|

+ для каждого поля вердикт: помогает/нейтрал/вредит + пик λ + причина по данным/метрикам.
+ комбо-вывод (Тест D): суммируются ли поля или конфликтуют.
+ bg-вывод (Тест E): удалось ли снизить оверхед.
Складывай в `loop_ideas/tflow_field_sweep/results.md` ПО ХОДУ (после каждой волны), сырьё —
`bench_results/tflow_field_sweep/<test>/` (CSV + out.json + viewer-копия). Baseline-сверка с
`solution/readme/planners/baselines_maps.md` (дополни строками).
