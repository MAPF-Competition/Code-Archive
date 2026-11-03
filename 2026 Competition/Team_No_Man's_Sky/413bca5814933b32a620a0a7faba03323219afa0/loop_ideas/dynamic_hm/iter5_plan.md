# iter5 — реализация 3 директив пользователя (код готов, бенч ждёт разрешения)

## Директива #1: шум ±15% / гонки
**Диагноз (по коду + данным):** шум — НЕ thread-race. Доказательство: в iter2
maze-A дал ±0% по 3 идентичным baseline, rand-A ±11%. Если бы это была гонка
потоков, maze-A тоже шумел бы. Источник — **обрезание anytime-солвера EPIBTX по
wall-clock** (`get_now() >= end_time`, epibtx.cpp:1301/2580/...): на больших
картах (rand 1500) solver НЕ сходится за plan_budget → дедлайн режет бэктрекинг
на разной глубине → разные планы → ±15%. `--threads 1` не помогает (это не threads).
Неустранимо без смены budget-модели (вне scope). Малые карты (maze-A, room-B)
ДЕТЕРМИНИРОВАНЫ.

**НО я нашёл и починил РЕАЛЬНУЮ гонку, которую внёс сам:** execution-side
коллектор писал глобальный heatmap на main-потоке, а apply читал его на
async-воркере (STEP) — настоящий data race. Фикс: double-buffer.
- `badness_` (write, main) / `published_` (read, worker). `get()` читает published_.
- `publish()` (badness_→published_) вызывается ТОЛЬКО когда воркер idle:
  в STEP — из `AsyncStepPlanner::launch` (под локом, до старта воркера);
  в SYNC_STEP/TICK/DEFAULT — из коллектора (всё на main). → race-free.
- mode 0 (legacy planner-side) публикует в своём commit (та же нить worker'а).

**Замер:** для надёжности — медиана ≥8 реплик на шумных больших картах; малые
карты (maze/room) читаемы и по одному прогону. parallel 16, threads 1 (как просил).

## Директива #2: чистый config
Переписан doc-блок в config.hpp (EpibtxConfig): «как включить» (stuck_lambda>0),
сгруппированы параметры (что штрафуем / как копим / как штрафуем / источник).
Все env: `LORR_EPIBTX_STUCK_{LAMBDA,DECAY,WAIT_WEIGHT,NOPROGRESS_WEIGHT,
RANDOM_ONLY,COLLECT_MODE,THRESHOLD,APPLY_MODE,SIGNAL_MODE}`.

## Директива #3: heatmap штрафует за ТРАФИК (не только wait)
Новый `stuck_signal_mode` (env `LORR_EPIBTX_STUCK_SIGNAL_MODE`):
- **0 WAIT** (default) — где буксуют (loc+ori+counter неизменны).
- **1 PRESENCE** — КАЖДЫЙ активный агент → его клетка: плотность присутствия.
  «Где толпа» → штраф уводит маршруты в обход (Traffic Flow Optimization, как
  просил юзер). Вес = stuck_wait_weight.
- **2 MOVEMENT** — агент, который сдвинулся → его клетка: плотность потока.
Apply тот же: `base += λ·f(max(0, h−thr))`.

## Планируемые прогоны (ждут разрешения юзера)
1. PRESENCE λ-свип: `--scenarios simple tunel dense --threads 1 --parallel 16
   --env-sweep LORR_EPIBTX_STUCK_SIGNAL_MODE=1 --env-sweep LORR_EPIBTX_STUCK_LAMBDA=0,0.5,1,2,4`
2. MOVEMENT λ-свип (signal_mode=2), аналогично.
3. Лучший signal+λ → медиана 8 реплик на шумных картах (rand) + чтение
   детерминированных (maze/room) для вердикта.
4. decay/threshold/apply_mode свипы вокруг лучшего.

## Полный набор knobs heatmap (все env LORR_EPIBTX_STUCK_*, default = no-op)
Включение: `LAMBDA>0`. Полная дока — config.hpp (EpibtxConfig).

**ЧТО учитываем (агенты):**
- `SIGNAL_MODE` 0 WAIT / 1 PRESENCE (каждый агент=трафик) / 2 MOVEMENT (поток).
- `WAIT_WEIGHT` — вес события.
- `STREAK_SCALE` (>0) — эскалация по длительности застоя (WAIT): weight·(1+scale·
  min(streak−1, STREAK_CAP)). «Давно стоит» → сильнее. `STREAK_CAP` потолок.
- `RADIUS` 0/1 — разлёт вклада на 4 свободных соседа (затор=регион).
  `RADIUS_FALLOFF` вес соседей (0.5).

**КАК накапливаем:**
- `ADD_MODE` 0 SUM / 1 MAX (хранит худшее, не растёт от повторов).
- `CAP` (>0) — насыщение клетки (гасит runaway).

**КАК затухаем:**
- `DECAY` фактор/тик. `DECAY_MODE` 0 MULT (v*=decay) / 1 LINEAR (v−=(1−decay)).

**КАК штрафуем (apply):**
- `NORM_MODE` 0 RAW / 1 FLEET (h·NORM_REF/fleet, map-robust) / 2 MAXNORM (h/max∈[0,1]).
- `THRESHOLD` (штраф только h>thr). `APPLY_MODE` 0 LIN / 1 SQRT / 2 LOG1P.
- `RANDOM_ONLY` — только RANDOM-карты.

**Источник:** `COLLECT_MODE` 1 execution-side (default) / 0 planner-side (legacy).

## Статус кода
Реализовано, НЕ скомпилировано (run_remote запрещён юзером до разрешения).
Файлы: movement_heatmap.{hpp,cpp} (double-buffer), async_step_planner.cpp
(publish при idle), executor_dispatch.cpp (collector + signal_mode + publish),
epibtx.cpp (apply threshold/nonlinear + mode0 publish), config.{hpp,cpp},
benchmark.py (label stsm).
