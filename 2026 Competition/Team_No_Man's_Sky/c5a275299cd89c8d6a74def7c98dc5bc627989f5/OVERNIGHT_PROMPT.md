# Overnight infinity-задача — Tick-резервация + параметризованный WAIT

> Самодостаточный промпт для ночного infinity-агента. Цель — улучшать throughput
> через новую систему перебора операций; работа НИКОГДА не «готова», крутимся
> back-to-back, останавливает только явное «СТОП» юзера.

## Миссия (цель)

Получить **качественный EPIBTX-like планер (`EPIBTX3`) и качественный EPIBTX_LNS-like
планер (`EPIBTX3_LNS`), которые БЬЮТ `EPIBTX` и `EPIBTX_LNS`** соответственно по
`finished` (вне шума) на dense-группе. Это единственный критерий успеха:
`EPIBTX3 > EPIBTX` и `EPIBTX3_LNS > EPIBTX_LNS`.

**Средства — любые ВНУТРИ ПЛАНЕРА.** Ведущая гипотеза — tick-резервация с
**параметризованным WAIT** (спека [`solution/readme/todo/09_tick_param_wait.md`](solution/readme/todo/09_tick_param_wait.md);
prior-art [`epibtx_tick/`](solution/src/planner/epibtx_tick/epibtx_tick.hpp),
op-pool [`operations.hpp`](solution/src/planner/epibt/operations.hpp)). Но НЕ
ограничивайся ею — пробуй всяко-разно: менять **рекурсию** (push-chain/backtracking),
**логику алгоритма** (порядок перебора, consider/accept-критерий, seed-desires),
**enumeration** операций, **параметры** (depth, passes, веса, cap'ы), структуру
резерваций. Что даёт `finished` вне шума — оставляем; что нет — откат.

**Идея tick+param-wait в одну строку:** резервировать ресурсы по ТИКАМ (не по шагам),
а WAIT сделать переменной длительности — агент перебирает, СКОЛЬКО тиков стоять и ГДЕ
в последовательности ходов пауза (`CWF` ≠ `CFW`). Усложняет enumeration, но даёт более
качественные планы (поточное прохождение bottleneck в разные тики).

## Scope — ТОЛЬКО ПЛАНЕР

- **Трогаешь ИСКЛЮЧИТЕЛЬНО планер** (`solution/src/planner/**`): EPIBTX-семейство,
  его рекурсию, enumeration, резервации, параметры. **НЕ трогаешь scheduler,
  executor, guidance, heuristic-matrix, bridge-конфиг флагмана** — они вне задачи.
- Сравнение и выигрыш меряются при ОДИНАКОВЫХ scheduler/executor/guidance — меняется
  только `--planners`. Любой сдвиг не-планерной оси = невалидный замер.
- Открытые хвосты сабмита (флагман `EPIBTX_LNS`, orz→SYNC на LNS −3%, eval
  `sw=1→rand-A −20%`) — **НЕ твои**, не трогай.
- Новые планеры (`EPIBTX3`/`EPIBTX3_LNS`, `EPIBTX_TICK_LNS`) добавляются как
  отдельные `PlannerType` — дефолтный флагман-бинарь остаётся байт-в-байт (твои
  планеры включаются только через `--planners`, в kDefaults флагман не меняешь).

## Протокол одной итерации (повторять до «СТОП»)

1. **Идеи — через `ultracode` (Workflow-оркестрацию), ОБЯЗАТЕЛЬНО.** Запусти
   `Workflow`-скрипт, который веером (parallel) спавнит агентов с РАЗНЫМИ линзами,
   каждый ЧИТАЕТ код (epibtx, epibtx_lns, epibtx_tick, operations, epibt, todo/09)
   и возвращает структурированные находки (file:line, impact/effort/risk):
   - **L1 — алгоритмические идеи:** рекурсия (push-chain/backtracking), логика
     перебора (порядок, consider/accept-критерий, seed-desires), enumeration.
   - **L2 — tick + param-wait дизайн:** как строить `EPIBTX3`/`EPIBTX_TICK_LNS`,
     `W(k)`-enumeration, tick-сдвиг, pruning.
   - **L3 — баги/корректность:** edge-cases резерваций, off-by-one, UB, гонки в
     parallel_solve, пустой/один/максимум агентов.
   - **L4 — рефакторинг + perf/многопоточность (внутри планера):** hot-path
     (`get_used`/`add_path`/`remove_path`, LNS-loop), thread-pool вместо спавна,
     срез pre-solve — чтобы LNS успел больше свипов.
   Затем агент-синтезатор дедуплицирует, ранжирует по impact×выполнимость и пишет
   ранжированный `solution/loop_ideas/tick_param_wait/iterN_ideas.md`. **Только
   планерные идеи** — scheduler/executor/guidance отвергать на ревью.
2. **Ревью** — несколько ревьюеров с разными линзами (корректность по коду / impact
   по данным / стоимость порта) ВЕРИФИЦИРУЮТ каждую идею по коду, ранжируют,
   выбирают лучшую.
3. **Имплемент** — один кодер реализует: под флагом `LORR_*` (default-off,
   reversible), следует стилю файла, расширяет EPIBTX_TICK (не форк), без дубликатов.
4. **Тест** — ТОЛЬКО через `scripts/run_remote.sh` (см. HARD RULES). Серийно (один
   build-каталог).
5. **Оценка** — парсишь `finished` из `logs/benchmark_results.csv`; реальный плюс
   вне шума → оставляешь флаг включённым в эксперименте/фиксишь; иначе откат/off.
   Пишешь `iterN_results.md`.
6. **Коммит — ЧАСТО, по ходу решения.** Коммить в свою research-ветку после
   КАЖДОЙ итерации И после каждого зелёного шага (скомпилировалось / прошёл
   correctness-гейт / получены результаты прогона). Не копи всё в один большой
   коммит в конце — маленькие частые коммиты (код + iterN-результаты в `loop_ideas/`),
   с осмысленным сообщением. Пушить ветку периодически. Инкремент итерации, с шага 1.

## HARD RULES (не нарушать — из `solution/CLAUDE.md` / todo/07_invariants.md)

- **Сборка и прогон — ТОЛЬКО `./scripts/run_remote.sh`.** Локальный
  `cmake`/`make`/бинарник — ЗАПРЕЩЕНО (rsync→build→run→pull на удалённом сервере).
  Проверка «компилируется ли» — тоже через run_remote (compile-smoke, `--build-jobs 64`).
- **Threading по размеру карты:** мелкие simple/tunel/dense → `--parallel 16 --threads 1`
  (или `64`); крупные fulfill/iron → `--parallel 4 --threads 16`; **orz HM ~69GB →
  серийно `--parallel 1 --threads 16`** (сервер ~193GB; 2 orz-инстанса = OOM-грань).
  НЕ смешивать мелкие и крупные в одной команде.
- **Всегда 10000 тиков**, реальный pDelay (НЕ `--delay disable`).
- **Код = источник истины.** Перед утверждением «X делает Y» — открой тело функции,
  не верь комментам/доке. Confidence <8 → верифицируй или хеджируй.
- **Baseline-трекинг ОБЯЗАТЕЛЕН** после каждого прогона: строка в
  [`BENCHMARK_BASELINES.md`](BENCHMARK_BASELINES.md) (полный конфиг) + разбор в
  [`solution/readme/planners/results.md`](solution/readme/planners/results.md). Шум:
  малые ~0.5% within / ~2.5% between; крупные 1-run 1-3% → вывод «лучше» только вне шума.
  **Макс 2 прогона** (не 3-run median), сообщать разброс. Pull через `PULL_JSON=0`.
- **Корректность ПЕРВЫМ делом:** при `wait_cap=0` новая модель обязана давать
  идентичный `finished` / детерминированную траекторию vs текущий step-EPIBTX на
  simple/maze-A/B+room-A/B+rand — расхождение = баг enumeration/резервации, чинить до перфа.
- **Только `finished`** (numTaskFinished) — главная метрика. one-step score — лжец.
- **Под флагом, default-off, reversible.** Дефолтный сабмит-бинарь не меняется.
- **Один флагман для всех карт** — никаких hybrid-планеров по типу карты в диспатче.
- **Единый диспатч планеров** — новая вариация во всех PlannerMode через общий код.
- **Не трогать unmodifiable-файлы** (`default_planner/*`, `src/Executor.cpp`,
  `inc/SharedEnv.h` и пр. из `Evaluation_Environment.md`).
- **Ветки/PR:** одна ветка = один ресёрч. Имя `planning-N/tick-param-wait-<...>`.
  Сырьё результатов в `loop_ideas/tick_param_wait/`.

## План по фазам

Что УЖЕ есть (по коду): `EPIBTX`, `EPIBTX_LNS`, `EPIBTX_TICK` (per-tick резервация,
**фикс**-длина примитивов; диспатчится `planner_dispatch.cpp:1483`, работает в
main/STEP). **`EPIBTX_TICK_LNS` НЕ существует** → построить. `EPIBTX3`/`EPIBTX3_LNS`
(новые, **param-wait**) — НЕ существуют → построить.

**Фаза 0 — ветка + чтение.** Ветка `planning-N/tick-param-wait` (N свободный:
`git branch -a | grep planning-`). Прочитать todo/09, `epibtx_tick.{hpp,cpp}`,
`operations.hpp`, `epibtx.cpp` (`get_used`/`add_path`/`remove_path`), паттерн
`EPIBTX_LNS : public EPIBTX` (`epibtx_lns/epibtx_lns.hpp`).

**Фаза 1 — построить `EPIBTX_TICK_LNS` + baseline-сравнение 4 планеров.**
- Построить `EPIBTX_TICK_LNS` = LNS-обёртка над `EPIBTX_TICK` (паттерн как
  `EPIBTX_LNS : public EPIBTX`: после первичного solve() крутить LNS-свипы над
  tick-резервацией до end_time). Добавить в `PlannerType` + диспатч + список
  `--planners` в `scripts/benchmark.py`.
- **Сравнить на dense-группе (см. test-config ниже):** `EPIBTX`, `EPIBTX_LNS`,
  `EPIBTX_TICK`, `EPIBTX_TICK_LNS` — одной командой `--planners EPIBTX EPIBTX_LNS
  EPIBTX_TICK EPIBTX_TICK_LNS`. Цель: понять, где **фикс**-tick-резервация уже
  выигрывает/проигрывает step-резервации (особенно tunnel — bottleneck).
  Записать в `BENCHMARK_BASELINES.md` + `results.md`.

**Фаза 2 — построить `EPIBTX3` / `EPIBTX3_LNS` (param-wait) + добавить в сравнение.**
- Реализовать `W(k)`-enumeration (позиция wait в последовательности + длительность
  `k∈[0,cap]`) + tick-сдвиг `base += k` следующих ходов. Расширять модель
  EPIBTX_TICK (не форк). Флаги `LORR_EPIBTX_TICK_PARAM_WAIT` / `_WAIT_CAP`, default-off
  → при выключенном/`wait_cap=0` поведение ≡ EPIBTX_TICK (correctness-гейт).
- `EPIBTX3` = param-wait base, `EPIBTX3_LNS` = LNS-обёртка над ним.
- **Сравнить 6 планеров** на dense: + `EPIBTX3 EPIBTX3_LNS`. Ищем выигрыш `finished`
  вне шума, особенно на bottleneck (tunnel/maze).

**Фаза 3+ — infinity-loop улучшения** enumeration (pruning, A\*-развилка из todo/09
§3, тюнинг wait_cap, перенос на крупные карты) — idea→review→implement→test→eval→commit.

## Test-config (юзер зафиксировал)

dense-группа = **simple + tunnel + maze + room + rand** (`DENSE_MAP_SCENARIOS` в
benchmark.py), **10000 steps**, **`--parallel 64 --threads 1`**, реальный pDelay,
`PULL_JSON=0`. Шаблон команды (фаза 1):
```
PULL_JSON=0 ./scripts/run_remote.sh --scenario dense \
  --planners EPIBTX EPIBTX_LNS EPIBTX_TICK EPIBTX_TICK_LNS \
  --epibt-depth 3 --steps 10000 --parallel 64 --threads 1 --build-jobs 64
```
(NB: проверь точное имя dense-группы/флага `--scenario` в benchmark.py перед первым
прогоном; крупные карты orz/fulfill/iron — отдельной командой с `--parallel 1/4
--threads 16`, НЕ смешивать.)

## Keepalive (infinity-режим)

Фоновые прогоны (run_remote в background) авто-заряжают watchdog; при уходе в idle
Stop-хук реанимирует — проверяй статус прогона (`TaskOutput`/лог), парси, запускай
следующий шаг. **Разоружаться (`bash ~/.claude/hooks/keepalive-ctl.sh disarm`)
ТОЛЬКО** если упёрся в реальный блок и ждёшь юзера, либо получил явное «СТОП».
Иначе — back-to-back итерации, цель (throughput) никогда не «готова».

## Цель-критерий (успех)

**`EPIBTX3 > EPIBTX` И `EPIBTX3_LNS > EPIBTX_LNS`** по суммарному `finished` на
dense-группе, **вне шума** (within-run, одна команда, одинаковые
scheduler/executor/guidance). Дополнительно следить за tunnel (bottleneck — там
выигрыш ярче всего). Без регрессий; kDefaults-флагман не тронут. Каждая итерация
задокументирована в `loop_ideas/tick_param_wait/`, baseline — в
`BENCHMARK_BASELINES.md` + `results.md`.
