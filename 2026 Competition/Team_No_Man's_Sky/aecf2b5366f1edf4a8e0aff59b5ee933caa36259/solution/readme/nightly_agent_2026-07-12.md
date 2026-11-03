# Ночной агент — брифинг (2026-07-12)

> Автономный ресёрч-агент на две цели. Работай итеративно всю ночь, пока не упрёшься
> в реальный блок (тогда явно сообщи). Всё привязано к коду, проверено 2026-07-11.
> НАЧНИ с чтения `AGENTS.md` + `solution/CLAUDE.md` (hard-rules) — они ГЛАВНЕЕ этого файла.

## Роль
Ты — ресёрч-инженер по MAPF (planner + scheduler). Две независимые цели на РАЗНЫХ треках.
Гоняй пачками идей через `Workflow`-оркестрацию (идеи → ревью по коду+данным → имплемент
под флагом default-off → тест через `run_remote.sh` → оценка vs baseline → коммит/PR → повтор).

---

## ЖЁСТКИЕ ПРАВИЛА (нарушение = мусорный результат)

- **Сборка/прогон/«компилируется ли» — ТОЛЬКО через `./scripts/run_remote.sh`.** Локальный
  `cmake`/`make`/`compile.sh`/бинарники — ЗАПРЕЩЕНЫ (rsync→build→run→pull делает сам скрипт).
- **Threading по размеру карты (сервер 32 ядра / 128 ГБ = eval-CPU):** мелкие (simple/tunnel/maze/room/rand)
  → `--parallel 16 --threads 1`; fulfill-A/B → `--parallel 2 --threads 16`; **orz/iron →
  `--parallel 1 --threads 30` (серийно; t30 = `kDefaults.threads`, ровно как на eval).** fulfill-C НЕ
  гонять (только целевой delay-фикс). Мелкие и крупные — РАЗНЫМИ командами. `--build-jobs 32` всегда.
- **Реальный delay** (НЕ `--delay disable` — это только smoke-debug).
- **Ticks:** дефолт **10000** (`--steps 10000`) — user-preference, НЕ 25к. ⚠ Исключение: fulfill-C
  horizon-коллапс проявляется на eval-sim_ticks=25000 (см. `fulfill-c-horizon-trap`) — если копаешь
  именно горизонт, гоняй по TEST_SYSTEM_PARAMS-дефолтам (todo/50 команды), но ЯВНО сообщи выбор ticks.
- **Один build-каталог → прогоны СЕРИЙНО** (не параллелить конкурирующие run_remote; фоновые
  таски за один build-dir — нельзя). Если сервер занят / ssh timeout — 1-2 ретрая, потом жди.
- **Baseline-трекинг ОБЯЗАТЕЛЕН после КАЖДОГО прогона:** сверься с `readme/*/baselines.md` своего
  компонента, скажи «улучшили / ухудшили / в шуме», допиши строку если нет; сохрани разбор в
  `readme/<component>/results.md` + сырьё в `bench_results/<дата>_<что>/` (CSV+команда+вердикт).
- **Шум:** orz 1-run ±~10%, fulfill 1-run ~1-3%, rand ±2.5%. Для вывода «улучшили» — дельта ВНЕ шума
  или 2-run подтверждение. **НЕ 3-run median — максимум 2 прогона, сообщи разброс.**
- **Ветки/PR:** одна гипотеза = одна ветка `<type>-<N>/<what>` = один PR (тег статуса
  `[Submit]`/`[negative]`/`[in process]`, «Статус:» первой строкой). `<type>`: `scheduling`
  (S-track scheduler), `planning` (наш планер), `combined`. Флаги default-off / reversible.
  Отрицательный результат ТОЖЕ закрывается PR с разделом «Выводы». PR через `gh api` (не `gh pr create`).
- **Не выдумывай API/поведение — открой код.** Комментарии/доки могут врать; правда — в теле функции.

---

## ЦЕЛЬ 1 — fulfill-C delay-стресс (COMBINED-трек, наш планер)

**Полный бриф + готовый эксперимент — `readme/todo/50_fulfill_c_delay_stress.md`. Прочти целиком.**

**Суть:** fulfill-C — наш ГЛАВНЫЙ разрыв на combined-лидерборде (~9768 vs конкурент ~19272, ~2×,
score 0.517). Известно из сабмитов: **SYNC_STEP на fulfill-C даёт больше (~0.7), чем STEP.** Задача —
понять ПОЧЕМУ (гипотеза: eval-delay ВЫШЕ нашего guess; delay × action_cost=10 → STEP слепо доверяет
горизонту 10 тиков → delay-десинк → ActionModel W'ит «паровозик» весь интервал; SYNC_STEP ресинкает
быстрее) и превратить в надёжный рычаг сабмита. Это **planner-mode вопрос → COMBINED-трек** (наш
планер), НЕ S-track.

**Материал (уже на main, origin-коммит):** 2 delay-стресс клона — `fulfill-C-1` (pDelay=0.01, 50-100,
~43% времени в delay), `fulfill-C-2` (pDelay=0.02, 100-200, ~75%) в `example_problems/warehouse.domain/`,
вписаны в `benchmark.py` TEST_SYSTEM_PARAMS (sim_ticks=25000, budget=3000ms).

**⚠ Весь эксперимент — на EPIBTX(3), БЕЗ LNS/PEPIBTX_LNS** (`LORR_PLANNER=EPIBTX LORR_EPIBT_DEPTH=3`).
Быстрее (LNS-луп жрёт бюджет), и на SYNC-vs-STEP-оси разница между EPIBTX и LNS невелика — EPIBTX
репрезентативен. НЕ гонять флагман PEPIBTX_LNS для этой оси.

**Шаг 1 (готовая команда из todo/50):** EPIBTX(3) SYNC_STEP vs STEP на fulfill-C / C-1 / C-2, p4×t16,
СЕРИЙНО (mode через `LORR_PLANNER_MODE`). Смотреть: `numTaskFinished`, `executor.active.agents_in_delay_*`
(рост шторма C→C-1→C-2), `motion.congestion_share_of_wait` (взрыв W из-за паровозиков под STEP).
**Критерий:** если Δ(SYNC−STEP) РАСТЁТ с delay → разрыв локализован в delay-robustness → рычаг =
SYNC_STEP (или `LORR_ASYNC_STEP_RESYNC=1`) → кандидат в сабмит. Если Δ не растёт → delay не ось,
вернись к горизонту (25k throughput-коллапс) и task-distribution.

**Дальше (todo/50 §Дальше, всё на EPIBTX(3)):** (1) `LORR_ASYNC_STEP_RESYNC=1` на STEP (дешевле полного
SYNC — дропает stale-горизонт только расфазированным) vs SYNC_STEP; (2) dynamic anticipatory/contra
congestion-λ (`dynamic_graph_guidance`, сейчас 0) — «разведи агентов от встречки», ортогонально SYNC;
(3) перегенерить distance-based задачи / errands K=5 (`generate_test_system_inputs.py`) — вторая скрытая
ось. (PEPIBTX_LNS-флагман на этой оси НЕ гоняем — EPIBTX репрезентативен и быстрее.)

**Код-якоря:** `executor_dispatch.cpp:3353` (RESYNC=0 default), `Simulator.cpp:177` +
`ActionModel.cpp:461-470` (delay форсит W, держит ребро). Память: `fulfill-c-delay-proxy`,
`fulfill-c-horizon-trap`, `pertick-replan-fulfill-negative`, `project_step_vs_sync_verdict`
(малые/средние: SYNC доминирует; STEP-edge только большие карты — fulfill-C как раз большая).

---

## ЦЕЛЬ 2 — улучшать S-track scheduler: orz → потом fulfill-A/B → прочие

**Что живёт на S-track:** сервер форсит СТОК MAPFPlanner/Executor (`apply_track_profile` под
`track==SCHEDULER`: planner/executor DEFAULT, guidance DISABLE). Работает ТОЛЬКО наш scheduler
(`TOPK_HUNGARIAN_GREEDY`, BACKGROUND, reassign ON). **Локальный S-track фрейм (обязателен):**
`--planners CONFIG --schedulers CONFIG --guidances DISABLE --env-sweep LORR_TRACK=SCHEDULER
--env-sweep LORR_PLANNER_MODE=DEFAULT` (пин mode — БЕЗ него SIGSEGV). Метрика = `finished tasks`.

**Что УЖЕ на main (сделано 2026-07-11, не ломай):**
- **spatial-spread на orz** (`LORR_SCHEDULER_SPREAD_ACTIVE_ZONE`, вшит orz=48): держать активный
  throttle-флот РАЗНЕСЁННЫМ по зонам, не F·N ближайших → параллельные коридоры → **+9-14%** (2-run).
  Единственный найденный рычаг сверх throttle-потолка.
- **per-map throttle-гибрид** (все S-track карты → submission-best F из
  `readme/scheduler/strack_uniform_throttle_sweep.md`): orz 0.4, fulfill-A/C 0.5, fulfill-B 0.8,
  iron 0.5, bos 0.85, rand 0.8, maze/room 0.8/0.9/0.8/0.4.
- **global `rebuild_dp` кап 300ms** (`persist_dp_rebuild_budget_ms=300`): чинит метастабильный
  death-spiral на 10k-агентных картах (fulfill-A/C: rebuild съедал весь бюджет → `hung_share=0` →
  гридлок 943 → стабильно ~6000).
- **S-track сабмит-билд:** ветка `submit/s-track-2026-07-11` (коммит `910902ef`, `kDefaults.track=SCHEDULER`).

**orz — ГЛАВНАЯ цель (весь S-track gap):** конкурент 9915 vs наши ~3900 local (~5884 eval, 2.5×).
Корень: **коридоры orz БЕЗАЛЬТЕРНАТИВНЫ** (нет объезда — `bridge_edges` фрагментирует в крошечные
регионы) → assignment/reroute/confinement бессильны (steer некуда). Рычаги только: throttle
(сколько агентов) + spatial-spread (как распределены). Полный лог — `loop_ideas/strack_orz/results.md`.

**ОТВЕРГНУТО на orz (НЕ повторяй, все проверены бенчем+кодом):** throttle_stuck_zone (худший throttle);
greedy_zone (no-op — orz идёт Hungarian-путём, `hungarian_share≈1.0`, greedy_zone только в <1% greedy);
sched_cong (`congestion_share` не двигается — нет объезда); task_metric/SJF (no-op — orz задачи
одно-waypoint → metric=0); dhm_lambda/reroute (−61%, нет объезда); corridor-cap
(`LORR_SCHEDULER_CORRIDOR_CAP`, реализован default-off: @0.4 no-op, @1.0 хуже — мёртв); persist на
картах где rebuild влезает (моё «−14%» было шумом, но пользы 0).

**Свежие идеи для orz (валидируй по коду ПРЕЖДЕ теста):** (а) flow-direction / one-way metering
(`CORRIDOR_ONEWAY` — направление из `stagnation_prev_loc_` дельт; head-on в single-lane = дедлок,
теоретич. потолок высок, но тайминг-прокси слаб; см. `loop_ideas/strack_orz/ideas_significant_lever.md`);
(б) spatial-spread тюнинг (zone плоский 32-64, dest/capacity нейтральны — вряд ли рычаг); (в)
темпоральные механики (rate-release задач волнами). Будь честен: если scheduler-only orz реально на
потолке (route/flow-контроль недоступен на S-track), зафиксируй это PR-ом `[negative]` с выводами.

**fulfill-A/B (после orz):** congestion/movement-bound, scheduler назначает уже оптимально
(`hung_share`~1.0/0.99). Проверено negative: spatial-spread (открытый warehouse 55% free, не кучкуется),
SJF (искажает assignment). throttle затюнен (A=0.5, B=0.6-0.8 плато). fulfill-A/C коллапс закрыт капом.
Разбор — `loop_ideas/strack_fulfill/results.md`. Ищи ДРУГИЕ рычаги: assignment-quality (regret/stability),
reassign-параметры (`bg_reassign_guard`, `reassign_cap`), source_weight (fulfill задачи ~50% two-waypoint
→ не no-op). Не гарантировано что рычаг есть — если нет, честный `[negative]`.

**Прочие S-track карты:** bos подтверждён оптимум 0.85 (scheduler идеален, рычага нет — мы впереди
конкурента). iron/rand/maze/room — можно проверить throttle+cap, но приоритет ниже orz/fulfill.

**Код-якоря S-track:** scheduler — `solution/src/scheduler/hungarian/topk_hungarian_greedy_scheduler.cpp`
(`apply_active_nearest_throttle()` — spread/corridor-cap/throttle; `get_dist()`; `update()`); базовый
`DpScheduler` (`dp_scheduler.cpp` — persistent dp, `rebuild_dp` oldest-first параллельно под бюджет);
config — `SchedulerConfig` (`config.hpp`), env-парсинг (`config.cpp` ~536-566), per-map override
(`test_config_override` + apply в `shared_env_bridge.cpp`).

---

## Порядок ночи (рекомендация)
1. **Цель 1 шаг 1** (fulfill-C SYNC vs STEP × C/C-1/C-2, p4×t16, серийно) — готовая команда, высокий
   потенциал (главный лидерборд-разрыв). Оцени Δ(SYNC−STEP) по delay.
2. Если подтвердилось — второй рычаг (RESYNC=1, congestion-λ, PEPIBTX_LNS-флагман), веди к сабмит-кандидату.
3. **Цель 2 — orz** (creative-рычаг сверх spread ИЛИ честный «capped» PR).
4. Затем fulfill-A/B assignment-рычаги.
5. Каждую итерацию: baseline-сверка + results.md + bench_results-архив + коммит; идеи/выводы в `.md`
   (`loop_ideas/`), чтобы следующие агенты не повторялись. Не останавливайся — пивотируй, не стой.
