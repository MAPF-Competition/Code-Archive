# 47. Reassign: анти-thrash / грамотный reassign

**Компонент:** scheduler. **Ветка:** `scheduling-22/reassign-anti-thrash-levers`.
**Статус:** switch-margin ПРИМЕНЁН warehouse-дефолтом (margin=5) после серверного A/B 2026-07-12. **Приоритет:** P2.

> **Реализовано 2026-07-12.** Диагностика thrash (метрики + per-tick series-кривые для viewer) +
> **4 анти-агрессивных рычага reassign, все порог-на-APPLY** (НЕ cost-discount = refuted
> `stability_bonus`), все default-off → флагман байт-в-байт. Дизайн, обоснование и отклонённые
> идеи (A/B cost-discount): [loop_ideas/reassign_thrash/2026-07-12_iter1_design.md](../../../loop_ideas/reassign_thrash/2026-07-12_iter1_design.md).

## Серверный A/B 2026-07-12 → switch-margin применён warehouse-дефолтом
Прогон на EPIBTX (compute-vm-2, 10000 steps). Полный разбор:
[loop_ideas/reassign_thrash/2026-07-12_iter1_results.md](../../../loop_ideas/reassign_thrash/2026-07-12_iter1_results.md).
- **switch-margin работает:** fulfill-A **+3.5%** (23077 vs 22292 @ margin=5), fulfill-B **+0.9%** (32545 vs 32258);
  thrash (switch_before_open/tick) **−62%** (735→280), schedule errors A **326→~20**. finished РАСТЁТ с margin
  (не тает как refuted `stability_bonus`) → порог-на-APPLY душит только churn.
- **dense не страдает** (total ±0.2%, rand/room/simple/tunnel стабильны; разброс — шумный maze).
- **Применено:** `reassign_switch_margin_pct_warehouse=5` в `kDefaults` ([config.hpp](../../src/utils/config.hpp)),
  gate `get_map_type()==WAREHOUSE` в [scheduler_dispatch.cpp](../../src/scheduler/scheduler_dispatch.cpp) →
  fulfill-A/B/C получают margin=5 (C — как A, не тестировался: C≈«медленный A»), прочие карты — общий 0
  (байт-в-байт). eval-совместимо: WAREHOUSE детектится `infer_map_type_from_map_basename` по `find("warehouse")`.
  Env-override: `LORR_SCHEDULER_REASSIGN_SWITCH_MARGIN_PCT_WAREHOUSE` (0 → откат, reversible).

### ⏳ Ещё протестировать (потом) — margin на НЕ-warehouse картах
Warehouse-gate НЕ трогает orz (GAME) / bos (CITY) / iron (IRON_HARVEST) — там reassign-thrash не мерян.
Прежде чем включать margin на них, прогнать A/B (свип `LORR_SCHEDULER_REASSIGN_SWITCH_MARGIN_PCT=0,1,2,3,5`):
- **orz** `--parallel 1 --threads 30`, **bos** `--parallel 1 --threads 30`, **iron** `--parallel 1 --threads 30`.
- Если margin помогает и там — расширить gate (доп. `_GAME`/`_CITY`/`_IRON` поля или общий не-random).
- Также: **2-й прогон fulfill** margin=5 vs 0 для строгого шум-контроля (+3.5% на 1-run на границе шума);
  перепроверка на **PEPIBTX_LNS** (MT-флагман, калибровали на EPIBTX). Незавершённые свипы iter1:
  min-hold (2/10), ping-pong, частотный лимит, комбо — можно докрутить как отдельную ось.

## Цель
**Значительно улучшить скор за счёт грамотного reassign.** Reassign даёт +56.6% на fulfill-A,
но агрессивен: на warehouse агент часто меняет ещё не начатую цель до того, как к ней доехал
(«кружит туда-сюда»). Оставить выгодные переназначения, отсечь малополезные / осциллирующие /
слишком частые. Тест на **EPIBTX** (текущий kDefaults-планер, быстрый → быстрые свипы).

## Гипотеза (юзер, 2026-07-09)
При **reassign** агент слишком часто меняет назначенную задачу. BACKGROUND-scheduler пересчитывает
расписание каждый фоновый цикл; пока агент не доехал до первого waypoint'а, его могут переназначить
на другую (ближе на текущий тик). Цель «дрожит» цикл-к-циклу → агент разворачивается / петляет →
потерянный travel. Дорого на warehouse (длинные коридоры). Идея: переназначать только если новая
задача выигрывает у текущей с запасом (гистерезис), а не при любом малом улучшении.

## Механика thrash + что уже было в коде (проверено)
- reassign во флагмане: BACKGROUND, `bg_reassign_guard=6`, `reassign_cap=3000` ([config.hpp](../../src/utils/config.hpp)),
  логика в [scheduler_dispatch.cpp](../../src/scheduler/scheduler_dispatch.cpp) (сброс назначений,
  about-to-open guard по Manhattan, cap самых дальних). Задача reassignable, пока владелец не прошёл
  1-й waypoint (`idx_next_loc==0`) и стоит далеко (Manhattan>2). На fulfill-A n(free_robots) обычно
  ≥ threshold(2000) → путь `solve_greedy_heap` (nearest-first).
- `stability_bonus` (default 0) — cost-discount на текущую задачу в `get_dist` воркера. **REFUTED**
  (bench6 dense-8: errors 16k→4k, но throughput монотонно тает; stab8000 ≈ reassign-off) — душит
  выгодный reassign вместе с churn. Поэтому новые рычаги — **НЕ cost-discount**, а порог на APPLY.
- Счётчика смен задачи раньше НЕ было → thrash данными не подтверждён (шаг 1 — диагностика).

## Реализация — весь изменённый код

### Конфиг (5 полей, все OFF по умолчанию)
- **`solution/src/utils/config.hpp`** — в `SchedulerConfig` (после `reassign_cap`):
  `reassign_min_hold_ticks`, `reassign_switch_margin_pct`, `reassign_pingpong_guard`,
  `reassign_max_switches_per_window`, `reassign_switch_window_ticks`. Дефолты в `kDefaults`:
  `0`/`false`/окно `50` → флагман байт-в-байт.
- **`solution/src/utils/config.cpp`** — env-парсинг 5 переменных (`LORR_SCHEDULER_REASSIGN_*`).

### Ядро — трекер + guards
- **`solution/src/scheduler/scheduler_dispatch.cpp`**:
  - `ReassignThrashTracker` (анонимный namespace, main-thread single-writer). `observe(env)` в начале
    `schedule_impl` сравнивает `env->curr_task_schedule` тик-к-тику (гейт по `system_timestep`):
    классифицирует смены (`switch_before_open` = сменили НЕначатую живую задачу = thrash;
    `switch_after_gone` = прежняя завершилась = легитимный оборот), копит агрегаты + per-tick series,
    ведёт `assign_system_tick` (min-hold), `task_before_current` (ping-pong), скользящее окно смен
    (частотный лимит). Геттеры `assignment_age` / `previous_task` / `switches_in_window` / `snapshot` /
    `snapshot_series`; `active_reassign_thrash_metrics()` / `active_reassign_thrash_series()`.
  - В **pass-1 apply** (`schedule_impl` BACKGROUND) guard-секция — min-hold, затем (только при
    реальном предложении воркера сменить, `w_out != cur && w_out != w_in`) ping-pong / частотный /
    switch-margin. HM-хелпер `hm_agent_to_wp` (min по 4 dirs, как `hm_from_cell`).
- **`solution/src/scheduler/scheduler_metrics.hpp`** — `ReassignThrashMetrics` (агрегаты) +
  `ReassignThrashSeries` (SoA-кривые) + декларации геттеров.

### Диагностика → out.json / CSV / viewer
- **`src/motion_metrics.cpp`** — блок `metrics.scheduler.reassign`: агрегаты + `series`
  (`{tick, switch_before_open, committed_switch, switch_after_gone, agents_with_task}`, под -DLORR_STATS).
- **`scripts/benchmark.py`** — CSV-whitelist `scheduler.reassign.*` (7 агрегатов; series в CSV не идут).
- **`scripts/viewer.html`** — `collectMetricSeries` доработан (вынесена `processSeries`, подхватывает
  вложенный `metrics.<comp>.<sub>.series`, напр. `scheduler.reassign.series`); `switch_before_open`
  включена дефолтно (`METRIC_DEFAULT_ON`).

## Рычаги (env, все default-off → флагман байт-в-байт, комбинируются)

| env-переменная | default | механика |
|---|---|---|
| `LORR_SCHEDULER_REASSIGN_MIN_HOLD_TICKS` | 0 | cooldown: не трогать задачу моложе N системных тиков |
| `LORR_SCHEDULER_REASSIGN_SWITCH_MARGIN_PCT` | 0 | сменить, только если новая цель ближе (HM) на ≥N% (юзер: 1-5%) |
| `LORR_SCHEDULER_REASSIGN_PINGPONG_GUARD` | 0 | не возвращать на задачу, что держал прямо перед текущей |
| `LORR_SCHEDULER_REASSIGN_MAX_SWITCHES_PER_WINDOW` | 0 | ≤K смен за окно на агента |
| `LORR_SCHEDULER_REASSIGN_SWITCH_WINDOW_TICKS` | 50 | окно W для частотного лимита |

## Диагностика (что смотреть)
- **CSV** (`results/*.csv`): `scheduler.reassign.switch_before_open_per_tick` (главная — интенсивность
  thrash), `…agents_ever_thrashed`, `…committed_switch_total`, `…switch_after_gone_total`,
  `…max_switches_before_open`.
- **viewer** (`scripts/view.sh out_*.json`, панель «Диагностика по тикам», группа scheduler): кривая
  `scheduler.reassign.series.switch_before_open` (вкл. по дефолту) на общей оси tick с
  `throughput.series.finished`. Пики thrash ↔ провалы throughput = reassign мешает; поднимаешь рычаг —
  пики падают. **Не занулять thrash любой ценой** (выключит полезный reassign) — цель: пики вниз БЕЗ
  потери `finished`. Доп. кривые (тоглятся): `committed_switch`, `switch_after_gone`, `agents_with_task`.

## Тест-план (EPIBTX; всё pre-approved в авто-цикле; серийно, один build-каталог)

Планер **EPIBTX** = текущий kDefaults (submission-флагман, коммит `58680ad`). Scheduler
TOPK_HUNGARIAN_GREEDY BACKGROUND+reassign (kDefaults), executor PRIORITY_TPG, guidance ENABLE.
`--guidances` НЕ передавать (ячейка = `CONFIG`); планер явно `--planners EPIBTX` для ясности CSV.
`--steps` опустить (дефолт 10000). **Threading (сервер 32 ядра = eval-CPU):** fulfill →
`--parallel 2 --threads 16`; dense → `--parallel 16 --threads 1`; orz/iron (если понадобятся) →
`--parallel 1 --threads 30` (= kDefaults, как на eval). **fulfill-C НЕ гонять** — дорогой
(табличный `sim_ticks=25000`, delay-robustness), для калибровки рычагов достаточно fulfill-A/B как
прокси warehouse; C добавлять только под целевой delay-фикс.

**Шаг 0 — compile-smoke (собирается ли; дёшево).**
```
./scripts/run_remote.sh --scenarios fulfill-A --parallel 1 --threads 16 --build-jobs 32 --steps 500
```
Убедиться: билд ок, прогон без крашей, в CSV появились колонки `scheduler.reassign.*`.

**Шаг 1 — диагностика baseline (все рычаги OFF): ПОДТВЕРДИТЬ/ОПРОВЕРГНУТЬ thrash.**
```
./scripts/run_remote.sh --scenarios fulfill-A fulfill-B --parallel 2 --threads 16 --planners EPIBTX
./scripts/run_remote.sh --scenarios dense --parallel 16 --threads 1 --planners EPIBTX
```
Смотреть `scheduler.reassign.switch_before_open_per_tick` + кривую в viewer. Высокий на fulfill →
thrash реален, идём в шаг 2. Низкий / как на dense → reassign доброкачественный, ось закрыть.

**Шаг 2 — свипы рычагов (ПО ОДНОМУ, изолировать эффект) на fulfill-A/B (без C).**
```
# switch-margin — ГЛАВНЫЙ (юзер: «не сильно улучшает — не менять», 1-5%)
./scripts/run_remote.sh --scenarios fulfill-A fulfill-B --parallel 2 --threads 16 --planners EPIBTX \
    --env-sweep LORR_SCHEDULER_REASSIGN_SWITCH_MARGIN_PCT=0,1,2,3,5
# min-hold cooldown
./scripts/run_remote.sh --scenarios fulfill-A fulfill-B --parallel 2 --threads 16 --planners EPIBTX \
    --env-sweep LORR_SCHEDULER_REASSIGN_MIN_HOLD_TICKS=0,5,10,20,30
# ping-pong guard
./scripts/run_remote.sh --scenarios fulfill-A fulfill-B --parallel 2 --threads 16 --planners EPIBTX \
    --env-sweep LORR_SCHEDULER_REASSIGN_PINGPONG_GUARD=0,1
# частотный лимит (окно 50 дефолт; свип K)
./scripts/run_remote.sh --scenarios fulfill-A fulfill-B --parallel 2 --threads 16 --planners EPIBTX \
    --env-sweep LORR_SCHEDULER_REASSIGN_MAX_SWITCHES_PER_WINDOW=0,2,4,8
```
Параллельно свипить **и на dense** (главный рычаг — контроль, что мелкие карты не проседают):
```
./scripts/run_remote.sh --scenarios dense --parallel 16 --threads 1 --planners EPIBTX \
    --env-sweep LORR_SCHEDULER_REASSIGN_SWITCH_MARGIN_PCT=0,1,2,3,5
```

**Шаг 3 — комбо лучших + dense-регрессия.**
```
# пример комбо (подставить победителей шага 2), напр. margin=2 + min-hold=10:
./scripts/run_remote.sh --scenarios fulfill-A fulfill-B --parallel 2 --threads 16 --planners EPIBTX \
    --env-sweep LORR_SCHEDULER_REASSIGN_SWITCH_MARGIN_PCT=2 --env-sweep LORR_SCHEDULER_REASSIGN_MIN_HOLD_TICKS=10
# dense не должен просесть:
./scripts/run_remote.sh --scenarios dense --parallel 16 --threads 1 --planners EPIBTX \
    --env-sweep LORR_SCHEDULER_REASSIGN_SWITCH_MARGIN_PCT=0,2,3
```

## Критерии
- **Успех:** `numTaskFinished` на fulfill ↑ **вне шума** (1-run ~1-3% → нужна дельта >3%, макс 2
  прогона со средним+разбросом) при падающем `switch_before_open_per_tick`, без просадки dense.
- **Мимо:** finished монотонно падает с ростом рычага → он пере-душивает reassign (юзер: «адаптивно,
  не слишком агрессивно»), откат в 0/false.
- Победитель → возможно дефолт (map-split warehouse-only паттерном, как `*_RANDOM_ONLY`), после
  подтверждения. Результаты — в `readme/scheduler/results.md` + строка в `readme/scheduler/baselines.md`
  (все оси конфига), сырьё — `bench_results/<run>/`. PR по правилу «одна ветка = один ресёрч».

## Риск / что помнить
- `stability_bonus>0` (cost-discount) REFUTED (bench6) → рычаги сделаны порогом на APPLY, не через
  него. Не возвращаться к cost-discount.
- Вредный thrash данными ещё не доказан (часть reassignment = доброкачественный finish→reassign) →
  шаг 1 обязателен ПЕРЕД тюнингом.
- `reassign_cap`/`guard` уже частично ограничивают — рычаги ортогональны (ловят дальних молодых).
- Частотный лимит считает ВСЕ committed-смены (вкл. быстрый finish→reassign) — при малом K может
  залочить быстрый оборот; свип K с 8 (мягко), окно 50 фиксированное.
- switch-margin при `d_cur=0` (агент на waypoint) блокирует любую смену — намеренно (агент у цели).
- Калибровка на EPIBTX (быстро); финальный кандидат стоит перепроверить на PEPIBTX_LNS (MT).
- Всё default-off / reversible, флагман байт-в-байт.

## Родня
- [35. Disabling agents / fleet-throttle](35_disabling_agents.md), [26. S-track gap](26_strack_gap_sjf.md) —
  соседние scheduler-оси. Механика reassign — [scheduler/improve.md](../scheduler/improve.md).

## Локальный замер switch-margin на maze/room A/B (2026-07-13, задача 53)

⚠ ЛОКАЛЬНО через benchmark.py (не eval). База — **plain EPIBTX(4) SYNC_STEP**, группа `ab`
(эталоны + variant-датасет), свип `LORR_SCHEDULER_REASSIGN_SWITCH_MARGIN_PCT={0,5,10,20,40}`,
2 прогона. Сырьё: `bench_results/ab_switch_margin{,_r2}/`, анализ `scripts/analyze_switch_margin.py`.

**Промежуточно (НЕ закрыто): switch-margin режет reassignment 51%→21% (механически работает), но
throughput пока плоско.** Per-scenario mean Δ vs margin=0: m5 −0.66% / m10 +0.76% / m20 −0.15% /
m40 −0.39% (в пределах шума, wins≈losses). По Σfinished семейств — лёгкий минус: **maze −3..−9%,
room −0.5..−1.9%** (maze-B-3 −22% @m20). ⚠ maze-A base шумит ±22% between-run (N=50, 1 сэмпл) → на
эталонах maze per-scenario дельты не доверять.

**Протестирована лишь малая часть — анти-thrash на maze/room ОСТАЁТСЯ ОТКРЫТЫМ (план — задача
[53](53_epibtx_sync_maze_room_nonlns.md) §6, эксперименты A1-A7):** (A1) мелкий margin 1-5% (грубый
свип 5-40 пропустил низ гипотезы); (A2) `LORR_SCHEDULER_REASSIGN_MIN_HOLD_TICKS` (ДРУГОЙ механизм —
время, не дистанция); (A3) `..._PINGPONG_GUARD`; (A4) `..._MAX_SWITCHES_PER_WINDOW` + окно; (A5)
`..._BG_REASSIGN_GUARD` свип; (A6) попарные комбо; (A7) перепрогон поверх planner-фикса (анти-wait/
DHM), когда характер churn изменится. Судить по Σ семейств + вариантам (не шумным maze-эталонам).
Серверный A/B на warehouse (fulfill) отдельно — там switch-margin=5 давал +3.5% (это НЕ maze/room-эффект).
