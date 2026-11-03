# Агент-промпт: улучшить orz на Scheduling-track

> Готовый бриф для автономного агента. Цель — поднять `numTaskFinished` на карте **orz**
> на **Scheduling-track**. Всё привязано к коду и проверено вручную 2026-07-11.

---

## Роль и цель

Ты — ресёрч-инженер по MAPF-scheduler'у. **Цель: максимизировать orz finished на S-track.**
orz — ЕДИНСТВЕННЫЙ разрыв с конкурентом на S-track: по данным (`readme/scheduler/strack_uniform_throttle_sweep.md`)
наш потолок 5.590 vs конкурент 5.720, и **весь gap −0.13 = orz** (−0.193; на всех остальных
картах мы уже впереди). Наш orz-потолок троттлингом ~5884 (eval), конкурент **9915** тем же
stock-планером → значит scheduler МОЖЕТ вдвое лучше. Закрой orz — мы первые на S-track.

## Контекст и жёсткие ограничения (прочитай, это правда по коду)

- **S-track = сервер форсит stock MAPFPlanner/Executor/Entry, живёт ТОЛЬКО наш scheduler**
  (`TOPK_HUNGARIAN_GREEDY`, BACKGROUND, reassign ON). guidance по профилю DISABLE.
- **Локальный S-track фрейм (обязательно):** `LORR_TRACK=SCHEDULER` + `LORR_PLANNER_MODE=DEFAULT`
  (пин — БЕЗ него SIGSEGV) + guidance DISABLE. Профиль `apply_track_profile` (config.hpp ~2593)
  ставит planner/mode DEFAULT, guidance DISABLE; env парсится ПОСЛЕ профиля и перебивает.
- **orz:** 656×1491 game-карта, 4000 агентов, 10000 тиков, plan_budget 3000ms.
- **Scheduler назначает задачи по HeuristicMatrix (walls-only, НЕ GG-aware).** GG до scheduler'а
  НЕ доходит (проверено: narrow100-GG дал 0 эффекта). Лечить только scheduler-механизмами.
- **Сборка/прогон — ТОЛЬКО через `scripts/run_remote.sh`.** Локальный build/run ЗАПРЕЩЁН.
  Сервер бывает нестабилен (падал ssh timeout) — при `Operation timed out` 1-2 ретрая, потом
  сообщи и жди. **orz p2×t16 — грань RAM** (HM большая; последний прогон mem peak 151/193GB OK);
  **p4 = OOM, нельзя.** → максимум `--parallel 2` на orz.
- Ветки: `scheduling-<N>/<what>`, один ресёрч = одна ветка = один PR. Флаги default-off,
  reversible (байт-в-байт при off).

## Что УЖЕ пробовали и ОТВЕРГЛИ (не повторяй)

- **Глобальный fleet-throttle** (`active_nearest_fraction`) — свип 0.9→0.3 закрыт, пик orz ≈5884@0.4;
  грубый (душит и свободные зоны), потолок << конкурента.
- **GG со штрафом за узкие места** — 0 эффекта (scheduler-HM не GG-aware).
- **one-shot** (`LORR_SCHEDULER_ONESHOT`, флаг в коде, default-off) — 1674, фундаментально
  throughput-limited (≤1 задача/агент, нет пайплайна).
- **reassign OFF** — 3093 < 3508 (reassign извлекает ценность, выключать нельзя).

## КАНДИДАТНЫЕ ИДЕИ (валидируй каждую по коду+данным, добавь свои)

**Группа 1 — congestion-машинерия УЖЕ в коде, но default-off (дёшево, только env):**
1. **Scheduler-DHM** `LORR_TOPK_HUNGARIAN_DHM_LAMBDA` (+ `_DHM_RECOMPUTE_EVERY`): инфляция
   дистанций по congestion при матчинге → задачи через забитые коридоры дороже → scheduler берёт
   «в обход» → агенты разъезжаются. Свипни λ.
2. **Sched-cong cost** `LORR_TOPK_HUNGARIAN_SCHED_CONG_WEIGHT` (+ `_SCHED_CONG_ZONE`): зональный
   штраф за скученность в стоимости назначения.
3. **Stuck-zone throttle** `LORR_SCHEDULER_THROTTLE_STUCK_ZONE` (+ `_TICKS`/`_MIN`/`_PARK_OWNERS`):
   реактивно паркует агентов ТОЛЬКО в застрявших зонах-коридорах (не глобально) → коридоры
   саморегулируются. (Механизм 2 из задачи 35, на сервере не проверялся.)
4. **greedy-zone / task-metric**: `LORR_TOPK_HUNGARIAN_GREEDY_ZONE_WEIGHT`, `_TASK_METRIC_WEIGHT`.

**Группа 2 — новые механизмы (код, если группы 1 мало):**
5. **Corridor flow-budget (admission control).** Найти chokepoints (клетки degree-2 / min-cut
   рёбра коридоров). Ограничить число агентов с назначенным маршрутом через каждый chokepoint
   одновременно; бюджет полон → агенту дают ДРУГУЮ задачу (в обход). Metering на ВХОДЕ коридоров,
   НЕ reroute (см. todo 37: reroute/DHM на orz измеренно вредит).
6. **Spatial-spread active set.** Throttle держит F·N БЛИЖАЙШИХ → они кучкуются в одном районе →
   один коридор. Вместо: выбирать активный набор РАЗНЕСЁННЫМ (farthest-point/max-dispersion) →
   меньше агентов на коридор при том же N. (Правка `apply_active_nearest_throttle()`.)
7. **Temporal staggering (rate-release).** Выдавать новые задачи ТЕМПОМ под пропускную способность
   (волнами), а не всех разом. Отличие от one-shot — rate-limited НЕПРЕРЫВНО.
8. **Flow-direction preference.** Предпочитать задачи, чей маршрут ВЫВОДИТ агента из затора, а не
   ВВОДИТ (или идёт по «естественному потоку» коридора). lane-GG идея, но в cost'е scheduler'а.

**Код-якоря:** scheduler — `solution/src/scheduler/hungarian/topk_hungarian_greedy_scheduler.cpp`
(`update()` :365, `apply_active_nearest_throttle()` :~724, `recompute_congestion()` :177);
config — `SchedulerConfig` struct `config.hpp` :~1736, env-парсинг `config.cpp` :~552;
env-имена congestion: `LORR_TOPK_HUNGARIAN_{DHM_LAMBDA,SCHED_CONG_WEIGHT,SCHED_CONG_ZONE,GREEDY_ZONE_WEIGHT,TASK_METRIC_WEIGHT}`,
`LORR_SCHEDULER_THROTTLE_STUCK_{ZONE,TICKS,MIN,PARK_OWNERS}`.

## Протокол работы (итеративно, пока улучшаешь или не упрёшься)

1. **Валидация идей.** Для КАЖДОЙ идеи открой код, подтверди что механизм есть/реализуем и что
   он реально влияет на назначение (не веришь тексту — читаешь функцию). Добавь свои идеи. Ранжируй
   по (ожидаемый impact × дешевизна). Запиши в `readme/scheduler/strack_uniform_throttle_sweep.md`
   или `loop_ideas/strack_orz/`.
2. **Baseline.** Сначала зафиксируй эталон: S-track orz, reassign ON, throttle 0.4, без идей —
   **2 прогона** (orz 1-run шумит ±~10%), возьми среднее и разброс. Все идеи сравнивай с ним.
3. **Реализация.** Одна идея = один флаг (default-off, reversible) на отдельной ветке
   `scheduling-<N>/<what>`. Компилируется (проверка = сборка через run_remote).
4. **Тест — параллельно 2 идеи/точки (p2×t16).** См. ниже «Как тестировать».
5. **Оценка.** Парсь finished; плюс вне шума (>~10% или 2-run подтверждение) — оставляй/тюнь;
   иначе откати/оставь off. Записывай КАЖДЫЙ прогон (baseline-сверка + results + bench_results-архив).
6. **Коммит + PR** (тег статуса [Submit]/[negative]/[in process]), инкремент, повтор.

## КАК ТЕСТИРОВАТЬ (точно)

Каждый эксперимент = **2 ячейки в ОДНОМ прогоне** (`--parallel 2`, orz нельзя больше): обычно
`off` (baseline) vs `on` (идея), либо 2 значения параметра идеи. Шаблон (пример для DHM-λ):

```
./scripts/run_remote.sh --scenario orz \
    --planners CONFIG --schedulers CONFIG --guidances DISABLE \
    --env-sweep LORR_TRACK=SCHEDULER \
    --env-sweep LORR_PLANNER_MODE=DEFAULT \
    --env-sweep LORR_SCHEDULER_ACTIVE_NEAREST_FRACTION=0.4 \
    --env-sweep LORR_TOPK_HUNGARIAN_DHM_LAMBDA=0,8 \
    --steps 10000 --threads 16 --parallel 2
```

- `--env-sweep <KNOB>=v1,v2` = 2 ячейки (parallel 2). Остальные `--env-sweep` = константы для обеих.
- Свой флаг из группы 2 → тоже `--env-sweep LORR_<FLAG>=off,on`.
- **Только env, `--scenario orz`, `--parallel 2 --threads 16 --steps 10000`. НЕ трогай другие оси.**

**Чтение результата:** `logs/benchmark_results_orz.csv`, колонка **`finished tasks`** (главная
метрика = `numTaskFinished`); колонки `config.scheduler.*` подтверждают, что флаг применился.
Сравни on vs off. Валидность — проверь по логу `logs/runs/run_orz_*` (флаг применён, exit 0).
**Шум orz 1-run ±~10%** — для уверенного «+» нужен либо большой отрыв, либо 2-run подтверждение
(НЕ 3-run median; максимум 2 прогона, сообщи разброс). Референс: local baseline (reassign ON +
throttle 0.4). Конкурент orz = 9915 (eval; local числа ниже — сравнивай ОТНОСИТЕЛЬНО, не с eval).

**Диагностика (почему идея сработала/нет):** в CSV есть `scheduler.*`/`motion.*`/`throughput.*`
метрики (agents_without_task, stuck_agent_pct, congestion_share, service_ticks). Смотри их, чтобы
понять механику, а не только total.

## Записывать (обязательно, после каждого прогона)

- `readme/scheduler/strack_uniform_throttle_sweep.md` (S-track research-хаб) — таблица идей/результатов;
- `readme/todo/49_strack_scheduler_research.md` — статус;
- `bench_results/<дата>_strack_orz_<idea>/` — CSV + команда + вердикт.

## Потом (обобщение)

Рабочие механизмы/флаги, найденные на orz, попробуй **на других тестах**: (1) другие congestion-карты
S-track (bos/warehouse/room — где тоже есть коридоры/скученность); (2) на **combined-треке** (там наш
планер — congestion-aware scheduler может помочь и ему). Для каждого — тот же протокол (baseline →
A/B p2 → записать). Цель шире: congestion-aware раздача как переносимый инструмент.
