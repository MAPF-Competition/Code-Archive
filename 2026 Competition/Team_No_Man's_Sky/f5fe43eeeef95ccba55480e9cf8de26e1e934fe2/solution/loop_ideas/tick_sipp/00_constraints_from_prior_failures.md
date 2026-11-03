# Round-2 tick-планер (planning-42) — жёсткие требования из прошлых провалов

Мандат юзера (2026-07-10): «с нуля ебаш» — переоткрыта ось tick-резервации,
несмотря на вердикт planning-14. Цель: EPIBTX-like планер с резервацией по тикам,
**сильно лучше EPIBTX** на dense d3 (10k, p64×t1, real delay, SYNC_STEP-дефолт).

## Якоря (planning-14, dense-50, d3, 10k, SYNC_STEP, CONFIG sched/exec/guid)

| planner | finished Σ |
|---|---:|
| EPIBTX | 94 801 |
| EPIBTX_LNS | 110 158 |
| EPIBTX_TICK (fixed-tick, удалён) | 76 623 (−19.2%) |
| EPIBTX_TICK_LNS (удалён) | 73 722 (−33.1% vs LNS) |

In-EPIBTX `LORR_EPIBTX_RESERVATION_MODE=1` (жив в дереве): нейтрал +0.5% (3-run median,
2026-06-21). Бейзлайн пере-мерить в том же прогоне (между-run шум, код уехал: f_edge 51).

## Причины провалов — что round-2 ОБЯЗАН лечить

1. **Fixed op-pool не эксплуатирует tick-слоты.** Перебор фиксированных op-цепочек
   не находит «окна» в timeline → finer сетка даёт только больше ограничений.
   → Round-2: поиск обязан быть time-aware (интервалы/сдвиги), не голый пул.
2. **WAIT бесплатен в scoring** (param-wait −66..−98%): wait-вариант имел ту же
   smart_dist, что base-op → greedy пихал «бесплатные» ожидания, которые
   over-reserve'или timeline и блокировали bottleneck.
   → Round-2: время — часть стоимости. Прогресс дисконтируется по ТИКУ прибытия,
   не по op-глубине. Wait без выгоды по времени должен проигрывать всегда.
3. **Displacement (push) — суперсила EPIBT, её терять нельзя.** SIPP-per-agent
   без кооперативного выталкивания блокеров дедлочится на dense; LNS это не чинит
   (на tick LNS ВРЕДИЛ, −3.8%). → Round-2: сохранить рекурсивный push/journaling
   каркас EPIBTX поверх tick-таблицы.
4. **Uniform Δ = max(primitive_duration) — грубое over-reservation.** Все примитивы
   квантовались максимальной длительностью всех роботов. → Round-2: честные
   per-примитив длительности (verify по коду robot/ActionModel, agent-репорт).
5. **Timeline не выровнен по primitive_progress** — все агенты стартуют с base=0.
   Проверить: в SYNC_STEP выравнивание может быть гарантировано (тогда не-проблема),
   в STEP — нет. Тест вести в SYNC_STEP (dense-дефолт, planning-14: STEP бьёт tick
   сильнее из-за prediction-промахов).
6. **Capacity-баги tick-таблицы**: time_slots undersizing + тихая обрезка
   `if (last_slot >= time_slots) return;` → молчаливо нерезервированные слоты →
   коллизии. → Round-2: ASSERT вместо тихих скипов, размер = worst case.
7. **Регистрация нового PlannerType**: обязан быть в `planner_is_epibt_family()`
   (shared_env_bridge.cpp), enum/info.cpp, get_planner, worker_loop (STEP),
   benchmark.py ALL_PLANNERS/EPIBT_FAMILY — иначе 0 finished без краша.

## Методология теста

- Карта/сценарии: dense-50 (simple+tunnel+maze+room+rand), `--epibt-depth 3`
  явно (в TestConfig есть per-map override d4), 10k тиков, real delay, p64×t1.
- Один прогон A/B: `--planners EPIBTX <NEW>` в ОДНОМ вызове run_remote (общий
  бейзлайн, между-run шум исключён). Максимум 2 прогона, среднее + разброс.
- LNS-обёртку НЕ вешать до того, как greedy-ядро выйдет в плюс.
- Default-off: новый PlannerType не трогает kDefaults-флагман.
