# TICK improvement loop — iter 1 (идеи + план)

Цель: `LORR_PLANNER_MODE=TICK` (EPIBTX) набирает **сильно лучше** скора.
Baseline TICK Σ29 = **51857** (op_inherit=1); SYNC_STEP = 59878. Дефицит TICK — на
БОЛЬШИХ картах (dense −15%, tunel −5.5%); на крошечной simple TICK уже лучший
(simple-8 +179%). Полный разбор — [`../../solution/readme/planners/planner_mode_deep_dive.md`](../../solution/readme/planners/planner_mode_deep_dive.md).

## Корневая причина (по данным)
На больших картах TICK чистит+пересобирает depth-3 горизонт КАЖДЫЙ тик
(`executor_dispatch.cpp:1402-1415`), исполняет только front. Пересчёт 1500 агентов
каждый тик не находит лучшего решения (EPIBTX — ограниченная эвристика), а ломает
координацию на длинных путях → ходы уходят в ПОВОРОТЫ (rot/fwd 0.88 vs SYNC 0.73).
80% per-tick solve'ов вообще пере-решают Simulator-заблокированных mid-primitive
агентов (no-op). На крошечной volatile simple, наоборот, реактивный replan
выигрывает.

## Ключевая идея (как улучшить без map-gate)
Сделать carryover/commitment **адаптивным по рантайм-сигналу, НЕ по типу карты**:
- держать закоммиченный план агента, ПОКА он остаётся feasible/прогрессирующим;
- пере-решать агента только когда план заблокирован/исчерпан.
Тогда на volatile simple планы быстро инвалидируются → частый replan (реактивность
сохраняется), а на стабильной dense планы держатся → меньше churn (приобретаем
координацию SYNC). Потенциал: TICK уже бьёт SYNC на simple; если приблизит SYNC на
dense/tunel — суммарно может ОБОГНАТЬ SYNC_STEP.

## Рычаги (ранжировано)
| # | идея | механизм | стоимость | риск |
|---|---|---|---|---|
| 1 | **carryover-проба** | существующий `LORR_MICRO_PLANNER_STABLE_PLAN` (нести непустой staged) | 0 кода | naive carryover → stale (комментарий −84% на старом тесте; проверить на нашем бенче) |
| 2 | **feasibility-gated carryover** (ГЛАВНАЯ СТАВКА) | нести план агента пока front feasible против текущих позиций; re-solve только заблокированных/исчерпанных | средняя | сложность валидации feasibility |
| 3 | анти-thrash: стронгер op_inherit на TICK | свип `inherit_bonus` (если есть env; иначе добавить knob) | низкая | мягкий bias, может быть маргинально |
| 4 | event-driven re-solve | пересчитывать флот только на событие (delay/задача/инфизибилити) | средняя | близко к SYNC, надо аккуратно |

## План iter 1
1. **Зонд (0 кода):** TICK × `STABLE_PLAN={0,1}` на simple+tunel+dense — within-run,
   проверить наивный carryover на текущем бенче (а не верить старому комментарию).
2. Параллельно реализовать **feasibility-gated carryover** под флагом (default-off).
3. Тест feasibility-gated на TICK, сравнить с baseline 51857 within-run.
4. Оценка → если плюс вне шума, оставить; иначе следующий рычаг.

Все изменения — reversible (флаг, default-off), флагман STEP не трогаем.
