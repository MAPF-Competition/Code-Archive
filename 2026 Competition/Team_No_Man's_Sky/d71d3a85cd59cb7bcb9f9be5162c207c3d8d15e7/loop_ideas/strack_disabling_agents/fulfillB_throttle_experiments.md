# S-track «disabling agents» tuning — карта fulfill-B

Цель: найти лучшие настройки fleet-throttle для S-track на fulfill-B.

## Рамка / база
- **S-track фрейм**: `--planners DEFAULT --schedulers TOPK_HUNGARIAN_GREEDY --executors DEFAULT
  --guidances DISABLE --env-sweep LORR_PLANNER_MODE=DEFAULT`.
- **kDefaults scheduler**: BACKGROUND + reassign-on, throttle off.
- **fulfill-B**: WAREHOUSE, sim_ticks 20000 (run_remote дефолтит `--steps 10000`), plan_budget 900ms.
  Threading: `--parallel 4 --threads 16`.
- Рычаг: `LORR_SCHEDULER_ACTIVE_NEAREST_FRACTION`.

## Контекст (orz +50% @0.35, fulfill-A +36% @0.5 knife-edge)
Гипотеза юзера: на fulfill-B, вероятно, throttle off (1.0) корректен. Проверяем широким
брекетом: 1.0 (off) / 0.8 (mild) / 0.6 (хаос-зона на A) / 0.5 (пик на A).

## Эксперименты

### Итерация 0: широкий брекет
Команда:
```
./scripts/run_remote.sh --scenarios fulfill-B \
    --planners DEFAULT --schedulers TOPK_HUNGARIAN_GREEDY --executors DEFAULT --guidances DISABLE \
    --env-sweep LORR_PLANNER_MODE=DEFAULT \
    --env-sweep LORR_SCHEDULER_ACTIVE_NEAREST_FRACTION=1.0,0.8,0.6,0.5 \
    --parallel 4 --threads 16 --build-jobs 64
```

| ANF | finished | throughput | Δ vs 1.0 | заметка |
|---|---|---|---|---|
| 1.0 | 10037 | 1.0037 | (baseline) | throttle off |
| 0.8 | 11721 | 1.1721 | +16.8% | |
| 0.6 | **12065** | 1.2065 | **+20.2%** | пик брекета |
| 0.5 | 11484 | 1.1484 | +14.4% | |

Вывод: гипотеза «1.0 корректно» ОПРОВЕРГНУТА — throttle помогает и на fulfill-B (+20% @0.6).
Плато 0.5–0.8 гладкое (в отличие от хаоса fulfill-A). Пик ~0.6. Уточняю + проверяю нижний cliff.

### Итерация 1: уточнение пика + cliff-проба
Команда:
```
./scripts/run_remote.sh --scenarios fulfill-B \
    --planners DEFAULT --schedulers TOPK_HUNGARIAN_GREEDY --executors DEFAULT --guidances DISABLE \
    --env-sweep LORR_PLANNER_MODE=DEFAULT \
    --env-sweep LORR_SCHEDULER_ACTIVE_NEAREST_FRACTION=0.65,0.6,0.55,0.45 \
    --parallel 4 --threads 16 --build-jobs 64
```

| ANF | sample1 | sample2 | Δ vs 1.0 | заметка |
|---|---|---|---|---|
| 0.65 | 11730 | — | +16.9% | плато |
| 0.6 | 12065 | 11495 | +17.4% avg | пик (шум ~5%) |
| 0.55 | 11469 | — | +14.3% | плато |
| 0.45 | 10779 | — | +7.4% | мягкий спад, НЕ обрыв (cliff'а нет) |

Вывод: fulfill-B — гладкое плато 0.6–0.8 (~11720–11780, +17%), без cliff (0.45 не gridlock).
Риск-tradeoff'а нет (в отличие от fulfill-A).

**РЕШЕНИЕ (2026-07-05):** `active_nearest_fraction=0.65` (робастный центр плато, соседи 0.8/0.6
оба высокие). Закреплено per-map через `test_config_override` case FULFILL_B. Легко сменить.

### Подтверждение override (fulfill-B на дефолте, без env)
Команда:
```
./scripts/run_remote.sh --scenarios fulfill-B \
    --planners DEFAULT --schedulers TOPK_HUNGARIAN_GREEDY --executors DEFAULT --guidances DISABLE \
    --env-sweep LORR_PLANNER_MODE=DEFAULT \
    --parallel 1 --threads 16 --build-jobs 64
```
Ожидание: config-дамп 0.65, finished ≈ 11700 (не 10037). + compile rc=0.

| прогон | finished | вердикт |
|---|---|---|
| fulfill-B default (override) | 11952 | ✅ compile rc=0; config-дамп 0.65 (env не задан → override); +19.1% vs 10037 |
