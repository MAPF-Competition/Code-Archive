# S-track «disabling agents» tuning — карта fulfill-A

Цель: найти лучшие настройки fleet-throttle для S-track на fulfill-A (после orz).

## Рамка / база
- **S-track фрейм**: `--planners DEFAULT --schedulers TOPK_HUNGARIAN_GREEDY --executors DEFAULT
  --guidances DISABLE --env-sweep LORR_PLANNER_MODE=DEFAULT`.
- **kDefaults scheduler**: BACKGROUND + reassign-on, throttle off (`active_nearest_fraction=1.0`).
- **fulfill-A**: WAREHOUSE, ~10k агентов, sim_ticks 30000 (но run_remote дефолтит `--steps 10000`,
  как orz — совпадает с прежними S-track fulfill-A якорями), plan_budget 5000ms.
  Threading: `--parallel 4 --threads 16` (крупная карта).
- Главная метрика: `finished`.
- Рычаг: `LORR_SCHEDULER_ACTIVE_NEAREST_FRACTION` (v2 nearest-active-set, единственный работающий на S-track).

## Гипотеза
fulfill-A — warehouse, productive-throughput (агенты возят грузы, не congestion-bound как orz).
Ожидание: throttle либо flat, либо ВРЕДИТ (в отличие от orz +50%). Проверяем. Прежний
S-track anchor fulfill-A BG+re (kDefaults) ≈ 3904 (2×2 scheduling-16, 2026-07-02).

## Эксперименты

### Итерация 0: грубый свип active_nearest_fraction
Команда:
```
./scripts/run_remote.sh --scenarios fulfill-A \
    --planners DEFAULT --schedulers TOPK_HUNGARIAN_GREEDY --executors DEFAULT --guidances DISABLE \
    --env-sweep LORR_PLANNER_MODE=DEFAULT \
    --env-sweep LORR_SCHEDULER_ACTIVE_NEAREST_FRACTION=1.0,0.9,0.8,0.7 \
    --parallel 4 --threads 16 --build-jobs 64
```

| ANF | finished | throughput | Δ vs 1.0 | заметка |
|---|---|---|---|---|
| 1.0 | 4530 | 0.4530 | (baseline) | throttle off |
| 0.9 | 4511 | 0.4511 | −0.4% | flat |
| 0.8 | 4897 | 0.4897 | +8.1% | |
| 0.7 | **5868** | 0.5868 | **+29.5%** | тренд растёт вниз |

Вывод: гипотеза «warehouse не выиграет» ОПРОВЕРГНУТА. fulfill-A тоже congestion-bound под
сток-планером; throttle сильно помогает, пик ниже 0.7. Копаю как на orz.

### Итерация 1: копаем ниже 0.7
Команда:
```
./scripts/run_remote.sh --scenarios fulfill-A \
    --planners DEFAULT --schedulers TOPK_HUNGARIAN_GREEDY --executors DEFAULT --guidances DISABLE \
    --env-sweep LORR_PLANNER_MODE=DEFAULT \
    --env-sweep LORR_SCHEDULER_ACTIVE_NEAREST_FRACTION=0.6,0.5,0.4,0.3 \
    --parallel 4 --threads 16 --build-jobs 64
```

| ANF | finished | throughput | Δ vs 1.0 | заметка |
|---|---|---|---|---|
| 0.6 | 2478 | 0.2478 | −45% 🔴 | провал между 0.7 и 0.5 |
| 0.5 | **6038** | 0.6038 | **+33%** | пик, но соседи обвалены |
| 0.4 | 516 | 0.0516 | −89% 🔴 | GRIDLOCK |
| 0.3 | 255 | 0.0255 | −94% 🔴 | GRIDLOCK |

Вывод: fulfill-A — НЕ плато. Ниже 0.5 катастрофа (паркуем 60-70% флота на стартовых
клетках → gridlock в узких аллеях warehouse). Регион 0.5–0.7 бимодален (либо ~5900-6038,
либо частичный gridlock ~2478) — near-cliff, дикая single-run variance. Выбирать 0.5 по
одному прогону нельзя. Нужен replicate 0.5–0.8.

### Итерация 2: replicate 0.5–0.8 (variance у cliff)
Команда:
```
./scripts/run_remote.sh --scenarios fulfill-A \
    --planners DEFAULT --schedulers TOPK_HUNGARIAN_GREEDY --executors DEFAULT --guidances DISABLE \
    --env-sweep LORR_PLANNER_MODE=DEFAULT \
    --env-sweep LORR_SCHEDULER_ACTIVE_NEAREST_FRACTION=0.8,0.7,0.6,0.5 \
    --parallel 4 --threads 16 --build-jobs 64
```

| ANF | sample1 | sample2 | среднее | Δ vs 4530 | стабильность |
|---|---|---|---|---|---|
| 0.8 | 4897 | 4754 | 4826 | +6.5% | стабильно, далеко от обрыва |
| 0.7 | 5868 | 5251 | 5560 | +22.7% | стабильно (оба высокие) |
| 0.6 | 2478 | 4804 | — | — | 🔴 бимодально (chaos) |
| 0.5 | 6038 | 6291 | 6164 | +36% | оба высокие, НО 0.4=516 рядом (knife-edge) |

Вывод: fulfill-A response-поверхность шершавая/хаотичная в throttle-зоне.
- 0.5 — лучший и самосогласованный (6038/6291), но на «ноже»: 0.4 = обвал −89%. Риск на eval
  (single-run, иное timing) → gridlock.
- 0.7 — надёжный компромисс: +22.7%, оба сэмпла высокие, запас до обрыва.
- 0.6 — не брать (бимодально).
Warehouse: паркованные (-1) агенты стоят на стартовых клетках и забивают узкие аллеи →
глубокий throttle рискует gridlock (в отличие от открытой orz).

**РЕШЕНИЕ (2026-07-05):** пользователь выбрал агрессивный **0.5 (+36%)**. Закреплено per-map
через `test_config_override` case FULFILL_A → `active_nearest_fraction=0.5` (env-precedence,
default-off на прочих). ⚠ knife-edge: 0.4 рядом = gridlock. Явный
`LORR_SCHEDULER_ACTIVE_NEAREST_FRACTION` сильнее.

### Подтверждение override (fulfill-A на дефолте, без env)
Команда:
```
./scripts/run_remote.sh --scenarios fulfill-A \
    --planners DEFAULT --schedulers TOPK_HUNGARIAN_GREEDY --executors DEFAULT --guidances DISABLE \
    --env-sweep LORR_PLANNER_MODE=DEFAULT \
    --parallel 1 --threads 16 --build-jobs 64
```
Ожидание: config-дамп active_nearest_fraction=0.5, finished ≈ 6000-6300 (не 4530). + compile rc=0.

| прогон | finished | вердикт |
|---|---|---|
| fulfill-A default (override) | 6382 | ✅ compile rc=0; config-дамп 0.5 (env не задан → override); +40.9% vs 4530, стабильно с сэмплами (6038/6291/6382) |
