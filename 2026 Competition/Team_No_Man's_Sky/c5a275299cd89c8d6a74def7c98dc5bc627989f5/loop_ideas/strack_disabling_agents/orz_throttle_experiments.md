# S-track «disabling agents» tuning — карта orz

Цель: найти лучшие настройки fleet-throttle (disabling agents) для S-track на orz.

## Рамка / база
- **S-track фрейм** (eval форсит stock planner + stock executor, живёт только наш scheduler):
  `--planners DEFAULT --schedulers TOPK_HUNGARIAN_GREEDY --executors DEFAULT --guidances DISABLE`
  `--env-sweep LORR_PLANNER_MODE=DEFAULT` (обязателен: kDefaults planner mode=STEP → dev-build
  SIGSEGV на stock-планере; на eval не стреляет).
- **kDefaults scheduler** (база throttle): mode=BACKGROUND, enable_reassign=true,
  active_fraction=1.0, active_nearest_fraction=1.0, throttle_stuck_zone=0 (всё throttle off).
- **orz**: sim_ticks=40000, plan_budget=3000ms, 4000 агентов (GAME map). Threading: `--parallel 2 --threads 16`.
- Главная метрика: `finished` (numTaskFinished).

## Какие ручки реально влияют на S-track (по коду, 2026-07-05)
| Env | default | механика | S-track? |
|---|---|---|---|
| `LORR_SCHEDULER_ACTIVE_NEAREST_FRACTION` | 1.0 | v2 nearest-active-set: активны ≤ ceil(f·N) — owners taken/reassignable + ближайшие к задачам; остальные free → -1 (парковка). anti-flap, совместим с reassign-on | **ДА (главный рычаг)** |
| `LORR_SCHEDULER_THROTTLE_STUCK_{ZONE,TICKS,MIN,PARK_OWNERS}` | zone=0 (off) | динамич. throttle по stuck-зонам: free-агентам в «плохой» зоне задачи не выдаются (-1) | **ДА (если zone>0)** |
| `LORR_SCHEDULER_ACTIVE_FRACTION` | 1.0 | v1 budget−fixed_taken | no-op под reassign-on (отвергнута) |
| `LORR_THROTTLE_PARKING_RETREAT` / `_MIN_SCORE` | off | retreat-цель для -1 | **НЕТ** (stock-планер игнорирует; -1 → dummy_goals = tick-0 стартовая клетка) |

На S-track -1-агент ведётся stock-планером к своей стартовой клетке (dummy_goals), т.е. движется, а не паркуется на месте.

## Эксперименты

### Итерация 0: baseline + грубый свип active_nearest_fraction
Команда:
```
./scripts/run_remote.sh --scenarios orz \
    --planners DEFAULT --schedulers TOPK_HUNGARIAN_GREEDY --executors DEFAULT --guidances DISABLE \
    --env-sweep LORR_PLANNER_MODE=DEFAULT \
    --env-sweep LORR_SCHEDULER_ACTIVE_NEAREST_FRACTION=1.0,0.9,0.8,0.7 \
    --parallel 2 --threads 16 --build-jobs 64
```
Гипотеза: пик ниже 1.0 (зеркало Pikachu «disabling agents»). 1.0 = baseline-якорь.

| ANF | finished | throughput | Δ vs 1.0 | заметка |
|---|---|---|---|---|
| 1.0 | 2228 | 0.2228 | (baseline) | throttle off |
| 0.9 | 2030 | 0.2030 | **−8.9%** | просадка (немонотонность/шум) |
| 0.8 | 2297 | 0.2297 | +3.1% | |
| 0.7 | **2561** | 0.2561 | **+14.9%** | лучший в куске, тренд «ниже лучше» |

Вывод: пик ниже 0.7, gradient 0.8→0.7 = +264 задачи. orz (4000 агентов, game map) — congestion-bound, отключение ~30% флота сильно помогает (зеркало Pikachu «disabling agents»). Копаю ниже.

### Итерация 1: копаем ниже 0.7 (найти turnover)
Команда:
```
./scripts/run_remote.sh --scenarios orz \
    --planners DEFAULT --schedulers TOPK_HUNGARIAN_GREEDY --executors DEFAULT --guidances DISABLE \
    --env-sweep LORR_PLANNER_MODE=DEFAULT \
    --env-sweep LORR_SCHEDULER_ACTIVE_NEAREST_FRACTION=0.6,0.5,0.4,0.3 \
    --parallel 2 --threads 16 --build-jobs 64
```

| ANF | finished | throughput | Δ vs 1.0 | заметка |
|---|---|---|---|---|
| 0.6 | 2800 | 0.2800 | +25.7% | |
| 0.5 | 3301 | 0.3301 | +48.2% | плато |
| 0.4 | **3325** | 0.3325 | **+49.2%** | пик куска |
| 0.3 | 3273 | 0.3273 | +46.9% | плато |

Вывод: широкое плато **ANF 0.4–0.5** (0.3/0.4/0.5 в пределах ~1.5% = шум 1-прогона). Отключение ~55–60% флота = +49% на orz. Уточняю пик и низкий turnover.

### Итерация 2: уточнение пика 0.2–0.45
Команда:
```
./scripts/run_remote.sh --scenarios orz \
    --planners DEFAULT --schedulers TOPK_HUNGARIAN_GREEDY --executors DEFAULT --guidances DISABLE \
    --env-sweep LORR_PLANNER_MODE=DEFAULT \
    --env-sweep LORR_SCHEDULER_ACTIVE_NEAREST_FRACTION=0.45,0.35,0.25,0.2 \
    --parallel 2 --threads 16 --build-jobs 64
```

| ANF | finished | throughput | Δ vs 1.0 | заметка |
|---|---|---|---|---|
| 0.45 | 3042 | 0.3042 | +36.5% | провал ниже соседей → шум |
| 0.35 | **3604** | 0.3604 | **+61.8%** | пик |
| 0.25 | 3589 | 0.3589 | +61.1% | ~равно пику |
| 0.2 | 3415 | 0.3415 | +53.3% | |

Вывод: пик — плато **ANF 0.25–0.35**, но одиночный прогон на orz шумит сильно (0.45 выпал). Нужен 2-й сэмпл по плато.

### Итерация 3: replicate плато 0.25–0.4 (2-й сэмпл, усреднение)
Команда:
```
./scripts/run_remote.sh --scenarios orz \
    --planners DEFAULT --schedulers TOPK_HUNGARIAN_GREEDY --executors DEFAULT --guidances DISABLE \
    --env-sweep LORR_PLANNER_MODE=DEFAULT \
    --env-sweep LORR_SCHEDULER_ACTIVE_NEAREST_FRACTION=0.4,0.35,0.3,0.25 \
    --parallel 2 --threads 16 --build-jobs 64
```

| ANF | sample1 | sample2 | среднее | заметка |
|---|---|---|---|---|
| 0.4 | 3325 | _прерван_ | | |
| 0.35 | 3604 | _прерван_ | | |
| 0.3 | 3273 | _прерван_ | | |
| 0.25 | 3589 | _прерван_ | | |

Replicate прерван пользователем — решено зафиксировать **ANF=0.35** как лучшее (пик плато, +62%).

## РЕШЕНИЕ (2026-07-05): per-map orz override = 0.35
Поставлено НЕ глобальным дефолтом (0.35 проверен только на orz; на fulfill/iron/мелких
отключение 65% флота рискованно), а точечно через `test_config_override` (case ORZ):
- `TestConfigOverride.active_nearest_fraction` (default −1 = off), применяется в
  `apply_test_config_overrides` (shared_env_bridge.cpp) с env-precedence
  (`LORR_SCHEDULER_ACTIVE_NEAREST_FRACTION` сильнее).
- Другие карты не тронуты; на orz S-track scheduler держит ≈35% флота активным.

### Итог свипа orz (S-track, single-run каждый)
| ANF | 1.0 | 0.9 | 0.8 | 0.7 | 0.6 | 0.5 | 0.45 | 0.4 | 0.35 | 0.3 | 0.25 | 0.2 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| finished | 2228 | 2030 | 2297 | 2561 | 2800 | 3301 | 3042 | 3325 | **3604** | 3273 | 3589 | 3415 |

Пик — плато 0.25–0.35 (~3590–3604, +61%). 0.35 выбран как лучший single-run.
Одиночный прогон шумит (0.45=3042 выпал ниже соседей) — точное положение пика внутри
плато не критично.

### Подтверждение override (orz на дефолте, без env)
Команда:
```
./scripts/run_remote.sh --scenarios orz \
    --planners DEFAULT --schedulers TOPK_HUNGARIAN_GREEDY --executors DEFAULT --guidances DISABLE \
    --env-sweep LORR_PLANNER_MODE=DEFAULT \
    --parallel 1 --threads 16 --build-jobs 64
```
Ожидание: finished ≈ 3600 (override сам ставит 0.35), не 2228. + compile rc=0.

| прогон | finished | вердикт |
|---|---|---|
| orz default (override) | 3358 | ✅ compile rc=0; config-дамп active_nearest_fraction=0.35 (env не задан → взято из override); +50.7% vs baseline 2228, внутри плато 3273–3604 |

**Итог:** per-map orz throttle 0.35 закреплён в коде, подтверждён (override сам ставит 0.35,
throughput +50.7%). Single-run на orz шумит ~±10% — точное положение внутри плато 0.25–0.35
некритично.
