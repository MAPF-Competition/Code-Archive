# scheduler-DHM (congestion-cost) — iter0 results

**Дата:** 2026-06-12. **Статус:** реализовано, default-off, замерено (по 1 прогону на
группу), net-выигрыша нет → оставлено выключенным (`dhm_lambda=0`).

## Что это

congestion-aware стоимость назначения в `TopkHungarianGreedyScheduler`: cost задачи
считается по congestion-взвешенной дистанции (Дейкстра поверх `movement_heatmap`) по
**цепочке всех waypoint'ов** (`robot→wp0→wp1→…`), а не по чистому HM до первой точки.
Цель — не гнать задачи через забитые коридоры.

- Отдельный singleton `get_scheduler_dynamic_hm()` (тот же класс `DynamicHeuristicMatrix`,
  отдельное хранилище — НЕ конфликтует с EPIBTX-DHM).
- Цели Дейкстры = ВСЕ waypoint-клетки незанятых задач (с дублями = importance).
- `get_dist` (сегмент `robot→wp0`) и `task_metric` (сегменты `wp_i→wp_{i+1}`) идут через
  `dyn_or_hm()` с graceful HM-fallback. При `dhm_lambda=0` — байт-в-байт baseline.
- Поток-владелец один (`Request::congestion_owner`: BACKGROUND-worker / DEFAULT-sync).
- Флаги `LORR_TOPK_HUNGARIAN_DHM_{LAMBDA,SCALE,RECOMPUTE_EVERY,MAX_TARGETS,BUDGET_MS,
  RANDOM_ONLY}`. Default `dhm_lambda=0`, `dhm_random_only=true`, `dhm_budget_ms=40`.

Код: `topk_hungarian_greedy_scheduler.{hpp,cpp}`, `dynamic_heuristic_matrix.{hpp,cpp}`
(`get_scheduler_dynamic_hm`), `scheduler.hpp` (`congestion_owner`), `scheduler_dispatch.cpp`,
collector/publish-гейты в `executor_dispatch.cpp` + `async_step_planner.cpp`,
`config.{hpp,cpp}`.

## Прогон 1 — dense (simple+tunel+dense), флагман EPIBTX, `--parallel 16 --threads 1`

```
./scripts/run_remote.sh --scenarios simple tunel dense \
  --env-sweep LORR_TOPK_HUNGARIAN_DHM_LAMBDA=0,6 --threads 1 --parallel 16
```
Компиляция rc=0, все exit=0. DHM активна только на RANDOM (gate `RANDOM_ONLY=true`).

| RANDOM (DHM активна) | off (λ=0) | on (λ=6) | Δ | Δ% |
|---|---:|---:|---:|---:|
| rand-A | 11773 | 11732 | −41 | −0.35% |
| rand-B | 5412 | 5431 | +19 | +0.35% |
| **rand-C** | 18375 | **19561** | +1186 | **+6.45%** ★ |
| rand-D | 10195 | 10085 | −110 | −1.08% |
| **RAND total** | 45755 | **46809** | +1054 | **+2.30%** |

- non-RANDOM (simple/tunel/maze/room): код инертен по gate → расхождения арм = **шум
  бенча** (async STEP + реальный delay). Пример масштаба шума: `simple-7` 104→17 на
  тождественном пути, exit=0. Крашей нет.
- Overhead: scheduler `solve_ms_avg` (rand-A) 15.9 → 59.1ms (recompute Дейкстры).

## Прогон 2 — fulfill-A/B (warehouse), `--parallel 2 --threads 16`

```
.../scripts/run_remote.sh --scenarios fulfill-A fulfill-B \
  --env-sweep LORR_TOPK_HUNGARIAN_DHM_LAMBDA=0,6 \
  --env-sweep LORR_TOPK_HUNGARIAN_DHM_RANDOM_ONLY=0 --parallel 2 --threads 16
```
`RANDOM_ONLY=0` ОБЯЗАТЕЛЕН: fulfill → `warehouse.domain` → `MapType::WAREHOUSE`, иначе
дефолтный gate выключает фичу и A/B пустой. exit=0 обе.

| WAREHOUSE | off (λ=0) | on (λ=6) | Δ | Δ% | sched solve_ms o→n |
|---|---:|---:|---:|---:|---:|
| fulfill-A | 18629 | 18817 | +188 | +1.01% | 189.9 → 260.9 |
| fulfill-B | 29653 | 29572 | −81 | −0.27% | 46.4 → 118.7 |

Диагностика on-арма: fulfill-A `sched_calls=252` (мало проходов за 10k → стейл),
`zero_task%=7.56`, `sched_err=399`; fulfill-B `sched_calls=1169`, `zero_task=0`, `err=0`.

## Вердикт

**Net-выигрыша нет.** Уверенно плюсует только **rand-C (+6.45%)** — он же был главным
winner у EPIBTX-DHM, т.е. правдоподобно реальный. rand-A/B/D, fulfill-A/B — в пределах
шума. Overhead recompute (≈40-70ms) реален и на warehouse в BACKGROUND режет частоту
планирования (fulfill-A 252 прохода).

**Фундаментальная проблема на warehouse:** overhead ↔ покрытие тянут врозь — тысячи
waypoint-целей при budget 40ms покрываются частично (много HM-fallback), а поднять
budget = ещё больше кражи у scheduler-solve в BACKGROUND.

Похоже, фича скорее «dense/random-only» (rand-C), чем универсальная.

## Не сделано / следующие шаги (если возвращаться)

1. **3-run median на dense** — отделить rand-A/B/D от шума, подтвердить rand-C и net-RAND.
2. **Срезать overhead**: `dhm_recompute_every`>1 (амортизация без потери покрытия),
   `dhm_max_targets` cap.
3. **λ-свип** (3/6/10) — масштаб штрафа в scheduler-cost иной, чем в EPIBTX.
4. S-track НЕ мерить (указание юзера), planner только EPIBTX.

Решение iter0: оставить **выключенным дефолтом** (`dhm_lambda=0`), код в дереве.
