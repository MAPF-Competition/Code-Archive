# S-track пакет scheduling-15: протестировать реализованные рычаги

**Статус: код написан 2026-07-02, замержен в `main` (ветка
`scheduling-15/strack-ideas-package`); compile-smoke пройден (build rc=0, simple-1
no-op прогон ok), throughput НЕ тестирован — шаги 1-8 ниже актуальны.**
Ресёрч-основа: [`scheduler/strack_gap_2026-07-02.md`](../scheduler/strack_gap_2026-07-02.md),
план идей: [`21_strack_ideas_impl.md`](21_strack_ideas_impl.md).

## Что сделано (5 рычагов, все default-off / no-op)

| # | Рычаг | Env | Код |
|---|---|---|---|
| 1 | **Per-map S-track профиль** mode/reassign/sw: fulfill-A/B → sync+reassign-off+sw1, fulfill-C → sync+off+sw2, iron → sync+off, остальные карты → BACKGROUND+reassign-on. Явные `LORR_SCHEDULER_MODE`/`_REASSIGN`/`LORR_TOPK_HUNGARIAN_SOURCE_WEIGHT` сильнее профиля | `LORR_SCHEDULER_STRACK_PROFILE=1` | таблица `strack_scheduler_override` + сеттеры (config.hpp/cpp), применение в `apply_test_config_overrides` (shared_env_bridge.cpp) |
| 2 | **Endpoint-load congestion-поле**: per-zone счётчик waypoint'ов занятых задач (строится в конце `update()`), `get_dist += weight·load[zone(wp0)]` — обе ветки (Hungarian и greedy). Единственный congestion-сигнал для steady-state трикла | `LORR_TOPK_HUNGARIAN_SCHED_CONG_WEIGHT=<w>` (+`_SCHED_CONG_ZONE`, default 16) | `build_sched_cong_field` / `sched_cong_penalty` (topk cpp) |
| 3 | **Within-solve зоны** (mass-assign дисперсия): после каждого назначения greedy-ветки штамп зон вдоль HM-gradient-маршрута (wall-respecting, step-cap 64) + lazy reprice кучи. Только nearest-first (`greedy_regret_order=0`) | `LORR_TOPK_HUNGARIAN_GREEDY_ZONE_WEIGHT=<w>` (+`_GREEDY_ZONE_SIZE` 8, `_GREEDY_ZONE_STEP_CAP` 64) | `stamp_route_zones` / `greedy_zone_penalty` + reprice в `solve_greedy_heap` |
| 4 | **Fleet-throttle** (Pikachu «disabling agents»): бюджет новых назначений = `ceil(fraction·N) − busy`; сверх бюджета роботы остаются с `-1` (обе ветки + оба fallback'а; nearest-first → паркуются дальние) | `LORR_SCHEDULER_ACTIVE_FRACTION=<f>` (default 1.0) | `assign_budget` в `solve()` + гейты в ветках |
| 5 | **task_metric min-over-4-dirs**: цепочка multi-stop задач через `dyn_or_hm_from_cell` вместо hardcoded dir=0 | `LORR_TOPK_HUNGARIAN_TASK_METRIC_MIN_DIRS=1` | ветка в `update()` (topk cpp) |

Все параметры дампятся в `out.json["config"].scheduler` (motion_metrics.cpp) →
авто-колонки `config.*` в CSV. Профиль пишет строки `strack_profile: ...` в
BRIDGE-лог. Big bets (self-heat DHM, zone-Hungarian, GRAND, region-cap) НЕ
реализованы — по плану гейтятся результатом шага 4 ниже.

## Что и как тестировать (по порядку)

База всех S-track прогонов: `--planners DEFAULT --schedulers TOPK_HUNGARIAN_GREEDY
--executors DEFAULT --guidances DISABLE` **+ ОБЯЗАТЕЛЬНО `--env-sweep
LORR_PLANNER_MODE=DEFAULT`** (kDefaults mode=STEP: dev-сборка диспатчит
next_command по режиму без type-gate → async-worker получает пустой horizon от
DEFAULT-планера → SIGSEGV в `Simulator::record_planned_movements`; проверено
2026-07-02, см. config.hpp:2083. На eval не стреляет — там stock Executor.cpp);
env-оси — через `--env-sweep KEY=v1,v2` (декартово произведение, повторяемый флаг). Threading: fulfill/iron/orz/bos —
`--parallel ≤4 --threads 16`; rand/room/maze — `--parallel 64 --threads 1`,
крупные и малые РАЗДЕЛЬНЫМИ командами. `--steps` не задавать (per-scenario
дефолты). После каждого шага — строка в `BENCHMARK_BASELINES.md` + разбор в
`scheduler/results.md`.

0. **Compile-smoke + no-op проверка.**
   ```
   ./scripts/run_remote.sh --scenarios fulfill-A \
       --planners DEFAULT --schedulers TOPK_HUNGARIAN_GREEDY --executors DEFAULT --guidances DISABLE \
       --env-sweep LORR_SCHEDULER_MODE=DEFAULT --no-reassign \
       --parallel 1 --threads 16 --build-jobs 64
   ```
   Тот же прогон на `main` → finished в пределах шума (sync-режим детерминированней).
1. **Якорь #14 (диагностика).** То же, но `--scenarios fulfill-A orz --parallel 2`:
   (а) сойтись по порядку с eval #14 (8370 / 2825); (б) в run-логах по `mode=`
   (нужен `LORR_SCHED_LOG=1` через `--env-sweep`) подтвердить долю тиков
   GREEDY vs TOPK_HUN (ожидание: greedy ≈ только старт). Baseline-строки для
   всех следующих шагов.
2. **2×2 mode×reassign** (валидация таблицы профиля на ОДНОМ коммите):
   ```
   ./scripts/run_remote.sh --scenarios fulfill-A fulfill-C orz \
       --planners DEFAULT --schedulers TOPK_HUNGARIAN_GREEDY --executors DEFAULT --guidances DISABLE \
       --env-sweep LORR_SCHEDULER_MODE=DEFAULT,BACKGROUND \
       --env-sweep LORR_SCHEDULER_REASSIGN=0,1 \
       --parallel 4 --threads 16
   ```
   + вторая команда: `--scenarios rand-A room-B --parallel 64 --threads 1`.
   Клетка противоречит таблице → поправить `strack_scheduler_override`.
3. **Профиль целиком:** `--env-sweep LORR_SCHEDULER_STRACK_PROFILE=0,1` по всем 11
   картам (крупные/малые раздельно) vs шаг-1. Ожидание ~+0.19 score-эквивалент.
   В run-логе проверить строки `strack_profile:` (инфра жива на S-track пути —
   открытый вопрос §9 ресёрча).
4. **Congestion-зонд** (поверх профиля):
   `--env-sweep LORR_TOPK_HUNGARIAN_SCHED_CONG_WEIGHT=0,1,2,4`
   `--env-sweep LORR_TOPK_HUNGARIAN_SCHED_CONG_ZONE=8,16` на fulfill-A + orz
   (iron — вторым заходом, лучшей парой). Вопрос: двигает ли congestion-сигнал
   ХОТЬ ЧТО-ТО под fixed-goal planner. Смотреть solve_ms/rebuild_dp_ms.
5. **Within-solve зоны:** `--env-sweep LORR_TOPK_HUNGARIAN_GREEDY_ZONE_WEIGHT=0,1,2,4`
   `--env-sweep LORR_TOPK_HUNGARIAN_GREEDY_ZONE_SIZE=4,8,16` на orz + bos (+iron
   контроль лучшей парой). Метрики: finished + отдельно первые ~1000 тиков
   (волна); solve_ms tick-0 (стамп ~4M hm-lookup на orz — не должен выесть бюджет).
6. **Throttle:** сначала дёшево проверить парковку (агент с `-1`: уходит ли с
   коридора — короткий прогон orz `--steps 100` + PlanViz/лог позиций), потом свип
   `--env-sweep LORR_SCHEDULER_ACTIVE_FRACTION=1.0,0.9,0.8,0.7,0.5` на orz (+bos
   контроль). Гипотеза: пик ниже 1.0 на orz (зеркало Pikachu), flat/регресс bos.
7. **min-dirs:** `--env-sweep LORR_TOPK_HUNGARIAN_TASK_METRIC_MIN_DIRS=0,1` на
   fulfill-A/B/C — ожидать малое/flat; гнать ДО сравнения sw-вариантов
   (confound-remover).
8. **Комбо победителей** → кандидат S-track сборки (профиль + выигравшие веса,
   kDefaults-патч в submission-коммите), PR по правилам (`[Submit]`/`[negative]`),
   сверка с [`strack_gap_2026-07-02.md`](../scheduler/strack_gap_2026-07-02.md) §3.

## Риски / на что смотреть

- `heap key mismatch` ASSERT (512) не должен стрелять при zone_weight=0 (путь
  байт-в-байт); при zone_weight>0 ASSERT заменён lazy-reprice.
- Throttle: `-1`-агент, застрявший в коридоре, может НАВРЕДИТЬ (parking-transfer
  не доказан) — шаг 6 сначала проверяет поведение, потом свип.
- sched-errors / Invalid Actions в логах прогонов; BG-режим + профиль на малых
  картах (room/maze) — убедиться, что BG-воркер не голодает.
- Профиль меняет mode на BACKGROUND на не-fulfill картах: сравнение с #14
  (sync) корректно только через шаг 2 (иначе конфаунд mode vs код).
