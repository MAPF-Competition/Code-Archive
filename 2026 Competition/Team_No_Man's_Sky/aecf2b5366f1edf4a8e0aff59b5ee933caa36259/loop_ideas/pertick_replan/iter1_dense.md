# Per-tick replan (STEP_PERIOD=1) — iter1: dense (мелкие карты)

Цель: починить open-loop «проскальзывание» EPIBTX async STEP (горизонт строится на
предсказанном состоянии на action_cost вперёд, выполняется вслепую весь интервал,
delay расфазирует агента → он берёт устаревшее staged-действие). Гипотеза: per-tick
репланинг (`LORR_STEP_PERIOD=1`, готовый флаг) убирает расфазировку.

Механика по коду: `step_boundary_period` (executor_dispatch.cpp:3087) — период boundary;
дефолт=action_cost. При period=1 бюджет worker'а падает до `1*action_time-20` (=80ms на
fulfill), т.к. `cap_budget = period*action_time-20` когерентен периоду (executor_dispatch.cpp:3134).

## Прогон 1 — dense, EPIBTX(3), `LORR_STEP_PERIOD=0(baseline) vs 1`, 10k тиков, p64×t1 (2026-07-07)

Команда: `./scripts/run_remote.sh --scenario dense --planners "EPIBTX(3)" --env-sweep LORR_STEP_PERIOD=0,1 --parallel 64 --threads 1 --steps 10000`
Сырьё: `/tmp/run1_dense_period.csv`.

| группа | baseline p0 | per-tick p1 | Δ% |
|---|---:|---:|---:|
| simple | 1034 | 1133 | +9.6% |
| tunnel | 4769 | 4637 | −2.8% |
| **maze** | 12719 | 8981 | **−29.4%** ← ломает |
| room | 20396 | 19635 | −3.7% |
| **rand** | 58704 | 63998 | **+9.0%** ← растёт |
| TOTAL | 97622 | 98384 | +0.8% |

Худшие: maze-300 −50.7%, maze-600 −50.1%, maze-160 −47.9% (вся maze −30..−51%).
Лучшие: **rand-B +18.0%** (6446→7607), rand-A +13.8% (14751→16786), simple-4 +13.9%.

## Выводы iter1

1. **Глобально period=1 нельзя** — maze −29% (узкие извилистые коридоры + мелкий budget:
   maze-B 500ms → period=1 даёт ~action_time-20, солверу не хватает).
2. **Per-tick растёт на rand +9%** — особенно **rand-B +18%** (RANDOM, action_cost=10,
   budget 3000 = ближайший синтетический аналог fulfill-C) → сильный предиктор роста на
   fulfill-C. rand-A +13.8% (action_cost=5) — эффект и на низком cost.
3. **Стратегия:** гейтить короткий период по типу карты — включать на RANDOM/WAREHOUSE,
   НЕ на maze. Паттерн проекта `*_RANDOM_ONLY` (config.cpp) / map-split гейт по map_type.

Следующее: iter2 — fulfill A/B/C (прогон 2). Ожидание: fulfill-C растёт (rand-B +18% mirror).
