# Solution — оглавление

Все развёрнутые описания живут в [`solution/readme/`](./readme/). Этот файл —
короткий указатель верхнего уровня; точный индекс с разбивкой по разделам и
ссылками на каждый `.md` — в [`readme/README.md`](./readme/README.md).

> 🤖 **AI-агентам:** прежде чем менять код или принимать решения, прочитайте
> [`readme/AGENTS.md`](./readme/AGENTS.md) — это карта «задача → какие `.md`
> файлы читать». Так не повторяете чужих провальных экспериментов.

## Где что искать

| Раздел                                         | Что внутри                                                                             |
|-------------------------------------------------|----------------------------------------------------------------------------------------|
| [`readme/problem/`](./readme/problem/)         | Параметры тест-системы, журнал сабмитов, семантика тиков/коллизий, бенчмарк-аналитика. |
| [`readme/planners/`](./readme/planners/)       | Описание EPIBT-семейства (epibt2…epibt37) и EPIBTX-семейства (EPIBTX, MSEPIBTX, EPIBTX_TICK). |
| [`readme/scheduler/`](./readme/scheduler/)     | План улучшений task scheduler'а (главное направление S-track), сравнения GREEDY/HUNGARIAN/LNS. |
| [`readme/executor/`](./readme/executor/)       | План улучшений executor'а (E-track), motion-метрики, sweep'ы Smart/Rolling/Chain-push. |
| [`readme/guidance/`](./readme/guidance/)       | `HeuristicMatrix`, бенчмарк построения строк, prompt для оптимизации `graph_guidance`. |
| [`readme/tooling/`](./readme/tooling/)         | Бенчмарк-скрипты, удалённый прогон, PlanViz, layout кода, exit-коды ASSERT.            |

## Текущий статус (на 2026-06-06)

- **Flagship** (`solution/src/utils/config.hpp` `kDefaults`): `EPIBTX(3)` planner
  в режиме `STEP` + `TOPK_HUNGARIAN_GREEDY` scheduler + `PRIORITY_TPG` executor +
  guidance `DISABLE`. Последний сабмит — **#30** (`76a8515`, iron fix BlockPDB bs=6).
  См. [`readme/problem/submission.md`](./readme/problem/submission.md).
- ⚠ **`.tests` сейчас ORZ-ONLY** (`config.hpp` `.tests`, 2026-06-04): включён только
  `.orz`, остальные 10 карт в `false` → диагностический сабмит. На полном eval
  флагман гоняется **только на ORZ**, на прочих картах score=0.
- **iron** исправлен (BlockPDB block_size 16→6 + `find_largest_component_first_cell`):
  iron BREAKTHROUGH 34952 tasks (#30, ★ NEW best). Бывший orz-краш на eval был
  **OOM** (CPU-инстанс 64GB RAM vs GPU-инстанс 128GB), а не heap-fragmentation;
  orz больше не падает. Бюджет памяти — ≤64GB.
- **Известные gaps**: orz, fulfill-A и др. Подробный разбор по картам — в
  [`readme/todo.md`](./readme/todo.md).

## Быстрый старт

- Хочу понять **задачу** → [`readme/problem/test_system.md`](./readme/problem/test_system.md) +
  [`readme/problem/ticks_and_collisions.md`](./readme/problem/ticks_and_collisions.md).
- Хочу запустить **бенчмарк** → [`readme/tooling/benchmark_scripts.md`](./readme/tooling/benchmark_scripts.md).
- Хочу запустить на **сервере** → [`readme/tooling/run_remote.md`](./readme/tooling/run_remote.md).
- Хочу понять **layout кода** → [`readme/tooling/code_layout.md`](./readme/tooling/code_layout.md).
- Хочу **визуализировать прогон** → [`readme/tooling/planviz.md`](./readme/tooling/planviz.md).

Новые описания — по одному файлу на тему — добавляй в соответствующий
подкаталог `solution/readme/<раздел>/` и прописывай в
[`readme/README.md`](./readme/README.md).

## Свежие бенчмарки fulfill-B (2026-05-09)

Sweep `planner × scheduler × executor` на fulfill-B (5000 агентов, 10000 шагов, threads=30),
24 запуска по разрезам (LNS family, executor sweep, scheduler sweep, micro-architecture).

Артефакты прогонов (CSV, lifelong JSON, runs/*.log, PNG-хитмапы) лежат в `benchmarks/<id>_<name>/`.

Главные находки:
- Submission `MSEPIBTX(3)` без LNS = 16085 finished. Замена на `PMSEPIBTX_LNS(3)` или `MSEPIBTX_LNS3(3)` даёт **+52%** (24603 / 24419).
- `TOPK_HUNGARIAN_GREEDY` на fulfill-B хуже простого `HUNGARIAN_GREEDY` (+5.5%) — стоит проверить sweep по `k`.
- На fulfill-B inheritance в EPIBTX_TICK_MICRO **вредит** (-23% к EPIBTX_TICK без MICRO).
- `PEPIBTX_LNS(3)` и `PMSEPIBTX_LNS7(3)` имеют баги на fulfill-B (тысячи planner_errors, dead_tick > 60%).

Команда запуска (фиксирована):
```bash
./scripts/run_remote.sh --scenarios fulfill-B --steps 10000 --parallel 1 --threads 30 --heatmaps png \
    [--planners NAME(depth) | --schedulers NAME | --executors NAME | --micro-planners ENABLE --combined-mode]
```

# IMPORTANT FOR ME

# Перегенерировать editor.html из текущего <map>.txt
python3 scripts/visualize_gg.py fulfill-B --no-build --no-svg --no-heatmap --no-summary
# Открыть (Cmd-Shift-R если уже была открыта вкладка)
open gg_viz/fulfill-B/editor.html

1548
1503
698
698