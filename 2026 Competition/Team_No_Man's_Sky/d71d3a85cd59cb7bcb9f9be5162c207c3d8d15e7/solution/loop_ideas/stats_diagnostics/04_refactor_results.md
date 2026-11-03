# Metrics refactor — iter1 results (commit 1: prune + temporal story)

Дата: 2026-06-26. Ветка `tooling-2/metrics-prune-expand`. Тест СТРОГО ЛОКАЛЬНО через
`scripts/benchmark.py` на rand-A 3000t (по требованию задачи; НЕ run_remote). Флагман
(CONFIG-дефолты): planner EPIBTX_LNS/STEP, scheduler TOPK_HUNGARIAN_GREEDY, executor
PRIORITY_TPG, guidance ENABLE.

Метод: мульти-агентная оркестрация (Workflow, 19 агентов: 6 ideators → 3 дебата →
3 ревьюера → синтез). Спека — [`03_decided_spec.md`](03_decided_spec.md); идеи —
`iter1_*.md`. Каждая идея верифицирована по коду+данным самостоятельно (не доверяя
тексту): отловлены 2 неточных пути (epibtx_lns/, hungarian/) и 1 ложная привязка
(predict-массивы пишет benchmark.py, не C++ — мой первый C++-вариант был мёртвым кодом,
перенёс в python).

## Порог приёмки (объявлен до теста)
- finished (numTaskFinished) — в пределах rand-A шума (~0.5% within, ≤2.5% between);
- overhead ON vs OFF — в шуме; OFF (`--no-stats`) компилируется и НЕ пишет metrics;
- новые метрики — не нули, меняются по тикам (диагностичны); удалённые исчезли.

## Что УБРАЛИ (constants / derived / lossy-dup)
- `environment.occupied_cells_avg/max` + `series.occupied_cells` — всегда == n_agents
  (агенты не делят клетку). Бонус: убран per-tick `unordered_set<int>` в
  `environment_observe_tick` → меньше ON-overhead.
- `executor.<type>.go_share` — тривиально выводится `agents_go/n_agents`.
- CSV-дубли teamSize: `scheduler.active.n_agents_max`, `executor.active.n_agents_max`,
  `scheduler.dispatch.assigned_agents_avg` (== n на сатурированном флоте).
- Re-gate `refine_churn_avg` по своей `sum>0` (был вечный 0-столбец под `mode_known_runs>0`).

## Что ИСПРАВИЛИ
- `scheduler.<type>.solve_budget_remaining_us_min` — был 0 (артефакт tick0 DEFAULT-run,
  mode_used=-1, budget=0). Фолд min/avg теперь только по run'ам с реальной DP-работой
  (`free_robots>0 || free_tasks>0`, новый счётчик `budget_runs`). Стало 65553µs (реальный
  worst-case запас). Работает для всех DpScheduler (greedy/topk/lns), а не только TOPK.

## Что ДОБАВИЛИ (рассказ «как просело по тикам/в целом»)
- `scheduler.service_ticks_p50/p90/p99` — перцентили времени жизни задачи reveal→finish.
  **avg=714.8 ПРЯЧЕТ хвост: p50=540 ≪ p99=2592** (большинство быстро, единицы голодают).
- `motion.first_dead_tick` / `max_dead_run` — когда система впервые замерла + длиннейшая
  серия «мёртвых» тиков (эмит только при dead>0; на здоровом флагмане отсутствуют).
- `throughput.ramp_up_ticks`=120 (выход на режим). (`throughput.series.backlog` ДОБАВЛЯЛАСЬ,
  но УБРАНА после rand-C 10k: в lifelong пул задач фиксирован reveal-on-finish →
  `раскрыто−завершено` ≡ const = размер пула (2250), нулевая диагностичность — тот же класс,
  что удалённый occupied_cells. Сигнал темпа/затора несут finished + service_ticks_p*.)
- `throughput.q4_q1_ratio` — гейт от warm-up: nan, если q1<5% финишей (на 3000t q1 большой,
  ratio=0.931 валиден).
- `metrics.predict.series.{pos_miss,node_miss,ori_miss,manhattan_avg,worst_agent,tick}` —
  точность предсказания планера, СИНХРОННО с тиками (зеркало sidecar-массивов в
  benchmark.py). Теперь `viewer.html` (collectMetricSeries) рисует staleness поверх
  solve_ms/throughput. node_miss варьируется 0..1324 (len=1000). Отдельная группа (своя
  ось тиков). default-on в viewer: `predict.series.node_miss`.

## Валидация (rand-A 3000t, локально)
| прогон | LORR_STATS | finished | sim wall | вывод |
|---|---|---|---|---|
| pre-change baseline | ON | 5539 | — | эталон |
| post-change ON | ON | 5561 | 278.4s | finished +0.40% (в within-шуме); все новые метрики осмысленны; удалённые исчезли |
| post-change OFF | OFF (`--no-stats`) | 5637 | 278.5s | **компилируется; metrics-блока НЕТ** (no-op); top-level predict* остались (metrics_viewer работает) |

- **finished** 5539/5561/5637 — спред 1.8% < 2.5% between-run, без систематики
  (observability-only: изменения — post-hoc анализ out.json + StatCounter/diag + JSON,
  на планирование не влияют).
- **overhead** ON 278.4s vs OFF 278.5s → **−0.04%** (ноль; ON даже чуть быстрее — убран
  per-tick unordered_set).

## Дебаты (зафиксированы синтезом)
- `.active`-зеркало — **KEEP** (1.7KB = 0.012% файла; restructure рискует пустыми CSV на
  ~30 конфигах ради косметики). Per-field removals бьют по обеим копиям (.active и .<type>).
- `metrics_viewer.html` — **KEEP** (единственное окно в predict-данные при `--no-stats`,
  sidecar ungated). Закрыли разрыв через `metrics.predict.series` для viewer.html.
- per-cell spatial congestion — **отклонено** (overhead + occupied_cells==N бесполезен;
  contention-карта живёт в policy TU).

## Commit 2 (pipeline-добавления через diag-каналы, та же ветка)
Все через существующие pipeline'ы (StatCounter/SchedulerDiagStats, O(1)/run, OFF no-op).
Бонус: блок per-tick scheduler-статы в `scheduler_dispatch.cpp` обёрнут в `#ifdef
LORR_STATS` — в submission больше НЕ строится stat и не зовётся `last_diag_stats()`
(раньше комментарий врал про «нулевой overhead», а блок исполнялся).

- **scheduler `rdp_exit_deadline_sum` / `rdp_robots_processed_avg`** (rebuild starvation,
  всё DpScheduler-семейство через `base_diag_stats`): rdp_exit_deadline>0 = воркер бросил
  пересборку `dp[r]` по дедлайну → назначения на устаревших дистанциях. Флагман:
  `rdp_exit_deadline_sum=0`, `rdp_robots_processed_avg=97.1 == free_robots` → **coverage
  1.00** (весь флот пересобран, без staleness).
- **scheduler TOPK `hungarian_dummy_share` + `hungarian_assigned_real/dummy_avg` +
  `topk_build_ms_avg` / `hungarian_ms_avg`**: dummy_share растёт = matcher не нашёл
  реальных задач → greedy step-4 (ТИХИЙ сполз в greedy при mode_used==1). Флагман:
  `dummy_share=0.0` (всё реальное), build=0.11мс / JV=0.41мс (декомпозиция `solve_phase_ms`).
- **planner `agents_skipped_init_avg` + `series.agents_skipped_init`** (через diag-getter +
  `fill_family_diag` + оба observe-сайта): агентов, брошенных солвером на init (forced-F не
  зарезервировался = gridlock). Флагман: avg=16.7/1500 (~1.1%); серия ВАРЬИРУЕТСЯ
  `[0,0,14,10,9,17,13,13]` (всплеск = локальный gridlock по boundary, ≠ flat-zero).

### Валидация Commit 2 (rand-A 3000t)
| прогон | finished | вывод |
|---|---|---|
| ON | 5563 | finished в шуме (ON: 5561/5563, baseline 5539); все новые метрики present+диагностичны (rdp coverage 1.0, dummy_share 0, skipped_init серия варьируется) |
| OFF (`--no-stats`) | — | компилируется (см. ниже); metrics-блока нет; scheduler-стата под #ifdef не исполняется |

Отложено (cross-TU/cross-thread риск, отдельный PR): executor stop-cause split
(noplan/conflict через счётчик в priority_tpg policy TU), STEP replan-churn серия
(StepBoundaryStat, cross-thread).
