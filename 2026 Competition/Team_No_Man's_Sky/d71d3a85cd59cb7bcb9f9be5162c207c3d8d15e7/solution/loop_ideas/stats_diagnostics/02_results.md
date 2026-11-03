# Diagnostic-stats expansion — results & validation (rand-A, local)

Дата: 2026-06-26. Тест СТРОГО ЛОКАЛЬНО через `scripts/benchmark.py` (по требованию задачи;
НЕ run_remote). Флагман через `CONFIG`-дефолты: planner EPIBTX_LNS/STEP, scheduler
TOPK_HUNGARIAN_GREEDY, guidance ENABLE, executor PRIORITY_TPG.

## Что добавлено (Фаза 1)
Богатая per-tick + агрегатная диагностика под `-DLORR_STATS` (default ON; submission OFF →
no-op, нулевой overhead), через существующие sink-каналы:
- **planner.epibtx.\***: + build-исходы (`build_total_avg`, `build_reject_share`,
  `build_timeout_share`, `accept_first_try_share`, `accept_via_chain_share`), `op_accept_rate`,
  `push_chain_depth_avg`, `agents_wait_final_share`, фазовые тайминги
  (`phase_solve_loop_ms_avg/max`, `phase_cleanup_ms_avg`, `phase_init_smart_dist_ms_avg`).
  + per-tick серии `build_rejected`, `build_timeout`, `op_considered`, `op_accepted`,
  `agents_wait_final`, `phase_solve_loop_us`. (getter'ы поднимают уже-копившиеся StatCounter'ы.)
- **planner.mtlns.\*** (PEPIBTX_LNS2 only): `iterations_avg`, `chains_accepted_avg`,
  `committed_delta_avg` (из WorkerContext; пусто на флагмане).
- **scheduler.series_agg.\*** + series: `mode_used`/`hungarian_share`,
  `solve_budget_remaining_us_avg/min`, `refine_churn`, `topk_unique_tasks`, `free_tasks`,
  `fixed_taken` (через виртуальный `last_diag_stats()`, TOPK override).
- **executor.\*** + series: `headguard_rewrites`, `agents_in_delay`, `agents_stuck`
  (свёрнуты в существующие O(N)-циклы, без новых проходов).
- **throughput.finished** фикс off-by-one (`seq==L-1` → `==L`) → теперь == `numTaskFinished`.

## Валидация (rand-A, локально)
| прогон | ticks | LORR_STATS | finished | numTaskFinished | sim wall | вывод |
|---|---|---|---|---|---|---|
| baseline (старый код) | 10000 | ON | — | 17740 | 953.6s | `throughput.finished`=**1371** (БАГ: ≠ numTaskFinished) |
| validate ON | 1500 | ON | 2876 | 2876 | 133.5s | ✓ finished==numTaskFinished; все series+агрегаты заполнены и осмысленны |
| validate OFF | 1500 | OFF (`--no-stats`) | 2883 | — | 133.5s | ✓ submission компилируется+бежит (#ifdef→no-op) |
| final ON | 10000 | ON | **17648** | 17648 | ~954s | canonical; finished==numTaskFinished; в пределах шума vs старый baseline 17740 (регресса нет); `agents_stuck_max`=8 (на длинном прогоне сигнал застоя загорается, на 1500t был 0) |

**Overhead ON vs OFF (1500t):** sim wall **133.527s vs 133.517s** (Δ 0.01s, в шуме);
finished 2876 vs 2883 (0.24%, в пределах stoch-шума rand-A ~0.5%, т.к. LNS/threading
рандомизированы — статистика поведение НЕ меняет). → **overhead несущественный**, как и требовалось.

**Осмысленность метрик (1500t ON, агрегаты):** build_reject_share=0.05, accept_first_try=0.71,
op_accept_rate=0.13, push_chain_depth_avg=1.71, agents_wait_final_share=0.016,
phase_solve_loop_ms_avg=0.68 (≪ solve_ms_avg=461 → время в LNS-свипах, lns_sweeps_avg≈598);
scheduler hungarian_share=1.0, solve_budget_remaining_us_min=76139 (>0, без таймаута),
free_tasks_avg=854; executor headguard_rewrites_avg=0.86, agents_in_delay_avg=37,
agents_stuck=0 (здоровый короткий прогон — сигнал деградации корректно нулевой).

## Визуализатор (Фаза 2)
`scripts/viewer.html` расширен: панель кривых `metrics.*.series` синхронно с тиком (жёлтый
курсор), легенда по компонентам с readout на курсоре, тогглы кривых; слои поверх карты
(Congestion/Wait/Stuck) синхронно с тиком; feature-detect (нет metrics → панель скрыта);
авто-загрузка `?out=&map=`. Проверено агентом в браузере на rand-A out.json (serve_viewer.py +
preview): карта+агенты+congestion-оверлей + кривые с курсором рендерятся, readout синхронен
(tick 600: lns_sweeps=519, op_considered=10352, free_tasks=829, agents_in_delay=42,
agents_waiting=1271). Скрин/проверка — в сессии.

## Команды (локально)
```
python3 scripts/benchmark.py --scenarios rand-A --steps 1500 --parallel 1 --threads 12 --build-jobs 12   # ON
python3 scripts/benchmark.py --scenarios rand-A --steps 1500 --no-stats --parallel 1 --threads 12 --build-jobs 12  # OFF (submission)
python3 scripts/benchmark.py --scenarios rand-A --steps 10000 --parallel 1 --threads 12 --build-jobs 12   # canonical
```

## Доп. итерация — охват ВСЕХ planner-семейств + rename (2026-06-26)
Замечание ревью: planner-внутренняя диагностика была только для EPIBTX-цепочки. Расширено
на ВСЕ семейства через getter-detection (`fill_family_diag` в `run_epibt_family_solver`,
один на ~30 get_impl) + per-family namespace `metrics.planner.<family>`:
- `epibtx` (EPIBTX/EPIBTX_LNS/PEPIBTX_LNS/PEPIBTX_LNS2 + MICRO) — полный набор (recursion,
  build-исходы, push-chain, phase, lns).
- `epibt` (EPIBT[_LNS], EPIBT2..37, PEPIBT_LNS), `msepibtx` (MSEPIBTX[_LNS/_TICK]),
  `epibtx_tick` (EPIBTX_TICK[_MICRO]) — общее ядро: `calls`, `solve_ms_avg/max`,
  `planned_wait_share`, `op_considered_avg`, `op_accepted_avg`, `op_accept_rate`.
- `solver` — прочее (PIBT/TFOG/TICK_DIJKSTRA): `calls`/`solve_ms`/`planned_wait` (op-счётчиков нет).
- `mtlns` → переименован в `pepibtx_lns2` (multi-threaded LNS).

Проверено локально (rand-A --steps 400, по планеру):
| planner | namespace | calls | op_accept_rate | op_considered_avg | solve_ms_avg |
|---|---|---|---|---|---|
| EPIBTX_LNS | planner.epibtx (full) | 81 | 0.131 | 8204 | 312.3 |
| EPIBT | planner.epibt (lean) | 81 | 0.091 | 8489 | 3.6 |
| MSEPIBTX | planner.msepibtx (lean) | 81 | 0.059 | 14179 | 4.9 |
| EPIBTX_TICK | planner.epibtx_tick (lean) | 80 | 0.087 | 12402 | 7.4 |

Подсистемные серии (scheduler/executor/environment) + throughput — универсальны для любого
планера (подтверждено на MSEPIBTX-прогоне). Адверсариальная верификация: 2 LOW-находки
(EPIBTX_TICK двойной solve → op метрика = последний проход; MSEPIBTX_TICK/PMSEPIBTX портфели
без op-getter'а) — исправлены (getter на MSEPIBTX_TICK + честные комментарии). Zero runtime impact.
