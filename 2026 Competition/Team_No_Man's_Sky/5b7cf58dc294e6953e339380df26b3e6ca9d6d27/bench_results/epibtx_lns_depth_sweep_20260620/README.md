# EPIBTX_LNS depth-sweep + сравнение с EPIBTX — 2026-06-20

Свип глубины EPIBT-солвера для планнера **EPIBTX_LNS** (одношаговый LNS
destroy/repair поверх EPIBTX), те же группы/конфиг, что и у EPIBTX-свипа.

## Команда

```bash
PULL_LOGS=0 ./scripts/run_remote.sh --scenarios simple tunel dense \
    --planners "EPIBTX_LNS(3)" "EPIBTX_LNS(4)" "EPIBTX_LNS(5)" "EPIBTX_LNS(6)" \
    --threads 1 --parallel 16
```

- scheduler / executor / guidance = флагман CONFIG (TOPK_HUNGARIAN_GREEDY /
  PRIORITY_TPG / DISABLE); 116 ячеек; 10000 тиков; plan-budget per-scenario.
- `PULL_LOGS=0` — авто-pull отключён (иначе тянулись бы ~13 ГБ out.json часами);
  CSV/логи забраны точечным `scp`. rc=0, schedule errors = 4 (≈0).
- **Wall ≈ 100 мин** (vs EPIBTX ~50 мин): LNS жжёт почти весь per-tick бюджет
  каждый тик (solve_ms/call ≈ **633 мс** на всех глубинах), тогда как EPIBTX
  завершает solve за 3-32 мс.

## Содержимое
`benchmark_results.csv` (116×77), `per_scenario_csv/` (29), `build.log`, `run.log`,
`epibtx_lns_depth_sweep.{json,_cells.csv,_groups.csv}` (агрегатор по LNS),
`epibtx_vs_lns_depth_sweep.{json,_cells.csv,_groups.csv}` (объединённое сравнение
EPIBTX + EPIBTX_LNS). Полные out.json НЕ тянулись (13 ГБ на сервере).

## Главное — EPIBTX_LNS заметно сильнее EPIBTX по throughput

finished_total, EPIBTX_LNS vs EPIBTX на ОДНОЙ глубине:

| group | d3 | d4 | d5 | d6 |
|---|--:|--:|--:|--:|
| simple | +15.9% | +27.1% | +30.0% | +34.0% |
| tunel | +19.8% | +27.5% | +26.9% | +42.1% |
| dense | **+21.8%** | +15.5% | +18.5% | −38.4% |
| ALL | **+21.6%** | +16.6% | +19.4% | −26.0% |

- **Лучшие конфиги:** EPIBTX_LNS **d3 = 68695** (ALL) против EPIBTX **d4 = 57043** →
  **+20.5%**. LNS любит МЕЛКУЮ глубину (d3 best на dense/ALL), т.к. уже рефайнит
  сам; лишняя EPIBT-глубина только съедает бюджет (dense: d4 −4.6%, d5 −13%, d6 −74%).
- **depth 6 рушит и LNS** на dense (ALL −66% vs LNS-d3): глубокий EPIBT + LNS не
  лезут в бюджет.
- **Где выигрыш:** плотные rand (LNS-d3 vs EPX-d4): rand-A **+33.6%**, rand-D +23.7%,
  maze-B +21%, rand-C +17.1%, rand-B +15.8%; maze-A/room — ±шум.
- **Цена:** solve_ms/call ≈633 мс (×20…×224 к EPIBTX) — LNS budget-bound. На eval
  бюджет на тик и так есть, так что это плюс throughput; дорог только для локального
  бенча (wall ~100 мин).

Согласуется с историческим «EPIBTX_LNS +17% над EPIBTX» (fulfill-B, STEP) из
`BENCHMARK_BASELINES.md`. Регенерация: `python3 scripts/epibtx_depth_sweep.py --csv benchmark_results.csv --out /tmp/x`.
