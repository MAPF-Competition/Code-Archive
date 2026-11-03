# EPIBTX depth-sweep — 2026-06-20

Свип глубины EPIBT-солвера (`LORR_EPIBT_DEPTH`) флагмана EPIBTX на трёх map-type
группах. Архив отделён, т.к. следующий прогон (`EPIBTX_LNS`) затирает `logs/`.

## Команда

```bash
./scripts/run_remote.sh --scenarios simple tunel dense \
    --planners "EPIBTX(3)" "EPIBTX(4)" "EPIBTX(5)" "EPIBTX(6)" \
    --threads 1 --parallel 16
```

- **planner**: EPIBTX, `LORR_EPIBT_DEPTH` ∈ {3,4,5,6} (3 = флагман-дефолт).
- **scheduler / executor / guidance**: флагман — TOPK_HUNGARIAN_GREEDY /
  PRIORITY_TPG / DISABLE (в CSV помечены `CONFIG`).
- **сценарии**: simple-1..8 + tunnel-2..28 + dense (maze-A/B, room-A/B,
  rand-A/B/C/D) = 29 × 4 depth = **116 ячеек**.
- **ticks** 10000, **plan-budget** per-scenario, **threading** `--parallel 16 --threads 1`.
- **remote run id** `20260620T121502Z_80887`, **rc=0** (зелёный, schedule errors ≈ 0).

## Содержимое

| файл | что |
|---|---|
| `benchmark_results.csv` | плоский CSV benchmark.py, все 116 ячеек × 77 колонок |
| `per_scenario_csv/` | по-сценарные CSV (29 шт.) |
| `epibtx_depth_sweep.json` | агрегатор: cells + by_group + best_depth + производные метрики |
| `epibtx_depth_sweep_cells.csv` | одна строка на (depth, scenario) — все метрики + Δ-производные |
| `epibtx_depth_sweep_groups.csv` | одна строка на (group, depth) — агрегаты |
| `build.log` | лог сборки бинаря на сервере |
| `run.log` | stdout benchmark.py (build + `simulated X/116` + тайминги) |
| `out_json/` | **частичный** набор сырых `out_*.json` (10 шт., успели стянуться) |

> Полный набор `out_*.json` (~13 ГБ: rand 1500 агентов × 10000 тиков, по 40 МБ
> на файл) **на сервер НЕ тянулся** — pull прерван, т.к. при ~400 кБ/с занял бы
> часы, а все метрики уже сведены в CSV/JSON. `out_json/` — best-effort остаток.

## Главное (finished, главная метрика)

Best depth по `finished_total`: **dense / tunel / ALL → depth 4**, **simple → depth 3**.

| group | d3 | d4 | d5 | d6 | Δ4% | Δ5% | Δ6% |
|---|--:|--:|--:|--:|--:|--:|--:|
| simple | 812 | 811 | 757 | 717 | −0.1 | −6.8 | −11.7 |
| tunel | 4189 | **4413** | 4384 | 4149 | +5.4 | +4.7 | −1.0 |
| dense | 51491 | **51819** | 46102 | 26247 | +0.6 | −10.5 | −49.0 |
| ALL | 56492 | **57043** | 51243 | 31113 | +1.0 | −9.3 | −44.9 |

- **depth 4 — оптимум** (+1.0% ALL над дефолтным depth 3), сильнее всего на tunel (+5.4%).
- **depth 5/6 рушат dense**: solve_ms/call растёт 14→154 мс (d3→d6), солвер не
  укладывается в plan-budget → throughput коллапсирует. Особенно rand-A (−82% на d6)
  и rand-D (−77%). maze/rand-C, наоборот, любят глубину (rand-C best на d5 +7.9%).
- Регенерация: `python3 scripts/epibtx_depth_sweep.py --csv benchmark_results.csv --out /tmp/x`.
