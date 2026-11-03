# Dense-50 @10k: mode 2 v1 (lag=1, tail=full, leadw=1) vs mode 0 — −13.0%

2026-07-11. Команда: `run_remote.sh --scenario dense --planners EPIBTX --epibt-depth 3
--steps 10000 --parallel 64 --threads 1 --env-sweep LORR_EPIBTX_RESERVATION_MODE=0,2
--env-sweep LORR_EPIBTX_TICKTRUE_RELEASE_LAG=1`. CONFIG sched/exec/guid (TOPK_HG·BG /
PRIORITY_TPG / GG ENABLE), реальный pDelay, within-run пара. Сырьё:
`bench_results/tick_sipp_dense10k_v1_20260711/`.

| группа | mode 0 | mode 2 v1 | Δ% | errors 0→2 | solve_ms 0→2 |
|---|---:|---:|---:|---|---|
| simple Σ8 | 1 154 | 1 159 | +0.4% | 863→1 523 | 0.03→0.19 |
| tunnel Σ13 | 4 872 | 3 931 | −19.3% | 5 085→2 441 | 0.17→1.22 |
| maze Σ | 12 727 | 11 174 | −12.2% | 24 384→9 369 | 4.3→16.2 |
| room Σ | 20 119 | 19 578 | −2.7% | 1.95M→1.02M | 1.6→8.8 |
| rand Σ4 | 59 274 | 49 554 | −16.4% | 610k→564k | 5.7→29.0 |
| **ALL Σ50** | **98 146** | **85 396** | **−13.0%** | | |

mode0 total 98 146 ≈ якорь planning-14 (94 801, +3.5% — код уехал с 2026-06-29:
mask-51 и пр.; между-run уровень совпадает). solve_ms mode 2 ×4-6, но ≪ бюджетов —
не связывающее ограничение.

## Чтение

1. **Errors ≠ throughput.** mode 2 исполняется радикально чище (room −48% ошибок,
   maze −62%, tunnel −52%) и всё равно проигрывает: система живёт на оптимизме
   mode 0 (превышенные коммиты правятся per-tick retry executor'а + ре-солвом).
2. **Виновата W=1-семантика, не tick-гранулярность.** Треугольник на rand:
   mode 1 (uniform-Δ, W=окно) = нейтрал (iter1) / mode 2 (W=1 тик) = −16%.
   Единственная существенная разница на STEP-rand (фаза стёрта prediction'ом) —
   длительность W. Wait-варианты, в mode 0/1 разнесённые по окнам, в mode 2
   толпятся в первых тиках → конфликтуют → агенты деградируют в чистый W.
   Согласуется с tunnel-диагнозом (нет «подожди окно и поезжай»).
3. room почти не пострадал (−2.7%) при errors/2 — там плотность ошибок mode 0
   экстремальна (1.95M), чистое исполнение почти компенсирует потерю оптимизма.

## Следующий рычаг — LEADW (в прогоне)

`LORR_EPIBTX_TICKTRUE_LEADW_TICKS`: ведущие W как оконные ожидания (резервация +
staged-исполнение синхронно). LEADW=ac ≈ mode 1 + правда фазы + правда mid-op W +
lag. Свип 1,2,3,10 × dense @1k → победитель на 10k.
