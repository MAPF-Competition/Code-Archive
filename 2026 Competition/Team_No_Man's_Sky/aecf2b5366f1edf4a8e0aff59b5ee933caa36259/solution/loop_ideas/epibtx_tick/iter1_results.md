# iter1 — per-tick reservation в EPIBTX: РЕЗУЛЬТАТЫ A/B (2026-06-21)

Режим `reservation_mode` (0=per-depth флагман, 1=per-tick) в EPIBTX, within-run A/B
через `--env-sweep LORR_EPIBTX_RESERVATION_MODE=0,1` на simple/tunel/dense, p16×t1, 10k.
mode 0 = baseline (byte-identical, correctness-gate).

## Прогон A (guidance DISABLE) — `bench_results/epibtx_tick_iter1_20260621/`
Команда: `... --planners EPIBTX --guidances DISABLE --env-sweep LORR_EPIBTX_RESERVATION_MODE=0,1`

| group | mode0 (depth) | mode1 (tick) | Δ | Δ% |
|---|---:|---:|---:|---:|
| simple Σ8 | 793 | 783 | −10 | −1.3% |
| tunel Σ13 | 4164 | 4178 | +14 | +0.3% |
| dense Σ8 | 43092 | 43029 | −63 | −0.1% |
| **ALL Σ29** | **48049** | **47990** | −59 | **−0.1%** |

**Вердикт (DISABLE): per-tick NEUTRAL** — все группы в пределах ~2.5% шума. Δ dense
тащит maze-B (−27.9%, известная ±7-14% ячейка); без maze-B dense +0.4%. Tick РАБОТАЛ
(rand-C solve_ms 28.7→32.3, wall 197→209s — больше reservation-таблица), значит это
честный нейтрал, а не no-op.

## ⚠ Находка: документация врёт про guidance CONFIG
- kDefault guidance = **ENABLE** (config.hpp:1782), НЕ DISABLE.
- `/test` skill и run_remote.md называют флагман "guidance DISABLE" — НЕВЕРНО (CONFIG=ENABLE).
- depth-sweep baseline "dense 51491" имел ярлык "guidance DISABLE (= флагман CONFIG)" —
  противоречие; "= флагман CONFIG" = ENABLE → 51491 это ENABLE.
- Мой прогон A явно передал `--guidances DISABLE` → dense mode0=43092 (−16% vs 51491).
  Это НЕ регрессия и НЕ мой баг — это guidance ENABLE(+16% dense) vs DISABLE.
- Подтверждено: 5aecb577 (DHM anticipatory) и hm_congestion_lambda default 0.0 → byte-identical;
  mode0 byte-identical by construction; simple/tunel mode0 ≈ baseline (только dense сдвинут guidance'ом).

## Прогон B (guidance CONFIG=ENABLE = настоящий флагман) — `bench_results/epibtx_tick_iter1_enable_20260621/`
Команда: `... --planners EPIBTX --env-sweep LORR_EPIBTX_RESERVATION_MODE=0,1` (без --guidances → CONFIG=ENABLE).

**run1 (single):**
| group | mode0 (depth) | mode1 (tick) | Δ% |
|---|---:|---:|---:|
| simple Σ8 | 809 | 810 | +0.1% |
| tunel Σ13 | 3937 | 4241 | **+7.7%** |
| dense Σ8 | 52065 | 52483 | +0.8% |
| ALL Σ29 | 56811 | 57534 | +1.3% |

**Correctness-gate ✓:** mode0 dense=52065 ≈ depth-sweep 51491 (+1.1%), simple 809≈812, ALL 56811≈56492.
→ guidance-гипотеза ПОДТВЕРЖДЕНА (−16% в прогоне A = guidance DISABLE, НЕ регрессия), mode0 byte-identical.

**Сигнал tunel +7.7%** — но раздут одной ячейкой tunnel-24 (mode0=95 near-deadlock → mode1=268, +182%);
в прогоне A (DISABLE) tunnel-24 был 271/271 норм. Без tunnel-24 tunel ≈ +3.4%. dense +0.8% в шуме.
→ Нужен 3-run median (BG-scheduler недетерминирован). Прогоны 2,3 ниже.

**3-RUN MEDIAN (run1/run2/run3, per-cell median → group sum)** — `bench_results/epibtx_tick_iter1_enable_20260621/run{1,2,3}/`:

| group | mode0 depth | mode1 tick | Δ% |
|---|---:|---:|---:|
| simple Σ8 | 818 | 812 | −0.7% |
| tunel Σ13 | 4178 | 4166 | −0.3% |
| dense Σ8 | 51968 | 52248 | +0.5% |
| **ALL Σ29** | **56964** | **57226** | **+0.5%** |

**ВЕРДИКТ: per-tick reservation НЕЙТРАЛЕН** (+0.5% ALL, все группы в ±0.7% — внутри ~2.5% шума).
run1 «tunel +7.7%» = аномалия одной ячейки tunnel-24 (mode0 [95,268,268] — один near-deadlock,
median=268 → 0%). dense +0.5% (главная метрика, max выборка) — самый стабильный сигнал, нейтрал.
mode0 dense median 51968 ≈ baseline 51491 → byte-identical correctness-gate ПРОЙДЕН.

## Итог
op-pool tick fork (вариант 2 TODO) = **нейтрал на simple/tunel/dense**, на обоих guidance (DISABLE и
ENABLE), 3-run median. Granularity резервации НЕ рычаг throughput — фикс. op-pool не может
эксплуатировать освобождённые tick-слоты, а safe over-reservation (prev на всём окне) убивает streaming.
Фича корректна, reversible, default-off (foundation для A*-fork). Оставлена выключенной.
**Следующий рычаг = A*-fork (вариант 1 TODO)**: per-agent поиск пути (SIPP-стиль) в per-tick
reservation table вместо op-pool — единственное, что снимает op-pool-ограничение. Большой отдельный
планер, payoff неясен (op-pool нейтрал намекает, но A* меняет и гибкость ходов, не только granularity).

## Почему tick нейтрален (анализ)
Гипотеза TODO: per-tick пускает поток через bottleneck в разные тики → больше параллелизма.
Не материализовалось в throughput, т.к.:
- **over-reservation** (Δ_d=action_cost на всех d — safe против ActionModel sweep-collision;
  EPIBTX_TICK откатывал сокращение Δ_0 = −40%) держит prev на всём окне → убивает streaming.
- **op-pool** ограничивает: даже если tick освобождает слоты, кандидаты-ходы из фикс. пула
  не могут это эксплуатировать. Это ровно то, на что указывал TODO: новизна = A*-перебор
  (вариант 1), не ограниченный op-pool. op-pool fork (вариант 2) = нейтрал.

## Next
- A*-fork (TODO вариант 1): отдельный больший планер, поиск пути в per-tick reservation table.
  Высокий effort, payoff неясен (op-pool нейтрал намекает, что granularity не рычаг).
- Фикс доков guidance (CONFIG=ENABLE, не DISABLE) в /test skill + run_remote.md.
