# iter4 — PEPIBTX_LNS: objective + LNS. Результаты/прогресс

Тест-протокол (план §0, ИСПРАВЛЕН): rand-C, `--threads 12 --parallel 3 --steps 10000`,
`PULL_JSON=0`. **Реплики — через дублирование `--planners` (×3), НЕ `--scenarios`** —
`_resolve_scenarios` дедуплицирует сценарии (benchmark.py:2635), так что
`--scenarios rand-C rand-C rand-C` даёт 1 прогон. План §0 ошибался; фактический
способ 3-реплик — `--planners PEPIBTX_LNS PEPIBTX_LNS PEPIBTX_LNS`. A/B-арм —
через `--env-sweep FLAG=...` (тег ячейки получает суффикс `flag=val`).

Baseline (iter3 §0): EPIBTX_LNS single ~24800 (SYNC 24688); PEPIBTX_LNS default
SYNC ~14276; PEPIBTX_LNS full_solve ~17959; STEP-portfolio best-of-12 ~24810.

---

## B0 — run_portfolio → independent full solve (own dp). РЕАЛИЗОВАНО.
`pepibtx_lns.cpp::run_portfolio`. Корень отставания PEPIBTX_LNS от single найден
по коду (НЕ диспатч — SYNC vs STEP даёт ~0.5% на EPIBTX_LNS single 24688 vs 24800;
async_step-комментарий про «−26% dispatch» вводил в заблуждение). Реальная причина
была ВНУТРИ run_portfolio: либо слабый `parallel_solve`-от-WWW (mode 0), либо
shared-dp от единственного main (mode 1). Порт проверенного приёма из
`async_step_planner.cpp` (STEP-portfolio, 24810): N независимых полных
`EPIBTX_LNS::solve(seed)`, КАЖДЫЙ строит свой dp (3-arg ctor), best-of-N.

Флаг `LORR_PEPIBTX_PORTFOLIO_MODE` (default **2**):
- 0 — legacy parallel_solve + shared dp (= прежний default, байт-в-байт).
- 1 — full_solve + shared dp (= прежний LORR_PEPIBTX_FULL_SOLVE).
- 2 — full_solve + own dp (NEW DEFAULT; main не аллоцируется → нет серийного T_dp).
Старый `LORR_PEPIBTX_FULL_SOLVE` ретайрнут (нет ссылок в коде/скриптах).

A/B (rand-C, sweep MODE=0,1,2, ×3 реплики): **<ОЖИДАЕТСЯ>**
| mode | finished (avg 3) | vs single 24800 |
|---|---|---|
| 0 (legacy) | _ | _ |
| 1 (shared dp) | _ | _ |
| 2 (own dp, NEW) | _ | _ |

---

## B1 — random revisit per portfolio-instance. РЕАЛИЗОВАНО (default-off).
`epibtx_lns.cpp`: `LORR_EPIBTX_LNS_RAND_REVISIT=lo,hi`. Каждый `solve()`/
`parallel_solve()` семплит `effective_revisit_ ∈ [lo,hi]` из своего rnd; try_build
использует его вместо `config.planner.epibt.revisit` (=10). Разные инстансы
portfolio → разные глубины распутки заторов → разнообразие best-of-N. Не задан →
`effective_revisit_=0` → fallback на config (rnd НЕ трогается → байт-в-байт).

Статус A/B: pending (после B0).

---

## B2 — стохастический prune push-chain. РЕАЛИЗОВАНО (default-off).
`epibtx_lns.cpp::try_build`: `LORR_EPIBTX_LNS_PRUNE_PROB=p` (p∈(0,1)). С шансом p
пропустить вытеснение блокера (continue на след. op) перед `remove_path(to_r)`.
Дешевле обход → больше LNS-итераций; разные инстансы рубят разные ветки →
разнообразие. p<=0/не задан → guard short-circuit, rnd не трогается → байт-в-байт.

Статус A/B: pending (после B0). Sweep p∈{0.05,0.1,0.2}.

---

## A5 — диагностика score↔throughput. УЖЕ ОТУЛЕНО (iter2/iter3).
`epibtx_snapshot_bench.py --metrics` печатает throughput-correlated metric battery
(old_score, motion_ratio_free, goal_arrival_count/credit, path_progress_forward,
proximity_weighted_progress, spin_share, …); `epibtx_metric_correlation.py` считает
Spearman/Pearson каждой метрики vs numTaskFinished. iter3-вывод: one-step endpoint
score СЛАБО коррелирует с throughput → ветка A (objective-reshape) рискованна,
ветка B (LNS exploration diversity) выше по EV. Поэтому приоритет: B-кнобы.

---

## Очередь (по EV)
1. B0 verify (этот прогон) → честный baseline.
2. B1 rand-revisit A/B (sweep lo,hi).
3. B2 prune A/B (sweep p).
4. При плато B — A2 arrive / A3 near-goal (update_score:1187 / power:2129) + offline A5-корреляция.
