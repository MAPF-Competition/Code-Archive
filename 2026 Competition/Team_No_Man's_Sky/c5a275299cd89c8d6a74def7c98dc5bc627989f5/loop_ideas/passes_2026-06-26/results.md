# Task B — solve_passes / single-pass research (2026-06-26, planning-6)

## Что разбираем (код-правда)
- **EPIBTX (plain, STEP/SYNC persistent path)** делает MULTI-PASS: `solve_passes` дефолт **4**
  (config.hpp:1746; коммент «1 (default)» УСТАРЕЛ — починен в этом PR), score-gated early-stop.
  `LORR_EPIBTX_SOLVE_PASSES=1` НЕ даёт single-pass при op_inherit=true (floor поднимает до 2).
- Новый флаг **`LORR_EPIBTX_SINGLE_PASS=1`** (этот PR, default-off, байт-в-байт): форсит РОВНО один
  `EPIBTX::solve()` + unbiased recompute, в обход floor. Затрагивает ТОЛЬКО plain EPIBTX.
- **EPIBTX_LNS** НЕ читает solve_passes; baseline = ОДИН `EPIBTX::solve()` (default,
  `LORR_LNS_DOUBLE_BASE=0`) + LNS-свипы. «Single baseline» УЖЕ дефолт. Единственный рычаг —
  `LORR_LNS_DOUBLE_BASE=1` (ДВА baseline-прохода). Т.е. для LNS тестим single (default) vs DOUBLE.

## B1: EPIBTX single_pass=0 (default 4-pass) vs =1 (true single) — STEP, small maps
`bench_results/passes_epibtx_small_run1/` (within-run A/B → дельта вне between-run шума).
| group | sp=0 (default) | sp=1 (single) | Δ | solveMs 0→1 | recursion 0→1 |
|---|---:|---:|---:|---|---|
| simple Σ8 | 827 | 725 | **−12.3%** | 0.3→0.3 | 15.6→5.3 |
| tunel Σ13 | 4174 | 3466 | **−17.0%** | 0.4→0.3 | 126.7→55.4 |
| dense Σ8 | 62013 | 50049 | **−19.3%** | 11.3→9.2 | 1729→499 |
| **ALL Σ29** | **67014** | **54240** | **−19.1%** | 3.4→2.7 | 538→164 |

**2-прогон (шум):** run1 ALL −19.1% / run2 −19.5% → среднее **−19.3%, разброс 0.4%** (dense −19.3/−19.9,
tunel −17.0/−14.7, simple −12.3/−12.4). Эффект СОЛИДЕН, вне шума. run2 `bench_results/passes_epibtx_small_run2/`.

**Вывод B1:** single_pass=1 **РУШИТ throughput −19%** (все классы −12÷19%) за КРОШЕЧНУЮ экономию
solve_ms (dense 11.3→9.2мс ≈ −18%). recursion падает 1729→499 (×3.5 меньше backtracking) — один проход
делает меньше работы, но даёт сильно ХУДШИЙ план. Multi-pass рефайн ДЁШЕВ (score-gated early-stop, +2мс)
и КРИТИЧЕН (+19% throughput). **single_pass НЕ окупается ни на одной карте. Дефолт (multi-pass) верен.**
Механизм: pass1 при op_inherit — warm-start-СМЕЩЁННЫЙ (inertia к прошлому плану); без unbiased
доп-проходов план не дорефайнивается под текущий тик → −19%.

## B2: EPIBTX_LNS double_base=0 (default single baseline) vs =1 (double) — SYNC, small
`bench_results/passes_lns_double_base_sync/` (within-run A/B).
| group | db=0 (default) | db=1 (double) | Δ | recursion 0→1 | lns_sweeps 0→1 |
|---|---:|---:|---:|---|---|
| simple Σ8 | 1190 | 1183 | −0.6% | 8.2→13.4 | 86155→86514 |
| tunel Σ13 | 5398 | 5385 | −0.2% | 61.5→105.5 | 25927→26018 |
| dense Σ8 | 76172 | 76128 | −0.1% | 408.8→639.1 | 1359→1380 |
| **ALL Σ29** | **82760** | **82696** | **−0.1%** | 142.6→227.3 | — |

**Вывод B2:** double_base **НЕЙТРАЛЕН (−0.1%, в шуме)**. Второй baseline `EPIBTX::solve()` перед
LNS-свипами ИЗБЫТОЧЕН — свипы и так рефайнят из одного baseline. recursion растёт (×1.5 backtracking)
но throughput плоский = впустую сожжённый компьют. Дефолт (single baseline) ВЕРЕН. Генерализуется на
STEP (там baseline ещё меньшая доля непрерывного async-спиннинга → ещё нейтральнее). dense db=0 76172 ≈
depth-sweep LNS·SYNC·d3 75740 (кросс-чек). **LNS baseline-проходы НЕ влияют сверх дефолтного 1.**

## Вывод по solve_passes (для финала)
**single-pass УСКОРЯЕТ solve незначительно, но РУШИТ throughput → НЕ окупается нигде:**
- **EPIBTX multi-pass (default 4, gated):** убрать до 1 прохода = −19% throughput (small) за ~18%
  экономии solve_ms (dense 11→9мс). Рефайн дёшев (early-stop) и критичен. Дефолт верен.
- **EPIBTX_LNS baseline:** уже single (default); добавить второй = нейтрал (−0.1%). LNS-свипы — основной
  рефайн, baseline-passes не двигают счёт.
- **Speedup vs throughput:** экономия solve_ms мизерна (passes early-stop'ятся на сошедшихся картах);
  throughput-цена огромна (EPIBTX −19%). Для budget-bound LNS solve_ms вообще не released (выжигает
  budget). → single-pass бессмысленен: ни throughput, ни (для LNS) реального speedup.
- **fulfill (B3, `bench_results/passes_epibtx_fulfill/`):** single_pass бьёт МЕНЬШЕ (navigation-limited):
  fulfill-A −6.0% (19935→18732, solve 97→51мс ~2×), fulfill-B +1.4% нейтрал (30052→30487, solve 43→25).
  Шкала вреда = coordination-limited: small dense −19% ≫ fulfill-A −6% ≫ fulfill-B нейтрал. Окупается
  (speed без потери) ТОЛЬКО fulfill-B. **Общий вердикт: НЕ окупается; дефолт multi-pass верен.**
