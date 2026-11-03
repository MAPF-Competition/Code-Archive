# EPIBTX solve_passes / single-pass — ресёрч (2026-06-26, planning-6)

> **Вопрос.** EPIBTX делает несколько проходов `solve()` по всем агентам (multi-pass). Окупается ли
> ОДИН проход (`solve_passes=1`)? Ускоряет ли (solve_ms) и как бьёт по throughput, для каких карт.

## 1. Что в коде (источник истины)
- **EPIBTX (plain), STEP/SYNC persistent path** (`planner_dispatch.cpp:799-818`): multi-pass цикл.
  `solve_passes` дефолт **4** (config.hpp:1746; коммент «1 (default)» был СТАРЫЙ — починен в этом PR).
  pass1 (warm-start-biased при op_inherit) → unbiased recompute → до 3 доп-проходов со score-gated
  early-stop. **`LORR_EPIBTX_SOLVE_PASSES=1` НЕ даёт single-pass** при op_inherit=true: floor
  поднимает до 2 («warm-start нужен unbiased проход»).
- **Новый флаг `LORR_EPIBTX_SINGLE_PASS=1`** (этот PR, default-off, байт-в-байт): форсит РОВНО один
  `EPIBTX::solve()` + recompute, обходя floor. Затрагивает ТОЛЬКО plain EPIBTX (LNS-путь цикл не использует;
  PlannerMode::DEFAULT и так single).
- **EPIBTX_LNS** НЕ читает solve_passes (`planner_dispatch.cpp:794`). baseline = ОДИН `EPIBTX::solve()`
  (epibtx_lns.cpp:297) + LNS destroy/repair свипы. Второй baseline только при `LORR_LNS_DOUBLE_BASE=1`
  (default off). Т.е. **LNS baseline УЖЕ single-pass по дефолту** — тестируем single (default) vs DOUBLE.

## 2. Конфиг
STEP флагман (EPIBTX) / SYNC (LNS, рекоменд. малых карт); sched/exec/guidance = CONFIG; 10000 тиков,
реальный pDelay, p64×t1 (small) / p4×t16 (fulfill), PULL_JSON=0; within-run A/B через env-sweep.

## 3. Результаты

### 3.1 EPIBTX: single_pass=0 (default 4-pass) vs =1 (true single) — STEP, small (×2 прогона)
| group | sp=0 (default) | sp=1 (single) | Δ (среднее 2 run) | solve_ms 0→1 | recursion 0→1 |
|---|---:|---:|---:|---|---|
| simple Σ8 | 827/824 | 725/722 | **−12.4%** | 0.3→0.3 | 16→6 |
| tunel Σ13 | 4174/4252 | 3466/3625 | **−15.9%** | 0.4→0.3 | 127→56 |
| maze-A/B+room-A/B+rand-A/B/C/D Σ8 | 62013/62165 | 50049/49799 | **−19.6%** | 11.3→9.2 | 1729→499 |
| **ALL Σ29** | 67014/67241 | 54240/54146 | **−19.3%** (разброс 0.4%) | 3.4→2.7 | 538→164 |

**single_pass=1 РУШИТ throughput −19.3%** (вне шума, 2 прогона, within-run A/B) за КРОШЕЧНУЮ экономию
solve_ms (maze-A/B+room-A/B+rand-A/B/C/D 11.3→9.2мс ≈ −18%). recursion ×3.5 меньше (1729→499) — один проход делает меньше
backtracking, но даёт сильно ХУДШИЙ план. Multi-pass рефайн **дёшев** (score-gated early-stop, +~2мс)
и **критичен** (+19% throughput). Механизм: при op_inherit pass1 СМЕЩЁН (inertia к прошлому плану);
без unbiased доп-проходов план не дорефайнивается под текущий тик.

### 3.2 EPIBTX_LNS: double_base=0 (default single) vs =1 (double baseline) — SYNC, small
| group | db=0 (default) | db=1 (double) | Δ | recursion 0→1 |
|---|---:|---:|---:|---|
| maze-A/B+room-A/B+rand-A/B/C/D Σ8 | 76172 | 76128 | **−0.1%** | 408→639 |
| **ALL Σ29** | 82760 | 82696 | **−0.1%** (в шуме) | 142→227 |

Второй baseline ИЗБЫТОЧЕН: LNS-свипы и так рефайнят из одного baseline. recursion растёт (×1.5
backtracking) при плоском throughput = впустую сожжённый компьют. **Дефолт (single baseline) верен;
baseline-проходы LNS не двигают счёт сверх 1.** Генерализуется на STEP (там baseline — ещё меньшая
доля непрерывного async-спиннинга).

### 3.3 fulfill (warehouse) — EPIBTX single_pass=0 vs =1, p4×t16 (1-run ~1-3% noise)
`bench_results/passes_epibtx_fulfill/`.
| scenario | sp=0 (default) | sp=1 (single) | Δ | solve_ms 0→1 | schErr 0→1 |
|---|---:|---:|---:|---|---|
| fulfill-A (10000) | 19935 | 18732 | **−6.0%** | 97→51 (~2× faster) | 425→322 |
| fulfill-B (5000) | 30052 | 30487 | **+1.4%** (в шуме = нейтрал) | 43→25 | 0→0 |

**На fulfill single_pass бьёт МЕНЬШЕ, чем на малых** (A −6% vs small maze-A/B+room-A/B+rand-A/B/C/D −19%; B нейтрал). Warehouse
navigation-limited → multi-pass рефайн менее важен (как и depth был нейтрален на fulfill). single_pass
~2× ускоряет solve на fulfill (97→51 / 43→25мс). Окупается (speed без потери throughput) ТОЛЬКО на
fulfill-B (нейтрал +1.4%); fulfill-A теряет −6%.

## 4. Вывод по solve_passes / single-pass
**Ускоряет ли solve:** да (single_pass делает меньше backtracking) — но величина зависит от карты и от
budget-bound vs нет:
- plain EPIBTX small: solve_ms maze-A/B+room-A/B+rand-A/B/C/D 11→9мс (~18%, мало — passes early-stop'ятся на сошедшихся картах).
- plain EPIBTX fulfill: solve_ms ~2× (A 97→51, B 43→25мс) — на warehouse multi-pass реально дороже.
- EPIBTX_LNS: solve_ms НЕ released (budget-bound, всегда выжигает весь budget) → speedup = 0.

**Как бьёт по throughput / окупается ли — ПО КАРТАМ:**
| класс | single_pass Δ throughput | вердикт |
|---|---|---|
| small simple/tunel/maze-A/B+room-A/B+rand-A/B/C/D | **−12÷19%** (ALL −19.3%, 2 прогона) | катастрофа, НЕ окупается |
| fulfill-A (10000) | −6.0% | теряет, НЕ окупается |
| fulfill-B (5000) | +1.4% (нейтрал, в шуме) | единственная карта где «бесплатно» + 2× solve speedup |
| EPIBTX_LNS (double_base) | −0.1% (baseline уже single) | n/a — LNS уже single baseline |

**ИТОГ: single_pass НЕ окупается.** Multi-pass рефайн дёшев (gated early-stop) и критичен на
coordination-limited картах (small −19%). Чем плотнее координация — тем больше вреда от single-pass
(small maze-A/B+room-A/B+rand-A/B/C/D −19% ≫ fulfill-A −6% ≫ fulfill-B нейтрал, шкала = navigation- vs coordination-limited).
Speedup (~2× на fulfill) реален, но throughput-цена его перевешивает везде кроме fulfill-B (где нейтрал).
LNS вообще не выигрывает в speed (budget-bound). **Дефолт multi-pass (4, gated) — ВЕРНЫЙ;** флаг
`LORR_EPIBTX_SINGLE_PASS` остаётся default-off research-рычагом (доказали: включать не надо). Стале-коммент
`solve_passes` «1 (default)» (config.hpp:730) починен на «4».
