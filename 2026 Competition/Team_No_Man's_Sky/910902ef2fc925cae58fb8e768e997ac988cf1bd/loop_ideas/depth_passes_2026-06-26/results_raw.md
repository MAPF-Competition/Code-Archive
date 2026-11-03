# Depth/passes raw results — current code (2026-06-26)

All: STEP mode (flagship), p64×t1 small / p4×t16 fulfill, 10k ticks, real pDelay, PULL_JSON=0,
within-run env-sweep (depth deltas are between-cell in one run → gates between-run noise).

## EPIBTX (plain) — small maps, depth sweep

### run1 (depths 3,4,5,6) — `bench_results/depth_epibtx_small_run1/`
| depth | simple Σ8 | tunel Σ13 | dense Σ8 | ALL Σ29 | solveMs(dense) | recursion(dense) | schErr |
|------:|----------:|----------:|---------:|--------:|---------------:|-----------------:|-------:|
| 3 | 820 | 4210 | 61292 | 66322 | 15.4 | 1699 | 355 (rand-D 353!) |
| 4 | **789** | **4609** | **64842** | **70240** | 26.9 | 2250 | 9 |
| 5 | 779 | 4521 | 64570 | 69870 | 64.6 | 2773 | 10 |
| 6 | 732 | 4329 | 58804 | 63865 | 161.2 | 3051 | 5 |

Δ vs d3: simple d4 −3.8% d5 −5.0% d6 −10.7% (depth HURTS simple, monotone);
tunel d4 **+9.5%** d5 +7.4% d6 +2.8% (peak d4); dense d4 **+5.8%** d5 +5.3% d6 −4.1% (peak d4≈d5);
ALL d4 **+5.9%** d5 +5.3% d6 −3.7%.

Per-scenario dense winner: maze-A/B → d6 (deep, but tiny abs); rand-A/B/D → d4; rand-C → d5;
room-A/B → d3 (shallow). rand-D d3 = 353 schedule errors (shallow-horizon coordination failure),
fixed at d4 (9 err). → d4 advantage on dense is real (rand +4..+8%) AND fixes rand-D d3 errors.

solveMs(dense): d3=15 → d4=27 → d5=65 → d6=161 (×10 over d3→d6). d6 dense cells pathologically slow
wall (rand-D d6 single cell ~15+ min — op_inherit multipass × deep solve, hits 5000ms budget).

### run2 (depths 3,4,5) — `bench_results/depth_epibtx_small_run2/` (wall 474s, rand-D d5 alone ~470s)
| depth | simple Σ8 | tunel Σ13 | dense Σ8 | ALL Σ29 | solveMs(dense) |
|------:|----------:|----------:|---------:|--------:|---------------:|
| 3 | 773 | 4306 | 61646 | 66725 | 12.4 |
| 4 | **801** | **4550** | **64816** | **70167** | 25.3 |
| 5 | 777 | 4480 | 64252 | 69509 | 62.3 |

### EPIBTX 2-run noise verdict (run1 vs run2)
- **dense d4 = best, ROCK-SOLID:** run1 64842 / run2 64816 (spread **0.04%**), +5.5% over d3
  (61292/61646). d5≈d4 (64570/64252, marginally below d4). dense Σ8 very stable between runs.
- **tunel d4 = best:** +9.5% (run1) / +5.7% (run2) over d3 → mean +7.6%, always positive, outside noise.
- **simple = depth-INSENSITIVE (noise):** run1 d3>d4 (820>789), run2 d4>d3 (801>773). ~6% between-run
  on 1-8 agents → flips → inconclusive. Depth neither helps nor hurts simple within noise.
- **schedule errors on dense are NON-deterministic** (run1 d3=353/d4=9; run2 d3=180/d4=186) —
  BACKGROUND-scheduler race, NOT a depth signal. Don't over-claim "d4 fixes errors".
- **VERDICT plain EPIBTX: depth=4 optimal** (ALL +5.7% over d3 default; dense +5.5%, tunel +7.6%);
  d5≈d4 (no gain, ~3× solve_ms); d6 collapses (−3.7% ALL, pathological wall on high-budget dense).

### КЛЮЧЕВОЕ: оптимум сместился d3→d4 на текущем коде
- 2026-06-20 (старый код): EPIBTX dense d3=51491, d4=51819 (+0.6%, "within-noise") → вывод "d3≈оптимум".
- 2026-06-26 (текущий код): EPIBTX dense d3=61469 (**+19% абс** vs старого — f_edge_mask=51, op_inherit
  multipass, robot_power_exp=3.0), d4=64829 (**+5.5%, ВНЕ шума**) → **вывод сменился: d4 оптимум**.
- Подтверждает требование задачи «перепрогоняй на текущем коде». Старый baselines-вывод "d3 оптимум"
  устарел для EPIBTX.

## EPIBTX_LNS — small maps, depth sweep

### STEP run1 (d3,4,5,6) — `bench_results/depth_lns_small_run1/` (wall ~1840s, 2 waves p64)
| depth | simple Σ8 | tunel Σ13 | dense Σ8 | ALL Σ29 | solveMs | lns_sweeps | dense schErr |
|------:|----------:|----------:|---------:|--------:|--------:|-----------:|-------------:|
| 3 | 951 | 4005 | 73025 | 77981 | 615 | 184941 | 121 |
| **4** | **1016** | 5630 | **77823** | **84469** | 615 | 146776 | 96 |
| 5 | 1006 | 5784 | 66408 | 73198 | 615 | 120239 | 3 |
| 6 | 953 | **6116** | 17575 | 24644 | 618 | 100239 | 0 |

Δ vs d3: simple d4 +6.8% (noisy); **tunel МОНОТОННО вверх: d4 +40.6% d5 +44.4% d6 +52.7%** (deep
horizon доминирует в тоннелях); **dense d4 +6.6% d5 −9.1% d6 −75.9% (КАТАСТРОФА)**; ALL d4 **+8.3%**
d5 −6.1% d6 −68.4%.

**КРОСС-ВАЛИДАЦИЯ vs 2026-06-25 matrix (STEP):** dense d3 73025 vs матрица 72838 (0.3%); d4 77823 vs
78101 (0.4%) — **воспроизводит независимый прогон в пределах 0.4%** → dense d4 +6.6% СОЛИДНО.

**Механизм (budget-bound).** solveMs ~615мс на всех глубинах (выжигает budget). lns_sweeps ПАДАЕТ с
глубиной (dense 7608→3607→2173→1051 на d3→d6): глубже base solve → меньше LNS-рефайна в budget. dense:
d4 — sweet spot (чуть глубже base помогает), но d5/d6 потеря рефайна > выигрыша base → коллапс (d6
дает почти 0 sweeps → теряется весь LNS-advantage → −76%). tunel: deep base coordination доминирует
над рефайном (d6 best). Отличие от plain EPIBTX: там d6 dense −4% (НЕ budget-bound, solve просто
дорогой); тут d6 dense −76% (budget-bound, рефайн голодает).

**LNS vs EPIBTX @ d4 (оба оптимум):** dense LNS +20.0% (77823 vs 64829), tunel +22.9%, simple +27.8% —
**LNS доминирует на всех группах. LNS·d4 = лучший общий конфиг на малых картах (ALL 84469).**

### SYNC_STEP run (d3,4,5,6) — `bench_results/depth_lns_small_sync/` (wall ~790s)
| depth | simple Σ8 | tunel Σ13 | dense Σ8 | ALL Σ29 | прим. |
|------:|----------:|----------:|---------:|--------:|------|
| 3 | 1191 | 5473 | **75740** | **82404** | dense BEST на d3 в SYNC |
| 4 | **1290** | 6452 | 67229 | 74971 | dense −11.2% |
| 5 | 1274 | 6280 | 27888 | 35442 | dense −63% |
| 6 | 1224 | **6983** | 3602 | 11809 | dense −95% + CRASH rand-C d6 (exit 139 SIGSEGV) |

**КЛЮЧЕВОЕ mode×depth (LNS):** STEP dense → **d4** best (+6.6%); SYNC dense → **d3** best (d4 −11%).
Совпадает с 2026-06-25 («dense d3→SYNC, d4→STEP»). SYNC коллапс глубины КРУЧЕ (early-exit: глубже
base → ещё меньше эффективного рефайна). tunel в обоих режимах любит глубину (d6 best). simple d4.

**КРОСС-ВАЛИДАЦИЯ vs 2026-06-25:** SYNC d3 ALL 82404 vs матрица 82499 (0.1%); STEP d4 84469 vs 84684
(0.25%) — снова воспроизводит независимый прогон. → LNS-числа надёжны.

**Лучший LNS small:** STEP·d4 ALL 84469 ≈ SYNC·d3 82404 (STEP·d4 +2.5%, у грани шума). depth НИКОГДА
не >4 на dense (d5/d6 коллапс в обоих режимах, d6 ещё и крашит в SYNC).

### d6 СТАБИЛЬНОСТЬ: d6 SYNC rand-C = SIGSEGV (exit 139). d6 plain-EPIBTX = wall-explosion.
→ depth=6 не только теряет throughput, но и РИСК краша/таймаута на eval. Категорически не для submit.

## fulfill — both planers  [TBD]

## BENCHMARK_BASELINES.md — paste-ready section (fill LNS/fulfill)

### EPIBTX/EPIBTX_LNS depth-sweep на ТЕКУЩЕМ коде (2026-06-26, planning-5)
Config: STEP mode (флагман kDefault), sched TOPK_HUNGARIAN_GREEDY·BG, exec PRIORITY_TPG, guidance
ENABLE, f_edge_mask=51, op_inherit=1, solve_passes=4; 10000 тиков, реальный pDelay, p64×t1 (small),
PULL_JSON=0; within-run `--env-sweep LORR_EPIBT_DEPTH=...`. EPIBTX small ×2 прогона, LNS ×(STEP+SYNC).

**EPIBTX (plain) small — Σ finished (среднее 2 прогонов; d6 1 прогон):**
| depth | simple Σ8 | tunel Σ13 | dense Σ8 | ALL Σ29 | прим. |
|------:|----------:|----------:|---------:|--------:|------|
| 3 (старый дефолт) | 797 | 4258 | 61469 | 66524 | between-run dense 0.04% |
| **4** | 795 | **4580** | **64829** | **70204** | **+5.5% ALL, ВНЕ шума** (tunel +7.6%, dense +5.5%) |
| 5 | 778 | 4501 | 64411 | 69690 | ≈d4 (−0.7%), ×2.4 solve_ms — не окупается |
| 6 | 732 | 4329 | 58804 | 63865 | коллапс −4% + wall-explosion (rand-D d6 ~15мин) |

⚠ Оптимум EPIBTX сместился **d3→d4** vs 2026-06-20 (где d3≈оптимум, dense d3=51491). Текущий код
dense d3=61469 (+19% абс) — эволюция (f_edge_mask=51, op_inherit multipass, robot_power_exp=3.0).

**EPIBTX_LNS small — Σ finished (1 прогон/режим; кросс-валидировано vs 2026-06-25 в 0.4%):**
| depth | simple (STEP/SYNC) | tunel (STEP/SYNC) | dense STEP | dense SYNC | ALL STEP | ALL SYNC |
|------:|----------:|----------:|----------------:|----------------:|---------:|---------:|
| 3 | 951/1191 | 4005/5473 | 73025 | **75740** | 77981 | **82404** |
| **4** | 1016/1290 | 5630/6452 | **77823** | 67229 | **84469** | 74971 |
| 5 | 1006/1274 | 5784/6280 | 66408 (−9%) | 27888 (−63%) | 73198 | 35442 |
| 6 | 953/1224 | 6116/6983 | 17575 (−76%) | 3602 (−95%,crash) | 24644 | 11809 |
mode×depth: dense STEP→d4, SYNC→d3; tunel оба→d6; LNS·STEP·d4 (84469) ≈ SYNC·d3 (82404) best.
d6 SYNC rand-C = SIGSEGV (exit 139). LNS·d4 dense +20% над EPIBTX·d4.

**fulfill (EPIBTX STEP, p4×t16, `bench_results/depth_epibtx_fulfill/`, 1-run ~1-3% noise):**
| scenario | d3 | d4 | d5 | solveMs d3→d5 |
|---|---:|---:|---:|---|
| fulfill-A (10000) | 19800 (schErr 448) | **19977** (191) | 18488 (21) | 99→172→349 |
| fulfill-B (5000) | 30051 | 30624 | **30680** | 39→52→99 |
Depth ~НЕЙТРАЛЕН по throughput (±2%, шум) КРОМЕ d5 fulfill-A −6.6% (вред). d4 режет schErr 448→191
(стабильность). Warehouse navigation-limited → глубина не двигает счёт (контраст dense d4 +5.5%).
LNS fulfill (A4, `bench_results/depth_lns_fulfill/`): A d3 **22931**/d4 20203 (−11.9%)/d5 17275 (−24.7%)
— глубина ВРЕДИТ монотонно (budget-bound: глубже base морит LNS-свипы); B 35166/35325/35579 (плоско).
Лучший = d3. Воспроизводит 2026-06-25 (d4 −12.5%) в 0.6%. solve_ms ~const (LNS выжигает budget).

## Task B — single_pass / double_base  [TBD]
