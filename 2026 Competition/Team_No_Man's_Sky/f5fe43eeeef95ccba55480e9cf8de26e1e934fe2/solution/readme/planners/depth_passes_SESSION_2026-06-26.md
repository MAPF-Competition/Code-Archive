# Сессия 2026-06-26 — EPIBT depth-sweep + solve_passes (сводка всех результатов)

Консолидированный отчёт сессии. Детали: [`epibt_depth_research_2026-06-26.md`](epibt_depth_research_2026-06-26.md)
(depth) + [`epibtx_solve_passes_2026-06-26.md`](epibtx_solve_passes_2026-06-26.md) (passes).
Ветки/PR: depth = `planning-5` PR #6; single-pass = `planning-6` PR #7. Архивы `bench_results/{depth,passes}_*/`.

Конфиг всех прогонов: STEP-флагман (kDefault) если не указано иначе, sched TOPK_HUNGARIAN_GREEDY·BG,
exec PRIORITY_TPG, guidance ENABLE, f_edge_mask=51, op_inherit=1; 10000 тиков, реальный pDelay,
p64×t1 (small) / p4×t16 (fulfill), PULL_JSON=0, within-run env-sweep. Все числа = `finished`,
перепроверены перепарсингом CSV.

---

## 1. DEPTH — EPIBTX (plain), малые карты (2 прогона, STEP)
| depth | simple Σ8 | tunel Σ13 | maze-A/B+room-A/B+rand-A/B/C/D Σ8 | ALL Σ29 | solve_ms maze-A/B+room-A/B+rand-A/B/C/D | Δ vs d3 |
|---|--:|--:|--:|--:|--:|--:|
| 3 | 797 | 4258 | 61469 | 66524 | 14 | — |
| **4** | 795 | **4580** | **64829** | **70204** | 26 | **+5.5%** |
| 5 | 778 | 4501 | 64411 | 69690 | 63 | +4.8% |
| 6 | 732 | 4329 | 58804 | 63865 | 161 | −4.0% |

between-run разброс: maze-A/B+room-A/B+rand-A/B/C/D d4 = 64842/64816 (**0.04%**). **d4 оптимум** (maze-A/B+room-A/B+rand-A/B/C/D +5.5%, tunel +7.6%, вне шума).
simple нечувствителен (шум). d5≈d4 но ×2.4 solve. d6 коллапс + wall-explosion.

## 2. DEPTH — EPIBTX_LNS (флагман), малые карты (STEP + SYNC)
| depth | maze-A/B+room-A/B+rand-A/B/C/D STEP | maze-A/B+room-A/B+rand-A/B/C/D SYNC | ALL STEP | ALL SYNC | tunel STEP/SYNC |
|---|--:|--:|--:|--:|--:|
| 3 | 73025 | **75740** | 77981 | **82404** | 4005/5473 |
| **4** | **77823** | 67229 | **84469** | 74971 | 5630/6452 |
| 5 | 66408 | 27888 | 73198 | 35442 | 5784/6280 |
| 6 | 17575 | 3602 ⚠SIGSEGV | 24644 | 11809 | **6116/6983** |

- **maze-A/B+room-A/B+rand-A/B/C/D: STEP→d4 (+6.6%), SYNC→d3** — знак оптимума переворачивается режимом.
- **tunel: любит глубину** (STEP d6 +52.7%, SYNC d6 +27.6%).
- **d5/d6 коллапс на maze-A/B+room-A/B+rand-A/B/C/D** (budget-bound: глубже base морит LNS-свипы; d6 SYNC rand-C = краш).
- Воспроизводит 2026-06-25 в 0.1-0.4%. **LNS·d4 maze-A/B+room-A/B+rand-A/B/C/D +20% над EPIBTX·d4.**

## 3. DEPTH — fulfill (warehouse, p4×t16, 1-run)
| планер · scenario | d3 | d4 | d5 |
|---|--:|--:|--:|
| EPIBTX fulfill-A | 19800 | **19977** (+0.9% шум) | 18488 (−6.6%) |
| EPIBTX fulfill-B | 30051 | 30624 | **30680** |
| **LNS fulfill-A** | **22931** | 20203 (**−11.9%**) | 17275 (−24.7%) |
| **LNS fulfill-B** | 35166 | 35325 | **35579** (+1.2%) |

**fulfill: глубина НЕ помогает.** EPIBTX нейтрален; **LNS fulfill-A ВРЕДИТ d4 −11.9%** (воспроизводит
2026-06-25 −12.5% в 0.6%; budget-bound). Лучший fulfill = **d3**.

## 4. mode×depth по сценариям (EPIBTX_LNS, мои прогоны) — карта-гейт
| группа | STEP·d3 | STEP·d4 | SYNC·d3 | SYNC·d4 | лучший |
|---|--:|--:|--:|--:|---|
| simple | 951 | 1016 | 1191 | **1290** | **SYNC·d4** |
| tunel | 4005 | 5630 | 5473 | **6452** | **SYNC·d4** |
| maze/room | 3553 | 3327 | **3674** | 3519 | SYNC·d3 (в шуме) |
| rand (1500 аг) | 69472 | **74496** | 72066 | 63710 | **STEP·d4** |

rand-A/C/D: STEP·d4 лучший, SYNC·d4 на них −16÷17%. **SYNC·d4 на rand = ХУДШИЙ квадрант.**

**Карта-гейт (реальный оптимум, НЕ один глобальный конфиг):**
- **simple / tunel → SYNC·d4**
- **rand → STEP·d4**
- **maze / room → SYNC·d3** (в шуме)
- **fulfill → STEP·d3** (d4 вредит LNS −12%)

«d4 везде» проваливается на rand·SYNC (−14.5%) и LNS·fulfill (−12%). «SYNC везде на малых» проваливается
на rand (хочет STEP·d4).

## 5. SOLVE_PASSES / single-pass (НЕ окупается)
Флаг `LORR_EPIBTX_SINGLE_PASS=1` (default-off): 1 проход вместо multi-pass (solve_passes=4, score-gated).
| конфиг | default | single/double | Δ throughput | solve_ms |
|---|--:|--:|--:|--:|
| EPIBTX small ALL (×2) | 67014/67241 | 54240/54146 | **−19.3%** (разброс 0.4%) | 11→9 (~18%) |
| EPIBTX fulfill-A | 19935 | 18732 | −6.0% | 97→51 (~2×) |
| EPIBTX fulfill-B | 30052 | 30487 | +1.4% (нейтрал) | 43→25 |
| EPIBTX_LNS double_base | 82760 | 82696 | −0.1% (нейтрал) | budget-bound |

**single_pass НЕ окупается** (−19% small за ~18% solve). Multi-pass рефайн дёшев (gated) и критичен;
вред шкалируется с координацией. LNS baseline уже single (double нейтрал). **Дефолт multi-pass верен.**
Открытый вопрос ПОЧЕМУ → [`todo/06_epibtx_multipass_why.md`](../todo/06_epibtx_multipass_why.md).

## 6. Код-правда (поправлено)
- `solve_passes` дефолт = **4** (не 1, стале-коммент config.hpp:730 починен).
- `LORR_EPIBTX_SOLVE_PASSES=1` НЕ даёт single-pass (op_inherit floor→2); отдельный флаг `LORR_EPIBTX_SINGLE_PASS`.
- EPIBTX_LNS НЕ читает solve_passes; baseline уже single (рычаг `LORR_LNS_DOUBLE_BASE`).
- Дефолт `planner.type` = EPIBTX_LNS.

## 7. ВЕРДИКТ + submission-решение
**Лучшая depth:** малые карты **d4** (EPIBTX maze-A/B+room-A/B+rand-A/B/C/D +5.5%/tunel +7.6%; LNS maze-A/B+room-A/B+rand-A/B/C/D +6.6% STEP); fulfill **d3**
(LNS d4 −12%). d5 нигде; d6 коллапс+краш.

**Сабмит EPIBTX_LNS(4)** (дефолт depth 3→4, mode STEP, type уже EPIBTX_LNS):
- **Плюс:** малые карты STEP·d4 > STEP·d3 (maze-A/B+room-A/B+rand-A/B/C/D +7.2%, tunel +15%, simple +5% — 2026-06-25), rand-A (LH) +5%.
- **⚠ Минус:** fulfill-A −11.9% (warehouse). orz/iron/bos не тестировались локально.
- **Чистый эффект на eval — измерение:** малые/rand-выигрыш vs fulfill-A-проигрыш. Сабмит = замер на eval.
