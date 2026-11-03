# EPIBT-горизонт `depth` — подробный ресёрч (2026-06-26)

> **Что разбираем.** Какая глубина EPIBT-горизонта (`epibt_depth`, env `LORR_EPIBT_DEPTH` →
> `config.cpp:253` → `planner.epibt.depth`, применяется безусловно для всей EPIBT-цепочки) лучше — для
> планера **EPIBTX** (plain) и для флагмана **EPIBTX_LNS** (одношаговый LNS поверх EPIBTX), по классам
> карт (simple / tunel / maze-A/B+room-A/B+rand-A/B/C/D / fulfill). Прошлые свипы (2026-06-20 d3/4/5/6; 2026-06-25 STEP/SYNC×d3/d4)
> перепрогнаны на ТЕКУЩЕМ коде, т.к. кодбейз эволюционировал (f_edge_mask=51, op_inherit, mask-резервация).

## 1. Конфиг прогонов (флагман, всё `CONFIG`/kDefault)
- planner mode **STEP** (config.hpp:1523), scheduler `TOPK_HUNGARIAN_GREEDY`·BACKGROUND, executor
  `PRIORITY_TPG`, guidance `ENABLE`, op_inherit=true, f_edge_mask=51, reservation_mode=0, solve_passes=4.
- depth дефолт **3** (config.hpp:1528). Меняется только `LORR_EPIBT_DEPTH` через env-sweep (within-run
  A/B — гасит between-run шум для сравнения глубин).
- Группы: `simple` (simple-1..8), `tunel` (tunnel-2..28), `maze-A/B+room-A/B+rand-A/B/C/D` (maze-A/B, room-A/B, rand-A/B/C/D) =
  29 сценариев; `fulfill` = fulfill-A (10000 аг) + fulfill-B (5000 аг).
- 10000 тиков, реальный pDelay, plan-budget per-scenario. Сервер 96 ядер / 188 GB.
- Threading: мелкие p64×t1; fulfill p4×t16. `PULL_JSON=0` (все solver-метрики в CSV). `--build-jobs 64`.

### Команды
```bash
# мелкие, оба планера ×2 прогона (шум)
PULL_JSON=0 ./scripts/run_remote.sh --scenarios simple tunel maze-A maze-B room-A room-B rand-A rand-B rand-C rand-D --planners EPIBTX \
    --threads 1 --parallel 64 --build-jobs 64 --steps 10000 --env-sweep LORR_EPIBT_DEPTH=3,4,5,6
PULL_JSON=0 ./scripts/run_remote.sh --scenarios simple tunel maze-A maze-B room-A room-B rand-A rand-B rand-C rand-D --planners EPIBTX_LNS \
    --threads 1 --parallel 64 --build-jobs 64 --steps 10000 --env-sweep LORR_EPIBT_DEPTH=3,4,5,6
# fulfill, оба планера ×1
PULL_JSON=0 ./scripts/run_remote.sh --scenarios fulfill-A fulfill-B --planners EPIBTX \
    --threads 16 --parallel 4 --build-jobs 64 --steps 10000 --env-sweep LORR_EPIBT_DEPTH=3,4,5
PULL_JSON=0 ./scripts/run_remote.sh --scenarios fulfill-A fulfill-B --planners EPIBTX_LNS \
    --threads 16 --parallel 4 --build-jobs 64 --steps 10000 --env-sweep LORR_EPIBT_DEPTH=3,4,5
```

## 2. Прошлые результаты (контекст; код с тех пор изменился — НЕ финальные числа)

### EPIBTX depth-sweep 2026-06-20 (p16×t1, simple/tunel/maze-A/B+room-A/B+rand-A/B/C/D Σ finished)
| depth | simple Σ8 | tunel Σ13 | maze-A/B+room-A/B+rand-A/B/C/D Σ8 | ALL Σ29 | прим. |
|------:|----------:|----------:|---------:|--------:|------|
| 3 | 812 | 4189 | 51491 | 56492 | дефолт |
| 4 | 811 | **4413** | 51819 | **57043** | tunel +5.4% |
| 5 | 757 | 4384 | 46102 | 51243 | maze-A/B+room-A/B+rand-A/B/C/D −10.5% (solve_ms↑) |
| 6 | 717 | 4149 | 26247 | 31113 | maze-A/B+room-A/B+rand-A/B/C/D −49% (solve_ms 14→154мс) |
> Вывод тогда: d3≈оптимум для EPIBTX; tunel любит d4; maze-A/B+room-A/B+rand-A/B/C/D коллапсирует на d5/d6 (солвер не в budget).

### EPIBTX_LNS depth-sweep 2026-06-20 (p16×t1)
| depth | simple Σ8 | tunel Σ13 | maze-A/B+room-A/B+rand-A/B/C/D Σ8 | ALL Σ29 | Δ vs EPIBTX(d) |
|------:|----------:|----------:|---------:|--------:|---------------:|
| 3 | 941 | 5020 | **62734** | **68695** | +21.6% |
| 4 | **1031** | 5625 | 59848 | 66504 | +16.6% |
| 5 | 984 | 5564 | 54631 | 61179 | +19.4% |
| 6 | 961 | **5895** | 16162 | 23018 | −26.0% (коллапс) |
> Вывод тогда: LNS любит МЕЛКУЮ глубину (d3 best maze-A/B+room-A/B+rand-A/B/C/D/ALL) — сам рефайнит, лишняя EPIBT-глубина
> съедает budget. solve_ms/call ≈633мс на всех глубинах (budget-bound).

### STEP vs SYNC_STEP × depth, EPIBTX_LNS 2026-06-25 (p64×t1, текущий код)
| группа | STEP·d3 | SYNC·d3 | STEP·d4 | SYNC·d4 | лучший |
|---|--:|--:|--:|--:|---|
| simple | 983 | 1184 | 1028 | **1265** | SYNC·d4 |
| tunel | 4808 | 5278 | 5555 | **6484** | SYNC·d4 |
| maze-A/B+room-A/B+rand-A/B/C/D | 72838 | 76037 | **78101** | 68997 | STEP·d4 |
> Режим взаимодействует с глубиной: small→SYNC (d4>d3); maze-A/B+room-A/B+rand-A/B/C/D→знак переворачивается (d3 SYNC, d4 STEP).
> fulfill (p4×t16): STEP·d3 fulfill-A 22997 (+30.5% над SYNC), d4 НЕ окупается (−12.5%); fulfill-B d4≈d3.

## 3. НОВЫЕ результаты на текущем коде (mode=STEP флагман)
<!-- TBD: заполнить из bench_results/depth_*_run{1,2}/agg_groups.csv после прогонов -->

### 3.1 EPIBTX (plain) — small maps, Σ finished (среднее 2 прогонов; d6 — 1 прогон)
run1 `bench_results/depth_epibtx_small_run1/` (d3-6), run2 `..._run2/` (d3-5).

| depth | simple Σ8 | tunel Σ13 | maze-A/B+room-A/B+rand-A/B/C/D Σ8 | ALL Σ29 | solve_ms(maze-A/B+room-A/B+rand-A/B/C/D) | recursion(maze-A/B+room-A/B+rand-A/B/C/D) |
|------:|----------:|----------:|---------:|--------:|----------------:|-----------------:|
| 3 | 797 | 4258 | 61469 | 66524 | 14 | 1716 |
| **4** | **795** | **4580** | **64829** | **70204** | 26 | 2239 |
| 5 | 778 | 4501 | 64411 | 69690 | 63 | 2796 |
| 6¹ | 732 | 4329 | 58804 | 63865 | 161 | 3051 |

(¹ d6 — single run1; среднее d3-5 по двум прогонам.) Между-прогонный разброс: maze-A/B+room-A/B+rand-A/B/C/D **0.04%**
(64842/64816 на d4), simple ~6% (мало агентов, шум), tunel ~1.3%.

**Δ vs d3 (mean):** simple ≈0 (шум, знак флипается между прогонами); tunel d4 **+7.6%** d5 +5.7% d6 +1.7%;
maze-A/B+room-A/B+rand-A/B/C/D d4 **+5.5%** d5 +4.8% d6 −4.3%; ALL d4 **+5.5%** d5 +4.8% d6 −4.0%.

**Вывод EPIBTX: depth=4 — оптимум** (maze-A/B+room-A/B+rand-A/B/C/D/tunel/ALL +5.5..7.6% над d3-дефолтом, ВНЕ шума, оба прогона
согласны). d5 ≈ d4 но чуть ниже при ×2.4 solve_ms — не окупается. d6 коллапс (−4% + патологический wall
на dense rand-D 5000ms budget: одна ячейка ~15 мин). simple к глубине нечувствителен (шум).
Per-scenario maze-A/B+room-A/B+rand-A/B/C/D: rand-A/B/D → d4, rand-C → d5, maze → глубже (d6, но мелкий abs), room → d3.

### 3.2 EPIBTX_LNS — small maps, Σ finished по глубине (STEP, флагман)
run1 `bench_results/depth_lns_small_run1/`. ⚠ воспроизводит 2026-06-25 matrix в пределах 0.4% (maze-A/B+room-A/B+rand-A/B/C/D
d3 73025 vs 72838, d4 77823 vs 78101) → независимая кросс-валидация.

| depth | simple Σ8 | tunel Σ13 | maze-A/B+room-A/B+rand-A/B/C/D Σ8 | ALL Σ29 | solve_ms | lns_sweeps Σ | Δ_ALL |
|------:|----------:|----------:|---------:|--------:|---------:|-------------:|------:|
| 3 | 951 | 4005 | 73025 | 77981 | 615 | 184941 | — |
| **4** | **1016** | 5630 | **77823** | **84469** | 615 | 146776 | **+8.3%** |
| 5 | 1006 | 5784 | 66408 | 73198 | 615 | 120239 | −6.1% |
| 6 | 953 | **6116** | 17575 | 24644 | 618 | 100239 | −68.4% |

**Δ vs d3:** simple d4 +6.8% (шум); **tunel МОНОТОННО: d4 +40.6% → d6 +52.7%** (deep horizon рулит
в тоннелях); **maze-A/B+room-A/B+rand-A/B/C/D d4 +6.6%, d5 −9.1%, d6 −75.9% (коллапс)**; ALL **d4 +8.3%**.

**LNS vs EPIBTX @ d4:** maze-A/B+room-A/B+rand-A/B/C/D +20.0% (77823 vs 64829), tunel +22.9%, simple +27.8% — LNS доминирует.
LNS·d4 = лучший общий конфиг на малых картах (ALL 84469 vs EPIBTX·d4 70204, +20.3%).

SYNC_STEP (рекомендованный режим LNS на малых, 2026-06-25): см. §3.4 ниже.

### 3.3 fulfill (warehouse, p4×t16), Σ finished по глубине
**EPIBTX** STEP `bench_results/depth_epibtx_fulfill/`; **EPIBTX_LNS** STEP `bench_results/depth_lns_fulfill/`
(оба 1-run, ~1-3% noise).
| планер · scenario | d3 | d4 | d5 | solve_ms d3→d5 | вывод |
|---|---:|---:|---:|---|---|
| EPIBTX fulfill-A | 19800 (schErr 448) | **19977** (191) | 18488 (21) | 99→172→349 | d4≈d3 (+0.9% шум); d5 −6.6%; d4 режет schErr 448→191 |
| EPIBTX fulfill-B | 30051 | 30624 | **30680** | 39→52→99 | плоско (±2% шум) |
| **LNS fulfill-A** | **22931** | 20203 (−11.9%) | 17275 (−24.7%) | ~396 (const) | **глубина ВРЕДИТ монотонно; d3 best** |
| **LNS fulfill-B** | 35166 | 35325 | **35579** (+1.2%) | ~244 (const) | плоско (±1% шум) |

**fulfill depth:**
- **EPIBTX ~НЕЙТРАЛЕН** (warehouse navigation-limited; ±2% шум; d5 fulfill-A −6.6%; d4 режет schErr 448→191).
- **EPIBTX_LNS на fulfill-A ВРЕДИТ** (d4 −11.9%, d5 −24.7% — budget-bound: глубже base solve голодом морит
  LNS-свипы, как на small maze-A/B+room-A/B+rand-A/B/C/D). **Воспроизводит 2026-06-25 (d4 −12.5% → −11.9%, в пределах 0.6%).**
  fulfill-B плоско. **Лучший fulfill = d3** (EPIBTX d3-4 нейтрал, LNS d3 строго).
- solve_ms LNS ~const по глубине (budget-bound выжигает весь budget) — цена глубины не во времени, а в
  вытеснении LNS-свипов.

### 3.4 EPIBTX_LNS SYNC_STEP (рекомендованный режим малых карт) + mode×depth
`bench_results/depth_lns_small_sync/`. SYNC_STEP — solver синхронно, early-exit когда план не улучшается.
| depth | simple Σ8 | tunel Σ13 | maze-A/B+room-A/B+rand-A/B/C/D Σ8 | ALL Σ29 |
|------:|----------:|----------:|---------:|--------:|
| 3 | 1191 | 5473 | **75740** | **82404** |
| 4 | **1290** | 6452 | 67229 | 74971 |
| 5 | 1274 | 6280 | 27888 | 35442 |
| 6 | 1224 | **6983** | 3602 | 11809 |

**mode×depth для LNS (главный нюанс):**
- **maze-A/B+room-A/B+rand-A/B/C/D:** STEP → **d4** best (+6.6%); SYNC → **d3** best (d4 уже −11%, d6 −95%). Знак оптимума
  переворачивается режимом (как в 2026-06-25). SYNC коллапсирует глубину КРУЧЕ (early-exit + глубокий
  base → почти ноль рефайна).
- **tunel:** оба режима любят глубину, **d6 best** (STEP +52.7%, SYNC +27.6%).
- **simple:** d4 в обоих (шум).
- **Лучший LNS small:** STEP·d4 (84469) ≈ SYNC·d3 (82404), у грани шума (+2.5%).
- **Воспроизводит 2026-06-25 в пределах 0.1-0.4%** (SYNC·d3 82404 vs 82499; STEP·d4 84469 vs 84684).
- ⚠ **d6 СТАБИЛЬНОСТЬ:** rand-C d6 SYNC = SIGSEGV (exit 139). depth=6 рискует крашем на eval, не только
  throughput-коллапсом.

## 4. Анализ — где глубина помогает/вредит и ПОЧЕМУ

### 4.1 EPIBTX (plain, НЕ budget-bound — solve() идёт до конца дерева или до budget)
Цена глубины — рост solve_ms и recursion (объём backtracking) на maze-A/B+room-A/B+rand-A/B/C/D:
| depth | solve_ms(maze-A/B+room-A/B+rand-A/B/C/D) | recursion(maze-A/B+room-A/B+rand-A/B/C/D) | maze-A/B+room-A/B+rand-A/B/C/D Σ8 | вердикт |
|------:|----------------:|-----------------:|---------:|---------|
| 3 | 14 | 1716 | 61469 | дефолт |
| 4 | 26 (×1.9) | 2239 (×1.3) | **64829 (+5.5%)** | оптимум — глубина окупается |
| 5 | 63 (×4.5) | 2796 (×1.6) | 64411 (+4.8%) | плато: ×2.4 solve_ms vs d4, throughput НЕ растёт |
| 6 | 161 (×11.5) | 3051 (×1.8) | 58804 (−4.3%) | коллапс: solve слишком дорогой |

**Механизм.** Горизонт 3 примитива (d3) слишком короток для разрешения заторов на плотных rand и в
тоннелях → агенты выбирают локально-жадные ходы, конфликты копятся (rand-D d3 даёт всплеск schedule-
errors). d4 даёт +1 примитив lookahead → лучше разводит встречные потоки (tunel +7.6%, dense rand +5.5%)
ценой ×1.9 solve_ms — окупается. d5: solve дорожает ×2.4 vs d4, но дополнительный горизонт уже не
двигает throughput (план d4 уже хорош) → ноль/минус. d6: solve_ms 161мс на maze-A/B+room-A/B+rand-A/B/C/D, backtracking-дерево
взрывается; на high-budget картах (rand-D 5000мс) одна ячейка solve упирается в budget → throughput
−4% И wall-explosion (rand-D d6 ~15 мин/ячейка). simple (1-8 агентов): заторов нет, любой горизонт ≥3
избыточен → глубина = чистый оверхед в пределах шума.

### 4.2 EPIBTX_LNS (budget-bound — solve() крутит destroy/repair свипы до конца budget)
solve_ms ≈615мс на ВСЕХ глубинах (всегда выжигает весь budget). Цена глубины здесь — НЕ время, а
**вытеснение LNS-свипов**: глубже base EPIBTX::solve() → меньше времени остаётся на destroy/repair.
Σ lns_sweeps по глубине: ALL 184941 (d3) → 146776 (d4) → 120239 (d5) → 100239 (d6); maze-A/B+room-A/B+rand-A/B/C/D 7608 → 3608
→ 2173 → 1051.

**Механизм.** На малой глубине (d3) LNS делает МАССУ свипов (refinement) поверх неглубокого base. На
большой глубине base уже хорошо скоординирован, но свипов мало.
- **maze-A/B+room-A/B+rand-A/B/C/D:** d4 — баланс (чуть глубже base + ещё достаточно свипов = +6.6%). d5/d6: потеря свипов
  (7608→1051) перевешивает выигрыш глубины → коллапс (d6 −76%: почти ноль рефайна = теряется ВЕСЬ
  LNS-advantage, throughput падает к ~plain-EPIBTX-d6 уровню и ниже).
- **tunel:** наоборот — координация через бутылочные горла важнее рефайна, deep base доминирует
  (d6 +52.7% монотонно). Тоннели — единственная группа где LNS любит МАКСИМАЛЬНУЮ глубину.
- **simple:** заторов нет → и глубина, и LNS избыточны (d4 +6.8% в шуме).

**Контраст с plain EPIBTX:** у plain d6 maze-A/B+room-A/B+rand-A/B/C/D −4% (solve дорогой но один, throughput чуть падает); у
LNS d6 maze-A/B+room-A/B+rand-A/B/C/D −76% (budget-bound: дорогой base ГОЛОДОМ морит LNS-свипы → коллапс). Т.е. LNS «острее»
наказывается за лишнюю глубину на плотных картах. Согласуется с 2026-06-20 (LNS любит мелкую глубину),
но текущий код сдвинул оптимум maze-A/B+room-A/B+rand-A/B/C/D d3→**d4** (как и у plain).

## 5. Вывод — лучшая depth по планеру × классу карт
| планер | simple | tunel | maze-A/B+room-A/B+rand-A/B/C/D | fulfill | примечание |
|---|---|---|---|---|---|
| **EPIBTX (plain)** | d3-4 (шум) | **d4** | **d4** | d3-4 (нейтрал) | small d4 +5.5% ALL; fulfill depth нейтрален (±2%); d5≈d4 не окупается; d6 коллапс |
| **EPIBTX_LNS** | d4 (шум) | **d6** (deep!) | **d4** | **d3** | small maze-A/B+room-A/B+rand-A/B/C/D d4 +6.6%, tunel→d6 +52.7%; fulfill→d3 (d4 −12.5% A, 2026-06-25); d5/d6 коллапс на maze-A/B+room-A/B+rand-A/B/C/D |

**Главное:**
1. **Малые карты:** оба планера — **maze-A/B+room-A/B+rand-A/B/C/D оптимум = d4** (сдвиг с d3 на текущем коде, +5.5÷6.6% вне
   шума, воспроизведено 2 прогона/кросс-валидация 2026-06-25). **tunel любит глубину** (EPIBTX d4 +7.6%;
   LNS — чем глубже тем лучше, d6 +52.7%). **simple к глубине нечувствителен** (шум).
2. **fulfill (warehouse):** EPIBTX ~НЕЙТРАЛЕН (navigation-limited; ±2% шум). **LNS fulfill-A ВРЕДИТ:
   d4 −11.9%, d5 −24.7%** (мой прогон, воспроизводит 2026-06-25 d4 −12.5%); fulfill-B плоско. **Лучший
   fulfill = d3** (LNS строго d3; EPIBTX d3-4). → «d4 везде» проваливается на warehouse для флагмана LNS.
3. **LNS·d4 — лучший общий малый-карты конфиг** (ALL 84469, +20% над EPIBTX·d4).
4. **depth=5 нигде не оптимум** (EPIBTX ≈d4 но дороже; LNS maze-A/B+room-A/B+rand-A/B/C/D коллапс). **depth=6 — коллапс на
   maze-A/B+room-A/B+rand-A/B/C/D у обоих + риск краша** (LNS maze-A/B+room-A/B+rand-A/B/C/D −76÷95%; SYNC rand-C SIGSEGV; plain wall-explosion).
5. **mode×depth (LNS):** maze-A/B+room-A/B+rand-A/B/C/D STEP→d4, SYNC→d3 (знак переворачивается режимом).

**Рекомендация по глубине:** **d4 для малых карт (maze-A/B+room-A/B+rand-A/B/C/D/tunel выигрывают, simple нейтрал), d3-4 для
warehouse.** Текущий дефолт d3 субоптимален на малых (−5.5% maze-A/B+room-A/B+rand-A/B/C/D). Кандидат на смену дефолта d3→d4 —
но требует подтверждения на eval-системе (orz/iron/bos) + учёт wall-cost (d4 solve ×1.9).
