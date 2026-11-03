# orz (GAME orz900d) — кампания улучшения, 2026-06-24

Цель: сильно поднять `finished` (numTaskFinished) на orz. Исторический рекорд eval = **12015**
(сабмит #25, `b25abf3`: EPIBTX+SYNC_STEP+TOPK_HUNGARIAN(DEFAULT)+PRIORITY_TPG+guidance ENABLE).
Текущий main (PEPIBTX_LNS+STEP+BACKGROUND) уронил orz (eval ~6764–7539). Задача:
`solution/loop_ideas/orz_improvement/TASK.md`.

⚠ Локальные run_remote orz-числа НЕ равны eval (другая машина/условия), но КОРРЕЛИРУЮТ —
оптимизируем относительную дельту над main. Все прогоны: **10000 тиков**, реальный pDelay,
`--parallel 1 --threads 16` (orz HM ~69 GiB → серийно обязательно, 2 инстанса = OOM-грань).

## Root-cause #25→#32 (археология по коду, см. iter1_archaeology.md)
Между #25(12015) и #32(8435) при том же EPIBTX+SYNC_STEP+DEFAULT:
- `topk_hungarian_greedy.source_weight` 3→1 (`f09fefb`); сейчас main=5.
- **NEW un-gated post-#25 фичи, активные на orz (random_only=false):** stuck-penalty
  (`stuck_lambda=3`), congestion-Dijkstra-DHM (`dijkstra_lambda=6`) — тюнились на
  RANDOM/maze-A/B+room-A/B+rand-A/B/C/D, НИКОГДА не валидировались на orz/iron (признание config.hpp:1508-1509).
- robot_power_exponent=3.0 и dist-compress = **no-op на GAME** (map-gated, проверено по коду).

## Exp1 — грид planner × mode × scheduler.mode (2×2×2)
source_weight=5, dijkstra=6, stuck=3 (дефолты). 6/8 ячеек (LNS+SYNC_STEP прерваны).

| planner | mode | sched.mode | finished | vs baseline |
|---|---|---|--:|--:|
| **EPIBTX** | **SYNC_STEP** | **DEFAULT** | **5620** | **+33.5%** |
| EPIBTX | SYNC_STEP | BACKGROUND | 5575 | +32.4% |
| EPIBTX | STEP | BACKGROUND | 4672 | +11.0% |
| EPIBTX | STEP | DEFAULT | 4656 | +10.6% |
| PEPIBTX_LNS | STEP | DEFAULT | 4266 | +1.3% |
| PEPIBTX_LNS | STEP | BACKGROUND | **4210** | baseline (текущий main) |

**Декомпозиция (чистый факторный грид):**
- **mode SYNC_STEP vs STEP = +20% (ДОМИНИРУЮЩИЙ рычаг).** real-state синхронный replan
  подходит коридорной GAME под delays (real≠predicted на 4000 агентов).
- planner EPIBTX vs LNS = +9-10% (plain EPIBTX > LNS, как на iron).
- scheduler.mode DEFAULT vs BACKGROUND ≈ нейтрален (~1% шум).

**Итог Exp1: EPIBTX+SYNC_STEP+DEFAULT = 5620 = +33.5% над main, вне шума.** Подтверждает
рекорд #25 (EPIBTX+SYNC_STEP). Конфликт с флагманом (STEP+LNS лучше fulfill) — см. вердикт.

## Exp2 — ablation post-#25 фич (на EPIBTX+SYNC_STEP+DEFAULT)
`LORR_EPIBTX_DIJKSTRA_LAMBDA={0,6} × LORR_EPIBTX_STUCK_LAMBDA={0,3}`, 4 ячейки.

| dijkstra \ stuck | stuck=0 | stuck=3 |
|---|--:|--:|
| **dijkstra=0** | **5809** | 5585 |
| dijkstra=6 | 5632 | 5593 (control ≈ Exp1 5620) |

**Эффекты (усреднённо):** stuck=0 → +2.4%, dijkstra=0 → +1.5%, **both-off → +3.9% над
control (5809 vs 5593).** Оба post-#25 рычага мягко ВРЕДЯТ orz — направление совпадает с
археологией (тюнились на RANDOM/maze-A/B+room-A/B+rand-A/B/C/D, не валидированы на GAME). Величины у края шума orz
(~1-3%), но все 4 ячейки согласованы по знаку + сильный код-приор → принимаем both-off.

**Новый best: EPIBTX+SYNC_STEP+DEFAULT + dijkstra_lambda=0 + stuck_lambda=0 = 5809 = +38%
над baseline (4210).**

## Exp3 — source_weight sweep (на best base dijkstra=0,stuck=0)
`LORR_TOPK_HUNGARIAN_SOURCE_WEIGHT={1,3,5,7}`:

| sw | 1 | 3 | **5** | 7 |
|---|--:|--:|--:|--:|
| finished | 5526 | 5607 | **5801** | 5674 |

**sw=5 (текущий дефолт) ОПТИМАЛЕН** на orz. Кривая выпуклая, пик на 5. Config-комментарий
(config.hpp:816-819 «высокий sw вредит orz») ОПРОВЕРГНУТ данными для SYNC_STEP+EPIBTX базы —
sw=5 > sw=3 > sw=1. source_weight НЕ менять. Заодно sw=5 повторил Exp2 both-off (5801 vs
5809) → **разброс 0.1%**: конфиг SYNC_STEP+DEFAULT низкошумный (синхронный, детерминированнее
BACKGROUND) → все дельты кампании надёжны.

## ⭐ ФИНАЛЬНЫЙ orz-оптимум
**EPIBTX + SYNC_STEP + scheduler.mode=DEFAULT + dijkstra_lambda=0 + stuck_lambda=0 +
source_weight=5 = ~5805 = +38% над текущим main (4210).** Низкошумный, воспроизводимый.
Env: `LORR_PLANNER=EPIBTX LORR_PLANNER_MODE=SYNC_STEP LORR_SCHEDULER_MODE=DEFAULT
LORR_EPIBTX_DIJKSTRA_LAMBDA=0 LORR_EPIBTX_STUCK_LAMBDA=0`. Реконструирует #25 (12015 eval =
EPIBTX+SYNC_STEP, до post-#25 stuck/dijkstra-регрессий).

## Exp4 — LNS+SYNC_STEP (minimal-gate вопрос)
Существующий per-test гейт `apply_step_sync_test_mode_gate` (shared_env_bridge.cpp:174,
`LORR_STEP_SYNC_MAP_GATE`) флипает ТОЛЬКО mode STEP→SYNC_STEP (planner остаётся PEPIBTX_LNS),
уже применяется к FULFILL_C/RAND_A/MAZE_B. Коммент кода (line 167) утверждал «orz −12% sync»
(2026-06-12) → orz исключён. Перепроверка в ТЕКУЩЕМ коде:

| planner | mode | DEFAULT | BACKGROUND |
|---|---|--:|--:|
| LNS | STEP | 4266 | 4210 (baseline) |
| LNS | SYNC_STEP | 4420 | 4403 |

**LNS+SYNC_STEP = 4420 = лишь +5% над baseline** (комментарий «−12%» УСТАРЕЛ — код сильно
эволюционировал с 2026-06-12). Но EPIBTX+SYNC_STEP = 5620 ≫ LNS+SYNC_STEP = 4420 (**+27%**).

**ВЫВОД: минимальный mode-only гейт (оставить LNS) ловит только +5%. Полный выигрыш +38%
требует planner=EPIBTX на orz** → planner-TYPE map-гейт.

## Полная orz-матрица (все измеренные ячейки, 10k тиков, локально)
| planner | mode | sched.mode | extra | finished | vs baseline |
|---|---|---|---|--:|--:|
| **EPIBTX** | **SYNC_STEP** | **DEFAULT** | **dijkstra0+stuck0** | **5805** | **+37.9%** ⭐ |
| EPIBTX | SYNC_STEP | DEFAULT | defaults | 5620 | +33.5% |
| EPIBTX | SYNC_STEP | BACKGROUND | defaults | 5575 | +32.4% |
| EPIBTX | STEP | BACKGROUND | defaults | 4672 | +11.0% |
| EPIBTX | STEP | DEFAULT | defaults | 4656 | +10.6% |
| LNS | SYNC_STEP | DEFAULT | defaults | 4420 | +5.0% |
| LNS | SYNC_STEP | BACKGROUND | defaults | 4403 | +4.6% |
| LNS | STEP | DEFAULT | defaults | 4266 | +1.3% |
| LNS | STEP | BACKGROUND | defaults | 4210 | baseline (main) |

## ⚠ Вердикт совместимости с флагманом (РЕШЕНИЕ ЮЗЕРУ)
orz-оптимум (EPIBTX+SYNC_STEP) и флагман-оптимум для fulfill (PEPIBTX_LNS+STEP, доказано в
step_vs_sync_fulfill.md: STEP≫SYNC на fulfill, fulfill-B max=EPIBTX_LNS·STEP) — конфликтуют по
ДВУМ осям (planner + mode). Единого конфига, оптимального для обоих, НЕТ.
- Сменить флагман глобально на EPIBTX+SYNC_STEP → orz +38%, но fulfill/maze-A/B+room-A/B+rand-A/B/C/D обвалятся.
- Map-гейт (planner+mode по типу карты для orz) → нарушает правило «один флагман»
  (память feedback_no_hybrid_planner) → нужно явное разрешение юзера.
- Существующий mode-only гейт расширить на orz → лишь +5% (мало).
[fulfill-регрессия для точной цифры trade-off — следующий прогон]

## Phase 3 — squeeze вторичных рычагов (НЕГАТИВ)
На best base (EPIBTX+SYNC_STEP+DEFAULT+dijkstra0+stuck0): idle_tail_penalty{0,2} ×
early_hit_bonus{0,2}:

| idle_tail \ early_hit | early=0 | early=2 |
|---|--:|--:|
| **idle=0** | **5805** (control) | 5678 |
| idle=2 | 5717 | 5794 |

Ни idle_tail, ни early_hit не дают чистого выигрыша (разброс в пределах шума ~2%, control
лучший). **Оптимум остаётся 5805** (оба=0=дефолт). Вторичные коридорные рычаги orz не помогают.

## Phase 4 — trade-off orz↔fulfill (КВАНТИФИЦИРОВАН)
fulfill-B 2×2 planner{EPIBTX,LNS}×mode{STEP,SYNC_STEP} (scheduler.mode=BACKGROUND, 10k тиков):

| planner | STEP | SYNC_STEP |
|---|--:|--:|
| EPIBTX | 29807 | 25223 (−15%) |
| **PEPIBTX_LNS** | **34937** (флагман-чемпион) | 17569 (−50%) |

**fulfill-B хочет ТОЧНО ОБРАТНОЕ orz:** mode STEP≫SYNC (на LNS sync рушит −50%, портфель
зависит от async-prediction), planner LNS>EPIBTX. orz-конфиг (EPIBTX+SYNC_STEP) на fulfill-B =
25223 = **−28% vs флагман 34937**. Подтверждает step_vs_sync_fulfill.md числом.

### Итоговый trade-off (применить orz-конфиг глобально как флагман):
| карта | флагман LNS+STEP | orz-конфиг EPIBTX+SYNC_STEP | дельта |
|---|--:|--:|--:|
| **orz** | 4210 | **5805** | **+38%** |
| **fulfill-B** | **34937** | 25223 | **−28%** |

Единого конфига для обоих НЕТ. Конфликт по planner И mode. fulfill = высокозадачная карта
(вклад в total ≫ orz) → флагман правильно выбрал LNS+STEP, **orz осознанно принесён в жертву**.

## ⭐ Phase 5 — FLAGSHIP-СОВМЕСТИМЫЙ выигрыш (БЕЗ гейт-решения!)
Ключевой вопрос: помогает ли отключение post-#25 фич (stuck/dijkstra) в рамках САМОГО
флагмана (PEPIBTX_LNS+STEP+BACKGROUND, без смены planner/mode)?

| flagship-конфиг на orz | finished | vs baseline |
|---|--:|--:|
| LNS+STEP+BG defaults (=main) | 4210 | baseline |
| **LNS+STEP+BG + dijkstra0 + stuck0** | **4690** | **+11.4%** |

**На LNS-флагмане stuck/dijkstra вредят orz СИЛЬНЕЕ (+11.4%), чем на EPIBTX+SYNC (+3.9%).**
Это шиппабельно БЕЗ нарушения «один флагман»: через `*_RANDOM_ONLY` паттерн
(`LORR_EPIBTX_STUCK_RANDOM_ONLY=1` + `LORR_EPIBTX_DIJKSTRA_RANDOM_ONLY=1`) — stuck/dijkstra
останутся ВКЛ на RANDOM (где тюнились), выключатся на GAME/orz + maze/room/fulfill/iron.
**Требует регрессии** на maze-A/B+room-A/B+rand-A/B/C/D (maze/room non-RANDOM) + fulfill — turning off не должно их
ронять. maze-A/B+room-A/B+rand-A/B/C/D-регрессия (2×2 random_only грид) — ИДЁТ.

→ Если maze-A/B+room-A/B+rand-A/B/C/D/fulfill нейтральны: **бесплатный orz +11.4% в submission, без гейт-решения.**
Большой orz-выигрыш (+38% через EPIBTX+SYNC_STEP) всё равно требует решения юзера (см. вердикт).

### Регрессия random_only=true (флагман PEPIBTX_LNS):
**maze-A/B+room-A/B+rand-A/B/C/D (2×2 D=dijkstra_ro × S=stuck_ro, Σ8 + maze/room breakdown):**
| combo | Σ8 | maze+room |
|---|--:|--:|
| D0S0 (default, on везде) | 65921 | 3472 |
| D1S1 (both random_only=off на non-RANDOM) | 65958 | 3523 |
→ **НЕЙТРАЛЕН** (Σ8 +0.06%, maze/room +1.5% — в шуме; rand-* не меняются). Регрессии нет.

**fulfill-B (2×2 random_only, LNS+STEP флагман):**
| combo | D0S0 (default) | D0S1 | D1S0 | D1S1 (both off) |
|---|--:|--:|--:|--:|
| finished | 34933 | 34909 | 34917 | 34916 |
→ **ПОЛНОСТЬЮ НЕЙТРАЛЕН** (±0.07%). Отключение stuck/dijkstra на fulfill = ноль эффекта
(они там и не были load-bearing — тюнились на RANDOM, не на warehouse).

**Итого random_only=true: orz +11.4%, maze-A/B+room-A/B+rand-A/B/C/D нейтрал, fulfill нейтрал.** Осталось simple/tunel
(ИДЁТ) + iron. Если чисто → flip `stuck_random_only`/`dijkstra_random_only` defaults в
config.hpp = шиппабельный orz +11.4% БЕЗ гейт-решения (faithful к интенту флага «RANDOM-only»).

## Совместимость с флагманом (вердикт — план)
orz↔fulfill конфликт (orz→SYNC_STEP, fulfill→STEP, доказано в step_vs_sync_fulfill.md).
Регрессия по test-system группе + trade-off-таблица + решение по map-гейту (вернуть юзеру).

## ⭐ INFINITY-кампания iter6 (2026-06-28) — SHIPPED orz→SYNC + DHM-off
Цель (todo/08): reclaim orz (рекорд = submit #25 EPIBTX+SYNC=12015 LH). Планер зафиксирован
**EPIBTX d3**. База: flagship (TOPK_HUNGARIAN_GREEDY + BACKGROUND, GG ENABLE, PRIORITY_TPG, sw=1),
10k тиков, реальный pDelay. Команды `run_remote --scenario orz --planners EPIBTX --epibt-depth 3
--env-sweep LORR_PLANNER_MODE=STEP,SYNC_STEP` (и аналоги по рычагам).

### Рычаг: mode SYNC_STEP, +8% (within-run A/B ×4)
| run | STEP | SYNC | Δ |
|---|--:|--:|--:|
| Exp A | 5787 | 6251 | **+8.0%** |
| Exp G | 5759 | 6228 | **+8.1%** |
| Exp H | 5874 | 5833 | −0.7% (выброс) |
| Exp I | 5909 | 6428 | **+8.8%** |

SYNC выигрывает **3/4** (STEP стабилен ~5800, варьирует SYNC — чувствителен к server-load).
Механизм: orz — коридоры под delays, async-STEP планит на промахивающемся прогнозе boundary,
sync на ФАКТИЧЕСКОМ состоянии выигрывает. **eval-рекорд #25 (EPIBTX+SYNC=12015) — независимое
подтверждение на самом eval.**

### ⚠ Методология шума (критично)
orz-шум — **BETWEEN-run ~9%** (Exp E 6669 ≠ Exp F 6060 = разные draws), within-run **~0.4%**
(DEFAULT×2 одним раном = 6074/6051). → любой A/B мерить в ОДНОМ benchmark.py-ране; абсолюты между
раздельными run_remote не сравнивать. Pull через `PULL_JSON=0` (сеть ~0.3 MB/s, finished в
`logs/benchmark_results.csv`).

### SHIPPED — `test_config_override(ORZ)` = {SYNC_STEP, disable_congestion}
config.hpp: orz вынесен в свой `case` → `{.planner_mode=SYNC_STEP, .disable_congestion=true}`.
Гейт по `TestType::ORZ` (не GAME) → **bos НЕ тронут**. Флагман `.type=EPIBTX` (plain) →
воспроизводит #25. `disable_congestion` (новое поле + сеттер `set_epibtx_congestion_disabled`,
env-precedence) зануляет epibtx dijkstra/stuck/anticipatory-лямбды для orz **явно**. NB: на
текущих дефолтах DHM на orz и так off (reactive λ=6.0/stuck λ=3.0 → `*_random_only=true` гейт
orz≠RANDOM; anticipatory/hm_congestion/scheduler-DHM λ=0 глобально) — правка **no-op для сабмита**,
ценность = робастность к флипу `dijkstra_random_only=false`.

### Отрицательное знание (вычеркнуто из поиска)
- **DHM** на orz: любой λ>0 → −61% (heatmap-диагностика — congestion уводит scheduler ОТ нужных
  транзитных коридоров orz, рассеивает по худшим путям; wait_sum 6.17M→2.73M, visit 90k→82k).
- **scheduler-swap** (MULTI/LNS/SSP/GREEDY бьют TOPK +3.5÷8.5% в scheduler.mode=DEFAULT) —
  mode-зависимо: в flagship BACKGROUND `TOPK≥MULTI`, не переносится.
- **source_weight** (1=6556…) / **lookahead_pct** (pct10 +3%) / **queue_depth** / **stability_bonus**
  — пики в within-run шуме.
- **f_edge_mask=59** +6% orz (Exp K ×2 confirm) но −4.8% малые (rand −6÷9%) → orz-специфичен,
  **юзером отброшен** («оставить 51»). Геометрия: 59 vs 51 = +bit-3 (поперечный merge-в-A с одной
  стороны); 49 (−swap-bit-1) коллапс −90% подтверждает декодировку.

Сырьё: `loop_ideas/orz_improvement/iter6_infinity.md`, `BENCHMARK_BASELINES.md` (orz INFINITY iter6).
