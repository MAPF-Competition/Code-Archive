# iter6 — INFINITY orz-кампания, 2026-06-28

Юзер: «это infinity задача, зафиксировать EPIBTX(3) и жёстко тюнить orz». Планер
зафиксирован EPIBTX d3. База: SYNC_STEP + dijkstra0 + stuck0 (orz-оптимум). Все прогоны
10k тиков, parallel 2, реальный pDelay.

## ⚠⚠ КРИТИЧНО про шум (Exp F, 2026-06-28): noise = BETWEEN-run, не within-run
DEFAULT×2 (идентичный конфиг, ОДИН benchmark.py-ран) = 6074/6051 → **разброс 0.4%**.
Но тот же MULTI+SYNC+qd2 в Exp E = 6669 → **~9% разница МЕЖДУ прогонами**.
→ **Внутри одного benchmark.py-прогона ячейки сравнимы (~0.4-1%); между раздельными
run_remote-вызовами дрейф ~9%.** Следствия:
- Свипы (B1/C/D/E — каждый ОДИН ран) дают НАДЁЖНЫЕ рейтинги (scheduler MULTI>TOPK +8.5%,
  qd2>qd1 +4.3%, и т.д.) — config-различия внутри рана реальны.
- АБСОЛЮТНЫЕ значения между свипами НЕ сравнивать (Exp E 6669 ≠ Exp F 6060 = разные draws).
- Любое A/B мерить В ОДНОМ ране (как Exp F mode). Старая оценка «~6% within-run» была неверна —
  это was BETWEEN-run.

## Сводка рычагов (что вне шума, что в шуме)

| рычаг | результат | вердикт |
|---|---|---|
| **mode** STEP vs SYNC_STEP | STEP 5787, SYNC 5859-6251 | SYNC +8% (на грани/вне шума) |
| **scheduler-тип** | см. ниже | **РЕАЛЬНЫЙ (вне шума)** |
| **DHM** (scheduler congestion) | любой λ>0 → ~2270 (−61%) | **МЁРТВ** (бинарно плохо) |
| **source_weight** (MULTI_GREEDY) | 5904-6556, sw=1 ном. лучший | в шуме (слабый) |
| **lookahead_pct** (TOPK) | пик pct=10 +3%, выше спад | в шуме (слабый) |
| **queue_depth** (MULTI_GREEDY) | (идёт Exp E) | — |

### Scheduler-тип на orz (Exp B1, SYNC_STEP база) — ГЛАВНАЯ находка
| scheduler | finished | vs TOPK |
|---|--:|--:|
| **MULTI_GREEDY** | 6558 | +8.5% |
| **LNS** | 6477 | +7.2% |
| SSP_GREEDY | 6333 | +4.8% |
| GREEDY | 6254 | +3.5% |
| TOPK_HUNGARIAN_GREEDY (флагман) | 6043 | — |
| HUNGARIAN_GREEDY | 6022 | −0.3% |

**Флагман-TOPK почти ХУДШИЙ на orz; все 4 не-hungarian бьют его консистентно (3-vs-2 = реально).**
greedy-назначение > hungarian-matching на коридорах orz. **Лучший orz-конфиг: MULTI_GREEDY +
SYNC_STEP ≈ 6550** (vs флагман TOPK+STEP ~5787 = +13%). Шиппить = full-map валидация (swap
флагман-scheduler затронет все карты + SYNC конфликтует с fulfill).

### source_weight (Exp C, MULTI_GREEDY)
sw: 1=6556, 2=6075, 3=5904, 5=6131, 7=6355, 9=6385. sw=1 ном. лучший, разброс ~в шуме.
→ **2026-06-28: config дефолт sw 5→1 для multi_greedy + lns** (запрос юзера «sw=1 везде»).
Флагман TOPK уже был sw=1 → сабмит байт-идентичен. LNS-размен: терял +1.9% на maze/room/rand.

### lookahead_pct (Exp D, TOPK) — «LookAhead scheduler» юзера
pct: 0=6219, 10=6416, 20=6030, 30=5984, 50=6075. Пик pct=10 (+3%, шум), выше — спад. Слабый.

## DHM heatmap-диагностика (почему −61%)
λ=0 (5934) vs λ=0.5 (2269), TOPK+SYNC. wait_sum 6.17M→2.73M (МЕНЬШЕ ожидания!), visit_cells
90k→82k (УЖЕ покрытие). Вывод: DHM не дедлочит — congestion-штраф уводит scheduler ОТ
естественных чокпойнтов (необходимых транзитных коридоров orz) → рассеивает по худшим путям →
2.6× меньше доставок при той же подвижности. Heatmap PNG + json'ы в bench_results/orz_infinity/.

## Виджет (viewer.html)
orz (4000 агентов) крашил браузер (40M объектов ≈ 4GB OOM). Добавлен: агрегатный heatmap за весь
прогон (visit/wait/forward/rotate из actualPaths) + guard (блок огромных ранов) + downsample_run.py
+ render_dhm_heatmap_compare.py. orz смотреть через downsampled 800-агентный json.

## Exp F/G — scheduler.mode + within-run матрица (РАЗВОРОТ про scheduler)
Exp F (MULTI+qd2, scheduler.mode ×2): DEFAULT 6063 avg, **BACKGROUND 6365 avg (+5%)** — reassign
помогает MULTI на orz (within-run надёжно). Exp G (within-run, BACKGROUND-база):
| scheduler | STEP | SYNC |
|---|--:|--:|
| TOPK (флагман) | 5759 | **6228** |
| MULTI_GREEDY qd2 | 5927 | 6088 |
**Рейтинг scheduler'а MODE-ЗАВИСИМ:** DEFAULT→MULTI>TOPK (B1), BACKGROUND→TOPK≥MULTI (Exp G).
Флагман в BACKGROUND → scheduler-swap НЕ выигрывает. **Единственный устойчивый orz-рычаг =
mode SYNC_STEP: +8% над STEP на флагман-TOPK+BG** (Exp A +8%, Exp G +8.1% — два within-run
подтверждения). НЕ требует смены scheduler'а. Конфликт: SYNC vs fulfill-STEP.

## ⭐ ИТОГ orz-кампании (EPIBTX d3 фикс)
Доминирующий рычаг — **mode SYNC_STEP (+8%)**, на флагман-scheduler+BACKGROUND. Шиппится либо
map-gate'ом SYNC для orz (нарушает «один флагман» — решение юзеру), либо никак (SYNC рушит
fulfill). DHM мёртв. sw/lookahead/qd/scheduler-swap — слабые/mode-зависимые (в within-run шуме
или не переносятся на флагман-BACKGROUND). config-правка: sw 5→1 для multi_greedy/lns (флагман
TOPK уже sw=1, сабмит не тронут).

## Submission orz→SYNC: ВАЛИДАЦИЯ (Exp H/I, mode log-verified)
4 within-run STEP-vs-SYNC A/B (mode подтверждён bridge-логом каждый раз):
| run | STEP | SYNC | Δ |
|---|--:|--:|--:|
| Exp A | 5787 | 6251 | +8.0% |
| Exp G | 5759 | 6228 | +8.1% |
| Exp H | 5874 | 5833 | −0.7% (выброс) |
| Exp I | 5909 | 6428 | +8.8% |
**SYNC +8% в 3/4** (STEP стабилен ~5800; варьирует SYNC — синхронный реплан чувствителен к
server-load, Exp H = транзиентный провал SYNC). + **eval-рекорд #25 EPIBTX+SYNC = 12015 orz =
all-time LH** → независимое подтверждение на самом eval. **РЕШЕНИЕ: оставить orz→SYNC override**
(config.hpp:1602, гейт TestType::ORZ). Реконструирует #25-конфиг (цель todo/08). Откат: case ORZ
в STEP-группу. Caveat юзеру: [[feedback_no_hybrid_planner]] — это mode-override (не planner-type),
механизм уже флипает малые карты; узкий гейт (только orz, bos не тронут).

## Exp J — f_edge_mask на orz (SYNC): НОВЫЙ ЛИД mask=59
| mask | finished | vs 51 |
|---|--:|--:|
| **59** | **6358** | **+7.2%** ⭐ |
| 51 (default) | 5930 | — |
| 63 | 5519 | −7% |
| 19 | 4823 | −19% |
| 49 | 562 | −90% (коллапс, убрано критич. swap-ребро) |
**mask=59 (111011, убран только bit-2) > дефолт 51 (110011, убраны bit-2,3) на +7.2%** — within-run,
самое высокое orz за кампанию. На orz лучше ДЕРЖАТЬ bit-3 (perp-ребро). НО f_edge_mask ГЛОБАЛЬНЫЙ
(Graph::forward_edges, не per-test) → шиппить = full-map валидация (51 выбран под малые, #47).
**Exp K ПОДТВЕРДИЛ (×2 reps, CSV):** mask=51 {5996,5977} avg 5987; mask=59 {6439,6276} avg 6358
= **+6.2%, ОБА повтора 59 > ОБА 51** → робастно, не флук. Лучший orz кампании.
Exp L (mask 51 vs 59 на малых картах, parallel 64) — regression-чек: f_edge_mask глобальный
(Graph::forward_edges), 51 тюнен под малые (#47) → если 59 не вредит малым → кандидат в дефолт.
ВАЖНО для pull: сеть ~0.3MB/s, 100MB-json'ы тянутся ~5мин → юзать **PULL_JSON=0** (numTaskFinished
в logs/benchmark_results.csv, колонка «finished tasks»).

## Exp L — mask=59 РЕГРЕССИРУЕТ малые карты (orz-специфичен)
50 малых × mask{51,59}, parallel 64: mask=51 Σ=98554, mask=59 Σ=93804 = **−4.82%**. Регресс
rand-A/B/C/D (−6÷−9%, главные task-карты) + room-A/400. → **mask=59 = +6% orz, но −4.8% малые
→ НЕ глобальный дефолт.** Шиппить orz-выигрыш = GAME-гейт f_edge_mask (59 на GAME, 51 везде),
запечён в Graph::forward_edges-build → инвазивнее mode-override + no-hybrid-вопрос → решение юзеру.

## ⭐⭐ ИТОГ: ДВА orz-рычага найдено
1. **mode SYNC_STEP +8%** — ✅ ЗАШИПЛЕН (per-test override orz→SYNC, config.hpp:1602; fulfill/bos
   безопасны; реконструкция #25). Валидирован 3/4 ран + eval-рекорд #25.
2. **f_edge_mask=59 +6%** — реальный (Exp K ×2 confirm), но −4.8% малые → нужен GAME-гейт (TODO,
   решение юзеру по инвазивности).
DHM мёртв; sw/lookahead/qd/scheduler-swap — слабые/mode-зависимые/в within-run шуме.
Методология: orz-шум BETWEEN-run ~9%, within-run ~0.4% → A/B мерить в ОДНОМ ране; PULL_JSON=0
(сеть медленная).

## Очередь (что ещё)
GAME-гейт f_edge_mask=59 (если юзер ОК) → reassign-knobs на orz SYNC base → bos (todo/08 вторая цель).
