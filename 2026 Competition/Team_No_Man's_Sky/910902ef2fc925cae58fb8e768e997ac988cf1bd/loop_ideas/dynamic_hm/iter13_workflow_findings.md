# iter13 — мульти-агентный hunt (ultracode): баги + идеи

Workflow `dijkstra-improve-hunt` (6 hunters × diverse lens → adversarial verify →
rank), 35 агентов, 16/29 findings подтверждены. Топ-результаты:

## КРИТИЧЕСКИЙ БАГ (conf 9) — ship был NO-OP, ФИКС применён
Option-C рефактор (commit 36e38ae) сменил pre-solve guard на
`dijkstra_deadline - now <= 50ms`. Pre-solve передаёт `dijkstra_deadline = now +
compute_budget`, где `compute_budget ≤ budget_ms`. Ship budget_ms=40 → 40 ≤ 50 →
guard ВСЕГДА триггерил → recompute СКИПался → `ready()` всегда false → REPLACE не
применялся → **dijkstra полностью выключен в shipped-конфиге (4f10f18)**.
- Run D/E (commit f79046e, ДО option-C) имели СТАРЫЙ guard `local_deadline-now>50`
  (local_deadline ~900ms → проходит) → dijkstra РАБОТАЛ → **их +5.9% РЕАЛЕН**
  (подтверждено: в Run C видел `[DIJKSTRA] rows=830`; git show f79046e подтвердил guard).
- Run F «pre» (commit 36e38ae) был задушен ЭТИМ багом (не contention!) → pre=pure
  additive, post=real dijkstra → отсюда мнимое post≫pre.
- **ФИКС:** budget-aware slack floor — `floor = (budget_ms>0) ? 8ms : 50ms`.
  budget_ms=40 → floor 8 → 40>8 → recompute идёт. Воспроизводит Run D/E.

## Прочие баги (фикс применён)
- **Deadline poll раз в 8 строк** (0x07 маска) → overrun до 7 строк (~9ms) сверх
  deadline. Фикс: poll каждую строку (now()~20-50ns ≪ 1.3ms/строка). low-impact.
- **POST-solve heatmap race** (conf 9): только при `dijkstra_recompute_after_solve=1`
  (default off, никогда не бенчилось). Формальный UB (aligned-float load benign на
  x86/ARM, но компилятор вправе кэшировать). Фикс: исправлен вводящий в заблуждение
  «race-free» комментарий + пометка «нужен private-snapshot до default-on». Флаг
  остаётся default-off.

## Ядро Дейкстры — КОРРЕКТНО (conf 9)
Adversarial-трейс build_row vs HM::build_row: reverse-edge геометрия, Dial ring
bound, sentinel/clamp, staleness, uint32-overflow — всё верно. `dyn ≥ HM` строго
(та же reverse-граф + неотриц. штрафы). Narrow-collapse — это REPLACE-инфляция (нет
альтернативы), НЕ баг Дейкстры; гейтится random_only.

## ТОП-ИДЕЯ (conf 8) — ADDITIVE_EXCESS apply mode (РЕАЛИЗОВАНА, тестится Run G)
REPLACE base=dyn идёт через log1p-компрессию на RANDOM → congestion сжата для
дальних агентов (как pre-compress аддитив — потолок) → объясняет почему rand-B/D
(loose budget) ~0. Решение: `dijkstra_apply_mode=1` — base=HM (сжимается как HM), а
route-aware излишек `(dyn−HM)` вливается ПОСЛЕ компрессии с `dijkstra_excess_lambda`
(как stuck_penalty_post, iter10 находка +9.6%). Гипотеза: расширяет random-выигрыш.
Caveat (verifier): излишек route-интегрирован (может быть 10s-100s) → excess_lambda
МАЛЕНЬКИЙ; может не побить REPLACE (REPLACE перепланирует весь путь). Median-проверка.

## Прочие идеи (в очередь, не реализованы)
- **action_cost-gated effect** (conf 8): rand-C выигрывает из-за tight budget
  (ac=3→280ms), не структуры. Гейтить эффект по action_cost (runtime-скаляр, НЕ
  map-dispatch). Medium-cost (надо протащить action_cost в worker). Защищает rand-C,
  не открывает B/D.
- **cell-level Дейкстра** (conf 7.5): ~4× дешевле recompute (4 ориентации→1) →
  больше budget на rand-B/D. Сигнал-change (теряет turn-cost) → median A/B. RANDOM-only
  (cell-collapse невалиден при GG=ENABLE).
- **scheduler heatmap** (conf 7): влить congestion в TOPK_HUNGARIAN get_dist.
  Неисследовано, но BACKGROUND-scheduler поток + heatmap single-reader → нужен
  main-thread snapshot (иначе data race). Medium-cost.

## Применено в коммите (Run G тестит)
config: dijkstra_apply_mode(0=REPLACE default), dijkstra_excess_lambda(0). epibtx:
mode-ветка + влив излишка после компрессии. async: guard slack-floor фикс + poll
фикс комментария. dynamic_hm: poll каждую строку. Всё default → ship (mode 0) байт-в-байт.

## Run G (median 2, dense): guard-фикс ПОДТВЕРЖДЁН + A/B REPLACE vs EXCESS(0.5)
Δ% vs baseline (l0, dijkstra off). Узкие gated off (random_only) → их дельты = 2-rep
шум, игнорировать. RANDOM (dijkstra активен):
| map | REPLACE(m0) | EXCESS(m1,λ.5) |
|---|---|---|
| rand-A | +6.1% | +4.2% |
| rand-B | +0.3% | +3.3% |
| rand-C | +15.0% | +11.0% |
| rand-D | +0.1% | +3.5% |
| **RAND total** | **+7.4%** | +6.5% |

**Guard-фикс работает:** REPLACE +7.4% rand vs baseline (до фикса ship был no-op).
Ship (REPLACE, kDefaults) восстановлен и подтверждён.
**Находка:** REPLACE и EXCESS КОМПЛЕМЕНТАРНЫ — REPLACE доминирует tight (rand-A/C),
EXCESS вытаскивает loose rand-B/D (+3.3/+3.5% где REPLACE ~0; компрессия душит
REPLACE на loose, как и гипотеза). REPLACE total чуть выше (rand-C). 2 реплики —
оба в пределах шума, но паттерн REPLACE-tight / EXCESS-loose устойчивый по знаку.

### iter14: stacked mode 2 — ОТВЕРГНУТ (Run H, median 2, RANDOM)
| | REPLACE(m0) | STACKED(m2,e.5) |
|---|---|---|
| rand-A | +5.0% | +3.2% |
| rand-B | +0.1% | +1.4% |
| rand-C | +10.2% | +4.9% |
| rand-D | +0.7% | +4.1% |
| **RAND total** | **+5.5%** | +3.9% |
STACKED broaden'ит loose (rand-D +4.1, rand-B +1.4) но КРАТЕР rand-C (+4.9 vs +10.2):
double-count congestion (base=dyn squashed + post-excess) переусиливает на tight. Total
ниже. **Вердикт: REPLACE (mode 0) — лучший apply-mode** {REPLACE +5.5/+7.4 > EXCESS
+6.5 > STACKED +3.9}. Ship остаётся REPLACE λ6 random_only budget_ms=40. mode 1/2 —
флаги default-off (записаны). rand-C REPLACE +10-15% across runs = 2-rep шум магнитуды,
знак устойчив.

### Следующее: coverage-свип budget_ms (code-free) — на rand ~30 строк/recompute при
40ms; больше coverage может вытащить rand-B/D без rand-C-tradeoff. Затем (если зайдёт):
cell-level Дейкстра (4× дешевле → больше coverage).

### iter15: budget_ms coverage-свип (Run I, median 2, RANDOM REPLACE λ6) — 40 оптимум
| budget_ms | RAND total | vs 40 | rand-C rows |
|---|---|---|---|
| 40 (ship) | 46575 | — | 986 |
| 100 | 46626 | +0.1% | 1168 |
| 0 (uncap) | 46446 | −0.3% | 1185 |
Coverage растёт с budget (rows 986→1185), но throughput ПЛОСКИЙ (±0.3% шум) → coverage
НЕ узкое место (rand-B/D имеют полное покрытие, их непобеда = compression-squash +
loose budget, не coverage). budget_ms=40 — лучший баланс. **Ship-конфиг финализирован:
REPLACE λ6 random_only budget_ms=40.** Дальнейший tuning в этой фиче — в пределах шума.

### iter16: финальная end-to-end валидация флагмана (Run J, median 2, full set)
dijkstra off(l0) vs ship(l6=kDefaults λ6 random_only budget40):
| group | off | ship | Δ |
|---|---|---|---|
| rand | 43857 | 46174 | **+5.3%** (rand-C +10.2, rand-A +2.8, rand-D +2.5, rand-B ~0) |
| simple | 794 | 806 | +1.6% (шум) |
| tunel | 4218 | 4087 | −3.1% (ШУМ: tunnel map_type=SIMPLE, НЕТ [DIJKSTRA]-строк → dijkstra gated OFF, байт-в-байт; tunnel-18 ship[245] = backtracking-крон, не dijkstra) |
| maze/room | 3387 | 3352 | −1.0% (шум, gated off) |
| **ALL** | 52256 | 54419 | **+4.1%** |
Ship валидирован: dijkstra даёт +5.3% на random, не-random байт-в-байт (random_only гейт
работает — подтверждено map_type=SIMPLE + отсутствием [DIJKSTRA]-логов на tunnel). Дельты
узких = 2-rep STEP-шум (карты вроде tunnel-18/22 свингуют ±15% независимо от dijkstra).

## iter17: воркфлоу #2 (congestion-next-lever) — congestion-работа ЗАВЕРШЕНА
20 агентов, 15 unique идей, **14 ОТВЕРГНУТЫ** (все verified по коду):
- **dijkstra-on-warehouse**: coverage-infeasible — warehouse 154k nodes → ~14ms/строка →
  budget_ms=40 строит ~3 строки/recompute → 0.4-1.1% покрытие тысяч целей → REPLACE не
  фирит (no-op, крадёт solve). REJECT.
- **scheduler-congestion** (TOPK get_dist): избыточен с planner-reroute (planner уже
  обходит congestion) + RACE с BACKGROUND-scheduler-потоком (heatmap single-reader). REJECT.
- **percentile-norm / stuck_cap / directional/conflict/swap signal / decay-tuning**: уже
  тестированы (iter6 PRESENCE>WAIT/MOVEMENT; iter8 MAXNORM) или мёртвые (MAXNORM scale-инв.
  к decay). REJECT.
- **robot_power / op-ranking / backtrack-eviction congestion**: избыточно (те же пути уже
  сортируются по robot_power/smart_dist). REJECT.
**Единственное worth-doing (conf 0.78): де-риск аддитива на eval.** Аддитив (stuck=3) УЖЕ
LIVE на warehouse/orz/bos (gate `!stuck_random_only`, =false), тюнился только на dense/
simple/tunel. Риск низкий (компрессия off → λ·norm≤3 vs HM в сотнях = <2% пертурбация;
fulfill-A/B прошлый 1-rep +0/+2.8% не регрессил). Run K: stuck 0 vs 3 на fulfill-A/B/C+bos
(--parallel 2 --threads 16, дефолт-параметры). Если регресс → gate (восстановление очков);
если neutral → де-риск сабмита.

**ВЫВОД:** congestion/heatmap-рычаг исчерпан. Reliable score-win сессии: dijkstra +5.3%
rand (валидирован, баг-фикс). Дальнейшие congestion-расширения отвергнуты агентами по коду.
