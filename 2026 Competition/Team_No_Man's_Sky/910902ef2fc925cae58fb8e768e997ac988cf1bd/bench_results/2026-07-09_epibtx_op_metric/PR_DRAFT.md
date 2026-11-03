# [in process] planner: hit_tail_mode=4 — анти-спин + at-goal promotion на errand'ах (planning-39)

Статус: в работе

## Итоговый кандидат: hit_tail_mode=4 (дефолт ветки)

mode4 = mode3 (next-wp penalty-only на hit-хвостах) + AT-GOAL PROMOTION (цель под ногами →
скорим op'ы сразу к targets[1]). **Флагман PEPIBTX_LNS dense 5-run: +0.64/+1.17/+1.69/+0.72/
+0.38 (avg +0.92%), simple-1 78-82→93 (+16%) во всех прогонах.** EPIBTX_LNS 6-run avg +1.30%.
EPIBTX standalone: mode4 ломает maze (−7.6, жадный без repair) — но EPIBTX не шипится; для
него оптимум mode3 (+2.30%). kDefaults ветки = hit_tail_mode=4 (пост-ревью фикс: коммит
43fa322c менял только комментарий).

Побочно вскрыт и ПОЧИНЕН базлайновый краш-класс (~1-2%/LNS-ячейку, SIGSEGV в unmodifiable
Simulator: один 100ms-хиккап next_command в последних тиках → dead-tick записи за пределы
чанк-буферов). Писатели hot-path: predict-NDJSON per-round fflush + unbuffered stderr-лог
(std::cerr unitbuf). Фиксы: setvbuf 64KB + отложенный flush из saveResults. Верификация на
краш-композиции: 4/200 → 1/200 → 0/200. Механика bench-only (LORR_STATS; eval не затронут).

## Гипотеза / изменение

Кампания planning-39 (метрика операций EPIBTX, `get_smart_dist_IMPL`). Корень «холостых
кручений» найден target-trace'ом на simple-1 (1 агент, 3×3): при цели ПОД НОГАМИ (errand
назначен/завершается) early-hit даёт dist=0 всем op с неподвижным первым шагом, и тай-брейк
`−desired` выбирает движение-тяжёлый спекулятивный разворот (RFF/CFF), чьё направление
флипает от валидности хвоста при смене ориентации → холостая пара R↔C на каждом errand'е
(~весь rotate 42% simple-1). Прежние диагнозы (diagonal axis-tie прошлой сессии,
шедулер-churn) опровергнуты трейсом с печатью target.

**Фикс: `hit_tail_mode` (env `LORR_EPIBTX_HIT_TAIL_MODE`; механика mode3, дефолт ветки = 4 = mode3+promotion):**
- hit-op, чей post-arrival хвост УВОДИТ от следующего waypoint'а задачи
  (`robots[r].targets[1]`), получает +1 HM-юнит → спекулятивные развороты проигрывают;
  «закрыть errand стоя и ехать к следующему» выигрывает ничьи через существующий индексный
  тай-брейк БЕЗ score-инфляции (reward-вариант mode2 рефутирован: dist=−1 < WWW=0 раздувал
  diff и валил разреженный maze до −12.7%).
- Без следующего waypoint'а (последний errand) — fallback: +1 повороту после прибытия.
- Не-hit ordering не задет (hit ≤ 3 < 4 ≤ min non-hit raw); LNS-rollback телескопируется
  (smart_dist_dp прекомпьютится за solve).
- Флагман PEPIBTX_LNS наследует фикс (PEPIBTX_LNS2 : EPIBTX_LNS : EPIBTX, IMPL общий).

## Результаты

### dense (EPIBTX, 50 ячеек, 10k тиков, p64×t1, within-run A/B 0↔3, 2 прогона)

| группа | run F | run G | 2-run avg |
|---|--:|--:|--:|
| simple | +11.2% | +10.6% | **+10.9%** |
| tunnel | +1.0% | +1.2% | +1.1% |
| maze | +4.3% | +3.3% | **+3.8%** |
| room | +0.8% | +1.1% | +1.0% |
| rand | +1.8% | +0.3% | +1.05% |
| **Σ** | **+1.95%** | **+1.00%** | **+1.47%** (все 5 семейств в плюсе в обоих прогонах) |

### big (EPIBTX, fulfill-A / bos / orz, 10k тиков, p2×t16, within-run A/B 0↔3, 1 прогон)

| карта | mode0 | mode3 | Δ% |
|---|--:|--:|--:|
| fulfill-A | 23237 | 23409 | +0.7 |
| bos | 15219 | 15267 | +0.3 |
| orz | 8097 | 8046 | −0.6 |

Всё в 1-run шуме больших карт (1-3%) → **нейтрал** (at-goal boundary — малая доля тиков
на больших картах). Регрессий нет — валиден как глобальный дефолт.

### флагман (PEPIBTX_LNS, dense 50 ячеек, p64×t1, within-run A/B 0↔4, 2 прогона)

| группа | run 1 | run 2 |
|---|--:|--:|
| simple | +9.7% | +10.9% (simple-1: 80→93, **+16%**) |
| tunnel | −1.3% | +0.3% |
| maze | −2.2% | +2.1% |
| room | +4.1% | +0.5% |
| rand | +0.3% | +1.1% |
| **Σ** | **+0.64%** | **+1.17%** (avg **+0.9%**) |

EPIBTX_LNS 6-run: +1.60/+0.92/+1.68/+1.02/+0.73/+1.82 (avg +1.30%). Итог флагмана — 5-run avg +0.92% (см. шапку).

### флагман big (PEPIBTX_LNS, fulfill-A/bos/orz, p2×t16, within-run 0↔4, 1 прогон)

fulfill-A +0.4%, bos −0.1%, orz +0.2% — нейтрал (1-run шум), регрессий нет.

## Побочные знания кампании

- op_inherit map-split: rand +5.8% / tunnel −5.4% (изоляция inherit_bonus 0↔4).
- obj_profile Δ-комбайнеры (β first-step-bonus / κ penalize-backward, целая HM-шкала):
  выбор op почти не флипают, Σ в шуме — endpoint-base доминирует. Discounted (γ<1) myopic.
- op-type reward (движение≻WAIT на ничьих) несущий: убрать = −41%.
- Метрики motion: delay% / planned-wait% / dead% разделены (analyze.py кампании).

Сырьё: `bench_results/2026-07-09_epibtx_op_metric/` (RESEARCH.md, архивы 00-31).
