# TrafficFlow fulfill — итерация 2: congestion-presence root-fix → +37% fulfill-A (знак разный!)

**Дата:** 2026-07-13. Стенд: no-delay, p2×t16, EPIBTX(3) SYNC_STEP, v2-GG, 10k, DHM-off.

## Реализовано (default-off, 3 правки)
Оживлён congestion-presence канал (был мёртвый no-op — presence-режим делает traffic_.clear()):
1. `epibtx_tflow_service.hpp` — accessor `TflowSnapshot::presence_at(cell)`.
2. `epibtx_tflow_service.cpp` — копировать presence в снимок когда `tflow_presence &&
   congestion_penalty_lambda>0` (раньше только под dump-гейтом).
3. `epibtx_score.cpp` — congestion-блок при `tflow_presence` читает `snap.presence_at(end_pos)`
   (реальная плотность агентов) вместо пустого traffic. Штраф ВНЕ stale-guard (always-on).
Тест: congestion_penalty_lambda {0,2}, follow-потребление off (reward=penalty=0) → изолирует
density-канал. presence_threads=4.

## Результаты (numTaskFinished, 1 прогон)
| Сценарий | baseline (без TF) | λ=0 контроль (presence on) | λ=2 congestion-presence |
|---|---|---|---|
| fulfill-C-D2H | 42185 | 36925 (−12.5%) | 33034 (−21.7%) |
| fulfill-A | 8763 | 8332 (−4.9%) | **12019 (+37.1%!)** |

## Выводы
- **congestion-presence РАБОТАЕТ на fulfill-A: +37%** (12019 vs 8763; +44% vs контроль 8332).
  Санити OK (throughput 1.202, follow off, congLam=2 — чистый density-канал, не артефакт).
- **Знак ПРОТИВОПОЛОЖНЫЙ на C-D2H: −21.7%.** Гипотеза: fulfill-A = uniform задачи → реальные
  динамические заторы, presence-density их избегает; C-D2H = distance-based → GG уже задал
  оптимальный структурированный поток, presence-объезд его ломает.
- **presence-overhead (контроль):** C-D2H −12.5% (budget 3000, CPU-кража бьёт сильнее),
  fulfill-A −4.9% (budget 5000). Разница контроль vs λ=2 = ЧИСТЫЙ congestion-эффект (overhead в обоих).
- Итерация 3: воспроизвести +37% (two-run), свип λ {1,2,4}, presence_threads=1 (guide-пути для
  congestion не нужны → снизить overhead). Разобраться с C-D2H (низкий λ? гейт по task-dist?).

## ⚠ Гейт-вопрос (feedback_no_hybrid_planner)
Знак разный fulfill-A vs C-D2H — оба WAREHOUSE, разница в task-distribution. Гибрид по map_type
запрещён; по task-dist внутри warehouse — открытый вопрос. Валидация под REAL delay + flagship
PEPIBTX_LNS обязательна перед сабмитом.
