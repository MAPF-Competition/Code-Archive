# iter3 — near-goal-deprioritize (снизить вес БЛОКЕРА) поверх uniform-RO — НЕГАТИВ (planning-21)

Гипотеза (из урока stuck-flatten iter2: «анлок требует СНИЗИТЬ вес БЛОКЕРА, не поднять жертву»):
понизить robot_power агентов близко к цели (HM-dist <= dist) множителем factor — точечно опускает
вес near-goal БЛОКЕРА (vs uniform, равняющий ВСЕХ до 1) → sacrificial ещё выгоднее. Применяется
ПОСЛЕ сорта (только consider()-objective, не build-order). RANDOM-only. Контр-эксперимент к моей
гипотезе «это пересакрифайсит → срежет imminent-завершения».

Флаги `LORR_EPIBTX_NEARGOAL_DEPRIO_DIST` (0=off) + `_FACTOR` (1.0=no-op). epibtx.cpp recompute.

## A/B (rand p16×t1 10k SYNC_STEP, uniform-RO ВКЛ, dist=5, factor∈{1.0,0.5,0.1})
factor=1.0 = uniform-RO baseline (множитель ×1.0 exact → байт-в-байт):

| scenario | f1.0 (uniform-RO) | f0.5 | f0.1 |
|---|---|---|---|
| **rand-A (EVAL)** | 19635 | 19486 (−0.76%) | 19485 (−0.76%) |
| rand-B | 9006 | 8885 (−1.34%) | 8986 (−0.22%) |
| rand-C | 31831 | 31951 (+0.38%) | 32018 (+0.59%) |
| rand-D | 15352 | 15458 (+0.69%) | 15701 (+2.27%) |
| **TOTAL** | 75824 | 75780 (−0.06%) | 76190 (+0.48%) |

## Вердикт: НЕГАТИВ (within-noise; eval rand-A регрессирует)
eval rand-A −0.76% обоими factor (deprio срезает imminent-завершения на rand-A). Total within-noise
(f0.1 +0.48% тащит ТОЛЬКО rand-D +2.27%, но rand-A/B вниз → mixed = шум). **Гипотеза «пересакрифайс»
ПОДТВЕРЖДЕНА:** для throughput хочется чтобы near-goal агент ЗАВЕРШИЛ (вот-вот сдаст задачу); опускание
его веса ниже хвостов held-back'ает завершения.

## Урок — RAND OBJECTIVE-ОСЬ ЗАКРЫТА ОКОНЧАТЕЛЬНО
**uniform (вес=1 всем) = ОПТИМУМ rand-objective.** Три точки доказывают:
- exp3 (флагман): sacrificial-lock (блокер не уступает) → rand-плато.
- uniform (=1): анлок, максимизирует #progressing → **+6.3% (captured, PR #15)**.
- near-goal-deprio (<1 блокеру): пересакрифайс → −0.76% eval (срезает завершения).
И подъём жертвы (stuck-flatten iter2) тоже не бьёт uniform. → симметрично: отклонение веса блокера
в ЛЮБУЮ сторону от uniform хуже. uniform = вершина. **rand тщательно закрыт по objective; вместе с
search (anneal dead, iter1) → rand-пространство ПОЛНОСТЬЮ исчерпано.** Флаг default-off planning-21.
