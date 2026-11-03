# iter2 results — threshold sweep + КРИТИЧНАЯ noise-находка

Команда:
```
PULL_JSON=0 ./scripts/run_remote.sh --scenarios dense --threads 1 --parallel 16 \
    --env-sweep LORR_EPIBTX_STUCK_LAMBDA=0,1 --env-sweep LORR_EPIBTX_STUCK_THRESHOLD=0,5,20
```
λ=0 × thr={0,5,20} → 3 ИДЕНТИЧНЫХ конфига (apply-блок гейтится λ>0) = 3 noise-реплики.

## ГЛАВНОЕ: шум одиночного прогона огромен

3 идентичных baseline-прогона (λ=0) расходятся по throughput:
| map | baseline noise (range/mean) |
|---|---|
| maze-B | **±19.3%** |
| rand-A | **±11.1%** |
| room-A | ±8.2% |
| rand-D | ±7.6% |
| rand-C | ±7.0% |
| rand-B | ±3.7% |
| maze-A | ±0.0% |
| room-B | ±0.3% |

**Вывод: эффект фичи (~5%) МЕНЬШЕ шумового пола одиночного прогона.** iter1
«rand-A +5.6%» был ШУМОМ, а не сигналом. Single-run сравнения на high-throughput
картах бесполезны.

## Источник шума (диагностировано по коду)
- `DelayGenerator rng(config.seed)` → delay ДЕТЕРМИНИРОВАН по seed (НЕ источник).
- Remote = 64 ядра, parallel=16, loadavg~0 → НЕ CPU-контеншн.
- Источник: **STEP async-deadline-гонка**. Async-воркер планирует горизонт под
  wall-clock дедлайн; main thread поллит результат с дедлайном. Timing-jitter →
  иногда свежий горизонт используется, иногда fallback (stale/forced) → разные
  планы → ±10-20% throughput. Неустранимо в STEP (it races the clock).

## threshold-эффект (с учётом шума)
Почти всё В ПРЕДЕЛАХ ШУМА → нет чистого сигнала. На low-noise картах:
- maze-A (±0%): λ1 -1.9% (реальный мелкий минус).
- room-B (±0.3%): λ1 thr0 -2.7%, thr5 +2.0% → threshold помогает (мелко).
- rand-B (±3.7%): λ1 +1.8..+2.9% (на грани).
Высоконойзовые (rand-A/C/D, maze-B, room-A): всё в шуме, вывода нет.

## ПИВОТ МЕТОДОЛОГИИ: мерить в SYNC_STEP
STEP шумит из-за async-гонки. **SYNC_STEP** (PlannerMode, solver синхронно на
main thread без async-воркера — executor_dispatch.cpp:3693) НЕ имеет гонки →
ДЕТЕРМИНИРОВАН (фикс passes + seeded delay) → single-run валиден. §3 NB разрешает
SYNC «для контроля». Execution-side коллектор и apply работают в SYNC_STEP так же
(всё на main thread, даже без cross-thread race).

План: iterate формулы на SYNC_STEP (чисто, быстро, single-run), победителя
валидировать на STEP реплики+медиана. Effect-direction должен переноситься
(тот же планер/apply).

## Следующий шаг
SYNC_STEP determinism-check (2 реплики идентичны?) + λ-свип {0,1,2,4} на dense.
Если детерминирован — фича research резко ускоряется.
