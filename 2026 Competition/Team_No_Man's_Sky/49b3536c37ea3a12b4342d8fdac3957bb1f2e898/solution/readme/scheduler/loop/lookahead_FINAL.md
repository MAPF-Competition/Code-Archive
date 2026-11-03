# Lookahead scheduler — финал autoresearch-цикла

## Идея
Свободных роботов ~50/10000, задач ~5000. Расширяем пул назначения: помимо
свободных, в матчинг добавляем top-K **скоро-освобождающихся** занятых роботов,
спозиционированных в точке завершения их текущей задачи (+ остаток пути как
cost-офсет). Они конкурируют за задачи в Hungarian и «уводят» их у свободных
роботов; в фреймворк их назначение НЕ пишется (занятый держит текущую задачу) —
забранная задача достаётся claimer'у, когда он освободится (реализуется через
серию вызовов, без персистентного состояния).

## Победитель (подтверждён, медиана 3 повторов, threads=1)
**TOPK_HUNGARIAN_GREEDY + lookahead, K = 20% от числа свободных задач**, depth=1.

Флаги (default-off; всё под env, kDefaults без изменений):
- `LORR_TOPK_HUNGARIAN_LOOKAHEAD_PCT=20` — K = pct% × free_tasks (адаптивно под размер карты).
- `LOOKAHEAD_BASE=0` (free_tasks), `QUEUE_DEPTH=1`, `LOOKAHEAD_OFFSET_WEIGHT=1` — дефолты.

## Результат (simple+tunel+maze-A/B+room-A/B+rand-A/B/C/D, медиана 3 прогонов)
| группа | pct=0 | pct=20 |
|---|--:|--:|
| simple | 832 | +0.6% |
| tunel | 4176 | +6.0% |
| maze-A/B+room-A/B+rand-A/B/C/D | 35540 | +5.7% |
| **ИТОГО** | 40548 | **+5.6%** |

Плюс на всех группах. Драйверы: maze-B +17.9%, rand-C +13.1%, tunel +6%, rand-A +5.1%.
room-A −1.7% (единственный лёгкий минус).

## Что отброшено (данными)
- **Абсолютный K** вместо процента: не масштабируется (K=200 ломает мелкие карты).
- **Высокий pct (30-100%)**: агрегат не растёт, room обваливается (−21% при pct100).
- **Multi-task цепочки (queue_depth≥2)**: пере-резервируют задачи, нетто −3…−8%.
  Помогает только лабиринту maze-A (+12%).
- **offset_weight (штраф ожидания)**: tradeoff — чуть тянет room/maze, но убивает rand.
- **congestion-aware cost** (ранее): congestion-share не двигался, эффект = шум.

## Нюанс fulfill-A
На fulfill (free_tasks~5000) pct=20 → K=1000, что было −1.4% (слишком большой K).
fulfill хочет pct~5-10 (K~250-500, там lookahead был +1-2%, шумно). Один глобальный
pct не оптимален и для fulfill, и для cross-map. Компромисс ~pct10-15 или
подтвердить отдельно. Для submission (метрика = суммарный throughput) cross-map
выигрыш доминирует.

## Реализация
`solution/src/scheduler/hungarian/topk_hungarian_greedy_scheduler.{hpp,cpp}`:
build_lookahead_pool (отбор top-K + eff_k из pct), get_dist (source/offset override),
solve restore. Config: `solution/src/utils/config.{hpp,cpp}` TopkHungarianGreedyConfig.
