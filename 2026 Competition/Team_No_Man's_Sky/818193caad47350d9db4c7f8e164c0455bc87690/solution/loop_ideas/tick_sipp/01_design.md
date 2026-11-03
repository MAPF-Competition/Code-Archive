# Дизайн round-2: tick-TRUE резервация в EPIBTX (reservation_mode=2)

Дата: 2026-07-11. Ветка `planning-42/tick-sipp-planner`. Основа — три отчёта разведки
(механика EPIBTX / интеграция / тайминг-модель) + разборы iter1 и planning-14.

## Открытие, на котором строится дизайн

Верифицировано по коду (Simulator.cpp:211-241 staged-consume, ActionModel.cpp:454-518):

- **W-оп исполняется за 1 тик; F/R/C — за `max_counter` (amc, 3..10) тиков.**
  Длительность униформна per-map (env->max_counter), НЕ per-action и НЕ per-robot;
  единственная асимметрия — W.
- **Агенты постоянно фазово сдвинуты** относительно mc-сетки solve-boundary:
  каждый W-оп (1 тик), каждый delay-stall (замораживает counter), каждый
  ActionModel-downgrade (F→W), каждый head_conflict_guard hold сдвигают фазу.
  Ни один режим НЕ гарантирует primitive_progress==0 на границе solve.
- SYNC_STEP (simple/tunnel/maze/room) подаёт планеру РЕАЛЬНОЕ mid-primitive
  состояние; STEP (rand) — предсказание с counter=0 (фаза стирается).

## Почему обе прошлые модели — фикции

| модель | время W | фаза агентов | итог |
|---|---|---|---|
| mode 0 (depth, флагман) | 1 op-слот (= mc тиков фиктивно) | все на сетке | согласованная фикция |
| mode 1 (tick, iter1) | Δ=mc тиков | все base=0 | фикция ×Δ + W over-reservation |
| **mode 2 (round-2)** | **1 тик** | **из primitive_progress** | **время таблицы ≈ реальному** |

planning-14 standalone (−19%) и param-wait (−66..−98%) — крайние формы той же
W-over-reservation + отсутствие цены времени. EPIBTX_ASTAR (паритет) показал, что
гибкость перебора БЕЗ смены модели времени не рычаг. Непротестированная комбинация
ровно одна: честное время + цена времени в скоринге.

## Механизм ожидаемого выигрыша

1. **Планер перестаёт переплачивать за yield**: в depth-модели «уступить и поехать»
   (WFF) выглядит как задержка на полный op-слот (~mc тиков); реально это 1 тик.
   Пул УЖЕ содержит эти опы (WFW/WWF живы, дедуп по позиционному вектору) — но
   модель их систематически недооценивает по времени и неверно резервирует.
2. **Меньше fiction-mismatch ошибок**: конфликт-чек в реальном времени → меньше
   ActionModel-downgrade'ов (реальный W + сдвиг фазы + каскад) и head-guard holds.
3. **Фазовые окна**: mid-primitive агент (после delay/W) освобождает клетку в
   известный реальный тик — соседи могут планировать впритык, а не по сетке.

## Спецификация mode 2

`LORR_EPIBTX_RESERVATION_MODE=2` внутри EPIBTX (никакого нового PlannerType:
standalone-форк — повторение структурной ошибки planning-14; вся машинерия
build/push/journaling/clear/op_inherit/persistent-STEP наследуется как есть).

### Тайминг опа

Для робота r с состоянием (move_phase, progress p, duration mc) и опа op[0..depth):
- `t = 0`; если r mid-primitive (primitive_lock форсит op[0] = продолжение):
  первый оп занимает `mc − p` тиков (остаток), не полное окно.
- далее per-action: W → 1 тик; F/R/C → mc тиков.
- in_delay агенты: якорим по текущему состоянию (delay непредсказуем, как и
  сейчас; существующие stuck-F/skipped ветки зеркалим на tick-true раскладку).

### Раскладка резервации (форма из mode 1, тайминг честный)

- F, окно [t, t+d) (d = mc или mc−p): prev на [t, t+d−1), next на t+d−1,
  masked forward_edges на t+d−1. (Форма prev-до-предпоследнего подтверждена
  iter1: сокращение → −40% коллизий; освобождение prev на последнем тике — ок.)
- R/C, окно [t, t+d): prev на [t, t+d).
- W: prev на [t, t+1).
- **Tail-hold**: после конца опа (t_end < T) конечная клетка резервируется на
  [t_end, T) — честно (агент там стоит), и это аналог trailing-W в mode 0.
- `T = depth·mc + mc + 1` (запас на фазовый сдвиг + W-хвосты), `time_slots_=T`.
- Тихих обрезок НЕТ: выход слота за T = ASSERT (урок planning-14, capacity-баги).

### Скоринг: в v1 НЕ трогаем (одна переменная в A/B)

Решение после чтения скоринг-пайплайна: kDefault `dist_compress_mode=2` (LOG1P
активна на rand через random_only-гейт + rand-override scale=16) — любая смена
единиц raw ломает калибровку компрессии. Пул кандидатов mode 2 не расширяется
(те же опы, что в mode 0), поэтому канал катастрофы param-wait (новые бесплатные
wait-кандидаты) отсутствует. v1 изолирует ЕДИНСТВЕННУЮ переменную — правдивость
конфликт-модели. Цена времени (time-tiebreak в слоте `−desired` / K·ticks) —
отдельный слой v1.5 под своим флагом, если v1 покажет сигнал.

### Совместимости (форс-офф как в mode 1)

- multi_conflict / bargaining (журнал depth-индексный) — off (дефолт и так off).
- PEPIBTX_LNS2 solve_mt fallback: гейт `reservation_mode != 0` (сейчас `== 1`).
- EPIBTX_LNS поверх mode 2 работает через тот же API — но НЕ тестировать, пока
  greedy-ядро не в плюсе (урок: LNS на плохой модели усугубляет).

## Верификация

- Смоук: сборка через run_remote (build-only), затем mode 2 vs mode 0 на паре
  сценариев — 0 ASSERT'ов, errors (requested≠actual) не выше mode 0.
- A/B: `--scenario dense --planners EPIBTX --epibt-depth 3 --steps 10000
  --parallel 64 --threads 1 --env-sweep LORR_EPIBTX_RESERVATION_MODE=0,2`
  (within-run пара, реальный pDelay, CONFIG sched/exec/guid; mode-overrides карт
  остаются: simple/tunnel/maze/room=SYNC_STEP, rand=STEP). Максимум 2 прогона.
- Диагностика покомпонентно: solve_ms, planner errors, доля W-опов в desires,
  fallback-каунтеры — чтобы при нейтрале/минусе видеть ГДЕ фикция не окупилась.

## Риски

- get_used дороже ~×(mc) на слот-обходе (planning-14 это видел) — бюджеты малых
  карт (500-3000ms) с запасом, но следить за solve_ms.
- rand (STEP, 60% тотала) теряет фазовую часть выигрыша (prediction стирает
  counter) — остаётся W=1-семантика. Опционально later: LORR_EPIBTX_ZERO_PREDICT.
- Если ActionModel-семантика dest-занятости отличается от предположения — ловить
  на смоуке по errors; форма prev/next из mode 1 уже проверена корректной.
