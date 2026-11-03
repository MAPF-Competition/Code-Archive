# fulfill-C iter6 — STEP_PERIOD rewire + sweep (по директиве юзера)

Юзер: оставить STEP, но сделать период вызова планнера настраиваемым и свипнуть
1,2,3,... Сейчас планнер зовётся каждые action_cost=10 тиков; короче период =
свежее предсказание = меньше divergence.

## Что было сломано
`LORR_STEP_PERIOD` был полу-разведён: менял ТОЛЬКО consume-boundary
(executor_dispatch.cpp:3130), а launch-gating (4121) и глубина предсказания
(2939/2941) хардкодили action_cost → при period<action_cost воркер не стартовал
на off-grid boundary → stale staged → свип мерил мусор.

## Фикс (6 правок, executor_dispatch.cpp)
1. Хелпер `step_boundary_period(action_cost)` (читает LORR_STEP_PERIOD; unset → action_cost).
2. launch_async_step_solve_after_guard: `boundary_period` локально.
3. worker-budget cap = `boundary_period * action_time - 20` (было action_cost).
4. predict-глубина = `boundary_period` (было action_cost) — предсказываем до СЛЕД boundary.
5. consume-boundary через хелпер (убрал дубль).
6. launch-gating `% step_boundary_period` (было `% action_cost`).
7. wait_until budget через период.
Default (unset) → action_cost везде → флагман байт-в-байт. SYNC_STEP не тронут.

## Механизм
period=K: re-plan каждые K тиков, predict K вперёд. Агент, завершающий примитив,
получает staged, спланированный ≤K тиков назад на near-actual → выполним. Меньший
K → свежее → меньше stall. Tradeoff: budget=K×100ms; K=1→80ms режет solve (82ms);
sweet spot ожидаю K=2-3.

## Свипы
- tunnel-proxy (tunfc-12/18, ac=10): шумно/неубедительно (throughput 100-220,
  высокая дисперсия) — слабый прокси, не показателен. Проводка работает (period
  меняет поведение, сборка rc=0).

### ★ fulfill-C period-sweep (10000 тиков, EPIBTX/STEP флагман, тот же бинарник)
| LORR_STEP_PERIOD | finished | throughput | vs baseline (4437) | vs SYNC (8689) | [PRED] div |
|---:|---:|---:|---:|---:|---:|
| **1** | **8326** | **0.833** | **+87.6%** | **95.8%** | 1.08% |
| 2 | 6421 | 0.642 | +44.7% | 73.9% | 1.19% |
| 3 | 4490 | 0.449 | +1.2% | — | — |
| 5 | 4591 | 0.459 | +3.5% | — | — |
| 10 (baseline=action_cost) | 4437 | 0.444 | — | 51.1% | ~36% |

**Вывод: period=1 — оптимум, закрывает 96% разрыва STEP→SYNC, оставаясь в STEP**
(async, worker_ms 52-65 < 80ms budget, got_async=1.00, dead_ticks~0). Divergence
рухнул 36%→1.08%. Кривая резко немонотонная: помогает только очень короткий период
(1 ≫ 2 ≫ 3≈5≈10). Это и есть фикс STEP без if/SYNC.

## Открытый вопрос (валидация перед запеканием)
period=1 глобально = переплан каждый тик ВЕЗДЕ. Риск на больших картах (iron/orz/bos):
budget воркера = period×action_time = 80ms при period=1, а их solve тяжелее → может
не успеть → блокировки/cut. Нужна валидация `LORR_STEP_PERIOD=1,0` (0=baseline) на
fulfill-A/B + dense + iron/orz/bos. Если period=1 вредит большим — нужен компромисс
(глобальный period не может быть и 1, и ≥5; per-map = if, запрещено).
