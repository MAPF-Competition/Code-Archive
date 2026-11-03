# TICK improvement campaign — сводка (2026-06-22)

Цель: поднять скор `LORR_PLANNER_MODE=TICK` (EPIBTX). Итог: **+17.3%** (51251→60106),
вровень с SYNC_STEP. Один флаг `LORR_TICK_ADAPTIVE_COMMIT=1` (default-off → флагман
STEP байт-в-байт).

## Корневая причина (deep-dive)
Полный разбор «почему TICK < STEP/SYNC» — [`../../solution/readme/planners/planner_mode_deep_dive.md`](../../solution/readme/planners/planner_mode_deep_dive.md).
Кратко: дело НЕ в частоте вызова, а в **commitment'е whole-fleet joint-плана**.
`TICK ≡ SYNC_STEP(period=1)`; `SYNC_STEP(period=action_cost)` коммитит горизонт и
выигрывает (+17%). На больших картах TICK churn'ит повороты (rot/fwd 0.88 vs 0.73).
Инструмент сырья — `LORR_MICRO_AGENT_TRACE` (буферизованный per-agent json).

## Лестница итераций
| iter | идея | Σ29 | вердикт | файл |
|---|---|---:|---|---|
| — | plain TICK | 51857 | baseline | — |
| 1 | executor carryover `stable_plan` | 39406 | **−23%** провал (joint-break) | [iter1_results.md](iter1_results.md) |
| 2 | solver freeze committed `LORR_EPIBTX_FREEZE_COMMITTED` | 49002 | **−5%** (over-reserve tail, kills joint-opt) | [iter2_results.md](iter2_results.md) |
| 3 | adaptive whole-fleet commit (boundary) | 56382 | **+8.7%** | [iter3_results.md](iter3_results.md) |
| 4 | + early-resolve pct sweep | 55738-57080 | early-resolve тупик; boundary best | [iter4_results.md](iter4_results.md) |
| 5 | + STALE_FLUSH | **59399** | **+14.5% ≈ SYNC** ✅ | [iter5_results.md](iter5_results.md) |
| confirm | один флаг, within-run | **60106** | **+17.3%** clean A/B | — |
| fulfill | большие карты | =SYNC | works, STEP wins fulfill | [fulfill_verification.md](fulfill_verification.md) |

## Ключевой урок
**Per-agent commitment (нести/морозить отдельных агентов) ломает/убирает
joint-оптимизацию EPIBTX — её главную силу.** Работает только commitment ВСЕГО
флота сразу (whole-fleet), без cherry-pick. adaptive-TICK по конструкции = SYNC →
лучший на мелких (+17% над plain TICK), на fulfill уступает async-STEP.

## Реализация (default-off, флагман байт-в-байт)
- `LORR_TICK_ADAPTIVE_COMMIT=1` — `next_command_tick_adaptive_commit` в
  `executor_dispatch.cpp`: re-solve всего флота на primitive boundary, между — GO
  по закоммиченному staged; `process_new_plan_micro` не чистит staged.
- `LORR_TICK_COMMIT_STALE_FLUSH` (default-on под adaptive) — un-stick committed-F.
- `LORR_TICK_COMMIT_RESOLVE_PCT` (default -1 = boundary-only; early-resolve — тупик).
- `LORR_EPIBTX_FREEZE_COMMITTED` (iter2) — негатив, default-off.

## Сырьё
- `bench_results/tick_adaptive_commit_20260622/` (мелкие, within-run A/B)
- `bench_results/tick_adaptive_commit_fulfill_20260622/` (fulfill-A/B)
- `bench_results/epibtx_planner_mode_trace_20260622/` (per-tick trace + README)
- Реестр — [`../../BENCHMARK_BASELINES.md`](../../BENCHMARK_BASELINES.md) (секция deep-dive).

## Открытое направление (следующий autoresearch)
Превзойти SYNC: вернуть plain-TICK реактивность на крошечной simple без потери
commit на dense. Кандидаты: **per-tick reservation (`reservation_mode=1`) +
incremental plan maintenance** — поддерживать план, при новом solve сверять
прогресс агентов (кто продвинулся, кто mid-primitive, кто in_delay) и
доделывать/чинить/достраивать план, а не пересобирать cold.
