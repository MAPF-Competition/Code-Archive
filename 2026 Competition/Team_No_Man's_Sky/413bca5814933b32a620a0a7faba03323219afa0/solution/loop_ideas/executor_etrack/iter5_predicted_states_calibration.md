# iter5 — Calibrated predicted_states forward-projection (idea #3)

Ветка: `execution-2/predicted-states-calibration`. Скрин-фрейм (по указанию юзера):
**MSEPIBTX(3)**, mode=DEFAULT (executor активен), scheduler TOPK_HUNGARIAN_GREEDY,
GG ENABLE, `LORR_TEST_OVERRIDES=0`, executor PRIORITY_TPG, real pDelay, 10k тиков,
p4×t16. fulfill-A/B (executor-headroom = warehouse congestion).

⚠️ dev-фрейм MSEPIBTX = быстрый скрин; финал E-track валидируется на TFOG-планере
(`--planners DEFAULT --guidances DISABLE`). max_passes уже обжигал: dev +7% → eval регресс.

## Гипотеза (idea #3)
Планер планирует от `env->curr_states` = `predicted_states`, которые executor вернул
прошлым раундом (verified: `bridge_state_convert.cpp:82` `planning_state`,
`:131` `copy_planning_snapshot` читают `env->curr_states`). Сейчас predicted =
эндпоинт `window_size` MCP-субтиков (`executor_priority_tpg_policy.cpp` second pass,
`curr_states` → `predicted_states`). pos_miss заявлен 50-90% — планер систематически
планирует для позиций, где агентов не будет. Калиброванная честная forward-projection
на реальный planning-горизонт должна снизить рассинхрон и улучшить план.

Контекст-якоря: zero-predict (`PREDICT_AS_SYSTEM`, predicted=system, горизонт 0) =
−16..−33% (планеру нужен speculative foresight). Значит правда где-то между 0 и
«слишком далеко». execution_track_research.md «Открытые вопросы» #5.

## Реализация (default-off, staging НЕ трогаем)
Флаг `LORR_EXECUTOR_PREDICT_HORIZON` (int, default 0 = выкл = текущее поведение).
При H>0 в конце `process_new_plan` (после trim, до `clear_transient`) `predicted_states`
пересчитывается `project_states_along_plan()`: старт от `env->system_states`, H субтиков
priority cell-reservation вдоль non-W/NA плана (тот же `compute_priorities`, что в
next_command). `staged_actions` (prefix-validated commitment) не меняется — двигается
только planner-facing soft-hint. O(H·N log N). Развязывает planner-input от staging-окна.

Файл: `solution/src/executor/executor_priority_tpg_policy.cpp`
- `predict_horizon_value()` (флаг-хелпер рядом с `predict_as_system_enabled`).
- `project_states_along_plan()` (после `compute_priorities`).
- хук в `process_new_plan` после trim.

Build на сервере: rc=0 (21s). Компилируется.

## Эксперимент
A/B-свип `--env-sweep LORR_EXECUTOR_PREDICT_HORIZON=0,1,2,3,5` (0=baseline). pos_miss
ловится автоматом (`LORR_PREDICT_QUALITY=1` default в benchmark.py) → колонки
`pos miss %`/`node miss %` в CSV. Локализация: смотрю, снижает ли H pos_miss и трекает
ли finished за этим. Порог сигнала: среднее по 2 прогонам или >2.5% single-run; fulfill
1-run шумит ~1-3%.

### Результаты
(заполняется после прогона `20260630T124534Z_10910`)

| H | fulfill-A finished | Δ vs H0 | fulfill-A pos_miss% | fulfill-B finished | Δ vs H0 | fulfill-B pos_miss% |
|--:|---:|---:|---:|---:|---:|---:|
| 0 (baseline) | | — | | | — | |
| 1 | | | | | | |
| 2 | | | | | | |
| 3 | | | | | | |
| 5 | | | | | | |

Вердикт: TBD.

## План кампании (после #3)
- **#1 flow-gate (degree-gated softening priority)** — главный приз −0.42 на E-track.
  Якорь: sort в `next_command` (`compute_priorities`+`stable_sort`, ~стр.1462). Гейт
  агрессивности reorder по observable: `degree(cell)≤2` (узкий проход, чистая функция
  карты) И local occupancy. Узко → склон к plan/FIFO; open → full priority. rand safe.
- **#2 conditional override (pass-through на free cells)** — ломает dense↔open trade-off.
  Якорь: GO/STOP fixpoint (~стр.1516-1579). Priority-override только при реальном
  конфликте; free next_loc → планерский GO как есть.
- **#4 empty_staged / MCP-trim корень** — high-risk (все прямые staging-атаки −48..−98%).

Все — под env-флагом default-off, скрин на MSEPIBTX(3) fulfill-A/B, финал на TFOG.
