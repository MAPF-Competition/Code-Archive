# Heatmap→DHM tuning — сводка итерации 1 (2026-06-14)

Цель: больше `finished` на **dense, fulfill-A, fulfill-B** — менять heatmap, чтобы
DynamicHeuristicMatrix (DHM, congestion-Дейкстра) лучше отводил агентов от пробок.
Ветка `autoresearch/heatmap-iter1`. **Baseline = флагман с GG ENABLE** (не DISABLE).

## TL;DR
- ✅ **Главная находка: spatial-spread heatmap = +4.2% на dense** (3-rep median, робастно).
  Не магнитуда поля (cap/scale), а ФОРМА: разлёт heat-вклада на radius-2 превращает
  point-spike в холм с градиентом → DHM прорезает широкий объезд.
- ➖ **fulfill (A/B): spread не помог** (нейтрально ~0%) — DHM-сигнал в структурированных
  проходах склада уже насыщен. Целевые fulfill этим рычагом не улучшены.
- 📊 **DHM-вклад (off vs on):** мелкие ~+1.9% (simple +5.7%, dense +1.75%, tunel net+ но
  на узких тоннелях DHM может ОБРУШИТЬ карту — tunnel-16 −82%); fulfill — крупный
  (см. `dhm_ablation.md`).
- 🔧 Добавлено 5 env-knob'ов, **все default-off** (флагман байт-в-байт). НЕ в kDefaults.

## Что пробовал (хронология экспериментов)
| round | что | результат |
|---|---|---|
| baseline | флагман GG ENABLE dense | total 52229 (rand-C доминирует ~20k) |
| 1 | `stuck_cap × dijkstra_scale` (де-сатурация магнитудой) | **ноль** (всё в шуме; scale↑ слегка −) |
| 2 | `spread_mode × radius` (форма поля) | ★ cheby/ortho r2 **+4.2%**, r0≈baseline → эффект от радиуса |
| 3a | `spread radius × falloff` refine | плато ~+4.5%, radius 2-3 / falloff 0.5-0.7 ~tied |
| 3b | spread на fulfill-B | нейтрально (~0%, ни bleed, ни прибавки) |
| 4/5 | 3-rep median (spread vs baseline) | dense +4.19%, rand +4.33%, simple +1.83%, tunel +1.37% |
| DHM-ab | DHM off vs on | мелкие +1.9%; fulfill — in progress |

## Механизм (по коду, не комментам)
Один `get_movement_heatmap()` (collector `collect_movement_heatmap_from_execution`,
executor_dispatch.cpp:430) кормит ДВА слоя, оба ON в kDefaults:
1. аддитивный `stuck λ3 PRESENCE` штраф в `get_smart_dist_IMPL`;
2. `DHM λ6 REPLACE` (dynamic_heuristic_matrix.cpp) — полное congestion-перестроение дистанции.
Spread меняет collector `emit()`: раньше = только клетка агента, теперь опц. разлёт по
ядру/BFS. DHM penalty = `round(λ·scale·norm)` = `round(24·norm)` (dead-zone norm<0.021).

## Новые env-knobs (config.hpp/.cpp, все default = no-op → flagship byte-identical)
- `LORR_EPIBTX_STUCK_SPREAD_MODE` (0 shipped / 1 ortho-rings / 2 chebyshev-8 / 3 gaussian /
  4 BFS-geodesic wall-safe), `_SPREAD_SIGMA` (1.0), `_SPREAD_MASS_NORMALIZE` (false) — в emit().
- `LORR_EPIBTX_DIJKSTRA_THRESHOLD` (0.0, eff=norm−thr) и `_PENALTY_CAP` (0u, pen=min(pen,cap))
  — в DHM penalty-loop. **threshold/cap ещё НЕ тестированы** (идея D3/D4 против tunnel-коллапса).

## Файлы итерации
- `iter1_A_spatial_spread.md` … `iter1_E_fulfill_coverage.md` — 5 идеаторов (агенты), code-verified.
- `iter1_results.md` — детальный лог раундов + вердикты + данные.
- `dhm_ablation.md` — DHM off/on A/B (этот запрос).
- `.bench_runs/round{2,4}_results.csv`, `round5_run1.csv`, `dhm_ab_*.csv` — сырые числа.
- Память: `project_heatmap_spread_state.md`.

## Рекомендация / открытые вопросы
1. Зафиксировать dense-выигрыш: flip kDefaults (enable spread r2 — рекомендую `ortho r2 f0.5`,
   дешевле по main-thread cost) + регресс-чек orz/bos/iron/fulfill-A (spread кормит DHM/stuck
   на всех не-iron картах).
2. fulfill не сдвинулся spread'ом → отдельный warehouse-рычаг (dijkstra_scale/threshold/
   recompute_every — идеи D/E).
3. `dijkstra_threshold` против tunnel-коллапса (DHM-ablation показал реальный риск).
</content>
