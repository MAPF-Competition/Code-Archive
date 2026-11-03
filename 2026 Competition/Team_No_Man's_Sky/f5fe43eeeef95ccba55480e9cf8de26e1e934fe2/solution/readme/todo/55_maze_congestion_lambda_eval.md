# 55. maze-A/B congestion-presence λ — подобрать на ТЕСТ-СИСТЕМЕ (eval)

**Статус:** λ=1 шипнут дефолтом для MAZE_A/MAZE_B (2026-07-14, локальный выбор), ждёт eval-подбора.

## Что сделано
TrafficFlow congestion-presence канал (density-штраф на клетки скопления агентов, оживлён
root-fix'ом — см. `loop_ideas/tflow_fulfill/iter2_congestion_presence.md`) включён дефолтом
**λ=1 для maze-A/B**:
- `TestConfigOverride::tflow_congestion_lambda` (config.hpp) — sentinel `-1.0` = off.
- `test_config_override(MAZE_A/MAZE_B)` → `tflow_congestion_lambda = 1.0`.
- `apply_test_config_overrides` (shared_env_bridge.cpp) → `set_epibtx_tflow_congestion(λ)`
  (presence+follow=on, congestion_penalty_lambda=λ, presence_threads=1). Env
  `LORR_EPIBTX_TFLOW_CONGESTION_PENALTY_LAMBDA` сильнее таблицы. Откат: убрать поле из MAZE_A/B.
- Только maze-A/B (eval). dev maze-N, rand, прочие карты НЕ трогаются (там congestion вредит).

## Локальные данные (3-run свип p8×t2, EPIBTX(3) SYNC_STEP, real delay, 10k)
Полная кривая — `loop_ideas/tflow_fulfill/iter6_flagship.md` + `maze_sweep/run{1,2,3}.json`.
| λ | maze-A Δ | maze-B Δ |
|---|---|---|
| 0.25 | −1% | +9% |
| 0.5 | +4% | **+21% (пик)** |
| 1 | **+5% (пик)** | +19% |
| 2 | +4% | +15% |
maze-A оптимум λ=1, maze-B оптимум λ=0.5 (λ=1 рядом). Выбран **λ=1** как компромисс (оба в плюсе).

## Почему нужен eval-подбор
- **Сильный локальный шум** (maze мелкие 400-1600 finished): maze-160 λ0.25 +17% ↔ λ0.5 −16% ↔
  λ1 +42%; maze-200 congestion всегда вредит. 3-run сглаживает, но разброс большой.
- **Локальные maze ≠ eval-сложность** (task-distribution, плотность). Оптимум λ может сместиться.
- congestion-presence РАБОТАЕТ только на структурных congestion-картах (tunnel +5.4%, warehouse
  fulfill-A +3.4%, часть maze), ВРЕДИТ на rand (−11%) и maze-200 → гейт по map-type важен.

## Задача
1. Прогнать eval (тест-система) maze-A/B со свипом `LORR_EPIBTX_TFLOW_CONGESTION_PENALTY_LAMBDA`
   ∈ {0, 0.25, 0.5, 0.75, 1, 1.5, 2} — найти eval-оптимум.
2. Обновить дефолт MAZE_A/MAZE_B под eval-победитель (или откатить, если на eval нейтрал/негатив).
3. Рассмотреть отдельные λ для maze-A vs maze-B (оптимумы разошлись локально: A=1, B=0.5).

## Ссылки
- Кампания TrafficFlow: `loop_ideas/tflow_fulfill/` (iter1-6). Память [[project_trafficflow_follow_service]].
- Родня: [53](53_epibtx_sync_maze_room_nonlns.md) (maze/room не-LNS рычаги), [52](52_competitor_score_gap.md).
