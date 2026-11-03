[← TODO-индекс](../todo.md)

# 56. Выключить TrafficFlow congestion на fulfill-A (ухудшает eval −30.6%)

**Приоритет: P0 (снятие риска).** Подтверждённый eval-регресс на самой ценной warehouse-карте флагмана. Фикс — одна строка, reversible.

## Проблема
Per-map override `tflow_congestion_lambda = 4.0` для `FULFILL_A` шипнут дефолтом 2026-07-14 (λ-свип). На eval это **половина регресса #76**:

| | #75 `49b3536c` (10.170) | #76 `2df09cd` (9.546) |
|---|---:|---:|
| fulfill-A tasks | 27314 (🏆 LH) | **18952 (−30.6%)** |
| Δscore | — | **−0.306** (49% всего падения −0.624) |

Локально λ4 обещал **+4.3%** (λ-свип 2026-07-14, `loop_ideas/tflow_fulfill/iter6_flagship.md`). На eval — **−30.6%**.

## Корневая причина (по коду)
Congestion-штраф калибровался на **файловом** GG (`LORR_GG_WAREHOUSE_FILE=1` — прямо в комментарии `config.hpp` над FULFILL_A). А тест-система (eval) на fulfill крутит **программный v2-GG**:
- `shared_env_bridge.cpp:608-632` — eval без env → `warehouse_force_program = (WAREHOUSE && !explicit_load && file_env==null) = true` → `build_programmatic = true` → `get_gg() = GraphGuidance(WAREHOUSE, map)` = программный v2 (зональный `set_warehouse`).
- Программный v2 стал дефолтом fulfill с #75 (коммит `102ad03f`). Файловый GG — только явным `LORR_GG_WAREHOUSE_FILE=1`, eval его НЕ ставит.

→ Congestion-веса, настроенные под один guide-граф, на другом (v2) **мис-стирят агентов** — не +4.3%, а −30.6%. Свип на файловом GG для eval **нерелевантен**.

**Диагностика-подтверждение:** fulfill-B и rand-A байт-в-байт #75↔#76 (Δ +1 / −3) — congestion на них не применён (fulfill-B «не трогаем», rand исключён) → регресс именно map-gated congestion, не глобальный дефолт.

## Фикс
Глобально TrafficFlow congestion уже OFF (`tflow_congestion_penalty_lambda = 0.0` дефолт) — вредит ТОЛЬКО per-map override. Убрать строку в `config.hpp` `test_config_override`:
```cpp
// config.hpp:2841, case TestType::FULFILL_A:
    return TestConfigOverride{.active_nearest_fraction = 0.5,
                              .tflow_congestion_lambda = 4.0};   // ← удалить это поле
```
→ fulfill-A вернётся к чистому #75-варианту (27314). Ожидание: +0.306 к score.

**Альтернатива (если хотим congestion на fulfill):** перемерить λ на ПРОГРАММНОМ v2-GG — свип с `LORR_GG_WAREHOUSE_FILE` НЕ выставленным (как на eval), а не на файловом. Возможно правильный λ = 0 (congestion на v2-GG не нужен).

## Связанное
- **maze — та же болезнь:** `tflow_congestion_lambda = 1.0` на MAZE_A/MAZE_B (локальный +19% → eval maze-B −7.8%). См. задачу [55](55_maze_congestion_lambda_eval.md) — тоже подобрать/выключить на eval, а не по локальным 3-run свипам.
- Программный GG fulfill — задача [54](54_program_gg_autotune.md).
- Полный разбор регресса #76 — [problem/submission/76-fulfill-a-collapse.md](../problem/submission/76-fulfill-a-collapse.md).
- Урок: любой congestion/GG-тюнинг warehouse валидировать на программном v2-GG + eval, НЕ на файловом GG локально.
