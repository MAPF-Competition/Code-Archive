# AgentPriority history-boost (delay/LET/stuck) — кампания

Цель: аккумулировать per-agent историю хождения → приоритет → greedy-order + LNS-objective.
Целевой планер: **EPIBTX_LNS** на dense (depth не трогаем, d3). Литература: AD-DRESS (delay-based
LNS, arXiv 2408.02960), LET-priority (Multi-Dependency PIBT, 2603.23405).

## Реализация (default-off, флагман байт-в-байт)
Структура `AgentWeightModel` (agent_weight_model.hpp) расширена:
- `delay_accum[r]` = Σ(dt − net_progress) по текущей задаче, floored 0 (проксирует len−shortest).
- `elapsed_no_prog[r]` = LET: тиков подряд без приближения к цели (aging).
- (+ существующий progress_ema, + consec_wait из DeadlockForceState как stuck).

`history_boost = 1 + Σ λ_i·min(1, signal_i/scale_i)`, множит `robot_power` в
recompute_order_and_power (epibtx.cpp, после AWM). Один вектор → эффект и в greedy-order,
и в LNS-objective (Σ progress·robot_power).

Knob'ы (env, default 0/off): `LORR_EPIBTX_AP_{DELAY,LET,STUCK}_{LAMBDA,SCALE}`.
Scale-дефолты: delay 100, let 50, stuck 30. Гейт: {SIMPLE,RANDOM,ROOM,MAZE} (dense-only).

## Эксперименты
- iter1: delay_lambda ∈ {0,1,2} на dense EPIBTX_LNS (0=baseline). [идёт]

## iter1 результаты (delay_lambda {0,1,2}, dense EPIBTX_LNS, p64t1)
| группа | λ=0 | λ=1 | λ=2 |
|---|---:|---:|---:|
| simple | 1223 | -0.5% | -0.8% |
| tunnel | 5562 | +0.1% | -2.5% |
| maze | 14453 | **-15.8%** | -16.0% |
| room | 19009 | -1.8% | -1.8% |
| rand | 74878 | +0.3% | +0.2% |
| TOTAL | 115125 | -2.1% | -2.3% |

**Вердикт: delay-множитель no-go.** rand ФЛЭТ (+0.3% в шуме), maze -16% (boost ломает greedy-order
на тесных). Delay-boost добавляет к exp3-градиенту, но НЕ уплощает его → sacrificial-lock не тронут
(в отличие от uniform_power). Ordering-disruption на maze = основной вред.

## iter2: LET + stuck (2x2), затем при провале — Phase 2 (delay destroy-seed)
