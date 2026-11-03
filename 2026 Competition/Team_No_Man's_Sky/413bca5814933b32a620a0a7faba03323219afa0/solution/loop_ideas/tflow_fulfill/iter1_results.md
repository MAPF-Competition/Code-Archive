# TrafficFlow на fulfill — итерация 1 (presence+follow, свип reward) + диагноз

**Дата:** 2026-07-13. Стенд: no-delay, p2×t16, EPIBTX(3) SYNC_STEP, v2-GG, 10k, DHM-off (djl=0).
Baseline БЕЗ TF: fulfill-C-D2H=42185, fulfill-A=8763.

## Итерация 1 — presence+follow, свип reward_lambda {2,5} → НЕГАТИВ
| Сценарий | baseline | reward=2 | reward=5 |
|---|---|---|---|
| fulfill-C-D2H | 42185 | 35713 (−15.3%) | 36960 (−12.4%) |
| fulfill-A | 8763 | 7806 (−10.9%) | 7985 (−8.9%) |

Чистое включение TF presence+follow резко вредит. reward=5 менее плохо чем reward=2
(следование НЕ корень — presence-guide уводит с GG-путей + follow частично гейтится).

## Корневой диагноз (Workflow 3 линзы + синтез, verified-by-code)
1. **follow гейтится stale-guard** (epibtx_score.cpp:519 `last_targets[r]==target`):
   last_targets пишется только перестроенным агентам (traffic_flow.cpp:1075, rebuild
   deadline-capped) → на warehouse цели меняются часто → снимок часто stale →
   reward/penalty не применяются, а когда применяются — тянут по руслу vs GG → вред.
2. **congestion-presence канал = мёртвый no-op**: presence-режим делает traffic_.clear()
   (traffic_flow.cpp:1008) → traffic_at==0 → congestion-блок (epibtx_score.cpp:514-518)
   добавляет λ·0. НО presence копируется в снимок только под dump-гейтом
   (epibtx_tflow_service.cpp:177). Это ЕДИНСТВЕННЫЙ always-on канал ВНЕ stale-guard.
3. **idle-агенты засоряют** guide-построение (parking-цели тратят rebuild-квоту). Баг
   задачи 53 «target не актуален» ЛОЖЕН для task-агентов (только idle-случай реален).
4. Свипы presence_weight/reward/penalty бессмысленны за stale-guard — сначала coverage.

## Итерация 2 (реализовано, default-off) — root-fix congestion-presence
Оживить канал 2: (a) epibtx_tflow_service.cpp — копировать presence в снимок когда
`tflow_presence && congestion_penalty_lambda>0`; (b) epibtx_score.cpp — congestion-блок
при tflow_presence читает `snap.presence_at(end_pos)` (реальная плотность) вместо пустого
traffic; (c) TflowSnapshot::presence_at accessor. Тест: свип congestion_penalty_lambda
{0,2}, follow-потребление off (reward=penalty=0) — изолирует density-канал от вредного follow.
