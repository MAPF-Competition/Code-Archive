# Tier B: посредственные / знание-закрывающие идеи (гнать попутно)

**Приоритет P3 — дёшево, но ожидание мало.** Источник — драфты кампании
[`loop_ideas/idea_campaign_2026-07-02/drafts/`](../../../loop_ideas/idea_campaign_2026-07-02/drafts/).
Гнать хвостами к прогонам основных пакетов (26-33), по 1-2 за заход; негатив =
закрытая ось в results.md.

## Кандидаты

- LNS-14 seed-tick: `solve(0xC0FFEE ^ tick)` / worker-seeds ^ tick — убрать одинаковый
  паттерн исследования каждый boundary (`LORR_LNS_SEED_TICK`). Дешёвая проба, floor 1.5%.
- LNS-22 thread-clamp: `K_eff = clamp(N / agents_per_worker, 2, K)` на малых картах +
  унификация двух источников threads (persistent `get_config().threads` vs fresh
  `pepibtx_lns2.threads`) + K-свип 8/16/24/32 на fulfill-A.
- LNS-08 / PERF-14 плато-early-exit: shared «давно нет записей» → воркеры выходят до
  end_time (STEP-gate; анти-dead-tick страховка, не рост).
- PERF-18 DEFAULT-dispatch haircut: solver 80%→90% на Precomputed-HM картах
  (`LORR_DEFAULT_SOLVER_BUDGET_PCT`; ≠ мёртвый E1 full-budget — внутри exec_time_limit).
- PERF-20 pass-gating: не начинать pass 2-4, если остаток < β×стоимости pass-1.
- LNS-15 score-eps fixpoint для MT-construct fallback (ST=0 путь; для PEPIBTX-диагностики).
- GUIDANCE-02 iron op_weight un-kill (S): GG на iron сейчас op_weight-only и мёртв.
- GUIDANCE-13 DHM dead-zone threshold vs tunnel collapse (S, старый несвипнутый knob).
- HEURISTICS-01/02: ClusterPDB cs=9 точка + compact-grow A/B на iron (реализовано, не
  домерено, [project_blockpdb_rotation_iron]).
- CORE-20 demand-aware tie-break: среди равных по score ops — наименее востребованный
  футпринт (в band'е tie-break, как gait).
- MSEPIBTX-LNS-11 front-loaded budget (r≤1.5) — E-track фрейм.

## Контрарные (высокий риск, только при свободном слоте)

- CORE-05 pushed-WAIT fallback (вытесняемый может остаться на месте — LNS-arm первым).
- LNS-19 depth-discount дельты (против speculative-reservation доктрины — маппинг границы).
- LNS-13 clone-portfolio поверх ST-construct (L; память-гейт обязателен).
- LNS-06 corridor-segment destroy (L; преprocess-декомпозиция коридоров).
- SCHEDULER-18 greedy-only A/B (окупается ли Hungarian под reassign) — zero-code.
