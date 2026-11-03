# Кампания идей 2026-07 — обзор (план разнесён по задачам 26-34)

Источник: 6 драфтов [`loop_ideas/idea_campaign_2026-07-02/drafts/`](../../../loop_ideas/idea_campaign_2026-07-02/drafts/)
(120 идей, привязаны к коду) + код, прочитанный в сессии 07-03. Приоритизация —
в [todo.md](../todo.md); этот файл — принципы отбора и маппинг.

## Принципы отбора

1. **Идти по доказанным рычагам.** Прецеденты крупных выигрышей: f_edge_mask 63→51 =
   +13% малые / +2.8% fulfill (крупнейший); PriorityField PROGRAM = +12.8% fulfill-A;
   ST-construct = +8.17% fulfill-A; uniform-power RANDOM-only = +4.86%; spatial-spread
   heatmap = +4.5% dense. Прорывные ставки = следующие ступени ЭТИХ рычагов.
2. **Диагнозы важнее фантазий.** Измерено: MT-LNS noop_share ≈ 0.998; orz serial-LNS
   ~3 свипа; S-track gap −1.813 (orz ×3.5).
3. Всё default-off / reversible, один флаг = одна ось env-sweep, байт-в-байт при off.
4. Мёртвые оси не трогаем: per-tick reservation, candidate-order, one-step score-gate,
   warm-start между планингами, map-type диспатч бекендов, arrive-bonus, obj_path_progress,
   anneal на fulfill, revisit-deepening, EXEC-структурные рычаги, SIMD/prefetch,
   occ-bitset, heatmap-DHM на S-track.

## Маппинг план → задачи

| Ставка | Задача |
|---|---|
| S-track gap (resubmit + SJF-вес; пакет scheduling-15 уже отвергнут scheduling-16) | [26](26_strack_gap_sjf.md) |
| Zero-code бенчи (ST-construct риск, LNS-01 ablation, B1/B2, anneal-rand, поле-свип) | [27](27_zero_code_benches.md) |
| Reservation: per-node/depth/GG/per-agent маски | [28](28_reservation_topology_package.md) |
| LNS-плато: skip-on-best, wake-queue, кластеры, targeted sweeps | [29](29_lns_plateau_package.md) |
| orz: HM-сжатие 74→37GiB + dirty-set свипы | [30](30_orz_package.md) |
| Perf: unbias-light, flat op-paths, thread pool, u16, hoists | [31](31_perf_package.md) |
| Objective: next-leg credit, heat-priced дельта, phase-uniform | [32](32_objective_package.md) |
| PriorityField: decompose/turners/iron | [33](33_priority_field_axis.md) |
| Посредственные + контрарные | [34](34_tier_b_misc.md) |

## Статус кода

WIP-ветка `planning-32/default-off-idea-package` (черновики CORE-13, LNS-02/03/05,
CORE-01/06, PERF-02, CORE-17) **удалена 2026-07-03 по решению пользователя** —
реализовывать заново по драфтам кампании и задачам 28/29/31/32.
