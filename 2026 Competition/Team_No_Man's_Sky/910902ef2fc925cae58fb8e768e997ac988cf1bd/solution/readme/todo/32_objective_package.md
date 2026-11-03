# Objective-пакет: next-leg credit + congestion-член в LNS-дельте

**Приоритет P2 — развитие [12_lns_objective_metric.md](12_lns_objective_metric.md)**
(одношаговая сепарабельная метрика — слабый прокси throughput; прецедент acceptance-рычага:
uniform-power RANDOM-only +4.86%). Механизмы:
[planner-core draft, идеи 09/17](../../../loop_ideas/idea_campaign_2026-07-02/drafts/planner-core_draft.md),
[planner-lns draft, идеи 16/17/18](../../../loop_ideas/idea_campaign_2026-07-02/drafts/planner-lns_draft.md).
Мёртвые оси: one-step score-gate, arrive-bonus (A2), obj_path_progress, rand power-shaping.

## Состав

| # | Идея | Флаг | Статус |
|---|---|---|---|
| 1 | CORE-17 next-leg credit (backlog #46): среди early-hit ops с равным d — кредит за близость endpoint к `targets[1]` (следующее плечо), cap = ¼ межуровневого шага, warehouse-gate. Feasibility доказана: `robot.targets` заполняется в bridge всегда, HM-lookup валиден | `LORR_EPIBTX_OBJ_NEXT_LEG_LAMBDA` (+`_WAREHOUSE_ONLY`) | нет |
| 2 | LNS-18 heat-priced дельта: −λ·heat(to_pos) на pos-слот в `chain_add/remove_path` (симметрично → телескопируется); published-heatmap статичен всю LNS-фазу; первый congestion-член todo/12 | `LORR_PEPIBTX_LNS_HEAT_LAMBDA` (+`_RANDOM_ONLY`) | нет |
| 3 | LNS-16 phase-scoped uniform: вес=1 только в LNS-дельте (construction ordering не трогаем) — изолирует механизм uniform-power-выигрыша, шанс un-gate на все карты | `LORR_LNS_UNIFORM_DELTA` | нет |
| 4 | LNS-17 plateau-WAIT-filter: ≈0-дельта цепочки принимать только при wait_delta≤0 (движение как tie-break на плато; улучшения НЕ гейтит) | `LORR_PEPIBTX_LNS_PLATEAU_WAIT_FILTER` | нет |
| 5 | CORE-09 warehouse power-exp unlock (S): экспонента <2.0 на warehouse не мерена никогда | `LORR_EPIBTX_POWER_EXP_WAREHOUSE` | нет |

## Тест

- №1: fulfill-A/B 10k p4×t16, λ {0, 0.3, 0.6}; dense-регрессия (гейт).
- №2: dense 10k p64×t1 λ {0, 0.5, 2} + **tunnel состязательно** (история score-shaping
  −99%) + fulfill-регрессия; внимание на взаимодействие с DHM (не включать вместе).
- №3: rand-C + dense + tunel, реф-арм = obj_uniform_power_random_only=1.
- Успех ТОЛЬКО по finished вне шума (сама метрика — подозреваемый, todo/12 acceptance).
