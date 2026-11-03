# Reservation-пакет: топологические / глубинные f_edge-маски

**Приоритет P1 — продолжение крупнейшего доказанного рычага** (f_edge_mask 63→51 =
+13% малые / +2.8% fulfill). Все идеи bake-time (zero hot-path cost, кроме 15/16),
default-off. Детальные механизмы: [planner-core draft, идеи 13-16](../../../loop_ideas/idea_campaign_2026-07-02/drafts/planner-core_draft.md).

## Состав (по порядку)

1. **CORE-13 per-node маска** (M): класс origin-клетки по топологии — junction
   (ortho≥3 свободных, diag≤1) / open (ortho=4, diag≥3) / corridor→global; маска
   выбирается при бейке `Graph::forward_edges` ([graph.cpp:101-166](../../src/environment/graph.cpp))
   → консистентна во всех читателях (serial + MT chain) по построению.
   `LORR_EPIBTX_F_EDGE_MASK_JUNCTION` / `_OPEN` (>63 = не переопределено, default 64).
   Гипотеза: junction=63 (полная защита упорядочивает клипы), open=3 (lean снимает
   over-reservation).
2. **CORE-15 depth-conditional маска** (M/L): вторая edge-таблица (deep_mask), выбор по
   `depth >= deep_from`. Ре-открывает известную +4.4% rand ячейку deep_mask=3 и немеренную
   deep-swap-drop=1. ⚠ Требует согласованного изменения ОБОИХ путей чтения:
   `for_each_op_reservation` (epibtx.cpp) И `chain_get_used/chain_add/remove_path`
   (pepibtx_lns2.cpp) — расхождение = порча shared-таблиц.
3. CORE-14 GG-prune (M): занулить перп-рёбра против запечённого GG-потока (warehouse-gate).
4. CORE-16 per-agent класс масок (L, контрарная): lean-маска для far-from-goal — только
   если 1-2 дали сигнал; риск асимметричных клипов, нужен error-watchdog.

## Тест

dense-группа 10k p64×t1 (tunnel = канарейка head-on: swap-drop истории −95%),
победители → fulfill-A/B 10k p4×t16; 2 прогона + разброс. Маски свипать парами классов
(single-perp известно-плохи −5..−12%). Сверка с
[`planners/baselines_reservation.md`](../planners/baselines_reservation.md).
