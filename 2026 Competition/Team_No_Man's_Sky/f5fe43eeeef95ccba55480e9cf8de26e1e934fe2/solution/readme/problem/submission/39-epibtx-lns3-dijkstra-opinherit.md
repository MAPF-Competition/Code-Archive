[← Журнал сабмитов](../submission.md) · [Таблица результатов](results-table.md)

# #39 — `4179f3d` «EPIBTX_LNS(3) STEP + dijkstra + operation-inheritance (= #37 + op-inherit)» — **2-е ВПРИТЫК (9.454, Δ=0.008 от #37); рекорд tasks 186581, +4 LH; op-inheritance ~НЕЙТРАЛЕН**

- **Total score:** **9.455** на сервере (актуализир. 9.454 sum-then-round). **2-е место, Δ=0.008 от флагмана #37=9.462** — статистически равны.
- **Total tasks:** **186 581** — новый рекорд (+1 224 vs #37=185 357).
- **🏆 +4 Line Honours (подняли потолки лидерборда):** fulfill-A 22441→23137, fulfill-B 69739→69995, maze-A 182→185, rand-A 13948→14593 — все теперь 🏆 1.000. + room-A (#37=950) + orz (#25) = **6 LH в портфеле.**
- **Конфиг:** = #37 (EPIBTX_LNS / STEP / GG ENABLE / PRIORITY_TPG / TOPK BG+reassign / DynamicHeuristicMatrix dijkstra все карты кроме iron) **плюс op_inherit=true** (operation-inheritance warm-start — тот, что #38 тестировал без LNS). Ровно одна переменная vs #37: op-inheritance ON.
- **По картам vs #37 (одна переменная — op-inheritance):**

  | Карта     | #37 tasks | #39 tasks | Δ tasks | #37 score | #39 score | Δ score | Комментарий |
  |-----------|----------:|----------:|--------:|----------:|----------:|--------:|-------------|
  | bos       |      9120 |      9176 |    +56  |     0.960 |     0.966 |  +0.006 | win |
  | fulfill-A |     22441 |     23137 |   +696  |     0.970 |   **1.000 🏆** |  +0.030 | **NEW LH** |
  | fulfill-B |     69739 |     69995 |   +256  |     0.996 |   **1.000 🏆** |  +0.004 | **NEW LH** |
  | fulfill-C |      8416 |      8283 |   −133  |     0.483 |     0.475 |  −0.008 | loss |
  | iron      |     52703 |     52522 |   −181  |     0.746 |     0.744 |  −0.002 | loss |
  | maze-A    |       182 |       185 |     +3  |     0.984 |   **1.000 🏆** |  +0.016 | **NEW LH** |
  | maze-B    |       211 |       209 |     −2  |     0.876 |     0.867 |  −0.009 | loss |
  | orz       |      6762 |      6728 |    −34  |     0.563 |     0.560 |  −0.003 | loss |
  | rand-A    |     13948 |      14593 |   +645  |     0.956 |   **1.000 🏆** |  +0.044 | **NEW LH** |
  | room-A    |       950 |       910 |    −40  |   **1.000 🏆** |     0.958 |  −0.042 | **LH отдан назад #37** |
  | room-B    |       885 |       843 |    −42  |     0.929 |     0.885 |  −0.044 | loss |
  | **Total** | **185357** | **186581** |  **+1224** | **9.462** | **9.454** | **−0.008** |

- **Семантика — op-inheritance перераспределяет tasks, не добавляет относительный score:**
  - **Выигрыши (+4 LH, +1600 tasks на этих картах):** fulfill-A/B, maze-A, rand-A — на warehouse/rand-A inheritance warm-start ускорил сходимость → подняли потолок. + bos маленький win.
  - **Потери:** room-A (−40, отдал LH назад #37), room-B, fulfill-C, iron, orz, maze-B — где inheritance prefix-bias чуть мешает LNS.
  - Баланс: #39 берёт 5 карт по score, #37 — 6. Net по tasks +1224, по score −0.008 (room-A LH 1.000→0.958 = −0.042 и room-B −0.044 перевешивают rand-A/fulfill-A gains).
- **⚠ Warnings:** `[Invalid Schedules]`/`[Invalid Actions]` (как у #37/#38).
- **Verdict:** **op-inheritance поверх LNS — статистически нейтрален** (−0.008 score, +1224 tasks). В отличие от #38 (op-inheritance + откат LNS→non-LNS = −0.731), здесь LNS сохранён, поэтому регрессии нет — но и прироста относительного score нет. **#37 (чистый LNS) и #39 (LNS+op-inherit) практически равны; флагман — #37 по тонкому перевесу 0.008.** Главный апсайд по-прежнему per-map гейт LNS vs non-LNS (iron/orz/fulfill-C, где #38's non-LNS даёт ★ best). **POTENTIAL = 10.426.**

## Сводка «что принёс»

Что принёс #39 (EPIBTX_LNS + dijkstra + op-inheritance = #37 + op-inherit):
- **Рекорд по tasks (186581, +1224 vs #37=185357), но score −0.008 (9.454 vs #37=9.462) — op-inheritance ~нейтрален.** Тот же LNS-planner что у #37, плюс operation-inheritance warm-start (в отличие от #38, где LNS был откатан в пользу non-LNS EPIBTX).
- **+4 LH:** op-inheritance дал прирост tasks на лидерборд-картах → fulfill-A 22441→23137, fulfill-B 69739→69995, maze-A 182→185, rand-A 13948→14593 (все 🏆 1.000). Также bos 9120→9176 (win, не LH).
- **НО потерял** (vs #37): room-A (950→910, отдал LH назад #37), room-B (885→843), fulfill-C (8416→8283), iron (52703→52522), orz (6762→6728), maze-B (211→209). По score: **#39 берёт 5 карт** (bos/fulfill-A/B/maze-A/rand-A), **#37 — 6**; room-A (+0.042) + room-B (+0.044) для #37 перевешивают rand-A/fulfill-A gains #39 → #39 на 0.008 ниже.
- **Вывод: op-inheritance поверх LNS — статистически нейтрален** (перераспределяет tasks между картами без чистого прироста относительного score). #37 (чистый LNS) и #39 (LNS+op-inherit) практически равны; для submission подойдёт любой. Op-inheritance НЕ вредит как #38's non-LNS откат (8.752), но и не помогает.
- **⚠** warnings `[Invalid Schedules]`/`[Invalid Actions]` (как у #37/#38).

---
**Пересборка:** `git checkout 4179f3d -- solution/src/ && ./compile.sh`
