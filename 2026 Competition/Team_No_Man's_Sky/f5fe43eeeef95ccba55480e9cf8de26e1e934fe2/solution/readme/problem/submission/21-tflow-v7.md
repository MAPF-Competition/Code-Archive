[← Журнал сабмитов](../submission.md) · [Таблица результатов](results-table.md)

# #21 — `dde7acb` «tflow v7: GG-aware rotation-aware A* + path-aware HM replacement» — **РЕГРЕССИЯ −1.516 vs #20, потеряли LH rand-A**

- **Total score:** **5.828** (под current_max после #21; **регрессия −1.516 vs #20=7.344** на момент сабмита; **0 LH/★** в этом сабмите).
- **Total tasks:** **64 397** (−936 vs #20=65333).
- **🚨 Потеряли LH на rand-A:** между #20 и #21 max_global на rand-A прыгнул с 8 316 до **10 047 (+21% = +1731 tasks)** — кто-то на лидерборде сделал крупный новый сабмит. Наш #17 = 8 316/10 047 = 0.828 (был 1.000 🏆). Это первое движение лидерборда после стабильности 2026-05-06 → 2026-05-09.
- **Сейчас у нас 3 LH** (вместо 4): #19 maze-B (228/1.000), #19 room-A (729/1.000), #20 room-B (823/1.000).
- **Конфиг (tflow v7 экспериментальный, описание из commit):**
  - **tflow v7** — GG-aware (graph guidance weights в edge cost), rotation-aware A* в `state = (pos, dir)`, actions = {FW, CR, CCR}.
  - `edge_cost = graph.get_weight(node, action) + congestion (только FW)`.
  - `heuristic = hm.get(node, target_pos)` — exact rotation+walls+GG-aware.
  - `MSEPIBTX::get_smart_dist_IMPL` с `tflow_replace_hm=true`: заменяет baseline HM(end, target) на path-aware ribbon distance: `dist_via_path = min over i: HM(end_node, p[i]) + (len-1-i) + tail`.
  - Thread-safety: `tail_to_goal_` pre-computed в single-threaded `compute()` после Phase 2 → safe для 30-thread PMSEPIBTX_LNS portfolio.
  - kDefaults: `tflow_replace_hm=true, prefix=500, multiplicative_cost=true, iter_multiplier=1, deadline_ms=500`.
- **⚠ Warnings:** `[Invalid Actions]` на 4 из 11 карт (fulfill-A/B/C, rand-A). Хуже чем у #20 (3/11).
- **По картам vs #20 (тот же базис, разный планер: PMSEPIBTX_LNS + tflow v7):**

  | Карта     | #20 tasks | #21 tasks | Δ tasks | #20 score | #21 score | Δ score | Комментарий |
  |-----------|----------:|----------:|--------:|----------:|----------:|--------:|-------------|
  | bos       |      4676 |      4582 |    −94  |     0.508 |     0.498 |  −0.010 | small loss |
  | fulfill-A |     11723 |     11732 |     +9  |     0.625 |     0.625 |  ~0     | паритет (но #21 ★ best на +9) |
  | fulfill-B |     23244 |     23315 |    +71  |     0.345 |     0.345 |  ~0     | паритет |
  | fulfill-C |     12813 |     12366 |   −447  |     0.753 |     0.727 |  −0.026 | regression |
  | iron      |         0 |         0 |     0   |     0.000 |     0.000 |   0     | оба катастрофа |
  | maze-A    |       166 |        99 |    −67  |     0.897 |     0.535 |  **−0.362** ⚠ | catastrophic regress |
  | maze-B    |       221 |       154 |    −67  |     0.969 |     0.675 |  **−0.294** ⚠ | catastrophic regress |
  | orz       |      4909 |      5000 |    +91  |     0.639 |     0.651 |  +0.012 | small win |
  | rand-A    |      6125 |      6259 |   +134  |     0.610 |     0.623 |  +0.013 | small win (но из-за max+21% обе цифры низкие) |
  | room-A    |       633 |       433 |   −200  |     0.868 |     0.594 |  **−0.274** ⚠ | catastrophic regress |
  | room-B    |       823 |       457 |   −366  |     1.000 🏆 | 0.555    |  **−0.445** ⚠ | потеряли LH (но #20 max=823 удерживает 🏆) |
  | **Total** | **65333** | **64397** | **−936** | **7.214** | **5.828** | **−1.386** |

- **Семантика результата (tflow v7 не сработал — катастрофа на closed/maze картах):**
  - **Гигантский регресс на closed N=200** (room-A −32%, room-B −44%) и closed maze (maze-A −40%, maze-B −30%). На закрытых картах tflow v7 path-aware HM выдаёт плохие estimates — видимо когда коридоры узкие и есть rotation cost, новый GG-aware A* heuristic уводит agents в неоптимальные пути. По задумке heuristic должен быть **exact** rotation+walls+GG-aware, но на практике dispatches видимо переоценивает альтернативные пути из-за GG-flow.
  - **Малые wins** на open/warehouse: orz +91 tasks, rand-A +134, fulfill-A/B +71/+9 — но это в пределах шума.
  - **iron = 0** — никаких изменений, как и в #20/#19/#18.
- **Vs flagship #20 (тот же base, разный tflow вариант):**
  - #21 хуже на 8 картах: room-B (−0.445 ⚠), maze-A (−0.362 ⚠), maze-B (−0.294 ⚠), room-A (−0.274 ⚠), fulfill-C (−0.026), bos (−0.010), плюс room-A LH потерян.
  - #21 лучше на 4 картах: fulfill-A (+0.000 ★, на +9 tasks), fulfill-B (+0.000, +71 tasks), orz (+0.012), rand-A (+0.013).
  - Net Δ = **−1.386** — самая большая регрессия в истории сабмитов.
- **Хорошие новости:** **наши прежние LH удержались** (#19 maze-B max=228 — #21 = 154, max не сдвинулся; #19 room-A max=729 — #21 = 433, не сдвинулся; #20 room-B max=823 — #21 = 457, не сдвинулся). То есть #21 просто проиграл свою же копию #20 на closed-картах, но **наши исторические лучшие сабмиты #19/#20 удерживают LH** (max_global на этих картах не вырос).
- **Verdict:** #21 tflow v7 — **неудачный эксперимент**. Path-aware HM replacement + GG-aware A* регрессировали на closed/maze-картах. Гипотеза: новый heuristic возможно переоценивает GG-flow penalty в узких коридорах, делая agents неэффективными. **#20 остаётся flagship**. Для следующего сабмита: либо откат tflow v7 и улучшение базы #20 другими путями, либо tflow v7 с тюнингом параметров (multiplicative_cost, deadline_ms, prefix) для closed-карт.

---
**Пересборка:** `git checkout dde7acb -- solution/src/ && ./compile.sh`
