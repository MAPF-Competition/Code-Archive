[← Журнал сабмитов](../submission.md) · [Таблица результатов](results-table.md)

# #36 — `8d0e057` «merge origin/main + COMBINED flagship + dijkstra all-except-iron» — **🏆 БЫЛ ЛИДЕРОМ +1.288 (9.187) до #37; 2 NEW LH (fulfill-A/room-A), POTENTIAL >10** (актуализ. 8.869 после #37)

- **Total score:** **9.187** (sum-then-round = сервер). **🏆🏆🏆 НОВЫЙ ЛИДЕР +1.288 vs #34=7.899 — крупнейший рывок в истории, впервые >9.**
- **Total tasks:** **170 704** — рекорд (+43 929 vs #34, впервые >170K).
- **🏆 2 NEW Line Honours:** fulfill-A (21156/1.000) + room-A (921/1.000) — впервые обогнали лидерборд (max был 19389/841). Теперь **3 LH** (+ orz #25).
- **Конфиг (COMBINED flagship):** planner EPIBTX / mode STEP / guidance ENABLE (GG) / executor PRIORITY_TPG / scheduler TOPK BG+reassign (sw=5, k=100, guard=6, cap=3000) + **DynamicHeuristicMatrix (dijkstra)** на всех картах кроме iron (hard-off: F=2.2M → 354GB infeasible). Память = #active_targets × 4F × 4B (active rows): random ~98MB, warehouse/orz ~6GB, bos ~1.5GB.
- **★ 4 NEW best + 2 LH:** bos (9290/0.978), fulfill-B (57022/0.844), iron (56743/0.804), room-B (881/0.924) ★ + fulfill-A/room-A 🏆. **6 ★/LH одним сабмитом — рекорд.**
- **⚠ Warnings:** `[Invalid Schedules]` на fulfill-A/iron/orz; `[Invalid Actions]` на 10/11 (чисто room-B).
- **По картам vs #34 (поверх #34-стека EPIBTX STEP + BG+reassign добавлены DynamicHeuristicMatrix dijkstra + PRIORITY_TPG executor):**

  | Карта     | #34 tasks | #36 tasks | Δ tasks | #34 score | #36 score | Δ score | Комментарий |
  |-----------|----------:|----------:|--------:|----------:|----------:|--------:|-------------|
  | bos       |      7382 |      9290 |  +1908  |     0.777 |   **0.978 ★** |  **+0.201** | win |
  | fulfill-A |     15046 |     21156 |  +6110  |     0.711 |   **1.000 🏆** |  **+0.289** | **NEW LH** |
  | fulfill-B |     29760 |     57022 | +27262  |     0.440 |   **0.844 ★** |  **+0.404** | huge (+92% tasks) |
  | fulfill-C |      7187 |      9023 |  +1836  |     0.412 |     0.517 |  **+0.105** | win |
  | iron      |     50364 |     56743 |  +6379  |     0.713 |   **0.804 ★** |  **+0.091** | win |
  | maze-A    |       175 |       176 |     +1  |     0.946 |     0.951 |  +0.005 | паритет |
  | maze-B    |       195 |       188 |     −7  |     0.809 |     0.780 |  −0.029 | small loss |
  | orz       |      8445 |      7424 |  −1021  |     0.703 |     0.618 |  **−0.085** | loss |
  | rand-A    |      6589 |      7880 |  +1291  |     0.645 |     0.771 |  **+0.126** | win |
  | room-A    |       816 |       921 |   +105  |     0.886 |   **1.000 🏆** |  **+0.114** | **NEW LH** |
  | room-B    |       816 |       881 |    +65  |     0.856 |   **0.924 ★** |  **+0.068** | win |
  | **Total** | **126775** | **170704** | **+43929** | **7.899** | **9.187** | **+1.288** |

- **Семантика — DynamicHeuristicMatrix (dijkstra) = главный двигатель поверх scheduler-прорыва #34:**
  - **Wins на 9/11**, особенно warehouse: fulfill-B +0.404 (!), fulfill-A +0.289 (→LH), fulfill-C +0.105. Congestion-aware dijkstra HM ведёт агентов в обход заторов на dense.
  - **Closed/open тоже вверх:** bos +0.201, rand-A +0.126, room-A +0.114 (→LH), room-B +0.068.
  - **Losses:** orz −0.085, maze-B −0.029 (dijkstra HM чуть мешает на узких/закрытых; iron hard-off по памяти). Clean A/B (threads16): fulfill-B +24.4%, fulfill-A +12.8% от dijkstra HM.
- **Verdict:** #36 — **NEW FLAGSHIP, исторический рывок**:
  - **COMBINED стек целиком** (EPIBTX STEP + GG + PRIORITY_TPG + TOPK BG+reassign + dijkstra HM) — все компоненты вместе дали 9.187.
  - **2 NEW LH** (fulfill-A, room-A) + 4 NEW ★ best; **3 LH** в портфеле.
  - **Осталось добрать** (где лидируют другие наши): fulfill-C (#28=0.757 vs 0.517), maze-B (#19=0.946 vs 0.780), orz (#25 LH vs 0.618), rand-A (#17=0.814 vs 0.771). **POTENTIAL = 10.034.**
  - **iron — dijkstra hard-off** (354GB infeasible); memory-feasible вариант для iron = ещё апсайд.

---
**Пересборка:** `git checkout 8d0e057 -- solution/src/ && ./compile.sh`
