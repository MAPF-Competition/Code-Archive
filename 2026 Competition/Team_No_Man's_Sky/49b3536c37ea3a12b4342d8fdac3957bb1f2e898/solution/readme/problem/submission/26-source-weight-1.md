[← Журнал сабмитов](../submission.md) · [Таблица результатов](results-table.md)

# #26 — `f09fefb` «source_weight=1» — **регрессия −0.429 vs #25, 0 LH/★**

- **Total score:** **7.125** (под current_max после #26; **−0.429 vs #25=7.554**; +0.172 vs #22=6.953). #25 остаётся flagship.
- **Total tasks:** **77 895** (+416 vs #25=77479; самый большой task-count после #17=71845).
- **0 LH/★** в #26. Все 4 LH от предыдущих сабмитов удерживаются — max не вырос на наших картах.
- **Также источник свежих current_max_global.** Главный сдвиг — **rand-A 10041→10220 (+179)**: анонимный конкурент продолжает улучшать rand-A. Остальное в шуме.
- **Конфиг:** `source_weight=1` — параметр в greedy scheduler (как в #3 на early submissions). Видимо изменён только параметр greedy weight без других модификаций к #25-base.
- **⚠ Warnings:** `[Invalid Actions]` на 9 из 11 карт (maze-A/B без warning) — тот же уровень что у #25.
- **По картам vs #25:**

  | Карта     | #25 tasks | #26 tasks | Δ tasks | #25 score | #26 score | Δ score | Комментарий |
  |-----------|----------:|----------:|--------:|----------:|----------:|--------:|-------------|
  | bos       |      7215 |      6821 |   −394  |     0.784 |     0.741 |  −0.043 | small loss |
  | fulfill-A |     10572 |     11802 |  +1230  |     0.564 |     0.629 |  **+0.065** | win |
  | fulfill-B |     21018 |     23126 |  +2108  |     0.311 |     0.342 |  **+0.031** | win |
  | fulfill-C |     12804 |     12824 |    +20  |     0.748 |     0.749 |  ≈0 | паритет |
  | iron      |      6094 |      5066 |  −1028  |     0.103 |     0.086 |  −0.017 | regress −17% |
  | maze-A    |       149 |       149 |     0   |     0.805 |     0.805 |    0 | без изм |
  | maze-B    |       178 |       157 |   −21   |     0.781 |     0.689 |  **−0.092** | regress (но #19 max=228 🏆 удерживает) |
  | orz       |     12015 |     11023 |   −992  |     1.000 🏆 |     0.917 |  **−0.083** | LH потерян (но #25 max=12015 удерживает 🏆) |
  | rand-A    |      5904 |      5611 |   −293  |     0.578 |     0.549 |  −0.029 | regress (rand-A max +179) |
  | room-A    |       715 |       616 |    −99  |     0.920 |     0.793 |  **−0.127** | regress (но #23 max=777 🏆 удерживает) |
  | room-B    |       815 |       700 |   −115  |     0.961 |     0.825 |  **−0.136** | regress (но #23 max=848 🏆 удерживает) |
  | **Total** | **77479** | **77895** | **+416** | **7.554** | **7.125** | **−0.429** |

- **Семантика результата (warehouse wins, closed/iron losses):**
  - **Wins на warehouse:** fulfill-A +12%, fulfill-B +10%, fulfill-C ≈0. Greedy w=1 видимо лучше для open warehouse-задач.
  - **Losses на closed maps:** orz −8% (LH потерян), room-A −14%, room-B −14%, maze-B −12%. Greedy w=1 хуже на closed-картах с узкими коридорами.
  - **iron loss:** −17% vs #25, но всё ещё > 0 (iron breakthrough сохранён).
  - **bos loss:** −5% — открытая большая карта, greedy w=1 чуть хуже.
- **Vs flagship #25:** Net Δ = **−0.429** total. 2 wins (fulfill-A/B), 1 паритет (fulfill-C/maze-A), 6 losses, 1 минимум (bos). Warehouse wins не компенсируют closed losses.
- **Verdict:** #26 source_weight=1 — **не flagship**. Главный урок:
  - **greedy w=1** даёт warehouse-roi, но недостаточно для перевеса closed losses.
  - **#25 SYNC STEP параметры (видимо greedy w≠1) — оптимальны для нашего MSEPIBTX-base**.
  - **Следующий step** — не менять source_weight, искать другие улучшения на iron/warehouse.

---
**Пересборка:** `git checkout f09fefb -- solution/src/ && ./compile.sh`
