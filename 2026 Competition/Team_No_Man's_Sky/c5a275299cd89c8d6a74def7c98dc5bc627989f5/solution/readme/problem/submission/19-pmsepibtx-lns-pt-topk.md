[← Журнал сабмитов](../submission.md) · [Таблица результатов](results-table.md)

# #19 — `28306b3` «PMSEPIBTX_LNS(3)+GG+PRIORITY_TPG+TOPK_HUNGARIAN_GREEDY» — **🏆 НОВЫЙ ЛИДЕР: 6.627, 2 LH 🏆🏆 + 3 ★ best**

- **Total score:** **6.627** (+0.507 к прошлому лидеру #18=6.120 после пересчёта; +0.729 к #14=5.898; +1.534 к #1 default=5.093).
- **Total tasks:** **49 364** (+7494 к #18=41870; всё ещё меньше #17=71845, но в score сильно выше).
- **🏆 Line Honour на maze-B:** 228 tasks (max=228, мы лидер) — **новая LH, побит прежний best #12=216 на +5.6%**.
- **🏆 Line Honour на room-A:** 729 tasks (max=729, мы лидер) — **обновили #18=710 на +2.7%**.
- **★ best среди наших на maze-A:** 155 / 0.838 — обогнали #18 = 147/0.795 на +5.4%.
- **★ best среди наших на fulfill-C:** 9400 / 0.553 — обогнали #12 = 7400/0.521 на +27% tasks.
- **★ best среди наших на room-B:** 793 / 0.971 — обогнали #18 = 768/0.940. **Но room-B LH потерян** — кто-то на лидерборде сделал 817+, мы 793.
- **Также источник свежих current_max_global** для всей таблицы. **Главные сдвиги max_global vs прошлого источника (#18):** **fulfill-B +19097** (48084 → 67181, +40% — кто-то сильно прокачал!), **fulfill-C +2807** (14193 → 17000, +20%), **bos +491** (8658 → 9149, +6%), **room-B +49** (768 → 817 — мы потеряли LH room-B), **room-A +19** (710 → 729 — мы по-прежнему лидер 🏆), **maze-B +1** (227 → 228 — мы лидер 🏆). На fulfill-A/iron/maze-A/orz/rand-A max практически не изменился.
- **Конфиг (NOT pure S-track — гибрид PMSEPIBTX_LNS planner + TOPK_HUN scheduler + PRIORITY_TPG executor):**
  - **`planner.type = PMSEPIBTX_LNS`** (parallel portfolio of MSEPIBTX_LNS threads — как в #12, отсюда и обвал на iron)
  - `planner.epibt.depth = 3`
  - `scheduler.type = TOPK_HUNGARIAN_GREEDY` (sw=5, threshold=2000, k=100 — как #14)
  - **`executor.type = PRIORITY_TPG`** (как в #17, #18)
  - `guidance.type = ENABLE`
- **⚠ Warnings:** `[Invalid Actions]` на 2 из 11 карт (fulfill-A, fulfill-B). Гораздо лучше чем #18 (7/11) и #17 (10/11). Возможно warning specific to MSEPIBTX-семейства + PRIORITY_TPG combo на больших warehouse-картах.
- **По картам vs #18 (тот же executor+scheduler, но PMSEPIBTX_LNS вместо MSEPIBTX):**

  | Карта     | #18 tasks | #19 tasks | Δ tasks | #18 score | #19 score | Δ score | Комментарий |
  |-----------|----------:|----------:|--------:|----------:|----------:|--------:|-------------|
  | bos       |      4935 |      4419 |   −516  |     0.539 |     0.483 |  −0.056 | bos max вырос (8658→9149), оба score ниже |
  | fulfill-A |      5430 |      9275 |  +3845  |     0.292 |     0.499 |  **+0.207** | **huge win** — recovery на fulfill-A почти до #1 default уровня |
  | fulfill-B |     13175 |     15922 |  +2747  |     0.196 |     0.237 |  +0.041 | win, но fulfill-B max +40% делает score'ы низкими у обоих |
  | fulfill-C |      6415 |      9400 |  +2985  |     0.377 |     0.553 |  **+0.176** ★ | **★ best наш** — обогнали #12 на +27% tasks |
  | iron      |         8 |         0 |     −8  |     0.000 |     0.000 |  ~0     | оба катастрофа |
  | maze-A    |       147 |       155 |     +8  |     0.795 |     0.838 |  **+0.043** ★ | new ★ best |
  | maze-B    |       168 |       228 |    +60  |     0.737 |     1.000 🏆 |  **+0.263** ★ | **LH 🏆 +36% tasks** |
  | orz       |      5299 |      3054 |  −2245  |     0.691 |     0.398 |  **−0.293** ⚠ | **regression** vs #18 best |
  | rand-A    |      4815 |      5389 |   +574  |     0.579 |     0.648 |  +0.069 | small win |
  | room-A    |       710 |       729 |    +19  |     0.974 |     1.000 🏆 |  **+0.026** ★ | **LH 🏆**, max обновлён до 729 |
  | room-B    |       768 |       793 |    +25  |     0.940 |     0.971 |  **+0.031** ★ | new ★ best (но не LH — max=817 у конкурента) |
  | **Total** | **41870** | **49364** | **+7494** | **6.120** | **6.627** | **+0.507** |

- **Семантика результата (PMSEPIBTX_LNS добавил wins на warehouse + потерял orz):**
  - **PMSEPIBTX_LNS vs MSEPIBTX:** parallel-portfolio ЛУЧШЕ на fulfill-A/B/C (+0.207, +0.041, +0.176) и closed (room-A/B, maze-A/B). Это противоречит интуиции — на iron всё ещё ноль, но на других больших N (fulfill-A 2500, fulfill-B 1500..3500) parallel-portfolio с PRIORITY_TPG executor нашёл что-то полезное.
  - **orz регрессия −0.293** — тут наоборот, PMSEPIBTX_LNS уступает простому MSEPIBTX. Гипотеза: parallel-portfolio с разными random-seeds создаёт несовместимые plan'ы для PRIORITY_TPG ordering на длинном orz-коридоре, лучший из портфеля плохо координируется. Это надо разобрать.
  - **iron = 0** — катастрофа PMSEPIBTX_LNS на 10K агентов (как у #12). Стабильный паттерн всего семейства.
- **Vs flagship #14 TOPK_HUN:**
  - #19 лучше: maze-B (+0.294 🏆), room-A (+0.568 🏆), maze-A (+0.097 ★), fulfill-C (+0.279 ★), room-B (+0.312 ★), fulfill-A (+0.049), rand-A (−0.172 — НЕТ, хуже).
  - #19 хуже: bos (−0.348), fulfill-B (−0.084), iron (−0.298), orz (+0.030 — НЕТ, лучше), rand-A (−0.172).
  - Net = +0.729 total — MSEPIBTX-семейство с PRIORITY_TPG + TOPK_HUN превзошло чистый S-track формат.
- **Vs #18 (тот же конфиг, разный planner: MSEPIBTX → PMSEPIBTX_LNS):**
  - Net Δ = +0.507. Главные wins #19 от parallel-portfolio: **maze-B +60 tasks (LH)**, **fulfill-A +3845 tasks**, **fulfill-C +2985 tasks (★)**.
  - Главные loss #19: **orz −2245 tasks** (странный регресс), **iron −8** (оба ноль).
- **Verdict:** #19 — **NEW FLAGSHIP**. PMSEPIBTX_LNS+PRIORITY_TPG+TOPK_HUN добавил 2 LH + 3 ★ best vs #18. Принципиальные находки:
  - **PMSEPIBTX_LNS лучше MSEPIBTX** на warehouse (fulfill-A/B/C) и closed-N=200 (room-B), но хуже на orz.
  - **iron всё ещё блокер** — без честного фикса MSEPIBTX-семейства на 10K агентов теряем 0.32 score.
  - Если бы #19 имел iron как #15 (17697 → 0.307), total = 6.93 (+0.30 к текущему), приближение к POTENTIAL 8.17.

---
**Пересборка:** `git checkout 28306b3 -- solution/src/ && ./compile.sh`
