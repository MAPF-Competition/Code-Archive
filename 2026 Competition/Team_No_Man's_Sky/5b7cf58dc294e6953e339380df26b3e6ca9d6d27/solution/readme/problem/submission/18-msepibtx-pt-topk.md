[← Журнал сабмитов](../submission.md) · [Таблица результатов](results-table.md)

# #18 — `43dcf63` «MSEPIBTX(3)+GG+PRIORITY_TPG+TOPK_HUNGARIAN_GREEDY» — **🏆 НОВЫЙ ЛИДЕР: 6.392, 2 LH 🏆🏆 + 2 ★ best**

- **Total score:** **6.392** (+0.209 к прошлому лидеру #14=6.183 после пересчёта; +0.499 к #17=5.893; +1.034 к #1 default=5.358).
- **Total tasks:** **41 870** — наименьшее tasks среди наших top-5, но **3 LH 🏆🏆🏆** в портфеле (room-A 710, room-B 768, плюс наследует rand-A LH через #17 в общей истории).
- **🏆 Line Honour на room-A:** 710 tasks (max лидерборда = 710 = мы лидер). **Гигантский рывок** vs прежний best #11 = 538 (+32%).
- **🏆 Line Honour на room-B:** 768 tasks (max = 768 = мы лидер). **Перебили прежнего ★ #12 (726)** на +5.8% — #12 потерял свой единственный LH.
- **★ best среди наших на orz:** 5299 / 0.690 — обогнали прежнего ★ #11 = 5230/0.682 на +1.3%.
- **★ best среди наших на maze-A:** 147 / 0.795 — обогнали прежнего ★ #12 = 144/0.778 на +2.1%.
- **★ best среди наших на fulfill-C:** 6415 / 0.452 — нет, всё ещё #12 = 7400/0.521. #18 второе место.
- **Также источник свежих current_max_global** для всей таблицы — score'ы старых сабмитов пересчитаны с этой посылки. Главные сдвиги max_global vs прошлого источника (#17 PRIORITY_TPG): **room-A +171** (539 → 710 — мы лидеры 🏆), **room-B +42** (726 → 768 — мы лидеры 🏆), **orz +9** (7671 → 7680 — но конкурент 7678 всё ещё лидер). На fulfill/iron/bos/maze/rand-A max практически не изменился.
- **Конфиг (NOT pure S-track — гибрид MSEPIBTX planner + TOPK_HUN scheduler + PRIORITY_TPG executor):**
  - **`planner.type = MSEPIBTX`** (не DEFAULT — отсюда обвал на iron)
  - `planner.epibt.depth = 3`
  - `scheduler.type = TOPK_HUNGARIAN_GREEDY` (`sw=5`, `threshold=2000`, `k=100` — как в #14)
  - **`executor.type = PRIORITY_TPG`** (как в #17)
  - `guidance.type = ENABLE` (графовый guidance, как в #11)
- **⚠ Warnings:** `[Invalid Actions]` на 7 из 11 карт (bos, fulfill-A/B/C, rand-A, room-B). На iron, maze-A, maze-B, orz, room-A — без warning. Меньше чем у #17 (там 10/11), но всё ещё значимо. Гипотеза: warning приходит от PRIORITY_TPG executor, а MSEPIBTX planner на closed-картах с малым N не triggers его (потому-то на room-A нет warning, а на room-B — есть, видимо большее N=200 + плотность пересечений).
- **По картам vs #14 (TOPK_HUN — прошлый лидер):**

  | Карта     | #14 tasks | #18 tasks | Δ tasks | #14 score | #18 score | Δ score | Комментарий |
  |-----------|----------:|----------:|--------:|----------:|----------:|--------:|-------------|
  | bos       |      7599 |      4935 |  −2664  |     0.878 |     0.570 |  **−0.308** ⚠ | catastrophic regress |
  | fulfill-A |      8370 |      5430 |  −2940  |     0.450 |     0.292 |  **−0.158** ⚠ | warehouse регрессия |
  | fulfill-B |     21563 |     13175 |  −8388  |     0.448 |     0.274 |  **−0.174** ⚠ | warehouse регрессия |
  | fulfill-C |      4642 |      6415 |  +1773  |     0.327 |     0.452 |  **+0.125** | recovery (но ниже #12=0.521) |
  | iron      |     17171 |         8 | −17163  |     0.298 |     0.000 |  **−0.298** ⚠⚠ | **iron crash** |
  | maze-A    |       137 |       147 |    +10  |     0.741 |     0.795 |  **+0.054** ★ | new best |
  | maze-B    |       161 |       168 |     +7  |     0.709 |     0.740 |  +0.031 | small win |
  | orz       |      2825 |      5299 |  +2474  |     0.368 |     0.690 |  **+0.322** ★ | new best, +88% |
  | rand-A    |      6817 |      4815 |  −2002  |     0.820 |     0.579 |  −0.241 | regress (но #17 LH 🏆 8316 закрывает картину) |
  | room-A    |       315 |       710 |   +395  |     0.444 |     1.000 🏆 |  **+0.556** ★ | **LH 🏆 +125%** |
  | room-B    |       538 |       768 |   +230  |     0.701 |     1.000 🏆 |  **+0.299** ★ | **LH 🏆 +43%** |
  | **Total** | **70138** | **41870** | **−28268** | **6.183** | **6.392** | **+0.209** |

- **Семантика результата (specialist на closed/medium-N + хирургический attack по orz):**
  - **#18 — narrow specialist:** wins на 5 картах (3 closed/medium-N + orz + maze-B), но регресс на 5 (bos, fulfill-A/B, iron, rand-A).
  - **room-A/B blow** — главный gain. MSEPIBTX(3)+GG умеет дёргать closed-карты с N=200 в LH-zone, и комбинация с PRIORITY_TPG executor + TOPK_HUN scheduler даёт +30..40% к прежнему best (#11/#12).
  - **orz рекорд** — #18 = 5299 tasks. На closed-картах с узкими коридорами MSEPIBTX-based семейство традиционно сильно (всё семейство #9..#12). #18 побил всех своих ancestors.
  - **iron = 8** — катастрофа аналогична #12. MSEPIBTX(3) на 10K агентов либо timeout, либо assert. Без fallback на DEFAULT/TFOG для iron — постоянный блокер.
  - **fulfill-A/B регрессия** — MSEPIBTX(3)+GG на warehouse ниже DEFAULT. Это та же signature что у #9..#12, ничего нового.
  - **bos регрессия (−2664)** — MSEPIBTX на city-картах ниже DEFAULT planner.
- **Vs #17 PRIORITY_TPG (тот же executor + scheduler, разный planner):**
  - **#18 lучше:** room-A (+0.438), room-B (+0.353), orz (+0.483), fulfill-C (−0.067 — регрессия, но), maze-A (+0.260), maze-B (+0.185).
  - **#18 хуже:** rand-A (−0.421 — потеряли LH), fulfill-B (−0.243), iron (−0.262), bos (−0.109), fulfill-A (−0.117).
  - Net Δ = +0.499 — #18 лучше #17 за счёт LH room-A/B и orz/maze-A wins.
- **Vs flagship #14 TOPK_HUN:**
  - #18 лучше: room-A (+0.556 🏆), room-B (+0.299 🏆), orz (+0.322 ★), maze-A (+0.054), maze-B (+0.031), fulfill-C (+0.125).
  - #18 хуже: bos (−0.308), fulfill-A (−0.158), fulfill-B (−0.174), iron (−0.298), rand-A (−0.241).
  - Net = +0.209 total — wins на closed/medium-N перевешивают потери на open + warehouse + iron.
- **Verdict:** #18 — **NEW FLAGSHIP** благодаря 2 LH + 2 ★ best на closed-картах. Принципиальная находка: **MSEPIBTX + PRIORITY_TPG на closed (room/maze/orz) сильнее чем DEFAULT + TOPK_HUN**. Для следующего сабмита — приоритет: **iron-fix** (fallback на DEFAULT, чтобы не терять 0.298 score) и **investigation** invalid actions warning'а (если фикс даст +bos/fulfill-A/B — ещё +0.2..0.4).

---
**Пересборка:** `git checkout 43dcf63 -- solution/src/ && ./compile.sh`
