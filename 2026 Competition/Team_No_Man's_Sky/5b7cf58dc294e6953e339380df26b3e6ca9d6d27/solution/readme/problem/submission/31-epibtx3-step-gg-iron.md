[← Журнал сабмитов](../submission.md) · [Таблица результатов](results-table.md)

# #31 — `b9b3038` «EPIBTX(3) STEP, executor=NONE, GG=ENABLE, iron=true» — **🥇 рекорд по tasks (101012, впервые >100K), 3-е по total (7.141); orz вернулся + iron ★ NEW best, но fulfill-C/warehouse просели**

- **Total score:** **7.141** (по нашей методике sum-then-round; **7.142 на сервере** per-map-round). 3-е место среди наших: #25=7.263 > #27=7.144 > **#31=7.141** (отстаёт от #27 на 0.003).
- **Total tasks:** **101 012** — **новый абсолютный рекорд, впервые >100K** (+8653 vs #30=92359, +23533 vs #25=77479).
- **Конфиг (flagship-перестройка):** planner **EPIBTX**, `epibt.depth=3`; **`PlannerMode::STEP`**; executor **NONE** (в STEP не вызывается — планер сам выдаёт горизонт); scheduler **TOPK_HUNGARIAN_GREEDY**; **guidance ENABLE** (было DISABLE; local verify @10000 ticks: GG ENABLE +28% на simple+tunel+maze-A/B+room-A/B+rand-A/B/C/D, ALL=40459); **tests.iron=true** (причина прежних крашей — OOM, не heap-frag; по аналогии с orz verify exit=0). Флаги `LORR_STEP_USE_EXECUTOR` / `LORR_STEP_RAW_HORIZON` default OFF. Local verify: iron=10365, crashes=0, schedule_errors=0.
- **🎯 orz ВЕРНУЛСЯ:** 8290 tasks active (0.690) — впервые с #27, после трёх сабмитов STOP-all (#28/#29/#30 = orz 0). orz больше не катастрофа. Но **#25 LH (12015) удерживается** — #31 не побил.
- **★ NEW best на iron:** 39537 tasks — обновили #30=34952 на +13% (+4585), iron ★ best переходит #30→#31. **🚨 НО конкурент рванул iron max 58940→70351 (+19%)** — поэтому score 0.562 < бывшего #30=0.593, хотя tasks больше. До LH ещё +30K tasks.
- **⚠ Warnings:** `[Invalid Actions]` на 10 из 11 карт (чисто только maze-A).
- **По картам vs #30 (iron-fix base, orz disabled → #31 orz active + EPIBTX(3) STEP + GG ENABLE):**

  | Карта     | #30 tasks | #31 tasks | Δ tasks | #30 score | #31 score | Δ score | Комментарий |
  |-----------|----------:|----------:|--------:|----------:|----------:|--------:|-------------|
  | bos       |      7592 |      7458 |   −134  |     0.799 |     0.785 |  −0.014 | паритет |
  | fulfill-A |     13613 |     11600 |  −2013  |     0.702 |     0.598 |  **−0.104** | regress (warehouse) |
  | fulfill-B |     21877 |     20250 |  −1627  |     0.324 |     0.300 |  −0.024 | small loss |
  | fulfill-C |      6610 |      6248 |   −362  |     0.379 |     0.358 |  −0.021 | small loss |
  | iron      |     34952 |     39537 |  +4585  |     0.497 |   **0.562 ★** |  **+0.065** | **★ NEW best**, +13% tasks (но max +19%) |
  | maze-A    |       150 |       152 |     +2  |     0.811 |     0.822 |  +0.011 | small win |
  | maze-B    |       165 |       167 |     +2  |     0.685 |     0.693 |  +0.008 | small win |
  | orz       |         0 |      8290 |  +8290  |     0.000 |     0.690 |  **+0.690** | **orz ВЕРНУЛСЯ** (active) |
  | rand-A    |      5930 |      5722 |   −208  |     0.580 |     0.560 |  −0.020 | small loss |
  | room-A    |       697 |       772 |    +75  |     0.829 |     0.918 |  **+0.089** | win |
  | room-B    |       773 |       816 |    +43  |     0.811 |     0.856 |  **+0.045** | win |
  | **Total** | **92359** | **101012** | **+8653** | **6.416** | **7.141** | **+0.725** |

- **Семантика результата:**
  - **orz recovery (+0.690)** — главный выигрыш vs #30: orz больше не STOP-all.
  - **iron ★ NEW best** (+0.065 score, +13% tasks) — но конкурентский max +19% «съел» score-выигрыш.
  - **closed wins** room-A/B (+0.089/+0.045), maze-A/B small.
  - **warehouse regress** fulfill-A −0.104, fulfill-B/C −0.024/−0.021 — EPIBTX(3) STEP + GG ENABLE хуже на warehouse, чем #30-base.
- **Vs flagship #25 (7.263):** Net Δ = **−0.122**. **#31 huge win на iron (+0.475!)** vs #25=0.087, плюс fulfill-A (+0.053), room-A (+0.068), bos (+0.026). **Losses:** **fulfill-C (−0.376** — #25=12804 vs #31=6248), **orz (−0.310** — #25 LH 12015 vs #31=8290), maze-B (−0.046). Если бы #31 имел fulfill-C и orz как #25 — был бы лидером (~7.83); если бы #25 имел iron как #31 — #25 был бы ~7.74.
- **Verdict:** #31 — **рекорд по tasks (>100K) и первый сабмит с iron-fix + orz active одновременно**, но не flagship по total:
  - **iron breakthrough (39537) + orz active (8290)** объединены — это и было целью линии EPIBTX STEP.
  - **fulfill-C collapse vs #25** (−0.376) — главный must-fix. Похоже на конфликт GG ENABLE / EPIBTX STEP с warehouse-C.
  - **iron max +19% у конкурента** — наш iron-fix уже недостаточен для LH (нужно +30K tasks).
  - **#31 — самый «полный» сабмит на тот момент** (без нулей), но просадка fulfill-C и orz<LH держали его на 3-м месте. **#32 (SYNC_STEP) затем починил fulfill-C и забрал лидерство** — #31 опустился на 4-е.

---
**Пересборка:** `git checkout b9b3038 -- solution/src/ && ./compile.sh`
