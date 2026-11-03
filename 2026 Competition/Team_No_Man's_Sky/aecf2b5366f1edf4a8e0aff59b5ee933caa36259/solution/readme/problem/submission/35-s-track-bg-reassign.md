[← Журнал сабмитов](../submission.md) · [Таблица результатов](results-table.md)

# #35 — `961157b` «S-track scheduler — TOPK_HUNGARIAN_GREEDY BG+reassign on DEFAULT planner» — **S-track (5.295); NEW ★ best bos, но BG+reassign на DEFAULT не бьёт plain TOPK_HUN**

- **Total score:** **5.295** (sum-then-round; 5.295 сервер). **S-track формат, НЕ флагман** (DEFAULT planner). 19-е место среди наших (после #36-актуализации; флагман — #36=9.187).
- **Total tasks:** 63 197.
- **Конфиг (чистый S-track):** kDefaults — planner EPIBTX/STEP → **DEFAULT/DEFAULT**, guidance ENABLE → **DISABLE**, executor PRIORITY_TPG → **DEFAULT**. **Scheduler без изменений** (TOPK_HUN sw=5 k=100, BACKGROUND, reassign on, guard=6, cap=3000). На S-track сервер форсит stock MAPFPlanner/Executor/Entry → живёт только наш scheduler; mode=DEFAULT обязателен (STEP+DEFAULT-planner = пустой horizon). GG scheduler'ом не используется (только HM).
- **★ NEW best на bos** (7883/0.830, обновили #2=7702/0.811) — DEFAULT planner силён на Boston city.
- **⚠ `[Invalid Schedules]`** на iron/maze-B.
- **По картам vs #14 (ИЗОЛИРУЕТ scheduler на S-track: тот же DEFAULT planner+executor, #14=plain TOPK_HUN → #35=TOPK_HUN BG+reassign):**

  | Карта     | #14 tasks | #35 tasks | Δ tasks | #14 score | #35 score | Δ score | Комментарий |
  |-----------|----------:|----------:|--------:|----------:|----------:|--------:|-------------|
  | bos       |      7599 |      7883 |   +284  |     0.800 |   **0.830 ★** |  **+0.030** | win (★ NEW best) |
  | fulfill-A |      8370 |      7182 |  −1188  |     0.431 |     0.370 |  **−0.061** | **regress** |
  | fulfill-B |     21563 |     15858 |  −5705  |     0.320 |     0.235 |  **−0.085** | **regress** |
  | fulfill-C |      4642 |      3675 |   −967  |     0.266 |     0.211 |  **−0.055** | **regress** |
  | iron      |     17171 |     17049 |   −122  |     0.243 |     0.241 |  −0.002 | паритет |
  | maze-A    |       137 |       141 |     +4  |     0.741 |     0.762 |  +0.021 | win |
  | maze-B    |       161 |       166 |     +5  |     0.668 |     0.689 |  +0.021 | win |
  | orz       |      2825 |      3202 |   +377  |     0.235 |     0.267 |  **+0.032** | win |
  | rand-A    |      6817 |      7140 |   +323  |     0.667 |     0.699 |  **+0.032** | win |
  | room-A    |       315 |       330 |    +15  |     0.375 |     0.392 |  +0.017 | win |
  | room-B    |       538 |       571 |    +33  |     0.565 |     0.599 |  **+0.034** | win |
  | **Total** | **70138** | **63197** | **−6941** | **5.310** | **5.295** | **−0.015** |

- **Семантика — главная находка:**
  - **BG+reassign на DEFAULT-планере РЕГРЕССИРУЕТ на warehouse** (fulfill-A/B/C −0.061/−0.085/−0.055), хоть и выигрывает на closed/open (bos/maze/orz/rand/room). Net −0.015 vs plain TOPK_HUN (#14).
  - Это **ПРОТИВОПОЛОЖНО #34**, где BG+reassign дал warehouse +40%. **Вывод: warehouse-буст BG+reassign — синергия с EPIBTX planner**, а не свойство scheduler'а. DEFAULT planner не эксплуатирует reassigned-задачи на dense warehouse.
  - Local A/B (DEFAULT scheduler vs наш, identical DEFAULT-стек, maze-A/B+room-A/B+rand-A/B/C/D, 10000 steps): наш +25.7% (23174→29131), win на всех 8. Т.е. наш scheduler > stock DEFAULT, но на eval S-track ≈ plain TOPK_HUN (#14) — reassign на DEFAULT не помогает сверх TOPK.
- **Verdict:** #35 — **S-track датапойнт, не флагман**:
  - **NEW ★ best bos** (7883) — единственный ★ от DEFAULT-планера.
  - **Ключевой урок:** прорыв #34 (BG+reassign) работает только в связке с EPIBTX planner; на DEFAULT — нейтрально/хуже на warehouse.
  - **#34 остаётся flagship на тот момент** (#36 затем забрал лидерство COMBINED-стеком). Лучший наш S-track ≈ #14 (5.310) / #35 (5.295).

---
**Пересборка:** `git checkout 961157b -- solution/src/ && ./compile.sh`
