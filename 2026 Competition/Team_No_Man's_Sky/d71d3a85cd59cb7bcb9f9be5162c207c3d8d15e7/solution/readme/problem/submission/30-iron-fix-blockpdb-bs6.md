[← Журнал сабмитов](../submission.md) · [Таблица результатов](results-table.md)

# #30 — `76a8515` «iron fix: default BlockPDB block_size 16→6 (+218% iron throughput)» — **🎯 IRON BREAKTHROUGH 34952/0.593 ★ NEW best (+90% vs #8), 92359 tasks абсолютный рекорд**

- **Total score:** **6.544** (4-е место среди наших; −0.765 vs #25=7.309 после пересчёта; +0.461 vs #29=6.083).
- **Total tasks:** **92 359** — **новый абсолютный рекорд** по tasks среди всех наших сабмитов (+14 464 vs прежнего #17=71 845, +24 522 vs #29).
- **Конфиг:** root-cause iron-коллапса найден — coarse BlockPDB эвристика (block_size=16): within-block = Manhattan = wall-blind локальный градиент → EPIBTX greedy по неточному smart_dist → длинные пути → throughput-rate сваливается со временем (congestion). **НЕ тайминг** (STEP worker 60мс, 0 dead ticks).
- **Sweep block_size @15000 ticks (local):** bs16=3216, bs8=6810, bs6=10183 (+216%), bs4=92GB near-OOM (отклонён).
- **Дефолт BlockPDB block_size 16→6.** Submission-путь (без env) валидирован: iron @15000=10232 (+218% vs bs16).
- **Eval RAM=128GB** → bs6 (18GB matrix) безопасен. Затрагивает ТОЛЬКО iron (BlockPDB iron-only, не map-dispatch).
- **Env `LORR_HM_BLOCK_SIZE`** для дальнейшего свипа.
- **⚠ Warnings:** `[Invalid Actions]` на 9 из 11 карт (maze-A без warning; orz отсутствует) — тот же уровень.
- **По картам vs #29 (тот же base, iron fix):**

  | Карта     | #29 tasks | #30 tasks | Δ tasks | #29 score | #30 score | Δ score | Комментарий |
  |-----------|----------:|----------:|--------:|----------:|----------:|--------:|-------------|
  | bos       |      7607 |      7592 |    −15  |     0.806 |     0.804 |  −0.002 | паритет |
  | fulfill-A |     13671 |     13613 |    −58  |   **0.718 ★** | 0.715 |  −0.003 | паритет (но #29 ★ удерживает) |
  | fulfill-B |     21469 |     21877 |   +408  |     0.318 |     0.324 |  +0.006 | small win |
  | fulfill-C |      6549 |      6610 |    +61  |     0.375 |     0.379 |  +0.004 | small win |
  | iron      |      6632 |     34952 | **+28320** |     0.112 |   **0.593 ★** |  **+0.481** | **🎯 BREAKTHROUGH** +427% tasks! NEW ★ best |
  | maze-A    |       156 |       150 |     −6  |     0.843 |     0.811 |  −0.032 | small loss |
  | maze-B    |       165 |       165 |     0   |     0.688 |     0.688 |   0     | без изм |
  | orz       |         0 |         0 |     0   |     0.000 |     0.000 |   0     | оба disabled |
  | rand-A    |      5840 |      5930 |    +90  |     0.571 |     0.580 |  +0.009 | small win |
  | room-A    |       695 |       697 |     +2  |     0.837 |     0.840 |  +0.003 | паритет |
  | room-B    |       776 |       773 |     −3  |     0.814 |     0.811 |  −0.003 | паритет |
  | **Total** | **63560** | **92359** | **+28799** | **6.083** | **6.544** | **+0.461** |

- **Семантика результата (iron-fix только iron, остальное стабильно):**
  - **🎯 IRON BREAKTHROUGH:** 34952 tasks — **впервые приблизились к LH max=58940 на 59%**. Score 0.593 = почти **2× от прежнего best #8=0.311**. Это **самый большой single-fix в истории** (+0.482 за один сабмит).
  - **Total tasks 92 359** — новый абсолютный рекорд (вперёд #17=71 845 на +29%).
  - **Остальные карты стабильны** vs #29: bos/fulfill-A/B/C/maze/rand/room — в шуме (≤90 tasks разница).
  - **orz всё ещё disabled** (#30 не вернул `.orz=true`).
- **Vs flagship #25:** Net Δ = **−0.765** total. iron +0.593 vs #25=0.103 (+0.490!) перевешивает fulfill-C loss, но orz=0 + room-A/B LH потери всё ещё съедают много total.
- **Vs #29:** Net Δ = **+0.461** total. Главное достижение — iron breakthrough.
- **Verdict:** #30 — **главный technical breakthrough в истории**, но не flagship по total из-за orz=0 + потерянных room-A/B LH:
  - **🎯 IRON BREAKTHROUGH** (34952 tasks vs #8=18431, +90%) — впервые наш сабмит вторгся в зону, где раньше был только конкурент.
  - **Total tasks 92 359** — абсолютный рекорд (+29% к прежнему #17).
  - **POTENTIAL вырос с 8.513 до 8.793** благодаря iron NEW ★ (+0.280).
  - **Следующие шаги:** (1) **вернуть orz** (`.orz=true` + root-cause); (2) **закрепить iron-fix в flagship-base** (с SYNC STEP от #25); (3) ожидаемый total при orz>0 + iron 35K + SYNC STEP wins = **~7.8-8.0** (приближение к POTENTIAL 8.79).

---
**Пересборка:** `git checkout 76a8515 -- solution/src/ && ./compile.sh`
