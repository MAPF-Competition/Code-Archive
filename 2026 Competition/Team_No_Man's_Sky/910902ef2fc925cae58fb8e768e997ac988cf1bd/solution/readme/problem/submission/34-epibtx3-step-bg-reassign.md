[← Журнал сабмитов](../submission.md) · [Таблица результатов](results-table.md)

# #34 — `291210c` «keep plain EPIBTX(3) STEP (revert origin EPIBTX_LNS) for BG+reassign scheduler combo» — **🏆🏆 НОВЫЙ ЛИДЕР +0.750 (8.050); BG+reassign scheduler = прорыв, 4 NEW ★ best**

- **Total score:** **8.050** (sum-then-round = сервер 8.05). **🏆🏆 Новый лидер с огромным отрывом: +0.750 vs #32=7.300** — крупнейший скачок в истории.
- **Total tasks:** **126 775** — **новый абсолютный рекорд** (+22138 vs #32=104637, впервые >126K).
- **Конфиг:** planner назад на plain **EPIBTX(3)** (revert #33 LNS) + **STEP** + **scheduler TOPK_HUNGARIAN_GREEDY → BACKGROUND + reassign combo** (это и есть прорыв; executor NONE / GG ENABLE / iron=true как раньше).
- **★ 4 NEW best:** fulfill-A (15046/0.776, обновили #29=13671), fulfill-B (29760/0.441, обновили #22=27373), **iron (50364/0.715, обновили #31=39537 — огромный gap-close!)**, room-A (816/0.970, обновили #23=777).
- **⚠ Новый warning `[Invalid Schedules]`** на iron/orz (от BG-reassign scheduler) — зачлись, но стоит проверить, не теряются ли tasks.
- **По картам vs #31 (ИЗОЛИРУЕТ scheduler: тот же EPIBTX(3) STEP, только TOPK_HUN → BG+reassign):**

  | Карта     | #31 tasks | #34 tasks | Δ tasks | #31 score | #34 score | Δ score | Комментарий |
  |-----------|----------:|----------:|--------:|----------:|----------:|--------:|-------------|
  | bos       |      7458 |      7382 |    −76  |     0.785 |     0.777 |  −0.008 | паритет |
  | fulfill-A |     11600 |     15046 |  +3446  |     0.598 |   **0.776 ★** |  **+0.178** | huge (BG+reassign) |
  | fulfill-B |     20250 |     29760 |  +9510  |     0.300 |   **0.441 ★** |  **+0.141** | huge |
  | fulfill-C |      6248 |      7187 |   +939  |     0.358 |     0.412 |  +0.054 | win (но STEP всё ещё низко) |
  | iron      |     39537 |     50364 | +10827  |     0.561 |   **0.715 ★** |  **+0.154** | huge gap-close |
  | maze-A    |       152 |       175 |    +23  |     0.822 |     0.946 |  **+0.124** | win |
  | maze-B    |       167 |       195 |    +28  |     0.693 |     0.809 |  **+0.116** | win |
  | orz       |      8290 |      8445 |   +155  |     0.690 |     0.703 |  +0.013 | small win |
  | rand-A    |      5722 |      6589 |   +867  |     0.560 |     0.645 |  **+0.085** | win |
  | room-A    |       772 |       816 |    +44  |     0.918 |   **0.970 ★** |  **+0.052** | win |
  | room-B    |       816 |       816 |     0   |     0.856 |     0.856 |   0     | паритет |
  | **Total** | **101012** | **126775** | **+25763** | **7.141** | **8.050** | **+0.909** |

- **Семантика — BG+reassign scheduler радикально лучше TOPK_HUNGARIAN_GREEDY:**
  - **Wins почти везде** (9/11), особенно на больших-N: fulfill-A +0.178, iron +0.154, fulfill-B +0.141. BACKGROUND scheduler + reassign (переназначение занятых агентов) развязывает дефицит свободных (ровно look-ahead-идея из todo.md).
  - **fulfill-C под STEP всё ещё низкий** (7187/0.412 vs SYNC_STEP #32=11820/0.677) — STEP↔fulfill-C аномалия scheduler'ом не лечится.
- **Vs #32 (прежний flagship SYNC_STEP, 7.300):** Net Δ = **+0.750**. Две переменные (SYNC_STEP→STEP + scheduler), но scheduler-выигрыш доминирует; единственная потеря — fulfill-C (−0.265, из-за STEP).
- **Verdict:** #34 — **NEW FLAGSHIP, радикальный прорыв**:
  - **BG+reassign scheduler — главное достижение** (+0.909 vs #31 при чистой изоляции scheduler'а). 4 NEW ★ best.
  - **fulfill-C — единственная дыра** (STEP-режим). Очевидный next — **BG+reassign + SYNC_STEP** → к POTENTIAL 9.096.
  - **⚠ `[Invalid Schedules]`** на iron/orz — проверить, что reassign не теряет tasks.

---
**Пересборка:** `git checkout 291210c -- solution/src/ && ./compile.sh`
