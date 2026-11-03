[← Журнал сабмитов](../submission.md) · [Таблица результатов](results-table.md)

# #72 — `09bb950b` «FLIP SYNC_STEP/STEP per-map (planning-43)» — **95851 / 7.199 🚨 ТОТАЛЬНЫЙ РЕГРЕСС, rank 25; НО 🟢 fulfill-C +17.5% на SYNC — SYNC жив на eval**

- **Коммит:** `09bb950b` (planning-43, поверх #71 EPIBTX-базы). Развернули `planner_mode` на КАЖДОЙ
  карте в `test_config_override`: малые SYNC→STEP (maze/room), крупные STEP→SYNC (rand/orz/fulfill-A/B/C/iron/bos),
  rand дополнительно сброс `epibt_depth 4→3`. Цель — замерить SYNC vs STEP на eval (local ≠ eval).
- **Total: 95851 / 7.199** (exact-sum 7.201) — **−167915 tasks / −2.09 vs #71** (263766 / 9.290). rank 25.
- **Лидирует 0 карт → 0 LH; source current_max не тронут.**

## Результаты по картам (vs база #71, обе plain EPIBTX — менялся ТОЛЬКО режим)

| Map | #71 (STEP) | #72 (flip) | Δ | вердикт |
|---|---:|---:|---:|---|
| **fulfill-C** (STEP→SYNC) | 9678 | **11368** | **+17.5%** | 🟢 **SYNC ВЫИГРАЛ — единственная карта** |
| iron (STEP→SYNC) | 123184 | **2678** | **−97.8%** | 🔴 SYNC не решает iron-масштаб в бюджете |
| fulfill-B (STEP→SYNC) | 59860 | 24239 | **−59.5%** | 🔴 катастрофа |
| fulfill-A (STEP→SYNC) | 21713 | 11687 | **−46.2%** | 🔴 катастрофа |
| rand-A (STEP→SYNC+d3) | 14601 | 12270 | −16.0% | 🔴 SYNC+d3 хуже |
| bos (STEP→SYNC) | 13507 | 12934 | −4.2% | SYNC хуже |
| orz (STEP→SYNC) | 19055 | 18583 | −2.5% | ~шум/чуть хуже |
| maze-B (SYNC→STEP) | 230 | 205 | −10.9% | STEP хуже (потерял SYNC-бонус) |
| room-B (SYNC→STEP) | 885 | 846 | −4.4% | STEP чуть хуже |
| maze-A / room-A (SYNC→STEP) | 185 / 868 | 182 / 859 | ~шум | flat |
| **Total** | 263766 | **95851** | **−63.7%** | 🚨 регресс (iron/fulfill-A/B обвалили) |

`[Invalid Schedules]` на fulfill-A / iron / orz — здоровые числа, не нули (кроме iron-полуобвала).

## 🟢 ГЛАВНАЯ находка: SYNC_STEP помогает fulfill-C на EVAL — «SYNC мёртв» ОПРОВЕРГНУТО

Чистый A/B (EPIBTX, менялся только mode): **fulfill-C STEP 9678 → SYNC 11368 = +17.5%**.

Это **прямо противоречит** локальному расследованию 2026-07-12 (`fulfill_c_delay/`), которое на
7 уровнях delay × 2 djl × 2 tick-режимах получило «STEP ≥ SYNC везде, SYNC мёртв в текущем коде».
Причина расхождения — **ровно та, что подозревали: local delay слишком мягкий**. На eval-жёстком
delay (роняет флагман до ~10k) SYNC_STEP **delay-робастнее** STEP: ресинкает план ближе к per-tick,
не доверяет слепо 10-тиковому горизонту action_cost=10, который задержки постоянно инвалидируют.
Под мягким локальным delay эта разница не проявлялась. **Урок: fulfill-C-режим НЕЛЬЗЯ решать
локально — только на eval** (или на откалиброванном faithful-стенде, [задача 51](../todo/51_fulfill_c_delay_robustness.md)).

**НО SYNC катастрофичен везде, кроме fulfill-C** (iron −98%, fulfill-A/B −46/−60%): большие карты
не решаются синхронно в бюджете (SYNC = solve в main-thread), теряют async-throughput. Значит
SYNC — **строго per-map рычаг для fulfill-C**, не глобальный.

## Как мы ИСТОРИЧЕСКИ получали лучше скор на fulfill-C (ответ на вопрос юзера)

**SYNC_STEP — исторический рычаг №1 для fulfill-C.** По [results-table](results-table.md), fulfill-C tasks:

| эпоха | режим | fulfill-C tasks | заметка |
|---|---|---:|---|
| #31 EPIBTX(3) | **STEP** | 6248 | STEP-провал |
| **#32 (STEP→SYNC_STEP)** | **SYNC** | **11820** | **+89% над #31 — чистый SYNC-эффект** |
| #25 add SYNC STEP | SYNC | 12804 | SYNC-эпоха |
| **#28 fix stale iron** | SYNC | **13215 ★** | **наш BEST-ever fulfill-C** |
| #40 / #41 / #43 / #44 | SYNC/mixed | 13016 / 13188 / 13113 / 13047 | плато ~13k, SYNC-эпоха |
| #47 EPIBTX STEP f_edge51 | **STEP** | 9482 | переход на STEP-флагман (#47+) → просадка |
| #68 GoalRows (флагман) | STEP | 9968 | современный STEP |
| #71 EPIBTX plain | STEP | 9678 | база |
| **#72 (flip, EPIBTX+SYNC)** | **SYNC** | **11368** | **+17.5% над #71 — SYNC жив на eval** |

**Паттерн однозначен:** пики ~13k (#28 best) — все в **SYNC-эпоху** (#25–#44). Переход на STEP-флагман
(#47+) уронил fulfill-C до ~10k. SYNC давал fulfill-C +89% (#31→#32) в старом коде и +17.5%
(#71→#72) в новом. Современный STEP лучше старого (9678 vs 6248), поэтому SYNC-надбавка меньше,
но **SYNC по-прежнему выигрывает**. Прежний вывод «SYNC-выигрыш — артефакт старого кода» —
**неверен для eval**; верно лишь то, что STEP подтянулся, но не обогнал SYNC на fulfill-C.

## 🎯 Actionable: per-map SYNC-override только на fulfill-C

Следующий сабмит — **флагман #68 везде + `test_config_override` для FULFILL_C = {planner_type=EPIBTX,
planner_mode=SYNC_STEP}`** (оси `planner_type`+`planner_mode` в override уже есть). Ожидание:
fulfill-C ≈ 11368 (vs флагман 9968, **+14%**), остальные карты — на флагмане (не тронуты, т.к.
override гейтится по TestType). Прикидка скора: fulfill-C 0.448→0.511 = **+0.063** → флагман-total
9.954 → **~10.02**. Это ровно #52-стиль per-map override (тогда так же лечили orz/bos/fulfill-C).
⚠ проверить: EPIBTX+SYNC (11368, измерено) vs PEPIBTX_LNS+SYNC на fulfill-C (LNS-луп в SYNC не
получает окна — вероятно EPIBTX+SYNC лучше; брать EPIBTX). Апсайд к best-ever #28 13215 — ещё есть.

## Вердикт
🚨 **Регресс как сабмит** (7.199, iron/fulfill-A/B обвалены SYNC — глобальный flip нежизнеспособен),
но ✅ **ценнейший датапоинт:** SYNC_STEP **работает на fulfill-C на eval** (+17.5%), опровергая
локальный «SYNC мёртв». Прямой путь к +0.06 total — per-map SYNC-override на fulfill-C. Флагман
для сабмита остаётся **#68**.

**Пересборка / откат:** flip = `git checkout 58680ad -- solution/src/utils/config.hpp` (вернуть #71-режимы).
