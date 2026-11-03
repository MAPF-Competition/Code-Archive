[← Журнал сабмитов](../submission.md) · [Таблица результатов](results-table.md)

# #52 — `0eb2046` «per-map planner-type override (orz/bos/fulfill-C → plain EPIBTX) + TOPK sw=5» — **🏆 НОВЫЙ ФЛАГМАН 9.651 (1-е); рекорд tasks 220682; 0 LH**

- **Конфиг:** `test_config_override` расширен осью `planner_type` — per-map dispatch через `set_planner_type` в `apply_test_config_overrides` (env-pin по `LORR_PLANNER`; STEP-воркер пересоздаёт инстанс при смене типа). Поверх LNS-флагмана [#50](50-rand-sync-d3.md) (`31e4395`, EPIBTX_LNS depth=3, малые→SYNC) — точечная замена планера на 3 картах:
  - **orz → plain EPIBTX + SYNC_STEP + DHM off** (реконструкция #25-конфига, был LNS+SYNC);
  - **bos → plain EPIBTX + STEP** (plain > LNS, ориентир #43=9595);
  - **fulfill-C → plain EPIBTX + STEP** (ориентир на момент решения «#47=13047 vs LNS 8353»; ⚠ КОРР 2026-07-04: 13047 — это #44 = LNS при SYNC_STEP-гейте, а #47 plain STEP = 9482 — пик C делал mode, не type; см. [#54](54-pepibtx-alns-priority-field.md)).
  - fulfill-A/B, iron, малые (rand/maze/room) — **LNS-флагман #50 без изменений**.
  - TOPK_HUNGARIAN_GREEDY `source_weight 1→5` — откат регрессии [#51](51-epibtx-plain-d3-sw1.md) (sw=1 уронил rand-A −20%) обратно к уровню #50.
- **🏆 НОВЫЙ ФЛАГМАН: Total 220682 / 9.651** (eval-отчёт 9.651, наш exact-sum 9.651) — рекорд по tasks, обогнал #50 (9.362, +0.289), #48 (9.148), #41 (9.107). Флагман **по балансу** (0 LH), как #50/#41.
- **Per-map override РАБОТАЕТ — выигрыш на всех 3 целевых картах (vs #50):** **orz 7928→11579 (+46.1%, наш 2-й результат всех времён, к LH #25 12015)**, **fulfill-C 8191→9523 (+16.3%)**, **bos 7283→8095 (+11.1%)**. plain EPIBTX быстрее LNS под лимитом на этих картах.
  - ⚠ но **не дотянул до исторических standalone-best** (bos #43 9595, fulfill-C эпоха #40-#44 ~13.0-13.2k; КОРР 2026-07-04: «#47 13047» — неверная атрибуция, 13047 = #44 LNS+SYNC-гейт): override меняет только `planner.type` поверх контекста #50 (sched/exec/guid/depth=3, **mode STEP**), а пики C шли на SYNC_STEP. Захвачена ЧАСТЬ преимущества, не всё. orz реконструкция точнее (11579 ≈ 96% от #25 12015).
- **Падения — только на картах с НЕИЗМЕНЁННЫМ конфигом (= eval-шум 1-run, не регресс):** rand-A 18157→16793 (−7.5%), room-A 924→896, room-B 916→895, maze-A 194→190, iron 77498→77106, fulfill-A 22916→22751, fulfill-B 72698→72617 — все ≤ between-run шума, конфиг идентичен #50. Net +3740 tasks (gains orz+fulfill-C+bos +5795, losses-шум −2055).
- **0 NEW ★/LH** — каждая карта < нашего же record (orz 11579 < #25 12015; bos 8095 < #43 9595; fulfill-C 9523 < #28 13215). #52 — флагман по сумме, не по отдельным картам.
- **eval vs наш exact-sum:** per-cell у нас bos 0.660 / iron 0.843 vs eval 0.661 / 0.844 (monotonic-pin: max 12261/91429 чуть выше eval-implied) — Total всё равно сходится в **9.651**.
- **⚠ Warnings:** `[Invalid Actions]` 9/11; `None` на maze-A/maze-B; `[Invalid Schedules]` на orz.
- **Verdict:** **per-map planner-type override — реальный плюс (+0.289 над #50), новый combined-оптимум.** Точечный plain EPIBTX на orz/bos/fulfill-C извлёк выигрыш, недоступный единому LNS-флагману, без регресса остальных карт. Для сабмита #52. iron остаётся узким местом (конкурент 91429 vs наш best 81835). **POTENTIAL = 10.280.**

## Сводка «что принёс»

Что принёс #52 (per-map planner-type override: orz/bos/fulfill-C → plain EPIBTX поверх LNS-флагмана #50 — новый флагман):
- **Механизм:** `test_config_override` получил ось `planner_type`; `apply_test_config_overrides` зовёт `set_planner_type` per-map (pin по env `LORR_PLANNER`); STEP-воркер пересоздаёт persistent-инстанс при смене типа планера. Это позволило держать единый бинарь, но гонять РАЗНЫЕ планеры на разных картах — то, чего не даёт компилируемый дефолт.
- **Что переопределено** (поверх #50 = EPIBTX_LNS d3, малые→SYNC, крупные→STEP): orz → plain EPIBTX + SYNC_STEP + DHM off (реконструкция #25); bos → plain EPIBTX + STEP; fulfill-C → plain EPIBTX + STEP. Остальные карты — #50 без изменений. TOPK `source_weight 1→5` (откат регрессии #51).
- **🏆 НОВЫЙ ФЛАГМАН: Total 220682 / 9.651** — рекорд, +0.289 над #50 (9.362). Валидировано локально на orz (bridge-лог: planner.type EPIBTX_LNS→EPIBTX, mode STEP→SYNC_STEP, congestion disabled; score 6264 = уровень plain-EPIBTX+SYNC vs LNS+SYNC ~5472 = +14.5% local; exit 0, RAM 78GB). bos/fulfill-C локально НЕ валидированы (механизм доказан на orz, опора на историч. #43/#47) — eval подтвердил плюс на обеих.
- **Выигрыш per-map (vs #50):** orz +46.1% (7928→11579, наш 2-й результат, LH #25 12015), fulfill-C +16.3% (8191→9523), bos +11.1% (7283→8095). plain EPIBTX быстрее LNS под лимитом на этих 3 картах.
- **Недотянул до standalone-best:** bos 8095 < #43 9595, fulfill-C 9523 < ~13.1k эпохи #40-#44 (КОРР 2026-07-04: не «#47 13047» — пики C шли при SYNC_STEP-гейте, #47 plain STEP = 9482) — override меняет лишь `planner.type` в контексте #50 (mode STEP); захвачена часть преимущества.
- **Падения = eval-шум:** rand-A −7.5%, малые/iron/fulfill чуть ниже #50 — но конфиг там ИДЕНТИЧЕН #50 → run-to-run variance 1-прогона, не регресс.
- **0 NEW ★/LH** — каждая карта < нашего же record. Держим 4 LH (fulfill-B #48, rand-A #49, room-A #45, orz #25).
- **⚠ Warnings:** `[Invalid Actions]` 9/11; `None` maze-A/maze-B; `[Invalid Schedules]` orz.
- **Вывод: per-map planner-type override — реальный плюс (+0.289 над #50), новый combined-оптимум.** Для сабмита #52.

---
**Пересборка:** `git checkout 0eb2046 -- solution/src/ && ./compile.sh`
