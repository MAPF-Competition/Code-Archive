# iter2 — ранжированные orz-рычаги (по коду) + дизайн Exp2/Exp3

Дата 2026-06-24. Источник истины — КОД (тело функций EPIBTX-солвера + topk-шедулера).
orz = orz900d, единственная MapType::GAME, ~4000 агентов, узкие коридоры, HM ≈ **69 GiB**
(Precomputed u16). Цена ячейки: **~10 мин** (serial, parallel=1 threads=16) → эксперименты
держим МАЛЫМИ.

## Что РЕАЛЬНО fires на orz (post-#25, не random_only-gated) — главные подозреваемые
Признание самого кода (config.hpp:1508-1509, 1534-1541): `stuck_lambda=3` и
`dijkstra_lambda=6` тюнились на simple/tunel/dense+RANDOM и **НЕ валидировались на
orz/iron/fulfill**. Оба активны на orz (random_only=false). → вероятные orz-киллеры.

## Ранжированные рычаги (топ для свипа)

| # | Рычаг | env | default | тест | направление | обоснование (file:line) |
|---|---|---|---|---|---|---|
| 1 | sched source_weight | `LORR_TOPK_HUNGARIAN_SOURCE_WEIGHT` | 5 | **1,3,5,7** | ниже→help | sw множит ТОЛЬКО robot→1й-wp leg; высокий = все гонят к ближайшему пикапу, игнор длины задачи (topk_hungarian_greedy_scheduler.cpp:128; config.hpp:816-819 «большой вес ВРЕДИТ orz»). #25=3, main=5 |
| 2 | dijkstra-DHM (REPLACE) | `LORR_EPIBTX_DIJKSTRA_LAMBDA` | 6.0 | **0,6** | 0→help/neutral | REPLACE меняет точный 69GiB HM на частичный+устаревший (every-5-boundary, 40ms-cap) congestion-Дейкстру; коридоры дают мало свободы reroute + recompute крадёт worker-budget (epibtx.cpp:736-776) |
| 3 | planner.mode | `LORR_PLANNER_MODE` | STEP | **STEP,SYNC_STEP** | SYNC_STEP→help | STEP планит на предсказанном state (async); SYNC_STEP — на реальном каждый boundary; под delays на 4000 агентов real≠predicted (executor_dispatch.cpp:3289-3335) |
| 4 | stuck-penalty | `LORR_EPIBTX_STUCK_LAMBDA` | 3.0 | **0,1,3** | 0→help/neutral | штрафует op, чей путь кончается в «застрявшей» клетке; в узких коридорах нет альтернативы → инъекция WAIT/осцилляции; PRESENCE-сигнал делает почти все коридорные клетки «горячими» (epibtx.cpp:838-896) |
| 5 | scheduler.mode | `LORR_SCHEDULER_MODE` | BACKGROUND | **BACKGROUND,DEFAULT** | unknown | BACKGROUND = continuous worker recompute + reassign churn; на одной huge-HM карте может не окупаться (config.hpp:1648-1653). #25=DEFAULT |
| 6 | planner | `--planners` | PEPIBTX_LNS | **EPIBTX,PEPIBTX_LNS** | EPIBTX→help? | #25 plain EPIBTX; LNS на iron вредит. Проверяется в Exp1 |

Вторичные (Phase 3, если базовые рычаги не добьют до 12015): reassign{0,1}+guard,
topk k{50,100,200}, threshold{2000,4000}, op_inherit/inherit_bonus, early_hit_bonus,
idle_tail_penalty/f_streak_bonus (tunnel-wins → коридоры?), stability_bonus, lookahead_pct.

## НЕ свипать на orz (доказанные no-op на GAME по коду)
`ROBOT_POWER_EXPONENT` (gated non-GAME → 2.0, epibtx.cpp:2344-2349), `DIST_COMPRESS_*`
(mode0+random_only, epibtx.cpp:920-921), `SOLVE_PASSES` (не читается в LNS-пути),
`OBJ_UNIFORM_POWER/POWER_FLOOR` (gated non-GAME), scheduler-DHM (off+random_only).

## Дизайн экспериментов (каждая ячейка ~10 мин → минимизируем)

**Exp1 (ИДЁТ): 2×2×2** planner{EPIBTX,PEPIBTX_LNS} × mode{STEP,SYNC_STEP} ×
sched.mode{DEFAULT,BACKGROUND}. current sw=5, dijkstra=6, stuck=3. 8 ячеек.
→ находит лучший верхний конфиг (H1/H2/H3), включает baseline-corner (LNS+STEP+BG=main).

**Exp2 (ABLATION post-#25 фич): 2×2 = 4 ячейки** на лучшем base из Exp1.
dijkstra_lambda{0,6} × stuck_lambda{0,3}, sw фикс 5.
→ прямо тестирует «вернуло ли отключение post-#25 фич orz к #25-уровню».
```
PULL_JSON=0 ./scripts/run_remote.sh --scenario orz \
  --planners <WIN_PLANNER> --schedulers TOPK_HUNGARIAN_GREEDY --guidances ENABLE \
  --env-sweep LORR_EPIBTX_DIJKSTRA_LAMBDA=0,6 \
  --env-sweep LORR_EPIBTX_STUCK_LAMBDA=0,3 \
  <+ LORR_PLANNER_MODE=WIN, LORR_SCHEDULER_MODE=WIN через --env-sweep одиночные> \
  --kill-running --parallel 1 --threads 16 --steps 10000
```

**Exp3 (source_weight): 4 ячейки** на лучшем base+ablation. sw{1,3,5,7}.
```
--env-sweep LORR_TOPK_HUNGARIAN_SOURCE_WEIGHT=1,3,5,7
```

**Decision rule:** после каждого Exp — parse out_*.json finished, сравнить с baseline-corner
(LNS+STEP+BG). Улучшение вне шума (orz 1-run ~1-3% → дельта >3% уверенно). Лучший конфиг →
кандидат. Фиксировать в BENCHMARK_BASELINES.md + readme/planners/results.md.

## RAM (дел. #4 для финала)
1 инстанс orz: пик RSS ~73-78 GB (69 GiB HM + working). Влезает в 125 GB с запасом.
2 инстанса: ~120-146 GB → НЕ влезает безопасно (free падал до 4 GB) → **orz ТОЛЬКО serial**.
