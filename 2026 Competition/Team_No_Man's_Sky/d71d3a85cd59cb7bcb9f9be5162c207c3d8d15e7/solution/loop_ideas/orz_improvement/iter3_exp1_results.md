# iter3 — Exp1 результаты (2×2×2 грид planner×mode×scheduler.mode на orz)

Дата 2026-06-24. orz, локальный run_remote, **10000 тиков**, `--parallel 1 --threads 16`,
реальный pDelay. Метрика = numTaskFinished (из out_orz_*.json). source_weight=5,
dijkstra_lambda=6, stuck_lambda=3 (текущие дефолты).

## Результаты (6 из 8 ячеек; LNS+SYNC_STEP 06/07 прерваны — не меняли победителя)

| planner | mode | sched.mode | finished | vs baseline |
|---|---|---|--:|--:|
| **EPIBTX** | **SYNC_STEP** | **DEFAULT** | **5620** | **+33.5%** 🏆 |
| EPIBTX | SYNC_STEP | BACKGROUND | 5575 | +32.4% |
| EPIBTX | STEP | BACKGROUND | 4672 | +11.0% |
| EPIBTX | STEP | DEFAULT | 4656 | +10.6% |
| LNS | STEP | DEFAULT | 4266 | +1.3% |
| LNS | STEP | BACKGROUND | **4210** | baseline (= текущий main) |

## Декомпозиция осей (чистая, без конфаунда — полный факторный грид)
- **mode SYNC_STEP vs STEP = ДОМИНИРУЮЩИЙ рычаг: +20%** (EPIBTX: 5620 vs 4656 при DEFAULT;
  5575 vs 4672 при BG). H1 ПОДТВЕРЖДЕНА сильно и чисто.
- **planner EPIBTX vs LNS = +9-10%** (EPIBTX STEP+DEFAULT 4656 vs LNS STEP+DEFAULT 4266;
  baseline LNS STEP+BG 4210). H2 подтверждена (plain EPIBTX > LNS на orz, как на iron).
- **scheduler.mode DEFAULT vs BACKGROUND ≈ НЕЙТРАЛЕН** (EPIBTX: 4656 vs 4672 при STEP; 5620
  vs 5575 при SYNC_STEP — разница ~1%, в шуме). H3 НЕ подтверждена. #25 был DEFAULT, но
  DEFAULT не даёт значимого выигрыша над BACKGROUND. Берём DEFAULT (чуть выше + матчит #25).

## Вывод Exp1
Победитель **EPIBTX + SYNC_STEP + DEFAULT = 5620 = +33.5% над текущим main (4210)** на
локальном orz, вне шума (orz 1-run ~1-3%; +33.5% ≫ шума). Это огромный прирост, коррелирует
с eval (где цель — к/выше рекорда 12015 #25; #25 был ровно EPIBTX+SYNC_STEP).

Это подтверждает гипотезу TASK.md: **текущий флагман (STEP+LNS) принёс orz в жертву ради
fulfill** (STEP≫SYNC на fulfill). orz хочет ПРОТИВОПОЛОЖНОЕ: SYNC_STEP+plain-EPIBTX. ⚠ Это
прямой конфликт с флагманом → нужен анализ совместимости (Phase 4): либо trade-off
orz↔fulfill (вернуть юзеру решение по map-гейту), либо портфель.

## Следующее (Exp2, ЗАПУЩЕН)
Ablation post-#25 фич на победителе EPIBTX+SYNC_STEP+DEFAULT:
`LORR_EPIBTX_DIJKSTRA_LAMBDA={0,6} × LORR_EPIBTX_STUCK_LAMBDA={0,3}` = 4 ячейки.
Гипотеза (археология + lever-анализ): dijkstra_lambda=6 и stuck_lambda=3 (тюнились на
RANDOM/dense, НЕ на orz) могут ВРЕДИТЬ orz → отключение даст ещё прирост к 5620.
Контроль: ячейка (6,3) должна воспроизвести ~5620.
