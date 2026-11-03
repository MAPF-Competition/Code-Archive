# fulfill-C 2×2: mode (STEP / SYNC_STEP) × DHM (off / on) — EPIBTX(3), 2026-07-04

Проверка гипотезы из разбора сабмита #54 (`solution/readme/problem/submission/54-pepibtx-alns-priority-field.md`):
исторически SYNC_STEP давал fulfill-C +89…+135% (эпоха #32 и гейта `apply_step_sync_test_mode_gate`,
пики #40-#44 ≈ 13k на eval), гейт выключен в #47 — ожидание было, что возврат SYNC_STEP вернёт ~13k.

## Команда

```bash
PULL_JSON=0 ./scripts/run_remote.sh --scenario fulfill-C \
    --planners EPIBTX \
    --dhm DISABLE ENABLE \
    --env-sweep LORR_PLANNER_MODE=STEP,SYNC_STEP \
    --parallel 4 --threads 16
# remote run id=20260704T071755Z_68284, сборка jobs=64, RAM peak 63/193 GB
```

Конфиг: fulfill-C (10000 агентов, action cost 10), 10000 тиков, plan-budget 3000 ms (табличный),
реальный pDelay; EPIBTX depth 3; scheduler/executor/guidance = CONFIG-дефолты
(TOPK_HUNGARIAN_GREEDY sw=5 / PRIORITY_TPG / GG ENABLE); PriorityField PROGRAM (дефолт, warehouse-builder).
DHM ENABLE = `djl=6, stl=3`; на fulfill-C реально активна только dijkstra λ=6
(stuck λ — random-only гейт). Верификация per-cell — в run-логах (`LORR_PLANNER_MODE resolved to ...`,
`LORR_EPIBTX_DIJKSTRA_LAMBDA resolved to ...`).

## Результат (finished tasks @10k тиков)

| mode \ DHM | DISABLE (djl=0) | ENABLE (djl=6) |
|---|---:|---:|
| **STEP** | 10161 | **11280** |
| **SYNC_STEP** | 10156 | 9827 |

Вторичные метрики: solve_time_ms_avg STEP 65.3/52.7, SYNC 33.1/30.2 (из бюджета 3000 ms —
утилизация 1-2%); dead_tick_fraction ≤0.003 везде; stuck_agent_pct_500t 0 (STEP) vs 0.16-0.28 (SYNC).

## Вердикт

1. **SYNC-гипотеза ОПРОВЕРГНУТА на текущем коде**: без DHM SYNC = STEP (10156 vs 10161, идеальный
   паритет), с DHM SYNC хуже всех (9827, −12.9% vs best). Историческое преимущество SYNC_STEP
   (июнь) исчезло — STEP-ветка с #47 прокачана (f_edge51, lazy opmap, PriorityField, DHM stuck-тюнинг)
   и догнала/обогнала.
2. **DHM (dijkstra λ=6) на fulfill-C = +11.0% на STEP** (10161→11280, вне шума 1-3%) — прод-дефолт
   оправдан. На SYNC DHM ВРЕДИТ (−3.2%): dijkstra-штрафы синергичны именно с async-STEP.
3. **Прод-конфиг #54 (STEP + DHM on) — лучшая ячейка матрицы.** Разрыв с конкурентом (×1.9
   per-action на eval) объясняется не mode.
4. **Главный найденный резерв: бюджет не используется** — солвер тратит 30-65 ms из 3000 ms/call.
   Направление: покупать качество за бюджет (LNS-итерации / depth / anytime) именно на C.

Ограничения: 1 прогон (дельты 11-13% при шуме fulfill 1-3%; parity-пара 10161/10156 показывает
низкий разброс); 10k тиков локально vs eval 25k; локальный throughput ≈2.8× eval-уровня
(легче сетап) — переносимы только относительные выводы.
