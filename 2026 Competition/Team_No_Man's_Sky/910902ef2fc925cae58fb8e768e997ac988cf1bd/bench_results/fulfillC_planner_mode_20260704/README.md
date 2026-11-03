# fulfill-C: тип планера (EPIBTX_LNS / PEPIBTX_LNS+ALNS) × mode (STEP / SYNC_STEP), DHM on — 2026-07-04

Продолжение утреннего 2×2 (`bench_results/fulfillC_mode_dhm_20260704/`): там лучшая ячейка —
plain EPIBTX + STEP + DHM = 11280, а solve ел 30-65 ms из 3000 ms бюджета. Вопрос: конвертируется
ли праздный бюджет в throughput тяжёлым солвером (LNS / MT-портфель с ALNS)?

## Команда

```bash
PULL_JSON=0 ./scripts/run_remote.sh --scenario fulfill-C \
    --planners EPIBTX_LNS PEPIBTX_LNS \
    --dhm ENABLE \
    --env-sweep LORR_PLANNER_MODE=STEP,SYNC_STEP \
    --parallel 4 --threads 16
# remote run id=20260704T075427Z_69774
```

Конфиг: fulfill-C (10000 агентов, action cost 10), 10000 тиков, plan-budget 3000 ms (табличный),
реальный pDelay, depth 3, DHM ENABLE (djl=6; stl random-only → на C неактивна), CONFIG-дефолты
(TOPK sw=5 / PRIORITY_TPG / GG ENABLE / PriorityField PROGRAM). PEPIBTX_LNS с ALNS (дефолт).

## Результат (finished tasks @10k тиков)

| planner \ mode | STEP | SYNC_STEP |
|---|---:|---:|
| EPIBTX (утренний якорь) | 11280 | 9827 |
| EPIBTX_LNS | 12173 | 9437 |
| **PEPIBTX_LNS+ALNS** | **12277** | 9987 |

Solve-метрики: EPIBTX_LNS STEP lns_avg=637 ms/boundary (бюджет реально ест!); PEPIBTX_LNS STEP
solve_avg=757 ms (MT). В SYNC_STEP LNS почти не итерирует (EPIBTX_LNS lns_avg=9.8 ms — солверу
достаётся только per-tick exec-дедлайн, не окно) — SYNC структурно не может тратить бюджет.

## Вердикт

1. **Бюджет НА C КОНВЕРТИРУЕТСЯ: LNS-семейство в STEP бьёт plain** — EPIBTX_LNS +7.9% (12173),
   PEPIBTX_LNS+ALNS **+8.8% (12277)** над plain 11280. Разница LNS vs PEPIBTX (+0.9%) — в шуме.
2. **Старый вывод «plain > LNS на fulfill-C» (основание per-map override #52) на текущем коде
   ОПРОВЕРГНУТ** — он был артефактом ошибочной атрибуции (реальный пик C ~13k делал SYNC-гейт
   эпохи #40-#44, а не plain-vs-LNS).
3. SYNC_STEP проигрывает для всех трёх типов (9437-9987) — подтверждение утреннего вывода +
   структурная причина: в SYNC LNS-луп не получает окна.
4. **Действие: убрать FULFILL_C из test_config_override (planner_type=EPIBTX)** — пусть C едет
   на флагмане PEPIBTX_LNS+ALNS+STEP+DHM, как fulfill-A/B. Ожидание на eval: ~+9% к C
   (9988 → ~10.9k, score 0.537 → ~0.59). BOS в том же case — НЕ трогать (bos 13057 = LH на
   plain EPIBTX; для bos plain-vs-LNS не мерился в новом коде).

Ограничения: 1 прогон на ячейку (дельты +8-9% при шуме fulfill 1-3% — вне шума; LNS-пара
12173/12277 согласована); 10k тиков локально vs eval 25k, локальный уровень ≈2.8× eval —
переносимы относительные выводы.
