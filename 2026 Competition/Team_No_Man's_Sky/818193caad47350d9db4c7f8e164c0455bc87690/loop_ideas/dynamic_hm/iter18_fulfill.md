# iter18 — улучшить fulfill-A/B congestion-механизмами (ultracode workflow #3)

Цель юзера: улучшить fulfill-A/B (warehouse) «этими штуками» (heatmap-congestion).

## Проверенные факты (карта + task-файлы)
- Карта warehouse_long_corridor_large: 140×500, 38643 свободных. Сетка: 12-широкие
  ПОЛКИ, разделённые 1-широкими вертикальными проходами + горизонтальные cross-aisles.
  **Альтернативные маршруты ЕСТЬ** (обойти забитый проход параллельным) — не форсированные
  коридоры. (Воркфлоу уточнил: ~70 вертикальных проходов width-4, cross-aisles width-4.)
- Цели РАЗБРОСАНЫ: ~38589 уникальных клеток в задачах (≈ все свободные). На тик тысячи
  разных текущих целей → dijkstra coverage НЕ feasible.
- fulfill-A: 10000 агентов, ac=5, ~30000t, ~5000ms. fulfill-B: 5000, ac=3, ~20000t, ~900ms.

## Воркфлоу #3 (16 агентов): 3/11 worth-doing — все одна тема (тюнинг аддитива)
**Dijkstra-на-warehouse — ОТВЕРГНУТ повторно** (top-K, potential-field варианты): coverage
infeasible (тысячи целей × 3.5-14ms/строка ≫ budget). **Scheduler / WAIT-signal / path-mode /
"E-W structural bottleneck"** — отвергнуты (redundant / no-op / disproved).

**Единственный feasible рычаг: аддитивный штраф, откалиброванный под warehouse.**
- BFS по реальной карте: медиана дистанции 196. При λ=3 MAXNORM-LINEAR штраф ∈[0,3] =
  **≤1.53% HM → почти инертен** на fulfill. Есть headroom.
- iter8: MAXNORM λ24 → SIMPLE +18.5% (т.е. высокий λ под MAXNORM РЕАЛЬНО двигает routing).
- warehouse/fulfill **НИКОГДА не был в λ-свипе** — shipped λ=3 там необоснован.
- **Механизм ОГРАНИЧЕН (ключевой кавеат):** depth=3 → штраф бьёт END-клетку op-пути (≤3
  клетки) → это локальный ≤3-шаговый tiebreaker среди ~5 ops, НЕ перепланировщик маршрута
  (глобальный маршрут несёт dist_hm). Локальная репульсия может разводить агентов между
  соседними lanes на junction'ах → плюс возможен, но МАЛЕНЬКИЙ. Ожидание: 0..+3%, в пределах
  шума, есть downside-риск.
- **CODE-FREE:** LORR_EPIBTX_STUCK_{LAMBDA,NORM_MODE,THRESHOLD,APPLY_MODE,CAP} уже env-
  override, гейт `!stuck_random_only` уже фирит на WAREHOUSE. Ноль compute (heatmap уже
  собирается). Если выигрышный λ ≠ хочу на synthetic → добавить warehouse-gated флаг.

## Тест (Run L, запущено): fulfill-B λ-свип
`stuck_lambda={0,3,13,27}` (MAXNORM), 1 rep, --parallel 2 --threads 16. 0=аддитив off
(baseline/де-риск), 3=текущий, 13/27=workflow-calibrated (delta-4/8-units). Направление →
подтверждение на fulfill-A. Дальше (если λ слаб): RAW-norm + threshold + cap (sweep2/3).

## Run L: fulfill-B λ-свип (1 rep) — СИГНАЛ есть
| stuck_lambda | finished | vs λ0(off) | vs λ3(текущий) |
|---|---|---|---|
| 0 (off) | 23811 | — | +0.9% |
| 3 (текущий ship) | 23607 | −0.9% | — |
| 13 | 23753 | −0.2% | +0.6% |
| 27 | 24145 | **+1.4%** | **+2.3%** |
**Находки (1 rep):** (1) текущий зашитый λ3 (тюнен на random) слегка ВРЕДИТ fulfill-B
(−0.9% vs off) — де-риск. (2) Высокий λ27 переворачивает в плюс (+1.4% vs off, +2.3% vs λ3),
ровно как предсказал воркфлоу (MAXNORM при высоком λ двигает routing; iter8 λ24 эффект).
sched_err=0 везде. → Run M: median 2 {0,3,27,40} подтвердить + найти пик. Если высокий λ
надёжен → warehouse-gated высокий λ (флаг); глобально нельзя (λ27 пере-штрафует random/simple).

## РЕЗУЛЬТАТ: многопоточный dijkstra-REPLACE на warehouse — БОЛЬШОЙ выигрыш
Реализовано (commit e8ac3f9): параллельный recompute (launch_threads(config.threads),
строки независимы, race-free как HM::sync_targets) + флаг dijkstra_warehouse + тайминг-лог.

**Тайминг (запрос юзера):** recompute ~93-155ms/пересчёт, строит ~96-152 строки в 16
потоков (node-level, 154k узлов/строка), упирается в remaining/3. Покрытие накапливается
~100-150 строк/пересчёт; непокрытые → HM fallback (постепенно, как и задумано).

**Чистый A/B (--parallel 1 --threads 16, 10000 steps, из out.json):**
| | wh=0 (baseline) | wh=1 (dijkstra) | Δ |
|---|---|---|---|
| fulfill-B | 23877 | 29698 | **+24.4%** (sched_err 0) |
| fulfill-A | 16757 | 18894 | **+12.8%** (sched_err 413→370) |

Confound parallelism снят (оба --parallel 1). Механизм: на warehouse компрессия off →
REPLACE base=dyn = полная route-aware congestion-дистанция → агенты обходят забитые
проходы (параллельные проходы есть) → throughput растёт. Это dijkstra, не аддитив.

**SHIP:** kDefaults `dijkstra_warehouse=true` + worker снимает budget_ms-cap на WAREHOUSE
(пересчёт получает remaining/3, как в валидации). random не тронут (budget_ms=40 остаётся).
На --threads 1 пересчёт single-thread → graceful (HM fallback). Откат: dijkstra_warehouse=false.
