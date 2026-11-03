# EPIBTX_LNS(4) × iterative-deepening A/B — 2026-06-20

Перенос idea «прогрессивный unlock глубины» на ЦЕЛЕВОЙ планнер EPIBTX_LNS(4):
помогает ли iter-deepening (старт с ≤3 base) использовать depth-4 без деградации?

## Команда

```bash
PULL_LOGS=0 ./scripts/run_remote.sh --scenarios simple tunel dense \
    --planners "EPIBTX_LNS(4)" \
    --env-sweep LORR_EPIBTX_ITER_DEEPENING=0,1 \
    --env-sweep LORR_EPIBTX_ITER_DEEPENING_START=3 \
    --threads 1 --parallel 16
```

CONFIG, 10k, 16×1, rc=0, schedule errors 11 (≈0). 2 варианта × 29 = 58 ячеек.
run id `20260620T163738Z_7683`, phase2 wall ≈ 62 мин.

## finished_total по группам

| group | arch LNS d3 | arch LNS d4 | plain d4 | iter d3→4 | Δ vs plain | Δ vs LNS d3 |
|---|--:|--:|--:|--:|--:|--:|
| simple | 941 | 1031 | 1017 | 976 | −4.0% | +3.7% |
| tunel | 5020 | 5625 | 5705 | 5563 | −2.5% | +10.8% |
| dense | 62734 | 59848 | 59315 | 60306 | +1.7% | −3.9% |
| **ALL** | **68695** | 66504 | 66037 | 66845 | +1.2% | **−2.7%** |

## Вывод — для LNS idea НЕ окупается (depth-3 остаётся лучшим)

- **iter d3→4 улучшает plain depth-4** (+1.2% ALL, dense +1.7%), но **всё равно ниже
  LNS depth-3 на −2.7%** (вне шума ~0.9%). Депт-3 остаётся лучшим LNS-конфигом.
- **Причина — LNS budget-bound**: solve_ms/вызов = **632.9 мс у ОБОИХ** вариантов
  (iter-deepening НЕ изменил расход бюджета). LNS и так жжёт весь per-tick budget;
  при depth-4 каждый EPIBT-solve дороже → меньше LNS-итераций влезает → меньше
  рефайна. base-passes iter-deepening лишь отъедают бюджет, который LNS потратил бы
  на улучшение. Качество base тут не лимитирует — лимитирует время.
- **Карт-зависимость:** depth-4 ВЫИГРЫВАЕТ на tunel (+10.8% vs d3) и rand-C (+8.4%),
  но проигрывает на rand-A (−19.4%) / rand-D (−16.4%). Агрегат → depth-3. Идеален был
  бы map-dependent depth, но это запрещено для submission (один флагман на все карты).
- **rand-D:** iter d3→4 = 10609 vs plain d4 = 9256 (**+14.6%**) — iter-deepening заметно
  чинит depth-4 локально, но d3 (12685) всё равно выше.

## Итог idea iter-deepening (обе серии)
- **plain EPIBTX(4):** iter d3→4 РАБОТАЕТ — ≥ depth-3 везде, tunel +7.9% (см.
  `epibtx_iterdeepen_d4_20260620/`).
- **EPIBTX_LNS(4):** НЕ помогает обогнать depth-3 (budget-bound). **Флагман остаётся
  EPIBTX_LNS depth-3.** Флаги (`ITER_DEEPENING`, `ITER_DEEPENING_START`) default-off —
  no-op, оставлены как research-инструмент.
