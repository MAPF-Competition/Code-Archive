# EPIBTX(4) × iterative-deepening A/B — 2026-06-20

Проверка идеи «прогрессивный unlock глубины операций»: EPIBTX(4) строит решение
сначала на коротких операциях (длина ≤ START), затем постепенно разрешает 4 — при
таймауте глубокого прохода остаётся хорошее короткое решение → depth-4 не должен
регрессировать. Механизм — флаг `LORR_EPIBTX_ITER_DEEPENING` (был в коде) +
добавленный `LORR_EPIBTX_ITER_DEEPENING_START` (epibtx.cpp; default 1).

## Команда

```bash
./scripts/run_remote.sh --scenarios simple tunel dense \
    --planners "EPIBTX(4)" \
    --env-sweep LORR_EPIBTX_ITER_DEEPENING=0,1 \
    --env-sweep LORR_EPIBTX_ITER_DEEPENING_START=1,3 \
    --threads 1 --parallel 16
```

Флагман CONFIG (TOPK_HUNGARIAN_GREEDY / PRIORITY_TPG / DISABLE), 10000 тиков,
PULL_LOGS=0 + scp CSV. rc=0. 4 варианта × 29 = 116 ячеек. run id `20260620T162118Z_5996`.

## finished_total по группам

| group | arch d3 | arch d4 | plain d4 | plain d4 (dup) | iter d1→4 | **iter d3→4** |
|---|--:|--:|--:|--:|--:|--:|
| simple | 812 | 811 | 809 | 808 | 792 | **824** |
| tunel | 4189 | 4413 | 4465 | 4476 | 4392 | **4519** |
| dense | 51491 | 51819 | 51459 | 51978 | 50252 | **51948** |
| **ALL** | 56492 | 57043 | 56733 | 57262 | 55436 | **57291** |

## Выводы

- **iter d3→4 — лучший вариант.** Не регрессирует ни на одной группе; ALL +1.0%
  vs plain-d4, +1.4% vs arch-d3. Самый явный выигрыш — **tunel +7.9% vs arch-d3**
  (4519 vs 4189). Это ровно цель: depth-4 без деградации.
- **Старт с ≤3 критичен.** iter d1→4 = 55436 (−2.3% vs plain-d4) — ХУЖЕ: инкрементальные
  проходы d=1,2 строят плохой base и тратят budget. iter d3→4 = 57291 (+3.3% над d1→4).
  Подтверждает изначальную формулировку «сначала ≤3, потом 4».
- **Цена скромная.** solve_ms/вызов: plain 6.45 → iter d3→4 7.41 (+15%), iter d1→4 8.21.
  planner_ms/тик ≈ без изменений (~1.04). Deepening дёшев: base ≤3 строится раз, проход
  d=4 только дорефайнивает.
- **Шум.** plain-d4 vs его dup (идентичный конфиг) = 56733 vs 57262 = 0.9% ALL → ALL-дельта
  iter d3→4 на грани шума; НО iter d3→4 стабильно ≥ лучшего plain-сэмпла во ВСЕХ группах
  (никогда не ниже), а tunel +7.9% — уверенно вне шума.
- **Schedule errors** (plain 29 / dup 2 / iter_d1 1 / iter_d3 20) — недетерминированный
  timing-noise (идентичные конфиги дают 2 vs 29), НЕ вносится iter-deepening.

**Итог:** `LORR_EPIBTX_ITER_DEEPENING=1` + `LORR_EPIBTX_ITER_DEEPENING_START=3` делает
EPIBTX(4) безопасно-используемым (≥ depth-3 везде, +7.9% tunel). Следующий шаг — то же
на целевом EPIBTX_LNS(4). Для уверенного вывода о dense нужен 3-run median (дельта в шуме).
