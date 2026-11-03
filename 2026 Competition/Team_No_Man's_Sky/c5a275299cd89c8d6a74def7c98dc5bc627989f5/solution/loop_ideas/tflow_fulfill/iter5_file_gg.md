# TrafficFlow congestion-presence на ФАЙЛОВОМ GG — перетест (правильная база)

**Дата:** 2026-07-13. КРИТИЧНО: прошлые итерации (1-4) шли на ПРОГРАММНОМ v2-GG (дефолт ENABLE
после 102ad03f), который ВДВОЕ хуже файлового на fulfill-A (8763 vs 16777, см.
[[project_program_gg_broken_fulfill_a]]). Юзер поймал по визуализации. Перетест на ФАЙЛОВОМ GG
(LORR_GG_WAREHOUSE_FILE=1). Стенд: no-delay, p2×t16, EPIBTX(3) SYNC_STEP, 10k, DHM-off.

## Файловый GG baseline (TF off)
| DHM | finished |
|---|---|
| off (djl=0) | 16777 |
| on (djl=6) | 17662 (+5.3%, DHM на файловом ПОМОГАЕТ, обратно программному) |

## congestion-presence на файловом GG (presence+follow, reward/penalty=0, threads=4)
| congestion λ | finished | Δ vs 16777 |
|---|---|---|
| 0 (overhead) | 16999 | +1.3% (overhead минимален!) |
| 2 | 18010 | +7.3% |
| 4 | **19535** | **+16.4%** |

## Выводы
- **congestion-presence РАБОТАЕТ на правильном файловом GG: +16.4% (λ=4).** Не артефакт
  сломанной базы. Меньше чем +37% на программном (там GG плох → congestion компенсировал больше).
- **19535 почти = исторический STEP-флагман 20471** (мы на SYNC_STEP) → congestion отыгрывает SYNC↔STEP.
- Overhead на файловом GG ~0 (λ=0 → +1.3%), в отличие от программного (−8%).
- Тренд растёт с λ (пик не достигнут; на программном обрыв λ≥6, на файловом может быть выше).

## Исторические fulfill-A (для контекста, real delay 10k EPIBTX STEP)
DISABLE 19507 · EPIBTX(3) STEP CONFIG 20471 · PriorityField PROGRAM 22964 · PEPIBTX_LNS 23995-24010.
⚠ Мой SYNC_STEP no-delay 16777 НИЖЕ историч STEP real-delay 20471 → SYNC_STEP занижает на fulfill.

## Следующее
- Оптимум λ выше {6,8} на файловом GG (пик не найден).
- STEP vs SYNC_STEP на файловом GG (выйти на историч ~20k).
- Валидация REAL delay + flagship PEPIBTX_LNS STEP.
