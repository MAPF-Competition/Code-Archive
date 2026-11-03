# Эксперименты над шедулерами — сессия 2026-06-18

Точка входа / индекс по экспериментам этой сессии. Детали — в файлах рядом.

## Конвенции конфига (если не оговорено иное)
- **dense** = maze-A, maze-B, room-A, room-B, rand-A, rand-B, rand-C, rand-D (8 карт).
- Пайплайн: planner **EPIBTX** (mode STEP), executor **PRIORITY_TPG**, guidance **GG ENABLE**,
  scheduler mode **BACKGROUND**. Тики **10000**, реальный pDelay.
- Threading: dense → `--parallel 16 --threads 1`; fulfill-A → `--parallel 2 --threads 16`
  (на 64-ядерном/128GB сервере 2 ячейки разом безопасны: ~14-38GB RAM, 32/64 ядра).
- Главная метрика — **finished** (`numTaskFinished`). `Σ8` = сумма по 8 dense-картам.
- Шум dense: rand-C ~0.5% within-run, ~2.5% between-run.

## Что сделано (хронология)
1. **[01] Concurrency-фикс LNS/LNS2** — segfault (LNS2 rand-D) + hang (LNS rand-B) из-за
   несинхронизированного class-static warm-start. Фикс `persistent_mutex_`. → `01_concurrency_fix.md`
2. **[02] step_stretch** (executor ждёт scheduler-worker) — валидирован ВРЕДНЫМ, default-off.
   → `02_step_stretch_harmful.md`
3. **[03] LNS full_budget кампания** — корень деградации full_budget (коллапс частоты
   планирования → idle), фикс **abort-on-fresh**, тюнинг objective/source_weight → **+8.3%** на dense.
   → `03_lns_fullbudget_campaign.md`
4. **[04] Сравнение reassign on/off** — все 8 straple-шедулеров, dense (+ fulfill-A).
   → `04_reassign_comparison.md`

## Headline-итоги
- **LNS на dense: 47578 → 51548 Σ8 (+8.34%)** — новые дефолты (objective SUM, source_weight 5,
  full_budget+abort-on-fresh). Закоммичено (`66e3864c`).
- **Concurrency-баг LNS/LNS2 устранён** (rand-B 0→5128, rand-D crash→10109).
- **step_stretch вреден** (−2.4% Σ8, LNS2 −16.5%) → остаётся default-off.
- **task reassignment** — крупный рычаг throughput на dense: +3%…+30% по всем шедулерам.

## Baseline all-schedulers dense Σ8 (из step_stretch off-колонки, 1 прогон)
| scheduler | finished Σ8 |
|---|--:|
| MULTI_GREEDY | 52261 |
| TOPK_HUNGARIAN_GREEDY | 52172 |
| HUNGARIAN_GREEDY | 51636 |
| GREEDY | 51627 |
| CONGESTION_GREEDY | 51563 |
| SSP_GREEDY | 48748 |
| LNS (старый дефолт P95/sw1/fb0) | 47825 |
| LNS2 | 44808 |

(между-прогонный шум ~2.5%; порядок верхушки MULTI/TOPK/HUN/GREEDY/CONGESTION — в пределах шума.)
