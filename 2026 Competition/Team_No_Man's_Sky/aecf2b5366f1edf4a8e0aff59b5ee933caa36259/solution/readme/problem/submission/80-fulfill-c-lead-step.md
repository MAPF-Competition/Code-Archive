[← Журнал сабмитов](../submission.md)

# #80 — `c5a2752` «fulfill-C LEAD_STEP(3) + arrive λ=0.5 global + component-scheduler maze/room» — 🏆🏆 НОВЫЙ ФЛАГМАН 310456 / 10.21 (+0.031 vs #79 10.179); 🚀 fulfill-C 11050→21112 (+91%, главный разрыв почти закрыт); 🏆🏆 2 NEW LH-рекорда: iron 134786 + bos 15411

**Коммит:** `c5a2752` (HEAD main, 2026-07-18; docs поверх `61fff8d4` config-override). Числа — из eval-отчёта. `c5a2752 = 190d466 (#79) + 3 shipped-дефолта` (см. ниже). Рекорд tasks — **310456** (+10753 vs #79 299703).

## Конфиг = #79 (`190d466`) + 3 изменения дефолтов

1. 🎯 **fulfill-C: per-test override `SYNC_STEP + throttle 0.5` → `LEAD_STEP(X=3)`, throttle снят** (`61fff8d4`, `config.hpp:3150`; `step_lead_ticks −1→3` глобально, но читается ТОЛЬКО в LEAD_STEP-режиме = только на C). Обоснование — probe-свип ветки `probe-1/fulfill-c-fast-score-exit` ([fulfill_c_probe_results.md](../fulfill_c_probe_results.md)): флагман **PEPIBTX_LNS + LEAD_STEP пик X=3 ≈ 20800** (+75.8% vs SYNC-флагман #75 = 11829, +8.3% vs plain EPIBTX X=3 = 19200). LEAD-режим глобально NEGATIVE (доминируется per-map STEP/SYNC-тюнингом) → включён точечно только на C.
2. **arrive λ=0.5 ГЛОБАЛЬНЫМ дефолтом** (task60 / planning-52, merge `bb1b496b`, `config.hpp:3949` `mobj_arrive_lambda=0.5`): многокомпонентная LNS-метрика — op, чей endpoint реально доводит агента до цели, получает бонус в `get_smart_dist_IMPL` (виден MT-LNS). Dev: fulfill-A **+5.4%** (3 замера, вне шума), dense +0.4%, паритет orz/bos/iron/fulfill-B. Развязан `objective_power` от `robot_power`; `order_stuck`/`order_field` — код готов, default-off.
3. **component-scheduler per-map для maze/room-семейства** (`SchedulerType::COMPONENT_TOPK_HUNGARIAN`, load-balancing по нарисованному вручную графу компонент): **MAZE_A/MAZE_B/ROOM_A/ROOM_B → `component_lambda=10`** (`config.hpp:2989-3019`; generic MAZE λ300). Глобальный дефолт `component_lambda=0.0` = байт-в-байт TOPK на остальных картах. Dev: maze-ab-suite +5.68% / room-ab +2.32% (свои суиты-зеркала eval).

**Оставлено с #79:** continuous scheduler ON, program-GG per-fulfill A=v2/B=v9/C=v2, maze-A tflow λ1, AgentPriority default-off.

## Результат: Total 310456 / 10.21 — 🏆🏆 РЕКОРД (первый >10.18)

| Карта | #79 | #80 | Δ tasks | Score | Итог |
|---|---:|---:|---:|---:|---|
| **bos** | 15240 | **15411** | +1.1% | 1.000 🏆 | 🚀 NEW max-рекорд, LH |
| fulfill-A | 26318 | 26439 | +0.5% | 0.968 | arrive λ0.5 (dev +5.4% на eval ~флэт; max #75 27314) |
| fulfill-B | 71635 | 71880 | +0.3% | 0.981 | паритет (max #77 73244) |
| **fulfill-C** | 11050 | **21112** | **+91.1%** | 0.949 | 🎯🎯 LEAD_STEP(3) — прорыв (probe-пик 20800 подтверждён; gap до LH −1123) |
| **iron** | 133597 | **134786** | +0.9% | 1.000 🏆 | 🚀 NEW max-рекорд (>#79 133597), LH |
| maze-A | 198 | 164 | −17.2% | 0.796 | 🚨 component-sched / шум малой (max #77 206) |
| maze-B | 242 | 197 | −18.6% | 0.770 | 🚨 component-sched / шум малой (max 256 конкурент) |
| **orz** | 19602 | **20101** | +2.5% | 0.962 | + (max #56 20899) |
| rand-A | 19926 | 18515 | −7.1% | 0.925 | 🚨 регресс вне шума (max #74 20022) |
| **room-A** | 930 | **976** | +4.9% | 0.995 | + (max #75 981) |
| room-B | 965 | 875 | −9.3% | 0.864 | 🚨 component-sched / шум малой (max 1013 конкурент) |
| **Total** | **299703** | **310456** | **+3.6% tasks** | **10.21** | **🏆🏆 НОВЫЙ ФЛАГМАН, +0.031 vs #79** |

**LH (raised max this run) = 2:** iron 134786 (>#79 133597), bos 15411 (>#79 15240). Warnings: [Invalid Actions] почти везде, [Invalid Schedules] на maze-A/orz/room-B — как и раньше, не фатально.

## Разбор

- 🎯🎯 **fulfill-C 11050 → 21112 (+91.1%) — ГЛАВНАЯ ПОБЕДА.** LEAD_STEP(3) на флагманском PEPIBTX_LNS сыграл ровно по probe-свипу (пик X=3 ≈ 20800, eval даже чуть выше — 21112). fulfill-C был крупнейшим eval-разрывом (score 0.448–0.497, конкурент 22235); теперь **0.949, gap до LH всего −1123 задачи (−5.3%)**. Механика: при lead≥3 async-worker портфель PEPIBTX_LNS успевает построиться и обгоняет plain, а LEAD-интерполяция (SYNC↔STEP) даёт delay-робастность, которой не хватало чистому STEP. Это первый крупный сдвиг на C с SYNC-эпохи (#40–#44 ~13k).
- ✅ **fulfill-A/B/orz/room-A — мелкие плюсы** (arrive λ0.5 + шум). fulfill-A dev-плюс +5.4% на eval не проявился (26318→26439, +0.5%) — вероятно, continuous scheduler / v2-GG маскируют arrive-бонус на A; но регрессий нет.
- 🚀 **iron 134786 + bos 15411 — 2 NEW LH-рекорда** (продолжение серии; iron 132433→133597→134786, bos 15156→15240→15411).
- 🚨 **maze-A/B, room-B — регресс на eval, rand-A −7.1%.** maze/room шипнули component-scheduler; на eval maze-A −17%/maze-B −19%/room-B −9% — **не отделить «реальный минус component-sched» от eval-лотереи малых карт (±10-20%)** без изолирующего A/B (dev-суиты давали +5.68%/+2.32%, но dev≠eval-сложность). rand-A −1411 (−7.1%) — вне 2.5%-шума, но rand-A исторически шумит сильно (#54→#56 −11% закрыт как шум, #63 отыграл); единственный глобал на rand — arrive λ0.5. **Суммарно maze-A/B+room-B+rand-A = −0.499 score, съели бы бóльшую часть fulfill-C-выигрыша (+0.452), если бы не плюсы (fulfill/orz/room-A +0.078) и 2 новых max.**

## Вердикт

**🏆🏆 НОВЫЙ ФЛАГМАН 10.21 (+0.031 vs #79 10.179), рекорд tasks 310456.** Заголовок — **fulfill-C прорыв LEAD_STEP(3): 11050→21112 (+91%), главный разрыв почти закрыт (0.949)**. Чистый плюс, но узкий: +0.452 на C наполовину съеден регрессами на maze-A/B/room-B/rand-A (−0.499), спасли 2 новых max (bos/iron) + мелкие плюсы. **current_max ↑ iron 134786 / bos 15411.**

**Дальше:**
1. **Изолировать component-scheduler на maze/room** (A/B с/без COMPONENT_TOPK_HUNGARIAN на eval) — dev +5.68%/+2.32% не перенеслись; отделить реальный минус от шума малых карт. Если минус реален → откатить maze/room в TOPK, вернуть ~+0.30–0.35 (maze-A/B −0.34, room-B −0.089).
2. **fulfill-C добить до LH** (21112→22235, gap −1123): досвипать X вокруг 3 на флагмане (probe показал плато 3-4), проверить снятие throttle на eval + interplay с continuous scheduler.
3. **rand-A −7.1%** — изолировать arrive λ0.5 на rand (dev dense +0.4% vs eval −7%): либо шум, либо arrive вредит rand → per-map гейт arrive (исключить rand/maze).
4. Актуализировать `results-table.md` + `recompute_submission_scores.py` (SUBMISSIONS отстаёт с #74 — backfill #74…#80).
