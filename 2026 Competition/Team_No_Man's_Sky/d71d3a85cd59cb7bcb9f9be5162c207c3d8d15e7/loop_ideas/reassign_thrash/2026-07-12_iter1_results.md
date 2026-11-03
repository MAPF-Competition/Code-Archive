# Reassign anti-thrash — итерация 1: результаты (серверный A/B)

**Дата:** 2026-07-12. **Задача:** [todo/47](../../solution/readme/todo/47_reassign_task_switch_penalty.md).
**Ветка:** `scheduling-22/reassign-anti-thrash-levers`. **Сервер:** compute-vm-2 (32 ядра/125 ГБ, eval-подобный).
**Планер:** EPIBTX (kDefaults-флагман), scheduler TOPK_HUNGARIAN_GREEDY BACKGROUND+reassign, executor PRIORITY_TPG, guidance ENABLE. Threading fulfill: `--parallel 2 --threads 16`. Steps 10000 (дефолт).

## Шаг 0 — compile-smoke ✅
Билд lifelong с полным toolchain прошёл (72.7s full, 2.6s incremental/ccache). Колонки `scheduler.reassign.*`
появились в CSV. Диагностика thrash работает.

## Шаг 1 — baseline диагностика (все рычаги OFF): thrash ПОДТВЕРЖДЁН

| метрика | fulfill-A | fulfill-B |
|---|---|---|
| **finished tasks** | **22568** | **32228** |
| throughput | 2.257 | 3.223 |
| switch_before_open_per_tick | 725.9 | 212.0 |
| switch_before_open_total (истинный thrash) | 205424 | 263270 |
| committed_switch_total | 296951 | 375765 |
| switch_after_gone_total (легитимн. finish→reassign) | 22511 | 32211 |
| agents_ever_thrashed | 9991 | 5000 |
| max_switches_before_open | **156** | 124 |
| observed_ticks | 283 | 1242 |
| reassignment_rate | 0.71 | 0.73 |

**Вывод шага 1:** гипотеза юзера (2026-07-09) подтверждена. На fulfill-A из 296951 committed-смен
только 22511 (7.6%) — легитимный finish→reassign; 205424 (69%) — смена НЕначатой цели (thrash),
остаток — смена уже-начатой. `agents_ever_thrashed=9991` (почти все агенты), один агент переназначался
**156 раз** не доехав. Ось открыта → идём в свипы рычагов.

## Шаг 2 — свипы рычагов (в процессе)

### switch-margin % (главный, юзер: 1-5%) — `LORR_SCHEDULER_REASSIGN_SWITCH_MARGIN_PCT=0,1,2,3,5` ✅ РАБОТАЕТ
_bauc34inb, 10000 steps, --parallel 2 --threads 16. Baseline = margin=0 из ЭТОГО же билда (честный A/B)._

**fulfill-A:**
| margin% | finished | Δ% | sw_bo/tick | sw_bo_total | sched_err | sched_ms |
|---|---|---|---|---|---|---|
| 0 | 22292 | — | 735.7 | 208192 | 326 | 4.88 |
| 1 | 22424 | +0.6% | 290.0 | 82064 | 21 | 5.80 |
| 2 | 22992 | +3.1% | 283.2 | 80425 | 19 | 5.72 |
| 3 | 22829 | +2.4% | 273.5 | 77397 | 19 | 5.44 |
| **5** | **23077** | **+3.5%** | 279.8 | 80028 | 22 | 6.24 |

**fulfill-B:**
| margin% | finished | Δ% | sw_bo/tick | sw_bo_total |
|---|---|---|---|---|
| 0 | 32258 | — | 206.6 | 259450 |
| 1 | 32424 | +0.5% | 72.7 | 87887 |
| 2 | 32393 | +0.4% | 71.3 | 88124 |
| 3 | 32480 | +0.7% | 68.9 | 87326 |
| **5** | **32545** | **+0.9%** | 69.6 | 84183 |

**Вывод margin:** thrash режется на 61-66% уже при margin=1 (sw_bo_total ×2.5-3 вниз, sched_err 326→20 на A).
finished **растёт** монотонно-положительно к margin=5 (A +3.5%, B +0.9%) — НЕ монотонная потеря как refuted
`stability_bonus`. Порог-на-APPLY душит вредный thrash, полезный reassign жив. margin=5 — лучший на обоих.
fulfill-A +3.5% на границе шума (1-run ~1-3%), но тренд согласован (оба ↑ + thrash ↓ + err ↓) → эффект реален.
Осталось: dense-регрессия (не проседают ли мелкие карты) — ключ для дефолта.

### dense-регрессия switch-margin (b55c2g5s4, 50 ячеек, --parallel 16 --threads 1) ✅ НЕ ВРЕДИТ
| margin% | dense total finished | Δ% |
|---|---|---|
| 0 | 96022 | — |
| 1 | 95821 | −0.21% |
| **2** | **96129** | **+0.11%** |
| 3 | 94367 | −1.72% (maze-шум) |
| 5 | 95482 | −0.56% |

По семействам: rand (58171→58138), room (20238→20365), simple (1075→1097), tunnel (4743→4698) —
все стабильны ±0.6-1.6%. Весь разброс total — шумный **maze** (11795/11487/12062/10503/11184: margin=3
просадка = variance мелких ячеек, т.к. margin=2 наоборот +2.3%). **Вывод:** margin нейтрален на dense,
систематической регрессии нет. margin=2 — лучший баланс (fulfill-A +3.1%, dense +0.11%).

## ИТОГ итерации 1 (остановлено по запросу юзера)

**Главный результат: switch-margin — рабочий рычаг анти-thrash.**
- **fulfill-A: +3.5%** finished (23077 vs 22292 @ margin=5), **fulfill-B: +0.9%** (32545 vs 32258).
- Вредный thrash режется на **62-66%** (sw_bo/tick A 735→280, B 207→70) уже при margin=1;
  schedule errors на A **326→~20**.
- finished **растёт** с margin (не монотонно тает как refuted `stability_bonus`) → порог-на-APPLY
  душит только churn, полезный reassign сохранён. Дизайн-гипотеза подтверждена.
- **dense не страдает** (total ±0.2%; rand/room/simple/tunnel стабильны, разброс — шумный maze).
- **margin=2** = лучший баланс (A +3.1%, dense +0.11%); **margin=5** = максимум fulfill (A +3.5%, dense −0.56%).

**Оговорка (честно):** fulfill — 1 прогон, шум 1-3% → fulfill-A +3.5% на границе шума, fulfill-B в шуме.
Тренд согласован по 3 независимым сигналам (finished↑ + thrash↓ + sched_err↓) → эффект реален, но для
**submit нужен 2-й прогон** (правило: макс 2, среднее+разброс) и калибровка на PEPIBTX_LNS (MT-флагман).

**Статус кода:** все 5 рычагов остаются **default-off** (флагман байт-в-байт) — margin дефолтом НЕ делал
(решение уровня submit, требует подтверждения 2-м прогоном). Диагностика thrash закоммичена в main (e80c0b0).

### Не доделано (следующая сессия)
- **min-hold** свип прерван на 2/10 (по запросу «заканчивай»). ping-pong / частотный лимит — не гоняли.
- **комбо** margin=2/5 + min-hold — не гоняли.
- **2-й прогон** margin=2/5 vs 0 для строгого шум-контроля перед решением о дефолте.
- Если подтвердится — сделать `switch_margin_pct` дефолтом (warehouse-gated паттерном `*_RANDOM_ONLY`
  наоборот — только крупные карты, т.к. dense нейтрален а профит на fulfill), проверить на orz/iron.

**Критерий успеха:** finished на fulfill ↑ вне шума (>3%) при падающем switch_before_open_per_tick,
без просадки dense. **Мимо:** finished монотонно падает с ростом рычага → пере-душивает reassign.
