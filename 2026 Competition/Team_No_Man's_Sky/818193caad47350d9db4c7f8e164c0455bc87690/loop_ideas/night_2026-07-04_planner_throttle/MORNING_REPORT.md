# MORNING REPORT — ночь 2026-07-03 → 2026-07-04: fleet throttle

**Статус: КАМПАНИЯ ЗАВЕРШЕНА — Part 1 негатив, Part 2 отменена пользователем** (2026-07-04 ~04:00)

**Part 1 вердикт: НЕГАТИВ.** Planner-throttle не работает ни на одной большой карте:
fulfill-B/iron/bos — монотонные минусы до −19..−27% @0.7; fulfill-A флэт @0.95;
orz — в шуме (+2.3% @0.95 2-run mean при разбросе control 3.1%). Локальный mac-сигнал
+13% не переносится. Механизм остаётся в коде default-off.

Две части: Part 1 = planner-side throttle EPIBTX(3) на больших картах;
Part 2 = S-track scheduler-side quota. Механизмы — `solution/readme/todo/35_disabling_agents.md`,
локальная валидация — `loop_ideas/disabling_agents_local_validation/REPORT.md`.

## Part 1 — planner throttle EPIBTX(3), big maps

Frame: `EPIBTX(3)` + TOPK_HUNGARIAN_GREEDY + GG ENABLE, 10k ticks, real delay,
per-scenario plan-budget. Threading: fulfill/iron/bos p4×t16, orz p1×t16.
Ветка: `planning-35/epibtx-throttle-big-maps`.

| map | control (f=1.0) | best setting | best finished | Δ vs control | 2nd run | вердикт |
|-----|----------------|--------------|---------------|--------------|---------|---------|
| fulfill-A | 23145 | f=0.95 r1 | 23148 | +0.0% (прочие −3..−10%) | не нужен | **негатив/флэт** — throttle не помогает |
| fulfill-B | 33174 | — (все хуже) | 32322 @0.95 | −2.6% … −27.5% | не нужен | **негатив** монотонный |
| iron | 18161 | — (все хуже) | 17895 @0.95 | −1.5% … −18.9% | не нужен | **негатив** монотонный (p4=OOM, добор p2) |
| bos | 14554 | — (все хуже) | 14238 @0.95 | −2.2% … −19.9% | не нужен | **негатив** монотонный, крашей нет |
| orz | 6002 (2-run mean, разброс 3.1%) | f=0.95 | 6141 (2-run mean) | +2.3%, знак стабилен, но в шуме | сделан | **в пределах шума** |
| dense (regression) | — | — | — | — | — | не нужен: лучшая глобальная настройка = OFF |

## Part 2 — S-track scheduler quota, big maps

Frame: DEFAULT planner/executor + TOPK_HUNGARIAN_GREEDY + GG DISABLE +
`LORR_PLANNER_MODE=DEFAULT` (обязательный пин). Якоря: fulfill-A ≈ 3761, orz ≈ 2110.
Ветка: `scheduling-18/strack-quota-big-maps`.

НЕ ГОНЯЛАСЬ: после негатива Part 1 пользователь остановил кампанию («вырубай всё»).
S1-orz sweep был запущен и убит через ~3 минуты (build-фаза, ячейки не завершались).
Локальный сигнал quota f=0.7 = +37% на canary остаётся НЕПРОВЕРЕННЫМ на сервере —
если возвращаться к теме throttle, начинать отсюда (S-track, механизм дешёвый и чистый).

## Сравнение scheduler-throttle vs planner-throttle

Не состоялось — Part 2 отменена.

## Что НЕ запущено и почему

- Part 1 Phase 2 (refine: retreat/power_scale оси, parking_min_score=1, расширение вниз) — пиков нет ни на одной карте, refine мёртвого рычага бессмысленен.
- Part 1 Phase 4 (dense regression) — лучшая глобальная настройка = OFF, регрессить нечего.
- Part 2 (S-track quota, весь) — остановлена пользователем после негатива Part 1.
- Part 3 (fallback: ST-construct, LNS-01) — не дошли.

## PR

- Part 1: https://github.com/MAPF-COMPETITION-REPOS/LORR26_Straple/pull/32 — [negative] planning-35.
- Part 2: не создан (кампания остановлена до прогонов).

## Самый важный следующий шаг

Если тема throttle ещё интересна — единственное непроверенное направление это
**S-track scheduler-quota** (`LORR_SCHEDULER_ACTIVE_NEAREST_FRACTION`, локально +37%
на congestion-canary): один orz-sweep (~50 мин, p1×t16) даст ответ. Planner-side
throttle закрыт навсегда (PR #32).
