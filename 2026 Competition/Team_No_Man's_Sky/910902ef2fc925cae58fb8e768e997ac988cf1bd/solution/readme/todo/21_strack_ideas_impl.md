# S-track: реализовать идеи ресёрча 07-02 (per-map профиль → sw → congestion → small-блок)

**Контекст.** Свежий снапшот противника (2026-07-02): gap **−1.296** (наш #14 = 4.509 vs
5.805). Полный разбор и пере-ранжирование идей —
[`scheduler/strack_gap_2026-07-02.md`](../scheduler/strack_gap_2026-07-02.md); базовая
мастер-таблица 17 экспериментов —
[`scheduler/strack_improvement_ideas.md`](../scheduler/strack_improvement_ideas.md).
Сдвиги vs прошлый план: fulfill-блок (−0.483) теперь больше orz (−0.414); small-блок
room/maze = −0.348 всего за +251 задачу; **iron вернулся в цели** (−0.054, «мы
выигрываем» было артефактом их временной регрессии); N-gated greedy-sw ≈ no-op при
reassign-off (steady-state везде Hungarian-ветка, greedy — только tick-0 волна).

**Все прогоны:** `run_remote.sh --planners DEFAULT --schedulers TOPK_HUNGARIAN_GREEDY
--executors DEFAULT --guidances DISABLE`; fulfill/iron `--parallel 4 --threads 16`,
малые `--parallel 64 --threads 1`; для #14-репликации форсить sync+reassign-off
(kDefaults сейчас BG+reassign). Каждое изменение — под флагом, default = текущее
поведение. Результаты — в `BENCHMARK_BASELINES.md` + `scheduler/results.md`.

## Шаги (по порядку, каждый гейтится результатом предыдущего)

1. **[диагностика]** Реплицировать #14-профиль локально на orz + fulfill-A; по логам
   (`mode=` в статах topk, [:70](../../src/scheduler/hungarian/topk_hungarian_greedy_scheduler.cpp))
   подтвердить долю тиков GREEDY vs TOPK_HUN (ожидание: greedy ≈ только старт);
   сойтись по порядку с eval (2825 / 8370).
2. **[per-map mode/reassign профиль, measured ~+0.19]** 2×2 `LORR_SCHEDULER_MODE` ×
   `LORR_SCHEDULER_REASSIGN` на fulfill-A/C + orz + rand-A + room-B на ОДНОМ коммите
   (подтвердить дельты #35-vs-#14: BG+reassign лучше на 7 картах, хуже на fulfill).
   Затем: добавить scheduler-поля (`scheduler_mode`, `enable_reassign`,
   `source_weight`) в `TestConfigOverride` ([config.hpp:1804](../../src/utils/config.hpp))
   — ⚠ сперва проверить, что `apply_test_config_overrides` вызывается на S-track
   сборке (stock Entry), иначе применить в scheduler-инициализации.
3. **[per-map sw]** Свип sw {1,2,5} на fulfill-A/B/C (инкрементальный Hungarian-режим),
   bos — boundary-контроль; bundle: `task_metric` min-over-4-dirs (идея #13, до свипа).
   Цель: вернуть −0.167 к стоку на fulfill-A/C. НЕ N-gate (no-op), а per-map.
4. **[congestion-зонд #4]** Endpoint/schedule-derived load-поле в `get_dist`
   (`cong_w` default 0, строить post-update, saturating) — fulfill + orz + **iron**
   (лёгкое поле, DHM-Дейкстра на iron нельзя по памяти). Калибровка: двигает ли
   congestion-сигнал хоть что-то под fixed-goal planner.
5. **[orz mass-assign #6]** Within-solve HM-gradient stamp + lazy reprice в
   `solve_greedy_heap` (default 0; НЕ straight-line — это был баг удалённого
   CONGESTION_GREEDY). A/B на orz/bos/iron; смотреть волну (первые ~500 тиков) отдельно.
6. **[small-блок]** refine() свип (`REFINE_ITERS`×`REFINE_K`) + congestion-терм в
   Hungarian-cost на room-A/B + maze-A/B (+251 задача = +0.35 score — самые дешёвые
   очки). Отдельно подумать над механизмом противника на room-A (+40% при нашем
   оптимальном matching).
7. **[big bets, по результатам шага 4]** throttle (сначала проверить parking
   поведения `proposed_schedule=-1`) → self-heat DHM (GAME-gate) → zone-Hungarian →
   GRAND-flow.
8. **[сабмит]** S-track сборка = per-map профиль (шаг 2) + победители шагов 3-6.
   Без профиля сабмит с HEAD повторит #35-регресс. Ветка `scheduling-15/...`, PR по
   правилам (тег статуса, результаты по всем 11 картам).

**Dead-ends (не повторять):** scheduler-DHM от movement_heatmap (пуст на S-track,
любой lambda = no-op); straight-line зоны; глобальный sw-свип; sync+reassign-on
(−63..−80%); поднятие Hungarian threshold; LNS-as-scheduler.
