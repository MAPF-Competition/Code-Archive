# E-track aisle-admission-metering — iter1 результаты (2026-07-18)

Ветка `execution-5/aisle-admission-metering`. Идея выбрана оркестрацией (5 идей →
3 ревью, все сошлись на idea5 → синтез «Aisle admission metering»). Идеи —
[iter1_ideas.md](iter1_ideas.md).

## Механизм (env-gated default-off)

`LORR_PRIORITY_TPG_AISLE_METER` (`config.executor.priority_tpg.aisle_meter_saturation`,
0 = OFF byte-identical). Держим агента (forced STOP) на **ШИРОКОЙ** junction-клетке
(degree > `flow_gate_degree`), если его FW-шаг ведёт в **УЗКИЙ** aisle
(degree ≤ `flow_gate_degree`), чей forward-сегмент узких клеток насыщен стоящими
телами (`occupied·100 ≥ saturation·segment_len`). Тело остаётся ПОЗАДИ затора на
валидной клетке — не парит в трубе/на чужой goal (чем убивался `park_top_fraction`).
Триггер локальный (occupancy сегмента), само-затухает при спаде плотности.
Сопутствующие: `_LOOKAHEAD` (ёмкость сегмента, def 6), `_HOLD` (пульс живости),
`_CAP_PCT` (глобальный cap % удержаний). Гварды: не трогаем `committed_in_flight`,
не блокируем свой финиш (next_loc==goal) и чужие goal-клетки (is_goal_cell).

Код: [executor_priority_tpg_policy.cpp:2396](../../src/executor/executor_priority_tpg_policy.cpp)
(блок между park_top и intended), config.hpp (поля+kDefaults), config.cpp:736 (env),
policy.hpp (member `aisle_meter_hold_`).

## Прогон 1 (2026-07-18) — ЧАСТИЧНО ЗАБРАКОВАН (OOM)

E-track фрейм: `--planners DEFAULT --schedulers DEFAULT --executors PRIORITY_TPG
--guidances DISABLE`, `LORR_PLANNER_MODE=DEFAULT`, `LORR_SCHEDULER_MODE=DEFAULT`,
10k тиков, real delay. Свип `AISLE_METER=0,100,90,80`, `--parallel 4 --threads 16`.

**Проблема: `--parallel 4` на fulfill упёрся в RAM (mem peak 128806/128806 MB =
100%) → OOM SIGKILL (exit −9) на 6 из 8 ячеек.** Урок: fulfill требует
`--parallel 1` (solution/CLAUDE.md предупреждал). Выжили 2 ячейки fulfill-B:

| test id | AISLE_METER | fulfill-B finished | vs baseline 13886 |
|---|---|---|---|
| 2 | 90 | **14376** | **+3.5%** |
| 3 | 80 | 1311 | −90% (фриз) |

- **Механизм ПОДТВЕРЖДЁН живым**: фриз 1311 при saturation=80 (агрессивный —
  блокирует aisle уже при 80% занятости) доказывает, что код исполняется (иначе
  было бы ~baseline). Компиляция OK (rc=0).
- **Слабый позитивный сигнал**: saturation=90 дал fulfill-B 14376 (+3.5%), но
  это single-run без in-build baseline (baseline 0 OOM-killed) → в пределах/на
  границе шума fulfill (~1-3% 1-run). Форма кривой: 90 ≈ baseline+, 80 фриз —
  оптимум мягкий (высокий порог насыщения).

## Прогон 2 (2026-07-18) — чистый parallel 1 → **НЕГАТИВ, диагноз ясен**

`AISLE_METER=0,100,90` × fulfill-A/B, `--parallel 1 --threads 16`, rc=0, без OOM
(mem peak 56093 MB). In-build baseline = AISLE=0.

| карта | AISLE=0 (base) | AISLE=90 | AISLE=100 |
|---|---:|---:|---:|
| fulfill-A | **3750** | 3598 (−4.1%) | 3555 (−5.2%) |
| fulfill-B | **14772** | 14464 (−2.1%) | 14046 (−4.9%) |

Диагностические метрики (base → 100 → 90):
- **planner errors ↓**: A 31530→28575→29222 · B 19029→16481→15560
- **f_reject (FW-downgrade) ↓**: A 0.001654→0.001539→0.001574 · B 0.000747→0.000660→0.000621
- **agents_moving_avg ↓**: A 2675→2631→2612 · B 2998→2944→2953
- **dead_tick_fraction ≈ 0** (A 0.0025, B 0.000) — **нет gridlock'а**

### Диагноз (по данным, честный)
Механизм РАБОТАЕТ ровно как задумано: держит агентов у устья узких aisle →
**меньше агентов ходят и меньше сталкиваются** (planner errors и f_reject упали,
moving_avg упал). **НО finished всё равно падает** (−2..−5%, монотонно с силой
метеринга). Гипотеза юзера «меньше ходят + меньше коллизий» — ПОДТВЕРЖДЕНА;
следствие «→ больше скора» — **ОПРОВЕРГНУТА**.

Корневая причина (по метрикам): `dead_tick_fraction≈0` → на fulfill **нет
gridlock'а**, который throttle мог бы расшить; throughput здесь **motion-bound, не
collision-bound**. Любое executor-veto снижает движение → режет finished сильнее,
чем экономит на коллизиях. Это тот же архитектурный приговор veto, что у
park-кампании (executor умеет только STOP, сток-TFOG о holds не знает и
переспланивает сквозь), но подтверждён на хирургичном локальном механизме с
покомпонентными метриками. Ранний +3.5% из прогона 1 = артефакт сравнения со
stale-baseline 13886 (истинный in-build baseline 14772 → AISLE=90 = −2.1%).

## Прогон 3 (2026-07-18) — orz, `AISLE=0,100,90`, parallel 1 threads 30

In-build baseline AISLE=0 = 1364. rc=0.

| AISLE | finished | Δ vs base | moving_avg | plan_err |
|---|---:|---:|---:|---:|
| 0 (off) | 1364 | — | 1019 | 1157 |
| **100** (мягчайший) | **1521** | **+11.5%** | 1073 ↑ | 1220 ↑ |
| 90 | 1318 | −3.4% | 986 ↓ | 1081 ↓ |

**Противоположно fulfill!** На orz (congestion/gridlock-bound GAME) при мягчайшем
метеринге (AISLE=100, блок только 100%-забитого aisle) finished **+11.5%**,
moving_avg ВЫРОС (больше агентов productively движется = расшитый gridlock). При
агрессивнее (90) → −3.4%. Форма: узкий пик у самого мягкого края.

## Прогон 4 (2026-07-18) — orz повтор → +11.5% НЕ воспроизвёлся (ШУМ)

Тот же свип `AISLE=0,100,90`, parallel 1 threads 30.

| | base (0) | AISLE=100 | AISLE=90 |
|---|---:|---:|---:|
| RUN #1 (прогон 3) | 1364 | 1521 (**+11.5%**) | 1318 (−3.4%) |
| RUN #2 (прогон 4) | 1489 | 1427 (**−4.2%**) | 1479 (−0.7%) |

Baseline сам прыгнул 1364→1489 (+9.2% между прогонами) = заявленный orz
single-run шум ~±10%. Знак дельты AISLE=100 **перевернулся** (+11.5%→−4.2%). Все 6
orz-ячеек в полосе 1318–1521 (±7% вокруг ~1430) → систематического эффекта нет,
чистый шум. **+11.5% из прогона 3 = шумовой артефакт** (base случайно занизился).

## ИТОГОВЫЙ ВЕРДИКТ (2026-07-18): НЕГАТИВ

| карта | база | лучшее | Δ | вывод |
|---|---:|---:|---:|---|
| fulfill-A | 3750 | 3598 | −4.1% | негатив (монотонно с силой) |
| fulfill-B | 14772 | 14464 | −2.1% | негатив (монотонно) |
| orz | ~1430 (шум ±10%) | — | шум | нет сигнала, знак пляшет |

**Что установлено (вычёркиваем):**
1. **Гипотеза «меньше агентов ходят + меньше коллизий» ПОДТВЕРЖДЕНА механически**:
   на fulfill aisle-meter реально снизил planner errors (31530→28575), f_reject
   (downgrades) и moving_avg. Механизм работает как задумано.
2. **Следствие «→ больше скора» ОПРОВЕРГНУТО**: finished всё равно упал. Причина
   по данным: fulfill **motion-bound** (`dead_tick_fraction≈0` — gridlock'а нет),
   throughput ограничен объёмом движения, а не коллизиями → executor-veto
   (единственный доступный рычаг) снижает движение и режет finished сильнее, чем
   экономит на коллизиях. Расшивать нечего.
3. **Тот же архитектурный приговор veto, что у park-кампании**, подтверждён на
   хирургичном локальном spacing-механизме с покомпонентными метриками (не только
   на грубой глобальной квоте). Executor умеет только STOP; сток-TFOG о holds не
   знает; на motion-bound картах veto = чистый минус.
4. **orz (единственная gridlock-кандидат карта)**: даже там сигнала нет вне ±10%
   шума (2 прогона, знак дельты перевернулся).

**Итог: E-track executor-throttle мёртв во ВСЕХ формах** (глобальная quota
park_top И локальная spacing aisle-meter), на motion-bound И congestion-bound
топологиях. Флаг остаётся default-off (`aisle_meter_saturation=0` = byte-identical
с #42). Следующим агентам: executor-veto throttle НЕ пробовать — исчерпано.
