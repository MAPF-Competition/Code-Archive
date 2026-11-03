# Disabling agents (fleet-throttle): полная система на все 3 трека

**Статус: локальная валидация simple+tunnel ЗАВЕРШЕНА 2026-07-03** (ветка
`scheduling-18/disabling-agents-local-validation`; полный разбор с таблицами —
[`loop_ideas/disabling_agents_local_validation/REPORT.md`](../../../loop_ideas/disabling_agents_local_validation/REPORT.md)).
Compile-smoke OK (0 фиксов), no-op parity OK (default-off = байт-в-байт main),
все 14 env-ручек ложатся в `out.json["config"]`. **Исправлено 3 бага** (см. §Баги).

**Серверные свипы 2026-07-04 (ночь, PR #32): механизмы 3+4 (Combined
planner-side + retreat) — НЕГАТИВ, закрыты.** Полный fraction-sweep
{0.95…0.7}×retreat=1 на fulfill-A/B, iron, bos, orz @10k: fulfill-B/iron/bos —
монотонный регресс до −19..−27% @0.7, fulfill-A флэт @0.95, orz в шуме (+2.3%
@0.95 2-run mean при разбросе control 3.1%). Локальный +13% НЕ переносится
(mac-канарейки плотнее реальных карт); остановленный агент = прямая потеря
throughput. Разбор: `readme/planners/results.md` (2026-07-04), сырьё:
`bench_results/2026-07-04_epibtx_throttle_bigmaps/`,
`loop_ideas/night_2026-07-04_planner_throttle/MORNING_REPORT.md`. Тюнинг осей
механизма 3 (power_scale, stand, parking_min_score) не гонять — рычаг мёртв.

**ОСТАЛОСЬ НЕ ПРОВЕРЕНО НА СЕРВЕРЕ: S-track и E-track.** Механизм 1 —
scheduler-side квота (`LORR_SCHEDULER_ACTIVE_NEAREST_FRACTION`, локально
**+37%** — сильнейший сигнал валидации, S1-orz sweep был запущен ночью и убит
по стопу пользователя до первых ячеек), механизм 2 — stuck-зоны шедулера,
механизм 5 — E-track executor park, + SJF-вес. План — §Серверный план шаги
1, 3, 4, 5 (шаг 2 закрыт). Для S-track фрейма обязателен пин
`LORR_PLANNER_MODE=DEFAULT`; следующая ветка — scheduling-19+ (18 занята
локальной валидацией).

## Реализовано (механики по трекам)

| # | Трек | Механика | Env-ручки |
|---|---|---|---|
| 1 | **S+Combined, scheduler-side, квота** | активный флот ≤ ceil(f·N); держим владельцев/lookahead (anti-flap), добираем БЛИЖАЙШИХ к задачам новичков (dp[r][0]); остальным -1 | `LORR_SCHEDULER_ACTIVE_NEAREST_FRACTION` (1.0=off) |
| 2 | **S+Combined, scheduler-side, динамика** | стагнация позиций на persistent-инстансе; зона (z×z) «плохая» при ≥min застрявших (≥ticks); свободным в плохой зоне задач не даём; опц. паркуем и владельцев reassignable | `LORR_SCHEDULER_THROTTLE_STUCK_ZONE` (0=off) `_TICKS` `_MIN` `_PARK_OWNERS` |
| 3 | **Combined, planner-side** | шедулер назначает всем, ПЛАНЕР держит активными ceil(f·N) ближайших к целям; остальным с НЕПОЧАТОЙ задачей (`!task_opened`) цель := своя клетка либо парковка; опц. вес ×scale | `LORR_EPIBTX_THROTTLE_FRACTION` (1.0=off) `_POWER_SCALE` (1.0) `_RETREAT` (0/1) |
| 4 | **Retreat-парковка (куда отойти)** | ParkingField: тупики (3) / углы (2) / у-стены (1); nearest-parking BFS; (а) беззадачные наших планеров при `LORR_THROTTLE_PARKING_RETREAT=1`; (б) planner-side выключенные при `_RETREAT=1` | `LORR_THROTTLE_PARKING_RETREAT` (0=off) `LORR_THROTTLE_PARKING_MIN_SCORE` (2) |
| 5 | **E-track, executor-side** | застрявшие (≥ticks) в плохой зоне (≥min) получают forced STOP; исключения: mid-primitive, staged-front не FW, клетка на чьём-либо staged-FW пути; global-jam guard; пульс живости ≤3×ticks | `LORR_PRIORITY_TPG_PARK_STUCK_ZONE` (0=off) `_TICKS` `_MIN` |
| + | SJF-вес (гипотеза №1 задачи 26) | `get_dist += task_metric·tmw` — предпочитать короткие задачи | `LORR_TOPK_HUNGARIAN_TASK_METRIC_WEIGHT` (1=off) |

Диагностика: `LORR_SCHED_LOG=1` → per-call строка `[sched] tick=... parked=
stuck_parked= bad_zones= kept_own=` (нужна сборка с `-DLORR_LOG_SCHED=4`;
benchmark.py собирает с `-DLORR_LOG_LEVEL=4` по умолчанию). `[parking_field]
built: min_score= parking_cells=` — BRIDGE/DEBUG, появляется при первом
потребителе retreat.

## Баги, найденные и исправленные локальной валидацией

1. **`ad6f1e7` planner-throttle парковал агентов с ОТКРЫТОЙ задачей.**
   `targets.size()>=2` — это число ОСТАВШИХСЯ waypoint'ов: у 3+-waypoint задач
   (simple-домен, eval-2026 multi-errand) после открытия остаётся ≥2 → агент с
   непереназначаемой (is_taken) задачей вставал навсегда. Фикс: поле
   `Robot::task_opened` (bridge, `idx_next_loc>0`), условие parkable —
   `!task_opened && targets.size()>=2`.
2. **`f620dfe` stuck-зоны шедулера были мертвы во всех режимах.**
   `DpScheduler::update()` получает `env->curr_timestep`, который bridge
   шедулеру НЕ синхронизирует (навсегда 0) → стагнация не росла → зоны не
   срабатывали никогда. Фикс: снапшот `env->system_timestep` в `before_solve`.
3. **`8b5e47a` E-track park: тотальный deadlock.** tunnel-22 замерзал в 0 задач
   за 1500т при ЛЮБЫХ порогах (все агенты STOP, освобождения нет — yield
   строился только из GO-агентов, а wanter сам STOP из-за parked). Фикс из 4
   частей (каждая была необходима, проверено по одной): yield по staged-FW ВСЕХ
   агентов; не-FW staged (повороты) не паркуем; global-jam guard (все зоны
   плохие → блок пропускается); пульс живости (parked ≤ 3×ticks подряд, затем
   окно свободы — фриз невозможен по конструкции). После: 57/47/48 без нулей,
   0 invalid actions.

## Локальные эксперименты и результаты (мак, 1 ядро; ЧИСЛА ЛОКАЛЬНЫЕ — в baselines не заносить)

Метод: benchmark.py локально, 5000 тиков, tunnel-22 (затор-канарейка, 22 агента
/ 28 клеток) + simple-7 (7/9); S/E-фреймы `-t 150` (стоковый планер сатурирует
любой бюджет; шум between-run 30-40% → среднее из 2 прогонов), Combined `-t
1000` (шум ±20% на 5000т). Базы: S-track t22=132, s7=66.5; Combined t22=203,
s7=66. Прогнано ~130 симуляций: parity (3 фрейма × 4 сценария × 2 стороны × 2
прогона), M1 квота (2 фрейма × 5 долей × 2 карты), M2 зоны (t/m-сетка + park_owners),
M3 planner-side (fr×retreat×scale), M4 ParkingField (min_score 1/2/3), M5 E-track
(пороги + фикс-итерации), M6 SJF (tmw 2/4/8) + поведенческие пробы с SCHED_LOG.

| Механизм | Лучшее локально | Худшее локально | Вердикт |
|---|---|---|---|
| M1 квота, S-track | **f=0.7 на t22: +37%** (184/177 vs 109/155 — вне разброса), f=0.9 +16% | f=0.3: −47% | **Главный кандидат.** Пик ниже 1.0 подтверждён (зеркало Pikachu Fig.7) |
| M1 квота, Combined | f=0.9 +1% (шум) | f≤0.5: −22..−50% | Combined квотой не выигрывает — планер сам разруливает |
| M2 зоны, S-track | — | все ячейки −44..−50% | На map-wide заторе вредна: паркует ПО МЕСТУ затора, а не по дистанции |
| M2 зоны, Combined | **min=4: +11..12%** (227/225 vs 203) | min=2: −7..−12% | Порог min — ось знака; редкое срабатывание помогает |
| M2 park_owners | — | **−89% при зоне≈карте** (finished=7, оба фрейма) | Positive feedback; нужен global-jam guard (на scheduler-side НЕ перенесён) |
| M3 planner-side | **f=0.9+retreat: +13% на ОБЕИХ картах**; retreat>stand во всех 6 парах; scale0≈retreat | f=0.5 stand: −49% (закупорка проходов) | **Retreat или scale=0 ОБЯЗАТЕЛЬНЫ при f<0.7** |
| M3 vs M1 на Combined | planner-side+retreat ≥ sched-side на каждой доле (229/213/198 vs 205/199/159) | — | Ответ «шедулером или планером»: **планером с retreat** |
| M4 ParkingField | классификация = ручной расчёт (t: 8/16/0 клеток при ms 2/1/3; s: 4/8/0); graceful при 0 парковок | retreat для sched-side квоты: нейтр/минус | Поле корректно; retreat полезен только planner-side |
| M5 E-track | после фиксов: без фризов, 0 invalid | на map-wide заторе −20% | Безопасен; кандидат только для локальных заторов |
| M6 SJF | tmw=2/4: +3..+8% (шум) | tmw=8: −20% (голодание длинных) | Не ломает; настоящий тест на orz (разброс длин ×6) |

**Два системных урока для ВСЕХ свипов:**
- **`ticks` должен быть ≥ 2×action_cost карты** (agentCounter из instance json /
  `[config]`-строки прогона): движение занимает action_cost тиков, порог ниже
  = «застряли все всегда» = перманентное срабатывание. Значения 6/12 из
  старого плана при action_cost=10 — в ловушке.
- **Механизмы парковки валидны только для ЛОКАЛЬНЫХ заторов** (зона ≪ карта,
  потоку есть куда стекать). При глобальном заторе — вред вплоть до коллапса;
  на executor-side стоит guard, на scheduler-side (в т.ч. park_owners) — НЕТ.

## Серверный план: все карты × все треки (пошагово)

Общие правила: сначала merge ветки `scheduling-18` (фиксы №1-3 обязательны —
без них механизмы 2/3/5 сломаны). Прогоны через `./scripts/run_remote.sh`.
Малые карты (`maze-A/B`, `room-*`, `rand-*`, dense-группа) — `--parallel 64
--threads 1`; крупные (`orz`, `bos`, `fulfill-A/B/C`, `iron`) — `--parallel 4
--threads 16`, не смешивать в одном вызове. Per-сценарные `sim_ticks` /
`plan_budget_ms` НЕ перекрывать. Протокол шума: до 2 прогонов на точку,
среднее + разброс; дельта засчитывается только вне шума (rand ~2.5%
between-run, fulfill/iron 1-3%). После каждого шага: строка в
`readme/scheduler/baselines.md` (или executor/planners по компоненту) + разбор
в `results.md` компонента + сырьё в `bench_results/<run>/`.

### Шаг 1 — S-track квота (наивысший приоритет: локально +37%)

Фрейм: `--planners DEFAULT --schedulers TOPK_HUNGARIAN_GREEDY --executors
DEFAULT --guidances DISABLE --executor-env LORR_PLANNER_MODE=DEFAULT` (пин
режима ОБЯЗАТЕЛЕН — известный SIGSEGV async-STEP).

```
./scripts/run_remote.sh --scenario orz --planners DEFAULT --schedulers TOPK_HUNGARIAN_GREEDY \
  --executors DEFAULT --guidances DISABLE --executor-env LORR_PLANNER_MODE=DEFAULT \
  --env-sweep LORR_SCHEDULER_ACTIVE_NEAREST_FRACTION=1.0,0.9,0.8,0.7,0.625 \
  --parallel 4 --threads 16
./scripts/run_remote.sh --scenario room-300 room-500 maze-A maze-B <тот же фрейм и свип> --parallel 64 --threads 1
./scripts/run_remote.sh --scenario iron fulfill-A <тот же фрейм, fraction=1.0,0.9,0.8> --parallel 4 --threads 16   # контроль
```

Ожидание: пик на 0.8-0.9 для orz (плотный), flat/лёгкий минус на iron/fulfill
(movement-bound, surplus≈0 — квота режет линейно). Смотреть `parked=` в
SCHED_LOG-пробе на 1-2 точках (санити состава). Если пик подтверждается —
кандидат в submit S-track немедленно (это дешёвый чистый рычаг).

### Шаг 2 — Combined planner-side — ✅ ВЫПОЛНЕН 2026-07-04, НЕГАТИВ (PR #32)

Прогнан ночью на всех 5 больших картах (fulfill-A/B, iron, bos, orz) с
EPIBTX(3)+TOPK+GG ENABLE вместо CONFIG-флагмана: монотонный регресс везде, кроме
orz (шум). Вторая ось (retreat/scale) и dense-контроль не гонялись — пиков нет,
тюнить нечего. Вопрос «шедулером или планером» на Combined сервером решён:
планером — НИКАК; scheduler-side (шаги 1/3) остаётся открытым. Детали в шапке.

Фрейм: дефолтный CONFIG (флагман). ⚠ stand-режим (retreat=0, scale=1.0) при
f<0.7 НЕ гнать — локально −49% (закупорка).

```
./scripts/run_remote.sh --scenario orz --env-sweep LORR_EPIBTX_THROTTLE_FRACTION=1.0,0.95,0.9,0.8 \
  --executor-env LORR_EPIBTX_THROTTLE_RETREAT=1 --parallel 4 --threads 16
# вторая ось на лучшей доле: retreat=1 vs scale=0 (stand):
./scripts/run_remote.sh --scenario orz --executor-env LORR_EPIBTX_THROTTLE_FRACTION=<best_f> \
  --env-sweep LORR_EPIBTX_THROTTLE_POWER_SCALE=1.0,0.0 --env-sweep LORR_EPIBTX_THROTTLE_RETREAT=0,1 \
  --parallel 4 --threads 16
./scripts/run_remote.sh --scenario dense <лучшая точка, 1 ячейка> --parallel 64 --threads 1    # регресс-контроль малых
./scripts/run_remote.sh --scenario fulfill-A <лучшая точка> --parallel 4 --threads 16          # movement-bound контроль
```

orz-специфика: комнаты → парковок score≥2 много; попробовать
`LORR_THROTTLE_PARKING_MIN_SCORE=1` (у-стены) отдельной ячейкой. Сравнить с
шагом 1 по throughput — вопрос «шедулером или планером» на Combined локально
решён в пользу планера, сервер должен подтвердить.

### Шаг 3 — Combined scheduler-side stuck-зоны (локально +11-12% при min=4)

```
./scripts/run_remote.sh --scenario orz --executor-env LORR_SCHEDULER_THROTTLE_STUCK_ZONE=16 \
  --env-sweep LORR_SCHEDULER_THROTTLE_STUCK_TICKS=<2x и 3x action_cost сценария> \
  --env-sweep LORR_SCHEDULER_THROTTLE_STUCK_MIN=6,8,12 --parallel 4 --threads 16
```

ticks: взять action_cost из `[config]`-строки (agentCounter) и ставить 2×/3×.
min — главная ось: начинать с ВЫСОКИХ (редкое срабатывание — локально только
оно в плюсе). zone 16 первым (зона ≪ карта); zone 8 — второй заход. Смотреть
`bad_zones=`/`stuck_parked=` в SCHED_LOG: доля тиков с парковкой должна быть
<20-30%, иначе перестрел (локальный признак минуса). `_PARK_OWNERS=1` НЕ гнать,
пока не перенесён global-jam guard на scheduler-side (см. Открытое).

### Шаг 4 — SJF-вес (S-track, дёшево — можно параллельно шагу 1 в одном свипе)

```
./scripts/run_remote.sh --scenario orz --planners DEFAULT --schedulers TOPK_HUNGARIAN_GREEDY \
  --executors DEFAULT --guidances DISABLE --executor-env LORR_PLANNER_MODE=DEFAULT \
  --env-sweep LORR_TOPK_HUNGARIAN_TASK_METRIC_WEIGHT=1,2,4 --parallel 4 --threads 16
```

Гипотеза №1 задачи 26 (occupancy-blindness, разброс длин ×6 на orz). tmw=8 не
гнать (локально голодание длинных). fulfill-контроль обязателен (reveal 1.5N,
но короткие могут кластеризоваться).

### Шаг 5 — E-track executor park (скромные ожидания)

Фрейм: `--planners DEFAULT --schedulers DEFAULT --executors PRIORITY_TPG
--guidances DISABLE --executor-env LORR_PLANNER_MODE=DEFAULT`.

```
./scripts/run_remote.sh --scenario orz fulfill-A <фрейм> \
  --executor-env LORR_PRIORITY_TPG_PARK_STUCK_ZONE=16 \
  --env-sweep LORR_PRIORITY_TPG_PARK_STUCK_TICKS=<2x,3x action_cost> \
  --env-sweep LORR_PRIORITY_TPG_PARK_STUCK_MIN=6,8 --parallel 4 --threads 16
```

Помнить вывод execution-1 (потолок в планере) и локальный −20% на map-wide
заторе: механизм теперь БЕЗОПАСЕН (guard+пульс, 0 invalid), но плюс возможен
только там, где заторы локальны. Если flat/минус на обоих — закрывать
направление negative-PR'ом без сожалений.

### Шаг 6 — комбинации (только после одиночных)

Лучшая точка шага 1 (S-track квота) × SJF (шаг 4) — независимые оси, возможна
суперпозиция. На Combined: лучшая точка шага 2 (planner-side) × шага 3
(stuck-зоны) — оба «прореживают», риск двойного удушения: гнать одну ячейку
и сравнить с одиночными. Квоту (M1) с planner-side (M3) НЕ совмещать —
дублирующие механизмы.

## Открытое (дизайн-уровень, кандидаты на доработку перед/по итогам свипов)

- Перенести global-jam guard (все зоны плохие → no-op) с executor-side на
  scheduler-side stuck-зоны и park_owners — локально park_owners без guard'а
  давал −89% на вырожденной сетке зон.
- Нормировать `*_STUCK_TICKS` на action_cost карты в рантайме (инфраструктура
  есть: `infer_action_cost`), чтобы свип-значения были переносимы между картами.
- BG-гонка шедулера «task already finished» (schedErr 0-8/прогон) — существует
  и на main с выключенными ручками; отдельная задача, к throttle не относится.

## Риски (уточнены валидацией)

- ~~Парковка «домой» на S-track = встречный трафик~~ — НЕ подтвердилось как
  проблема квоты (S-track +37%); подтвердилось для stuck-зон (паркуют по месту
  затора). Динамику на S-track можно де-приоритизировать.
- Осцилляции park→release: наблюдались умеренные (~раз в 60 тиков на Combined
  t4/m2); гистерезис работает, ticks↑ демпфирует.
- fulfill: movement-bound — контроль обязателен в каждом свипе (как и было).
