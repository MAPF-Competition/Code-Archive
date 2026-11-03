# E-track «disabling agents» tuning — executor park_stuck (задача 35)

Цель: найти лучшие параметры динамической парковки (forced STOP застрявших) для
Execution-track. Порядок карт (запрос юзера): orz → fulfill-A → fulfill-B →
fulfill-C → bos → rand-A → iron. Результаты дописываются сюда СРАЗУ после
каждого прогона.

## Рамка / база
- **E-track фрейм** (eval форсит stock planner + stock scheduler, живёт только наш executor;
  канон — `readme/executor/E-TRACK_HANDOFF.md`):
  `--planners DEFAULT --schedulers DEFAULT --executors PRIORITY_TPG --guidances DISABLE`
  `--env-sweep LORR_PLANNER_MODE=DEFAULT --env-sweep LORR_SCHEDULER_MODE=DEFAULT`
  (planner.mode=DEFAULT КРИТИЧЕН — иначе executor-policy не вызывается, executor_dispatch.cpp:4294).
- **Механики** (две независимые оси; scheduler-side ANF на E-track недоступен — scheduler stock):
  1. **park_stuck** (стуck-зоны): `executor.priority_tpg.park_stuck_{zone,ticks,min}`
     (config.hpp:1886, executor_priority_tpg_policy.cpp:2116). Агент «застрял», если location
     не менялся ≥ ticks; зона zone×zone «плохая», если застрявших ≥ min; forced STOP получают
     только застрявшие плохой зоны со staged-FW вне чужих путей. Пульс живости 3×ticks,
     global-jam guard. zone=0 (default) = OFF. Env: `LORR_PRIORITY_TPG_PARK_STUCK_{ZONE,TICKS,MIN}`.
  2. **park_top_fraction** (квота по близости к финишу; ДОБАВЛЕНО 2026-07-06 по запросу юзера):
     каждый тик агенты ранжируются по остаточной дистанции до выполнения задачи (HM до первого
     waypoint `env->goal_locations` + манхэттен по цепочке остальных; в mode=DEFAULT executor
     цели ВИДИТ — «exec_env без task-info» относится только к async-STEP), топ ceil(f·N) ходят,
     остальные forced STOP. «Толкают — уступи» транзитивно (BFS по staged-FW от активных сквозь
     запаркованных — против livelock конвоев, урок M5); committed_in_flight/не-FW front не
     трогаем; all-STOP фикспойнт невозможен (активные не паркуются). 1.0 (default) = OFF.
     Env: `LORR_PRIORITY_TPG_PARK_TOP_FRACTION`.
- **Прошлое знание**: deadlock пофикшен (`8b5e47a`, см. loop_ideas/disabling_agents_local_validation/REPORT.md M5);
  локально на map-wide заторе −20% → ценность ожидается только на локальных заторах больших
  карт; `ticks ≥ 2×action_cost` обязательно (иначе «застряли все»). Ожидания скромные.
- Тики: 10000 (стандарт, run_remote default). Delay: real (из JSON). Метрика: `finished`.
- action_cost по картам (agentCounter из JSON): orz=3, fulfill-A=5, fulfill-B=3,
  fulfill-C=10, bos=3, rand-A=5, iron=3 → минимальный ticks: 6/10/6/20/6/10/6.
- Threading: orz p2t16; fulfill-A/B/C, bos p4t16; rand-A p8t1; iron p2t16. PULL_JSON=0.
- Протокол на карту: (A) park_stuck грубый свип zone {0=baseline, 8, 16, 32} при ticks=2×ac,
  min=6 → (B) **квота** `PARK_TOP_FRACTION` {0.9, 0.7, 0.5, 0.35} (baseline 1.0 = zone=0 ячейка
  из прогона A) → (C) уточнение вокруг лучшего по выигравшей оси, если сигнал есть.
  Приоритет юзера — квота (B); S-track прецедент: ANF-пики orz 0.35, fulfill-A 0.5, fulfill-B/C
  0.65, iron 0.6, bos 0.9, rand-A 0.6 — стартовая сетка для E-track версии.

## Эксперименты

### orz — итерация 0 (park_stuck zone-свип) — ПРЕРВАНА
Свип `PARK_STUCK_ZONE=0,8,16,32` (ticks=6, min=6) остановлен на 0/4 ячеек: юзер
приоритизировал квоту park_top_fraction («должна улучшить значительно»). Ось
park_stuck отложена (вернуться, если квота не сработает).

### orz (GAME, 4000 агентов, ac=3) — итерация A: квота park_top_fraction, грубый свип
Команда (заодно компайл-чек нового кода):
```
PULL_JSON=0 ./scripts/run_remote.sh --kill-running --scenarios orz \
    --planners DEFAULT --schedulers DEFAULT --executors PRIORITY_TPG --guidances DISABLE \
    --env-sweep LORR_PLANNER_MODE=DEFAULT \
    --env-sweep LORR_SCHEDULER_MODE=DEFAULT \
    --env-sweep LORR_PRIORITY_TPG_PARK_TOP_FRACTION=1.0,0.7,0.5,0.35 \
    --parallel 2 --threads 16 --build-jobs 64
```
Гипотеза: orz congestion-bound (S-track ANF-квота дала +50..62% при f=0.35) →
executor-side квота по близости к финишу должна дать сопоставимый плюс; отличие от
S-track ANF: парковка на месте (не увод к tick-0 стартам), ранжирование по остаточной
дистанции (не nearest-to-task), «толкают — уступи» транзитивно.

| f (top fraction) | finished | throughput | Δ vs 1.0 | заметка |
|---|---|---|---|---|
| 1.0 (baseline, off) | 1435 | 0.1435 | — | E-track orz baseline (PRIORITY_TPG) |
| 0.7 | 23 | 0.0023 | **−98%** | фриз |
| 0.5 | 0 | 0 | **−100%** | тотальный фриз |
| 0.35 | 0 | 0 | **−100%** | тотальный фриз |

**Вердикт итерации A: катастрофический фриз.** Диагностика по CSV: при f=0.7
`agents_go_avg` 153/4000 (baseline 1069), `motion.stuck_agent_pct_500t` = 100% —
душатся и АКТИВНЫЕ. Механизм (v1 наивный, push только по front-клетке):
1. parked-тела остаются НА МЕСТЕ — в т.ч. на чужих goal-клетках → финиш активного
   блокирован навсегда (у S-track ANF инактивных УВОДИЛ планер — на E-track
   такой руки нет);
2. разморозка по front ползёт 1 клетка/тик — конвои умирают, планер продолжает
   строить joint-план сквозь замороженных (он о квоте не знает).
planner errors 1263→99/50/20 — «улучшение» ложное, просто никто не ходит.

### orz — итерация B: транзитивный wanted по staged-окну + goal (fix v2)
Фикс (executor_priority_tpg_policy.cpp): wanted активного = ВСЕ клетки его
staged-окна (симуляция CR/CCR/FW) + его goal-клетка; occupant wanted-клетки
размораживается и добавляет СВОЁ окно (замыкание «должен двигаться»). Паркуется
только тот, кто не стоит ни на чьём пути/голе — точная семантика «ходят или их
толкают». + ручка пульса живости `LORR_PRIORITY_TPG_PARK_TOP_HOLD` (0=off).
Риск в обратную сторону: на плотной карте замыкание может разморозить почти всех
→ квота станет no-op (это безопасное направление; смотрим числа).

Команда:
```
PULL_JSON=0 ./scripts/run_remote.sh --scenarios orz \
    --planners DEFAULT --schedulers DEFAULT --executors PRIORITY_TPG --guidances DISABLE \
    --env-sweep LORR_PLANNER_MODE=DEFAULT \
    --env-sweep LORR_SCHEDULER_MODE=DEFAULT \
    --env-sweep LORR_PRIORITY_TPG_PARK_TOP_FRACTION=0.9,0.7,0.5,0.35 \
    --parallel 2 --threads 16 --build-jobs 64
```
Baseline для сравнения = 1435 из итерации A (off-path byte-identical; orz
single-run шумит ~±10% — учитывать при вердикте).

| f (top fraction) | finished | throughput | Δ vs 1435 | заметка |
|---|---|---|---|---|
| 0.9 | 812 | 0.0812 | **−43%** | go_avg 731 (baseline 1069), stuck 93% |
| 0.7 | 156 | 0.0156 | **−89%** | stuck 99.9% |
| 0.5 | 54 | 0.0054 | **−96%** | stuck 100% |
| 0.35 | 5 | 0.0005 | **−100%** | stuck 100% |

**Вердикт итерации B: транзитивное замыкание помогло (0→812 на 0.9), но тренд
монотонно смертельный — чем больше паркуем, тем хуже, даже мягкие 10%.** Корень
глубже разморозки: stock TFOG строит КООРДИНИРОВАННЫЙ поток («поезда»), veto
любого вагона рушит цепь целиком; планер о квоте не знает и продолжает гнать
joint-план сквозь замороженных. Пассивное executor-veto ≠ S-track ANF (там
инактивных УВОДИЛ планер, зная их новые цели). Согласуется с прошлым знанием:
planner-throttle PR#32 (негатив на всех больших картах), M5 (map-wide jam −20%).

### orz — итерация C: stuck-гейт (v3 — парковать только уже-стоящих)
Гипотеза: чистая квота ломает работающие потоки; если парковать ТОЛЬКО тех из
bottom-квоты, кто УЖЕ стоит ≥ K тиков (стагнация позиции — им нечего терять,
их поток уже мёртв), то отключаются только бесплодные retry-попытки, работающий
поток не трогается. Новая ручка `LORR_PRIORITY_TPG_PARK_TOP_STUCK` (0 = чистая
квота v2; >0 = гейт по стагнации, реюз track_park_stagnation).

Команда: как итерация B, но `PARK_TOP_FRACTION=0.9,0.7 × PARK_TOP_STUCK=8,16`
(cross, 4 ячейки, p2t16).

| f × stuck | finished | Δ vs 1435 | заметка |
|---|---|---|---|
| 0.9 × 8 | 1088 | −24% | go_avg 786, stuck 96% |
| 0.9 × 16 | 1143 | **−20%** | лучший из v3; go_avg 844, stuck 89% |
| 0.7 × 8 | 599 | −58% | |
| 0.7 × 16 | 681 | −53% | |

**ВЕРДИКТ orz: НЕГАТИВ по всем трём версиям (v1 фриз → v2 −43% @0.9 → v3 −20%
@0.9×16).** Монотонный паттерн: чем меньше паркуем, тем ближе к baseline СНИЗУ —
зоны выигрыша нет, asymptote = baseline. Stuck-гейт лишь уполовинил урон.
Причина архитектурная: executor может только veto (не redirect), stock TFOG
строит координированный поток и о veto не знает; даже парковка «уже стоящих»
задерживает их выход из затора, который планер уже расшил. Согласуется с M5
(map-wide jam −20% — ровно наш v3-результат) и planner-throttle PR#32.
orz-ось закрыта; далее по списку юзера — fulfill-A (широкие проходы, локальные
заторы; S-track квота там давала +36% — другой шанс топологии).

### fulfill-A (WAREHOUSE, ~10k агентов, ac=5) — итерация A: квота ± stuck-гейт
Команда:
```
PULL_JSON=0 ./scripts/run_remote.sh --scenarios fulfill-A \
    --planners DEFAULT --schedulers DEFAULT --executors PRIORITY_TPG --guidances DISABLE \
    --env-sweep LORR_PLANNER_MODE=DEFAULT \
    --env-sweep LORR_SCHEDULER_MODE=DEFAULT \
    --env-sweep LORR_PRIORITY_TPG_PARK_TOP_FRACTION=1.0,0.9,0.7 \
    --env-sweep LORR_PRIORITY_TPG_PARK_TOP_STUCK=0,16 \
    --parallel 4 --threads 16 --build-jobs 64
```
(6 ячеек; 1.0×0 и 1.0×16 — дубль baseline = заодно сэмпл шума fulfill-A.)

| f × stuck | finished | Δ vs baseline | заметка |
|---|---|---|---|
| 1.0 (baseline ×2) | **3924 / 3855** | — | шум дубля 1.8% |
| 0.9 × 0 | 1033 | −74% | |
| 0.9 × 16 | 1427 | −64% | stuck-гейт снова лишь смягчает |
| 0.7 × 0 | 27 | −99% | фриз |
| 0.7 × 16 | 136 | −97% | |

**ВЕРДИКТ fulfill-A: НЕГАТИВ, ещё резче orz.** Широкие проходы не спасают —
ломается координация joint-плана как таковая (go_avg 2719→1724 при парковке
всего 10% флота). Executor-side квота вредит на обеих полярных топологиях.

### Оставшиеся карты списка: дешёвые пробы (baseline + лучший вариант)
Паттерн монотонный и архитектурный → по fulfill-B/C, bos, rand-A, iron гоняю
по 2 ячейки (f=1.0 baseline; f=0.9 × stuck=16 — самый мягкий и лучший вариант),
чтобы закрыть список честными данными.

Команда (батч больших карт):
```
PULL_JSON=0 ./scripts/run_remote.sh --scenarios fulfill-B fulfill-C bos \
    --planners DEFAULT --schedulers DEFAULT --executors PRIORITY_TPG --guidances DISABLE \
    --env-sweep LORR_PLANNER_MODE=DEFAULT \
    --env-sweep LORR_SCHEDULER_MODE=DEFAULT \
    --env-sweep LORR_PRIORITY_TPG_PARK_TOP_FRACTION=1.0,0.9 \
    --env-sweep LORR_PRIORITY_TPG_PARK_TOP_STUCK=16 \
    --parallel 4 --threads 16 --build-jobs 64
```

| карта | baseline (f=1.0) | f=0.9×16 | Δ | вердикт |
|---|---|---|---|---|
| fulfill-B | 13886 | 1011 | **−93%** | негатив (go_avg 2917→636) |
| fulfill-C | 3174 | 313 | **−90%** | негатив |
| bos | 8276 | 4998 | **−40%** | негатив |
| rand-A | 8318 | 3576 | **−57%** | негатив (go_avg 614→314; p8t1) |
| iron | 4017 | 3855 | **−4%** | негатив; самый мягкий — iron navigation-limited, executor мало решает (p2t16) |

## ИТОГ КАМПАНИИ (2026-07-06): универсальный НЕГАТИВ

| карта | baseline (f=1.0) | лучшая квота | Δ |
|---|---|---|---|
| orz | 1435 | 1143 (0.9×st16) | −20% |
| fulfill-A | 3924/3855 | 1427 (0.9×st16) | −64% |
| fulfill-B | 13886 | 1011 (0.9×st16) | −93% |
| fulfill-C | 3174 | 313 (0.9×st16) | −90% |
| bos | 8276 | 4998 (0.9×st16) | −40% |
| rand-A | 8318 | 3576 (0.9×st16) | −57% |
| iron | 4017 | 3855 (0.9×st16) | −4% |

**Выводы (что вычёркиваем и почему):**
1. **Executor-side fleet-квота мертва в E-track фрейме на ЛЮБОЙ топологии.**
   Монотонный паттерн по f на orz/fulfill-A (3 версии механики): меньше паркуем →
   ближе к baseline СНИЗУ; зоны выигрыша нет нигде.
2. **Корень архитектурный, не тюнится параметрами**: executor умеет только veto
   (STOP), не redirect. Stock TFOG строит координированный joint-план в
   предположении «все едут»; veto любого участника рушит цепочки, планер о veto
   не знает и продолжает планировать сквозь замороженные тела. S-track ANF
   выигрывал (+36..74%) ровно потому, что квота жила на стороне scheduler:
   инактивные получали -1 и планер САМ уводил их с дороги.
3. Смягчения работают в правильную сторону, но не меняют знак: транзитивное
   wanted-замыкание (v1 фриз 0 → v2), stuck-гейт (v2 −43% → v3 −20% на orz@0.9).
   Пульс живости (PARK_TOP_HOLD) не тестирован отдельно — при монотонном
   паттерне максимум сдвинул бы асимптоту к baseline.
4. Побочная ценность: сняты **первые E-track baseline-якоря** по всем 7 картам
   (см. таблицу; fulfill-A шум дубля 1.8%) + подтверждено, что policy видит
   `env->goal_locations` в mode=DEFAULT (комментарий «executor целей не видит»
   в config.hpp:1887 относится только к async-STEP exec_env).
5. Если возвращаться к disabling-agents на E-track — единственный незакрытый
   ход: veto, о котором планер УЗНАЁТ (например, через модификацию задач/целей
   на стороне, которую planner читает) — но это уже не executor-track механика.

Флаги остаются в коде default-off (1.0/0/0 = byte-identical): 
`LORR_PRIORITY_TPG_PARK_TOP_{FRACTION,HOLD,STUCK}`. Ось park_stuck (стuck-зоны,
итерация 0) не свипована на сервере — по итогам кампании ожидания отрицательные
(тот же veto-механизм), приоритет низкий.

## Итерация 2 (2026-07-18): aisle admission metering — ЛОКАЛЬНЫЙ spacing → тоже НЕГАТИВ

Ветка `execution-5/aisle-admission-metering`. Идея (оркестрация 5→3→1): вместо
глобальной квоты — держать агента на ШИРОКОЙ junction-клетке (degree>flow_gate_degree),
если его FW-вход ведёт в УЗКИЙ насыщенный aisle (degree≤flow_gate_degree,
`occupied·100≥saturation·segment_len`). Тело остаётся ПОЗАДИ затора на валидной
клетке — адресует корень смерти park (parked-тело на чужой goal/в трубе). Флаг
`LORR_PRIORITY_TPG_AISLE_METER` (+ `_LOOKAHEAD/_HOLD/_CAP_PCT`), saturation=0 = OFF
byte-identical. Подробности — [../../loop_ideas/etrack_throttle/iter1_results.md](../../loop_ideas/etrack_throttle/iter1_results.md).

E-track фрейм, 10k тиков, real delay, `--parallel 1` (fulfill p4 в первом прогоне
дал OOM — mem 128806/128806, урок закреплён).

| карта | базлайн (AISLE=0, in-build) | AISLE=90 | AISLE=100 | вердикт |
|---|---:|---:|---:|---|
| fulfill-A | 3750 | 3598 (−4.1%) | 3555 (−5.2%) | негатив, монотонно |
| fulfill-B | 14772 | 14464 (−2.1%) | 14046 (−4.9%) | негатив, монотонно |
| orz #1 | 1364 | 1318 (−3.4%) | 1521 (+11.5%) | шум (см. #2) |
| orz #2 | 1489 | 1479 (−0.7%) | 1427 (−4.2%) | +11.5% НЕ воспроизвёлся |

**Диагноз (покомпонентно): механизм РАБОТАЕТ как задумано** — на fulfill снизил
planner errors (31530→28575), f_reject (downgrades) и moving_avg (меньше ходят и
меньше сталкиваются). **НО finished всё равно падает.** Причина: fulfill
motion-bound (`dead_tick_fraction≈0`, gridlock'а нет) → throughput ограничен
движением, не коллизиями; executor-veto режет движение сильнее, чем экономит.
orz — единственная gridlock-кандидат карта, но и там сигнал в пределах ±10% шума
(2 прогона, знак дельты AISLE=100 перевернулся, baseline сам ±9%).

**Вывод: executor-veto throttle мёртв и в локальной spacing-форме**, не только в
глобальной quota. Гипотеза «меньше движения+коллизий → больше скора» опровергнута
на motion-bound картах (нечего расшивать). Флаги остаются default-off. Класс
«executor-side throttle/disabling-agents» на E-track закрыт полностью.
