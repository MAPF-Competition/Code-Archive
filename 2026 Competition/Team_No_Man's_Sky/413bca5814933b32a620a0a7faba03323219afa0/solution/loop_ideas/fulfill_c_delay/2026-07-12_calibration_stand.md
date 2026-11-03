# fulfill-C: калибровка faithful eval-стенда через тройной критерий (2026-07-12)

Цель (запрос юзера): опытным путём выяснить, что за eval-тест fulfill-C, из-за которого
мы просидаем. Опора — известная eval-сигнатура **EPIBTX(3): SYNC_STEP=11368 (0.511) >
STEP=9678 (0.435)** (сабмиты #71 STEP / #72 SYNC, чистый A/B, менялся только mode).

## Ключевая идея: тройной критерий совпадения (надёжнее подгонки 1 числа)
Faithful eval-стенд = локальный delayConfig, на котором EPIBTX(3) @25k даёт ОДНОВРЕМЕННО:
1. **STEP ≈ 9678**
2. **SYNC_STEP ≈ 11368**
3. **знак: SYNC > STEP** (ratio ≈ 1.175)

Знак — самый жёсткий фильтр: локально на ВСЕХ прежних delay-конфигах STEP ≥ SYNC
(инвертирован vs eval). Найти уровень, где знак переворачивается И абсолюты сходятся =
трёхточечное совпадение.

## Что подтверждено по коду (разведка 2026-07-12)
- **agentCounter = тики/действие** (C=10, A=5); delay меряется в ТИКАХ, от agentCounter НЕ
  зависит (src/DelayGenerator.cpp — decrement 1/тик; src/Simulator.cpp:177 форсит W, держит ребро).
- **STEP** коммитит окно = `action_cost = agentCounter = 10` тиков из **delay-free предсказания**
  на 10 тиков вперёд, применяет с задержкой в период, БЕЗ ревалидации (executor_dispatch.cpp).
  **SYNC_STEP** решает синхронно из ФАКТИЧЕСКОГО состояния — предсказания нет. → чем больше
  агентов заморожено delay'ем, тем сильнее ломается STEP-prediction, SYNC устойчив. Механизм
  знак-переворота.
- **TestType::FULFILL_C** = `infer_test_type(WAREHOUSE, agents==10000, action_cost==10)`
  (info.cpp:353) — любой клон C с teamSize=10000/agentCounter=10 авто-классифицируется и без
  пина получает SYNC_STEP override. **`LORR_PLANNER_MODE` env ПЕРЕКРЫВАЕТ override**
  (shared_env_bridge.cpp:176 mode_pinned guard) → чистый A/B через `--env-sweep`.
- **Faithful периферия #71/#72** = `--planners EPIBTX(3)` без прочих флагов: djl=6, guidance
  ENABLE, priority ENABLE, scheduler TOPK_HUNGARIAN_GREEDY/BACKGROUND, track COMBINED (throttle
  0.5 из FULFILL_C override НЕ применяется — гейт track==SCHEDULER).
- **Карта warehouse_long_corridor_large: только `.`(38643)/`@`(31357), НЕТ endpoint-разметки**
  → гипотеза «eval кластеризует задачи у стеллажей» (файл 2026-07-09) картой не поддерживается;
  генератор `sample_tasks` равномерный (rng.sample(free,k)). → разрыв 2.2× = delay, не task-dist.

## Пробел прошлого расследования
Локальная @25k лестница (investigation.md) гналась на **djl=0**, а eval — на **djl=6** (дефолт).
Никто не гонял @25k с djl=6 на жёстком delay. Прежний потолок клонов = C-3 (34% agents-in-delay),
STEP там 14328 >> eval 9678 → нужно жёстче.

## Партия 1 (запущена 2026-07-12)
Новые клоны (magnitude const 12-40 avg26, крутим ТОЛЬКО pDelay):
- **fulfill-C-4**: pDelay=0.016 → ~42% agents-in-delay
- **fulfill-C-5**: pDelay=0.021 → ~55%
- **fulfill-C-6**: pDelay=0.025 → ~65%

Команда:
```
./scripts/run_remote.sh --scenario fulfill-C-4 fulfill-C-5 fulfill-C-6 \
    --planners "EPIBTX(3)" --env-sweep LORR_PLANNER_MODE=STEP,SYNC_STEP \
    --steps 25000 --plan-budget-ms 3000 --parallel 2 --threads 16 --build-jobs 32
```
6 ячеек = 3 клона × STEP/SYNC. djl=6/guidance/priority/COMBINED = дефолт (eval-стек).

Ожидание: клон, где STEP пересекает 9678 и SYNC его обгоняет до ~11368. Если знак НЕ
переворачивается даже на 65% → одной частоты мало, партия 2 = ось magnitude / errands.

### РЕЗУЛЬТАТ партии 1 (EPIBTX3, djl=6, 25k, COMBINED, poisson+gaussian, mag 12-40 avg26)
| клон | agents-in-delay | STEP | SYNC_STEP | SYNC/STEP |
|---|---|---:|---:|---:|
| C-4 | 42% | **8972** | 6556 | 0.73 |
| C-5 | 55% | 6568 | 4496 | 0.68 |
| C-6 | 65% | 4669 | 3451 | 0.74 |

**Вывод: ГИПОТЕЗА ЧАСТОТЫ ОПРОВЕРГНУТА.** С точной eval-периферией (djl=6, 25k) знак НЕ
переворачивается — STEP >> SYNC (0.68-0.73), ровно как всегда локально. При этом STEP пересекает
eval-цель 9678 около ~40% (C-4=8972). Значит: (1) абсолют STEP воспроизводим частотой delay,
(2) но знак SYNC>STEP частотой НЕ достигается → djl/тики/частота — НЕ ось инверсии знака.
Механика: длинный delay (avg26=2.6 действия) делает агента статичным препятствием — и STEP, и
SYNC одинаково объезжают; SYNC-edge требует иного (короткие mid-primitive miss ИЛИ congestion).

### Партия 2 (по запросу юзера: РАСПРЕДЕЛЕНИЯ delay) — 2x2 матрица
Eval-спека: "Delay event distribution" Bernoulli/Poisson × "Delay duration distribution"
Uniform/Gaussian. Изолируем при фикс. magnitude 6-18 (avg12≈action_cost) и pDelay=0.033 (~40%,
где STEP≈eval-цель):
- **C-7**: poisson + gaussian (контроль, mag6-18@40%)
- **C-8**: poisson + uniform
- **C-9**: bernoulli + gaussian
- **C-10**: bernoulli + uniform
Uniform даёт тяжелее хвосты (больше и коротких, и длинных событий) → короткие ловят агента
mid-primitive → гипотеза: STEP-prediction мажет сильнее, SYNC подтягивается. Bernoulli vs
poisson — разная кучность заморозок. Ищем распределение, дающее SYNC≥STEP.
Команда (после партии 1, тот же build-dir — серийно):
```
./scripts/run_remote.sh --scenario fulfill-C-7 fulfill-C-8 fulfill-C-9 fulfill-C-10 \
    --planners "EPIBTX(3)" --env-sweep LORR_PLANNER_MODE=STEP,SYNC_STEP \
    --steps 25000 --plan-budget-ms 3000 --parallel 2 --threads 16 --build-jobs 32
```

## Механизм EPIBTX на delayed-агента (разведка по коду 2026-07-12)
Гипотеза юзера «планер даёт delayed-агенту WWW → простаивает» — **ОПРОВЕРГНУТА кодом** для
дефолта (`enable_delay_handling=false`, config.hpp:3067; на eval OFF, per-map override нет):
- delayed-агент (вне примитива) трактуется как FREE: получает лучший op по `smart_dist` —
  обычно **движение вперёд** (epibtx.cpp:1744-1758, цикл с desired=1, op0=WWW в пул не входит).
- планер **резервирует его следующую клетку + 6 рёбер** под движение, которого не будет
  (add_path epibtx.cpp:616-693); Simulator форсит W (Simulator.cpp:177).
- **сам агент НЕ простаивает дольше delay:** forced-W не консюмит staged-ход
  (Simulator.cpp:226,235), GO шлётся каждый тик → resume сразу как delay кончился, не ждёт
  boundary. Его цена ≈ raw delay d.
- **реальная потеря = congestion-экстерналия флоту:** delayed-агент = hard-block на ТЕКУЩЕЙ
  клетке для соседей (epibtx_score.cpp:766, вес ×2 :784) + фантом на следующей → соседи
  объезжают призрак весь 10-тик boundary. enable_delay_handling=ON (форсить WAIT) = −1.8%
  (config.hpp:442) т.к. отпускает next_cell → при resume клетка занята → агент ждёт/рероут.
- **STEP-специфичная потеря (caveat Q4):** async STEP планирует из ПРЕДСКАЗАННОГО boundary-
  состояния; непредсказанный delay → committed staged-ход рассинхронизирован → патчится в W
  head-conflict/resync guard'ами → re-plan latency до boundary. Чем ЧАЩЕ delay (короткие
  частые) → больше divergence-событий → STEP теряет > SYNC. **Это механическая опора партии 3.**

## Партия 3 (гипотеза юзера: КОРОТКИЙ+ЧАСТЫЙ delay)
Клоны magnitude 1-3 (avg2 << action_cost 10), лестница частоты:
- **C-11** pDelay 0.10 (~20%), **C-12** 0.20 (~40%), **C-13** 0.30 (~60%). poisson+gaussian.
Механика: короткий delay максимизирует divergence-события STEP-prediction на границах окна
(vs SYNC ресинк из факта) → кандидат на знак-переворот SYNC>STEP. Длинные delay (партия 1)
этого не давали (агент честно долго стоит, оба режима знают).
Команда (после партии 2):
```
./scripts/run_remote.sh --scenario fulfill-C-11 fulfill-C-12 fulfill-C-13 \
    --planners "EPIBTX(3)" --env-sweep LORR_PLANNER_MODE=STEP,SYNC_STEP \
    --steps 25000 --plan-budget-ms 3000 --parallel 2 --threads 16 --build-jobs 32
```

## РЕЗУЛЬТАТ партии 3 (короткий delay mag1-3) + ОКОНЧАТЕЛЬНЫЙ вывод по delay
| клон | доля | mag | STEP | SYNC | SYNC/STEP |
|---|---|---|---:|---:|---:|
| C-11 | 20% | 1-3 | 12011 | 6253 | **0.52** |
| C-12 | 40% | 1-3 | 7278 | 2973 | **0.41** |
| C-13 | 60% | 1-3 | (домолачивал, прерван) | | |

**Гипотеза юзера (короткий+частый delay → SYNC выигрывает) ОПРОВЕРГНУТА ЭМПИРИЧЕСКИ.**
Наоборот: короткий delay = ХУДШИЙ ratio (0.41-0.52) — SYNC главный проигравший, не победитель.
Механика: SYNC main-thread solve каждый boundary по нестабильному факту (агенты замирают/
размерзают каждый тик) + overhead; STEP async-prediction восстанавливается (короткий delay
быстро проходит). STEP=12011@20% даже > eval 9678 (короткий delay слабо душит throughput).

### СВОДКА ВСЕХ delay-осей — знак НИКОГДА не переворачивается
| ось | доля | mag | ratio |
|---|---|---|---|
| длинный (C-4/5/6) | 42-65% | 12-40 | 0.68-0.74 |
| средний (C-7) | 40% | 6-18 | 0.76 |
| короткий (C-11/12) | 20-40% | 1-3 | 0.41-0.52 |
| **EVAL-ЦЕЛЬ** | ? | ? | **1.17** |

**ВЫВОД: eval-сигнатура SYNC>STEP НЕ воспроизводится НИКАКИМ delayConfig** (длина/частота/
распределение [C-7 контроль] — все STEP>SYNC). Локально SYNC ВСЕГДА деградирует (main-thread
solve). H-delay (задача 51 ЛИДЕР) для ЗНАКА — ОПРОВЕРГНУТА. Абсолют STEP воспроизводим (C-4/C-7
≈9k), знак — нет. → eval fulfill-C особен по TASK-СТРУКТУРЕ (congestion/концентрация задач), не
delay. Следующее: партия 4 = концентрированный task-поток (заторы ломают STEP-prediction
динамически → кандидат на знак-переворот). См. файл 2026-07-09 RESULTS (синтетик-инстанс легче).

## Партия 2 промежуточно (распределения, mag6-18, 40%) — ПРЕРВАНА по команде юзера
Успели контроль C-7 (poisson+gaussian): STEP=9238 SYNC=7017 (0.76). C-8/9/10 не докручены.

## УПУЩЕННОЕ FAITHFUL-УСЛОВИЕ: threads=16 (мои прогоны) vs 30 (eval)
kDefaults.threads=30 (config.hpp:3847) — eval-дефолт. Я гонял ВСЕ партии на `--threads 16`
(fulfill p2×t16 из CLAUDE.md — для СКОРОСТИ, не faithful). EPIBTX solve параллелится
launch_threads(threads_) (epibtx.cpp:1691,1797). SYNC = solve в main-thread → чувствителен к
threads: при t16 SYNC-solve может не укладываться в budget=3000ms → недосчёт → деградация; при
eval-t30 успевает → SYNC лучше. **Гипотеза: t30 (не t16) может перевернуть знак → это и есть
причина eval SYNC>STEP.** Партия 4 = C-7 (+base) @25k --threads 30 --parallel 1, STEP vs SYNC,
прямое сравнение с t16 (C-7 t16=0.76). Плюс запущен аналитический агент по EPIBTX×delay×STEP/SYNC
(условия STEP<SYNC).
| клон | event+duration | STEP | SYNC | SYNC/STEP |
|---|---|---:|---:|---:|
| C-7 | poisson+gaussian | 9238 | 7017 | 0.76 |

**C-7 (контроль mag6-18@40%): STEP=9238 ≈ eval-цель 9678, но знак НЕ перевернулся (0.76).**
Средний magnitude воспроизводит STEP-абсолют почти идеально, но SYNC всё равно хуже. Распределения
(C-8/9/10) при том же mag6-18 ожидаемо дадут то же → ось распределений вряд ли переворот; короткий
delay (партия 3) приоритетнее.

## Анализ агента (EPIBTX×delay×STEP/SYNC) — КОРЕНЬ знак-переворота
Полный отчёт — в транскрипте агента. Ключевое (CONFIRMED по коду/логам):
- **Оба режима — ОДИН солвер**, отличаются только (end_time, input_state): SYNC 80ms из ФАКТА,
  STEP 980ms async-worker из ПРЕДСКАЗАННОГО (delay-free forward-roll). Солв single-threaded
  time-bounded (epibtx_solve.cpp:154-168); threads параллелят ТОЛЬКО препроцесс.
- **Знак определяется РЕЖИМОМ congestion/prediction, НЕ delay-распределением:**
  - STEP выигрывает когда карта НАСЫЩЕНА и prediction ~верна (короткий sub-window delay): его
    оптимистичный план (17.7% planned-WAIT vs SYNC 32.6%) прёт напролом, терпя reject-каскад.
  - SYNC выигрывает когда (i) ДЕКОНГЕСТ (throttle 0.5 → 5000 движущихся: точность>оптимизм +
    SYNC solve влезает в 80ms), (ii) ДЛИННЫЙ/persistent delay в длинных коридорах (STEP forward-
    roll неверен много окон, каскад), (iii) поздний эпизод 25k (STEP копит gridlock).
- **Короткий-delay парадокс объяснён:** НЕ SYNC хуже, а STEP относительно ЛУЧШЕ (короткий delay
  <окна → агент восстанавливается в том же окне → prediction точна → 980ms-преимущество STEP).
- **Измерено (t16, base): STEP 22823 / SYNC 16599; SYNC solve 53ms < 80ms budget → SYNC НЕ
  budget-starved на base.** Threads-гипотеза ослаблена (но на heavy delay solve дороже → t30
  может помочь).
- **eval throttle = OFF** (COMBINED track, override 0.5 гейтится SCHEDULER, shared_env_bridge:292).
  Отличие eval от моих прогонов = **threads(30 vs 16) + delay-параметры**. Throttle 0.5 —
  отдельный ЛОКАЛЬНЫЙ рычаг (env LORR_SCHEDULER_ACTIVE_NEAREST_FRACTION обходит gate).

## Партия 4 (ablation по рекомендации агента) — запущена
C-4 (heavy delay 42%, STEP≈eval-9k при t16) @25k, **threads=30** (faithful eval, не 16),
2×2: `LORR_SCHEDULER_ACTIVE_NEAREST_FRACTION=1.0,0.5` × `LORR_PLANNER_MODE=STEP,SYNC_STEP`.
Изолирует: threads (throttle1.0 t30 vs C-4 t16=0.73) + throttle (t30: 0.5 vs 1.0).
Гипотеза агента: throttle 0.5 — сильнейший переключатель знака; t30 — вторичный.
```
./scripts/run_remote.sh --scenario fulfill-C-4 --planners "EPIBTX(3)" \
  --env-sweep LORR_SCHEDULER_ACTIVE_NEAREST_FRACTION=1.0,0.5 \
  --env-sweep LORR_PLANNER_MODE=STEP,SYNC_STEP \
  --steps 25000 --plan-budget-ms 3000 --parallel 1 --threads 30 --build-jobs 32
```

## РЕЗУЛЬТАТ партии 4 (threads=30 + throttle ablation на C-4 heavy delay)
| конфиг | STEP | SYNC | SYNC/STEP |
|---|---|---:|---:|
| throttle 1.0, t30 | 9084 | 6391 | 0.70 |
| throttle 0.5, t30 | 7000 | 4835 | 0.69 |
| (C-4 t16 baseline) | 8972 | 6556 | 0.73 |

**НИ threads=30, НИ throttle 0.5 не переворачивают знак** (все ~0.70). Гипотезы агента
(threads, throttle) — обе ОПРОВЕРГНУТЫ на C-4. Метрики SYNC (t30, throttle1.0): solve 35ms <
80ms budget, build_timeout≈0 → **SYNC НЕ budget-starved**; больше wait (34% vs 27%) и reject
(25% vs 20%) по СУЩЕСТВУ (осторожность из факта на насыщенной карте), не из-за дедлайна.

## ИТОГ: eval-знак SYNC>STEP локально НЕ воспроизведён ничем
Исчерпаны оси: delay (длина/частота/распределение), threads (16→30), throttle (1.0→0.5). Все
дают STEP>SYNC (0.41-0.76). Локально SYNC всегда осторожничает (planned_wait 32-34%) и
проигрывает STEP-оптимизму на насыщенной 10000-агентной карте. eval SYNC>STEP (#72) остаётся
необъяснённым — либо eval-специфика (не воспроизводимая нашими ручками), либо #72 = шум/confound.

## ФИЧА delay_wait_prefix (идея юзера, РЕАЛИЗОВАНА default-off)
X = префикс форсированных WAIT для in_delay агента (config.hpp delay_wait_prefix, env
LORR_EPIBTX_DELAY_WAIT_PREFIX). X=0 → байт-в-байт (агент планирует движение, фантомно
резервирует next_cell). X>=1 → допустимы только op с первыми min(X,depth) действиями == WAIT
(не резервирует next_cell на этих шагах → меньше congestion-экстерналии соседям) + снят
verify-фильтр WC → в пул добавлены WCF/WRF (агент доворачивается к цели во время delay).
Файлы: config.{hpp,cpp}, epibtx.cpp (primitive_lock_allows), operations.cpp (verify_operation).
Compile-smoke: сборка OK, closure цел (rc=0). **РЕЗУЛЬТАТ @10k C-4 (heavy delay 42%, STEP):
X=0 baseline 3249 / X=1 2320 (−29%) / X=2 1451 (−55%). МОНОТОННЫЙ РЕГРЕСС — фича ВРЕДИТ.**
Корень (тот же, что enable_delay_handling ON −1.8..−33%): форсируя W-префикс, delayed-агент НЕ
резервирует next_cell → сосед её занимает → когда delay кончился, forward-клетка занята → агент
ждёт/рероут. Т.е. фантом-резервация при X=0 — это ФИЧА (держит клетку, агент едет сразу после
delay), а не баг. WCF-доворот не спасает (движение всё равно заблокировано). Вывод: X-префикс
для in_delay = тупик на fulfill-C (default-off оставлен). Не пробовать снова этот рычаг.

## АДАПТИВНЫЙ X (idea юзера, РЕАЛИЗОВАН default-off) — ТОЖЕ ВРЕДИТ, ХУЖЕ фикс
Per-agent X = ceil(max(0, avg_dur − streak)/action_cost): большой для только-вошедших (не
резервируй), 0 для почти-вышедших (резервируй движение). Флаг delay_wait_prefix_adaptive +
env LORR_EPIBTX_DELAY_WAIT_PREFIX_ADAPTIVE. Планер копит статистику длительности delay (avg из
переходов in_delay, tick через g_epibtx_debug_tick) + per-agent delay_entry_tick_. Compile OK.
**РЕЗУЛЬТАТ @10k C-4 STEP: ADAPTIVE=0 baseline 3152 / ADAPTIVE=1 = 1343 (−57%)** — ХУЖЕ даже
фикс X=2 (1451). Корень: только-вошедших агентов МНОГО (постоянный поток), им X=ceil(avg/ac)=3
(полный WWW) → не резервируют → на выходе (через avg тиков) клетка занята соседом → застревание.
**ВСЯ ОСЬ «ограничивать движение delayed-агента» МЁРТВА** (фикс И адаптивный): фантом-резервация
при X=0 — ОПТИМУМ (держит путь агенту на весь delay, едет сразу на выходе). Любое X>0 отпускает
клетку → сосед занимает → застревание, адаптивность не спасает (проблема не «когда», а «резервировать
ли вообще»). Код обоих вариантов оставлен default-off. ВЫЧЕРКНУТО окончательно.

## Ревью-агент: бага нет + идея predict-fix (тоже негатив на C-4)
Ревью adaptive-X: НЕТ функц-бага (единицы тиков консистентны, per-agent индексы верны, статистика
собирается). −57% реален = premise неверна (X=0 фантом ОПТИМАЛЕН, подтв. кодом резервации add_path;
резервация живёт 1 boundary но re-established каждый → держится весь delay). 2 вторичных дефекта:
(1) boundary-квантование → X грубый/завышенный (2-3); (2) снятие WC-фильтра меняет ГЛОБАЛЬНЫЙ пул
для всех агентов (архитектурно неверно). **Поправка: State.delay.min/maxDelay ЗАПОЛНЕНЫ реальными
границами (Simulator.h:81-86) — планер знает диапазон delay из состояния.**
Идея ревью #2 — `LORR_PREDICT_DELAY_PREFIX=-3` (чинить ПРЕДСКАЗАНИЕ позиций STEP, не резервацию):
param=-1 (default) морозит delayed-агента весь интервал; -3 = data-driven remaining=E[total]−age.
**РЕЗУЛЬТАТ @10k C-4 STEP: -1 baseline 3195 / -2 = 2762 (−13.5%) / -3 = 2914 (−8.8%).** НЕГАТИВ на
C-4. Причина: predict-fix полезен для КОРОТКОГО delay (<period=10, где заморозка неверна т.к. агент
реально движется быстро); C-4 delay ДЛИННЫЙ (avg26 > period 10) → заморозка -1 уже КОРРЕКТНА → -3
ошибочно предсказывает движение → вредит. Комментарий кода (executor_dispatch.cpp:2781) сам говорит
«реально delay 1-8 тиков» = fulfill-A профиль. → predict-fix стоит проверять на КОРОТКОМ delay
(C-11/12 mag1-3), не длинном. Открыто: predict -3 на коротком delay.

## Якоря (для сверки)
- eval #71 STEP=9678 / #72 SYNC=11368 (EPIBTX3, 25k, djl=6, COMBINED).
- локальный base fulfill-C.json @25k EPIBTX3 djl=0: STEP=21273 / SYNC=20099 (мягкий delay 1.5%).
- локальный C-3 @25k EPIBTX3 djl=0: STEP=14328 / SYNC=13251 (34%).
- competitor eval fulfill-C = 22235 (0.77 tasks/tick vs наш 0.40).
