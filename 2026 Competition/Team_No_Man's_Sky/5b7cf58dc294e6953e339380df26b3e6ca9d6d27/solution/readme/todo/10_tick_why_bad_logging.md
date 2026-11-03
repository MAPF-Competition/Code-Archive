# 10 — Почему EPIBTX_TICK / EPIBTX_TICK_LNS / EPIBTX3 / EPIBTX3_LNS так плохи (DEBUG-трейс)

**Статус: ЗАКРЫТО — ПОНЯТО (2026-06-29, DEBUG-трейс).** Код диагностики + полный разбор
с цифрами — на ветке `planning-14/tick-param-wait` (env `LORR_EPIBTX_TICK_DIAG=1`,
default-off → `EPIBTX_TICK::log_tick_diag`; writeup — `planners/results.md` «tick-резервация
AUTOPSY»). Память `project-tick-reservation-dead`. Прогон — **локально** через `benchmark.py`
(tunnel-8/12/22/26, action_cost=5) + прямые `bench_build/lifelong` для чистого трейса.

**Итог — ДВЕ РАЗНЫЕ болезни (не одна over-reservation):**
1. **EPIBTX3/`_LNS` (param-wait) — «бесплатный WAIT», ФАТАЛЬНО, LNS НЕ лечит.**
   `get_smart_dist(virtual) = smart_dist(base_op)` (`epibtx_tick.cpp:278`) → вставленный
   WAIT не штрафуется (трейс: `sd(virtual)=sd(base)`, equal=1). Перебор кредитует стояние
   как продвижение → **73–88% агентов коммитят `wait_pos=0` virtual op** (первое действие
   WAIT), `planned_wait` 0.99, W-доля 0.79, motion 0.01, **finished −97%** на tunnel. LNS
   крутит тот же слепой score → накручивает waits (committed_virtual 4→13), не убирает.
   Ablation `wait_cap=0` (= EPIBTX_TICK) → committed_virtual=0 → восстанавливается (значит
   причина — param-wait, не tick-модель). **Фиксы перепробованы (planning-14, default-off):**
   штраф WAIT в score — НЕ работает (build берёт первый *fitting* op, не лучший по score);
   запрет лидирующего WAIT — ливлок перетекает в rotate-phantom; forward-only+pos≥1 (P4) —
   устраняет катастрофу, но param-wait строго ≤ fixed-tick. **net-win нет** (разбор —
   `planners/results.md` «попытки фикса param-wait»).
2. **EPIBTX_TICK/`_LNS` (fixed-tick) — over-reservation, ЗАВИСИТ ОТ ПЛОТНОСТИ, LNS-recoverable
   на затыке.** R/C/W держат клетку весь `action_cost` (`for_each_reservation`, epibtx_tick.cpp:128),
   `time_slots=depth×action_cost`, трейс `over_reserve_x=5`(=action_cost), occupancy забит
   22/22. Низкая плотность tied, высокая **−49/−87%** greedy; LNS вытягивает на bottleneck
   (tunnel TICK_LNS≈LNS) но НЕ на открытом rand (−45%: 1500 агентов + нет flow).

**⚠️ CORRECTION (infinity-задача, mode1 isolation): болезнь #2 НЕ резервация.** `EPIBTX` с
`LORR_EPIBTX_RESERVATION_MODE=1` (та же tick-резервация в ПРАВИЛЬНОМ классе) = 24714 на rand-C
≈ step (24268); на tunnel тоже ≈. **Tick-резервация НЕЙТРАЛЬНА**, весь −42% — в СТАРОМ ФОРКЕ
класса `EPIBTX_TICK` (build_impl-рекурсия без накопленных доработок флагмана; НЕ
op_inherit/solve_passes/power_exp — ablation все ≈24k; НЕ prev-hold — dest-only `NO_PREV_HOLD`
дал 14079→15089). Почему «точнее ≠ лучше»: step + PRIORITY_TPG-executor уже max throughput,
планеру не нужно быть tick-feasible. **Улучшение:** брать `EPIBTX mode1` (+75% над сломанным
классом, = step), а классы EPIBTX_TICK/EPIBTX3 — мёртвый код. Полный разбор — `planners/results.md`
секция «CORRECTION (mode1 isolation)».

Follow-up к [09](09_tick_param_wait.md) (tick/param-wait — РЕАЛИЗОВАНО, результат
НЕГАТИВНЫЙ, PR #13, ветка `planning-14/tick-param-wait`).

<details><summary>Исходный план задачи (выполнен) ↓</summary>

**Цель.** Не просто «они проиграли», а **ПО КОДУ и ПО ТРЕЙСУ** понять механизм провала: что
именно эти планеры считают, что и на какие тики резервируют, кого и где блокируют, почему wait'ы
накапливаются. Жёстко залогировать под `LOG(PLAN, DEBUG)` / `DEBUG_LOG` (НЕ голый `cerr`/`fprintf`
— см. [`refactoring_patterns.md`](../refactoring_patterns.md)) и глазами пройти трейс на маленьком
детерминированном кейсе.

## Что известно (из PR #13 — это ГИПОТЕЗЫ, их и подтверждать/опровергать трейсом)
Результаты (dense d3 10k p64×t1 SYNC_STEP, vs флагман EPIBTX/EPIBTX_LNS):
| планер | дельта | предполагаемая причина (НЕ верифицирована трейсом) |
|---|---|---|
| `EPIBTX_TICK` (фикс-wait) | **−19%** | over-reservation: каждый примитив держит клетку `action_cost` тиков → открытый rand −45% |
| `EPIBTX_TICK_LNS` | **−33%** | то же + LNS-свипы не вытягивают (модель-, не бюджет-ограничен) |
| `EPIBTX3` / `_LNS` (param-wait) | **−66..−98%** | «бесплатные» waits: virtual op имеет тот же `smart_dist`, что base (wait не штрафуется) → greedy/LNS пихают паузы → timeline переполнен → bottleneck встаёт (tunnel −98%) |

## Что инструментировать (точки + что печатать)
Код EPIBTX3/EPIBTX_TICK_LNS — на ветке `planning-14/tick-param-wait` (в main/флагмане их НЕТ).
Сначала `git checkout planning-14/tick-param-wait` (или rebase нужных файлов), потом добавлять логи.

1. **Резервационная таблица по тикам** — `planner/epibtx_tick/epibtx_tick.cpp` (запись
   `used_pos[node][tick]` / `used_edge[edge][tick]`). Логировать на выбранный тик симуляции:
   - сколько tick-слотов держит КАЖДЫЙ примитив (F/R/C/W) и сумму занятости timeline;
   - **гистограмму occupancy по тикам** (сколько клеток занято на тик 0..depth×action_cost−1) —
     подтвердить/опровергнуть «over-reservation» (фикс-wait держит клетку весь action_cost).
   - сравнить с occupancy step-модели (EPIBTX) на ТОМ ЖЕ кадре.
2. **Param-wait enumeration** — `EPIBTX3` (`build_param_wait_candidates` / `resolve_op`,
   virtual op = base × wait_pos × wait_dur). Логировать:
   - сколько virtual-op'ов сгенерировано на агента, сколько из них с k>0 (реальная пауза);
   - `smart_dist(virtual)` vs `smart_dist(base)` — **подтвердить гипотезу «wait не штрафуется»**
     (если равны → greedy не видит цены паузы → ставит «бесплатные» waits);
   - сколько waits РЕАЛЬНО закоммичено в `desires` (доля агентов с k>0 в финале).
3. **Конфликты/реджекты** — `get_used` (tick-вариант) + `consider()` в tick-LNS. На каждый
   reject логировать: агент r, его выбранный op, тик-конфликт (какая клетка/ребро на каком тике уже
   занята и КЕМ) → видно, кто кого блокирует и накапливается ли «пробка» по тикам.
4. **Bottleneck-фокус** — прогнать с DEBUG на `tunnel-22..26` (там −98% у param-wait): глазами
   увидеть, как waits забивают окно и агенты не проходят коридор поточно (ровно обратное замыслу).

## Как смотреть (минимальный детерминированный кейс)
- Маленький кейс с few-agents, где tick vs step расходятся: `simple-7/-8` (8 агентов на 9 клетках,
  prior-art для force-rotate) или 2-4 агента на tunnel. Малый N → трейс читаем глазами.
- A/B на ОДНОМ кадре: дамп резерваций tick-планера vs step-планера для одного и того же входа →
  точка, где tick зарезервировал лишнее / вставил вредный wait.
- Лог гейтить env-флагом (напр. `LORR_EPIBTX_TICK_DIAG=1`), default-off, чтобы не шуметь в бенче.

## Критерий «понято»
Чёткий ответ с цифрами из трейса на каждый «почему»: (а) НАСКОЛЬКО over-reserve'ит фикс-tick (в
слот-тиках vs step), (б) ПОДТВЕРЖДЕНО ли, что param-wait `smart_dist`-нейтрален и сколько «бесплатных»
waits это плодит, (в) где конкретно встаёт bottleneck. Результат — в
[`planners/results.md`](../planners/results.md) (раздел tick) + обновить
память `project_tick_reservation_dead`.

**Связанное:** [09](09_tick_param_wait.md) (исходная задача), PR #13, память
`project_tick_reservation_dead`; `planner/epibtx_tick/`, `planner/epibtx/epibtx_score.cpp`
(`get_smart_dist_IMPL` — почему wait не штрафуется).

</details>
