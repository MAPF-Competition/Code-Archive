# LEAD_STEP на флагманском PEPIBTX_LNS — калибровка X по картам (planning-54)

**Дата старта:** 2026-07-19. **Ветка:** `planning-54/lead-step-flagship-curve`.

## Цель
Найти оптимальный `LORR_STEP_LEAD_TICKS` (X) для режима **LEAD_STEP** на **флагманском
планере PEPIBTX_LNS** для каждой карты. Затем зашить лучший X per-map через
TestConfigOverride и засабмитить.

**Гипотеза (из fulfill-C):** STEP планирует на forward-предсказанном состоянии, которое
портит delay → предсказание неточно → на delay-насыщенных картах меньший X (ближе к SYNC,
точнее предсказание) может бить STEP. Но X должен быть достаточно велик, чтобы **LNS-портфель
успел построиться** (LNS коллапсит на малом окне: из FULFILL_C-свипа «X=1 коллапс, X=2 −8.7%,
lead≥3 обгоняет plain»). → ищем sweet spot X: достаточно времени для LNS, но поменьше для
точности предсказания.

## Механика (verified по коду)
- **LEAD_STEP** (`executor_dispatch.cpp` next_command_step_planner): async worker стартует за
  X тиков до boundary, предсказывает ровно X вперёд (`World::predict`). X кламплен в
  `[0, action_cost]` (`config.cpp:308`).
  - **X=0 ≡ SYNC_STEP** (solve из ФАКТА, без forward-предсказания).
  - **X=action_cost ≡ STEP** (полный forward-roll; endpoints byte-identical флагману).
- **Флагман per-map режимы** (`config.hpp` `test_config_override`):
  - fulfill-A/B, iron, bos, rand → **STEP** (kDefaults) → флагман = X=ac.
  - **orz → SYNC_STEP** → флагман = X=0.
  - fulfill-C → уже LEAD_STEP X=3 (вне scope).
- **action_cost** (agentCounter из problem JSON): fulfill-A=5, rand-A=5; fulfill-B/orz/iron/bos=3.
- **Метод:** форсим `LORR_PLANNER_MODE=LEAD_STEP` + свип `LORR_STEP_LEAD_TICKS`. Прочие per-map
  оверрайды (throttle/spread/tflow/depth) СОХРАНЯЮТСЯ (env бьёт только mode →
  `apply_test_config_overrides`). Эндпоинт свипа = текущий флагман для карты → внутри-свиповый
  честный baseline (не путать с [[feedback_no_global_mode_force]] — тут baseline = правильный
  endpoint того же свипа, не инфлированная дельта).
- **Sync-fallback фикс** (`LORR_STEP_LEAD_SYNC_FALLBACK`, default ON) держит mid-period от
  gridlock на плотном warehouse (planning-53).

## Delay-предиктор (World::predict)
3 модели (`config.hpp` `PredictDelayModel`, дефолт **PESSIMISTIC**):
- **PESSIMISTIC**: delayed агент стоит дольше горизонта (`delay_left = action_cost+1`).
- **OPTIMISTIC**: delay снимается сразу (`delay_left = 0`).
- **SMART**: условное `E[remaining | age]`, total~uniform{minDelay..maxDelay}, age = сколько
  тиков агент уже в delay (`predict_smart_delay_left`).

Юзер просит **SMART по дефолту, если работает хорошо**. → на fulfill-A мерим PESSIMISTIC vs
SMART по всей X-кривой, дальше используем победителя. (Предиктор влияет только на агентов В
delay во время forward-roll; на X=0 нерелевантен.)

delayConfig по картам (из problem JSON) + оценка доли агентов в delay одновременно
(`≈ pDelay × avgDuration`) и релевантности предиктора (delay vs окно X≤ac):
| карта | ac | teamSize | min | max | event | pDelay | duration | ~% в delay | предиктор важен? |
|---|--:|--:|--:|--:|---|--:|---|--:|---|
| fulfill-A | 5 | 10000 | 2 | 8 | poisson | 0.003 | gaussian | ~1.5% | ⚠ частично (delay 2-8 ~ окно 5) |
| fulfill-B | 3 | 5000 | 2 | 8 | poisson | 0.003 | gaussian | ~1.5% | слабо (delay>окно 3) |
| iron | 3 | 10000 | 15 | 40 | bernoulli | 0.001 | uniform | ~2.7% | нет (delay 15-40 ≫ окно) |
| orz | 3 | 4000 | 5 | 20 | bernoulli | 0.001 | gaussian | ~1.2% | нет (delay 5-20 ≫ окно) |
| **bos** | 3 | 2000 | 10 | 25 | poisson | **0.01** | gaussian | **~17%!** | нет (delay≫окно), но 17% mispredict — сильнейший LEAD-кандидат |
| rand-A | 5 | 1500 | 1 | 4 | bernoulli | 0.01 | **uniform** | ~2.5% | **ДА** (delay 1-4 ≤ окно 5; uniform = SMART точен) |

**Выводы по предиктору (априори):**
- **SMART ≠ PESSIMISTIC ощутимо только когда delay ~ окно** (агент может «проснуться» внутри
  forward-roll): это **rand** (delay 1-4, uniform → SMART точен by-construction) и частично
  **fulfill-A** (delay 2-8, ac=5). На iron/orz/bos delay ≫ окна → агент заморожен весь window
  при любом предикторе (SMART≈PESSIMISTIC).
- **bos = сильнейший кандидат гипотезы**: 17% агентов в delay → STEP forward-roll массово
  mispredict'ит (эти агенты по факту стоят, а предиктор их либо морозит=PESSIMISTIC, либо…).
  При delay≫окно PESSIMISTIC (морозит) ближе к правде → на bos ждём PESSIMISTIC≈лучший, и
  малый X (меньше forward-roll ошибок) может бить STEP.
- ⚠ SMART предполагает uniform-длительность; реальный durationModel gaussian на fulfill/orz/bos
  (рантайм видит только бракет [min,max]) → SMART там — приближение. Точен только на rand/iron
  (uniform).

## Прошлые данные (plain EPIBTX d3, НЕ флагман — только для справки)
Свипы planning-53 (`baselines_modes_depth.md`), все на **plain EPIBTX**, дефолт-предиктор:
- fulfill-A: STEP(23176) лучший, LEAD не бьёт.
- fulfill-B: lead2 34356 (+0.7% vs STEP, малый, вне within-run шума).
- bos: lead1 15988 (+1.4%, плоско/шум).
- iron: lead2 21964 (+0.3%, шум; SYNC/lead1 коллапс 2163/2535 — forward-roll критичен).
- orz: монотонно →STEP 8285, LEAD не бьёт. ⚠ но это plain; флагман orz=SYNC — на LNS иначе.
**Не переносится на флагман:** PEPIBTX_LNS non-anytime→anytime, коллапсит на малом X.

## План прогонов (порядок задан юзером: fulfill-A → fulfill-B → iron → orz → bos → rand)
Все: `--steps 10000`, real delay, per-scenario plan_budget (НЕ оверрайдим), флагман PEPIBTX_LNS
(planner_type не форсим), `LORR_STEP_LEAD_SYNC_FALLBACK` default ON.

| # | карта | ac | X-свип | предиктор | threading | статус |
|--:|---|--:|---|---|---|---|
| 1 | fulfill-A | 5 | 0..5 | PESSIMISTIC+SMART | p2×t16 | ✅ STEP пик; X=1 баг найден+пофикшен |
| 2 | fulfill-B | 3 | 0..3 | PESS+SMART (floor=3) | p2×t16 | ⏳ считается |
| 3 | iron | 3 | 0..3 | (выбранный) | p1×t30 | ⏳ |
| 4 | orz | 3 | 0..3 | (выбранный) | p1×t30 | ⏳ |
| 5 | bos | 3 | 0..3 | (выбранный) | p2×t16 (2000 агентов, 256×256; RAM-check в рантайме) | ⏳ |
| 6 | rand | 5 | 0..5 | (выбранный) | p16×t1 | ⏳ |

---

## 🐛 БАГ X=1 gridlock — корень найден и пофикшен (planning-54)

**Корень (data-proven, трейс-агент + верифицировано по коду):** budget-starvation, НЕ off-by-one
и НЕ mid-primitive lock (обе гипотезы опровергнуты: `predictPosMiss=0` — предикт байт-в-байт).

Причинно-следственная цепь:
1. Бюджет worker'а lead-масштабирован: `budget_ticks = min(lead+1, period)` →
   `cap = (lead+1)·action_time − 20` (`executor_dispatch.cpp:3345-3361`). X=1 fulfill-A → **180ms**.
   Adaptive-контроллер (default ON для LNS) стартует ещё ниже: `action_time−20 = 80ms`.
2. Фиксированный per-boundary overhead (HM-recompute ~80ms + re-init солвера 10k агентов ~100ms)
   **съедает весь бюджет ДО первого `build()`**.
3. `EPIBT::solve()` (`epibt.cpp:330-333`): `for (r: order){ if(get_now()>=end_time) break; build(r); }`
   — при исчерпанном deadline **брейк на r=0**, ни один агент не построен.
4. Все агенты остаются на seed `vector(n, 0u)` = desire 0 = **all-WAIT op** (`async_step_planner.cpp:868`).
5. Публикуется all-WAIT горизонт (`expand_desires` → `[WAIT]`, avg_staged=1.0) → флот замерзает →
   следующий boundary читает замёрзшее состояние → **self-perpetuating gridlock (0 задач)**.

**Data-proof (X=1 vs X=2):** `op_considered/accepted/recursion = 0 на ВСЕХ 2001 boundary'ях` при X=1
(build-loop не запускается) vs 350k/17k/32k при X=2; `planned_forward=0`, `planned_wait=10000`;
`build_timeout=0` (сломался ДО build_impl, не таймаут); `predictPosMiss=0` (предикт точен).

**Почему sync-fallback (planning-53) не спасает:** он срабатывает на worker-MISS (`!got_async`).
Здесь воркер ПУБЛИКУЕТ валидный (но all-WAIT) план → `got_async=1.0` → fallback не триггерится.
Это ДРУГОЙ баг (отличается от метастабильного worker-miss gridlock).

**ФИКС (`executor_dispatch.cpp` `step_lead_min_budget_ticks`, planning-54):** floor итогового
`budget_ms` для LEAD mid-period — `LORR_STEP_LEAD_MIN_BUDGET_TICKS`, клампится к period
(`min(floor,period)·action_time−margin`) → НЕ превышает STEP-бюджет. Гейт СТРОГО `0<lead<period`
→ **STEP (X=period) и SYNC (X=0) байт-в-байт**. Обходит adaptive (флор на итоговый budget_ms).
**DEFAULT 0 (off, byte-identical весь флагман)** — ресёрч-свипы low-X LEAD включают `=3` явно.

**Почему default=0, а не 3:** FULFILL_C (единственная flagship-карта на LEAD, X=3 ac=10) попадает
под гейт `0<3<10` — default=3 мог бы поднять её бюджет если adaptive просядет <280ms. FULFILL_C
засабмичен → не рискуем. Другие карты LEAD low-X не используют → default=0 ничего не ломает.

**ВЕРИФИКАЦИЯ (fulfill-A X=1, SMART, run `20260719T083328Z_80131`):**
| floor | finished | вердикт |
|--:|--:|---|
| 0 (off) | **7455** | баг: метастабильное голодание (оригинал 0, тут 7455 — деградация vs X=2 15665) |
| **3** | **13086** | ✅ **фикс: gridlock ушёл, здоров, вписывается в монотонную кривую** |
| 5 | 7774 | пере-бюджет: late-launch (lead=1) держит boundary 480ms → dead-ticks |

**Итог:** floor=3 — sweet-spot (достаточно бюджета на build-loop, но не жжёт dead-ticks поздним
worker'ом). floor=0 подтвердил **метастабильность** (0 или 7455 на пороге overhead ≈180ms=cap X=1) —
это УСИЛИЛО диагноз budget-starvation. Кривая с фиксом монотонна:
9289 → **13086** → 15665 → 17017 → 19783 → 24050 (STEP). Дыра X=1 закрыта. Вердикт fulfill-A
не меняется (STEP=24050-25047 всё равно пик; LEAD не бьёт). Фикс нужен для чистых кривых на
остальных картах (где low-X может быть в игре) + чистота режима.

⚠ **Побочно (для будущих свипов):** floor задаёт sweet-spot per-map (overhead ∝ числу агентов).
На ac=3 картах floor=3=period → low-X получит полный STEP-бюджет (может быть пере-бюджет как
floor=5 тут). Возможно нужен floor=2 или meньше на ac=3. Смотреть по данным на каждой карте.

## ⚠️ ПОПРАВКА ДИАГНОЗА X=1 (2026-07-19, после пушбэка юзера)

**Первый диагноз (budget-starvation cold-start, op_considered=0) — НЕВЕРЕН.** Юзер справедливо
возразил: SYNC (X=0, бюджет ~80ms) РАБОТАЕТ (9190), а X=1 (бюджет 180ms, БОЛЬШЕ) даёт 0 — чистый
бюджет не может это объяснить.

**Диагностический прогон (fulfill-A, 2000 тиков, floor=0, SMART) ОПРОВЕРГ первый диагноз:**
| X | finished@2k | op_considered | solve_ms | preprocess_ms | init_smart_dist_ms |
|--:|--:|--:|--:|--:|--:|
| 0 (SYNC) | 3132 | 183144 | 79.3 | 21.7 | 8.5 |
| 1 (LEAD) | **3019** | **121228** | 77.9 | 39.7 | 27.2 |

**При 2000 тиках X=1 ЗДОРОВ (3019 ≈ SYNC 3132), build-loop крутится (op_considered=121k, НЕ 0).**
Коллапс-boundary'ев нет (только тривиальный tick-0 cold-start). Значит:
- Трейс-агент смотрел на УЖЕ замёрзший 10k-прогон и принял следствие (op_considered=0 в
  замёрзшем стейте) за причину. `predictPosMiss=0` тоже был артефактом заморозки (замёрзший флот
  тривиально предсказуем).
- **Настоящая природа: МЕТАСТАБИЛЬНЫЙ коллапс** — X=1 обычно работает, но где-то ПОСЛЕ 2000 тика
  сваливается в самоподдерживающийся freeze (0 или 7455, timing-зависимо). Мой floor-фикс —
  **band-aid** (больше бюджета = больше запаса до триггера спирали: 13086 vs 7455), НЕ корень.

**Отвергнутые гипотезы по коду:**
- `recompute_agent_balls` (launch-side HM, делит deadline с солвером — heuristic_matrix.cpp:2045):
  гейт `kind==AgentBall`, а **fulfill-A = ClusterPDB** (`cluster_pdb=true` в out.json config) →
  этот путь НЕ бежит. Мимо.
- preprocess не аномален (39ms vs 21ms — предсказанное состояние чуть дороже, но не 180ms).

**X=1 отличия preprocess/init_smart_dist ~2-3x SYNC** (39/27ms vs 21/8ms) — планирование на
predicted (mid-primitive) состоянии дороже, но НЕ катастрофа сама по себе.

**Идёт:** X=1@10k (floor=0, оба предиктора) с полным per-boundary `stepPlanner` series — ищу
boundary где случается переход healthy→frozen и что ему предшествует (worker-miss `used_async=false`?
падение `async_solve_ms`? постепенный рост `agents_empty_staged`?). Связь: планинг-53
[[project_lead_step_midperiod_gridlock_fix]] (метастабильный worker-miss spiral, sync-fallback —
но там got_async=false; тут в замёрзшем стейте got_async=1.0, т.е. другой/доп. триггер).

## ✅ КОРЕНЬ X=1 НАЙДЕН (2026-07-19, capture X=1@10k)

**Метастабильный freeze в all-WAIT fixed point** (НЕ cold-start starvation, НЕ deadlock-mid-run).

Замёрзший 10k-прогон (finished=0, оба предиктора) vs здоровый 2k-диагностик:
| метрика | здоровый (2k, 3019) | ЗАМЁРЗШИЙ (10k, 0) |
|---|--:|--:|
| op_considered_avg | 121228 | **8.03** |
| preprocess_ms_avg | 39.7 | 60.2 |
| init_smart_dist_ms_avg | 27.2 | 37.9 |
| avg_staged_size | ~2.4 | **1.0 (all-WAIT) с tick=5** |
| used_async / async_ms | T / 78 | T / 53-153 (**воркер СОЛВИТ, не 0**) |

**Механика:**
- Freeze начинается со ВТОРОГО boundary (tick=5) и держится весь прогон (не «коллапс посреди»).
  Метастабилен: тот же конфиг даёт 3019@2k (здоров) ИЛИ 0@10k (замёрз) — timing-развилка на
  первых boundary'ях.
- В замёрзшем стейте воркер РАБОТАЕТ (async_ms=53-153, used_async=T), но build-loop выдаёт почти
  ничего (**op_considered 8 vs 121k**) → все агенты на all-WAIT seed → флот стоит → predicted-state
  (roll замёрзшего флота) снова замёрзший → **самоподдерживающаяся петля**.
- `predictPosMiss=0` в замёрзшем стейте (замёрзший флот тривиально предсказуем) — вот почему
  трейс-агент решил «предсказание идеально» и не туда копал.

**Почему SYNC (X=0) НЕ замерзает при МЕНЬШЕМ бюджете (ключ, аргумент юзера):** SYNC планирует на
РЕАЛЬНОМ состоянии каждый тик — НЕТ prediction-feedback-петли → нельзя залочиться в предсказанном
all-WAIT fixed point. **Дело не в размере бюджета, а в петле обратной связи предсказания** на
коротком lead. Больше бюджета (floor=3→13086) лишь СНИЖАЕТ вероятность залипания (больше запаса
build-loop'у на первых boundary'ях), но не убирает петлю — **floor = band-aid**.

**Почему planning-53 sync-fallback не ловит:** он гейтится worker-MISS (`got_async=false`). Тут
воркер ПУБЛИКУЕТ валидный (но all-WAIT) план → `got_async=1.0` → fallback не триггерится.

**НАСТОЯЩИЙ ФИКС (план):** расширить sync-fallback — триггерить SYNC-реплан на ACTUAL не только на
worker-miss, но и когда воркер выдал **вырожденный all-WAIT** план (напр. доля agents с
непустым-но-WAIT staged / op_considered≈0 выше порога) при нетривиальном флоте. SYNC на actuals
ломает петлю (SYNC никогда не замерзает). Гейт mid-period, STEP/SYNC байт-в-байт.
⏳ Проверить: реализовать → X=1@10k ×2-3 (метастаб) → нет замерзаний.

## ✅✅ ИСТИННЫЙ КОРЕНЬ X=1 (2026-07-19, instrumented) — БАГ ADAPTIVE-КОНТРОЛЛЕРА

**Два прошлых «фикса» (budget floor, freeze-detect→SYNC) — band-aids. Юзер прав. Настоящий
корень — баг adaptive budget controller, найден инструментацией budget_ms per-boundary.**

Инструментировал `budget_ms` / `predict_ms` / `fill_ms` per-boundary в out.json. Прогон
fulfill-A X=1@10k, `LORR_ASYNC_STEP_LNS_ADAPTIVE`={0,1}:
| | adaptive=0 (budget фикс cap) | adaptive=1 (дефолт) |
|---|--:|--:|
| **finished** | **14834 (здоров)** | 7675 (freeze/деградация) |
| op_considered_avg | 298750 | 53886 |
| **budget_ms @tick10-20** | **180 (=cap)** | **20 (!!)** |
| staged @tick10 | 2.8 | 1.00 (all-WAIT) |

**Механизм (verified по коду, `step_lns_budget_controller` update ~executor_dispatch.cpp:4460):**
```cpp
if (sync_consume_ms > move_tl) {                       // main долго ждал воркера
    ctrl.current_budget_ms = max(20, current_budget_ms * 7/10);   // ужать ×0.7 → пол 20ms
}
```
1. LEAD X=1 → worker стартует за **1 тик** до boundary → main долго блокируется на harvest
   (`wait_until`), `sync_consume_ms > move_tl`.
2. Контроллер ужимает бюджет геометрически: 80→56→39→27→**20ms** (пол) за ~5 boundary'ев.
3. **budget=20ms < preprocess ~50ms** → солвер получает ОТРИЦАТЕЛЬНОЕ build-время →
   `EPIBT::solve` выдаёт all-WAIT seed → флот замерзает.
4. Замёрзший all-WAIT потребляется быстро (`sync_consume` мал) → контроллер думает «slack» →
   держит бюджет на дне 20-86ms → **самоподдерживающаяся петля В КОНТРОЛЛЕРЕ**.

**Почему это не «размер бюджета» (аргумент юзера):** adaptive=0 (тот же cap 180ms, но БЕЗ
ужимания) = 14834 здоров. SYNC (X=0) не использует контроллер → не голодает. Баг — в
**динамическом ужимании контроллера ниже preprocess**, а не в абсолютном бюджете. Модель
контроллера «high consume → бюджет велик → ужать» НЕВЕРНА для LEAD: high consume внутренне
из-за позднего launch (X<period), не из-за большого бюджета. STEP (launch за целый period →
consume мал → не ужимает) и SYNC не затронуты.

**ФИНАЛЬНЫЙ ФИКС (по директиве юзера — AIMD УБРАН ЦЕЛИКОМ):** adaptive AIMD-контроллер
(`step_lns_budget_controller` update + budget-ветка) удалён полностью. Worker всегда получает
фиксированный cap-бюджет `(X+1)·action_time − margin`. Дизайн (как описал юзер): executor ждёт
planner/scheduler пока готовы ИЛИ ~90ms (влезть в move_limit 100ms); cap спроектирован так, что
worker публикует ~80ms после boundary → executor забирает когда готов. Мёртвые ридеры
(`async_step_lns_adaptive`, `_target_ms`, band-aids `_MIN_BUDGET_TICKS`/`_UNFREEZE_PCT`) удалены.
Инструментация (`budget_ms`/`predict_ms`/`fill_ms` в stepPlanner) оставлена.

**Почему AIMD убран, а не пофикшен:** контроллер `if(sync_consume>move_tl) budget*=0.7` предполагал,
что worker оверлапит paced-цикл (block≈0 на dense) → неверно для LEAD low-X (поздний launch → block
велик внутренне) → ужимал бюджет в пол 20ms < preprocess → freeze. Для sparse-карт (где block=budget)
правильное решение — бортировать executor-WAIT в 90ms (worker не успел → sync-fallback), а НЕ ужимать
бюджет. cap-бюджет + wait-bound это делает без AIMD-костыля. ⚠ TODO: явный wait-bound на ~90ms для
sparse-полноты (сейчас dense влезает и так: sync_consume avg 38-75ms).

**ВЕРИФИКАЦИЯ (fulfill-A, AIMD убран, SMART, 10k, run bf3tyftv7):** кривая ЧИСТАЯ, freeze ушёл:
| X | finished | sync_consume avg/max (ms) | budget_ms |
|--:|--:|--:|--:|
| 0 (SYNC) | 8752 | — | — |
| 1 | **15654** | 75 / 143 | 180 |
| 2 | 15339 | 57 / 102 | — |
| 3 | 16556 | 38 / 139 | — |
| 4,5 | _досчит._ | | |

X=1 = 15654 (было 0/7455 freeze). `sync_consume` падает с X (75→57→38) — выше X = больше оверлапа =
короче executor-wait = лучше влезает в 100ms. `op_considered=365890` (нет голодания). ⚠ FULFILL_C
(LEAD X=3, засабмичен) тоже теперь без AIMD — X=3 в кривой здоров (16556), вероятно улучшит, но нужна
eval-сверка. ⚠ Setup (preprocess 49ms) съедает ⅓ бюджета солвера → [[todo/62]].

## Результаты

_(инкрементально)_

### 1. fulfill-A (ac=5) — кривая получена, X=5 досчитывается
Команда:
```
./scripts/run_remote.sh --scenarios fulfill-A \
  --env-sweep LORR_PLANNER_MODE=LEAD_STEP \
  --env-sweep LORR_STEP_LEAD_TICKS=0,1,2,3,4,5 \
  --env-sweep LORR_PREDICT_DELAY_MODEL=PESSIMISTIC,SMART \
  --steps 10000 --parallel 2 --threads 16 --build-jobs 32
```
Флагман PEPIBTX_LNS, 10k, real delay, plan_budget=5000. Run `20260719T065439Z_67728`.

**Кривая finished (флагман PEPIBTX_LNS):**
| X | PESSIMISTIC | SMART | avg_staged | uasync | заметка |
|--:|--:|--:|--:|--:|---|
| 0 (SYNC) | 9190 | 9289 | — | — | предиктор нерелевантен (=) |
| 1 | **0** | **0** | 1.00 | 1.00 | 🐛 depth-1 коллапс (воркер публикует куцый план) |
| 2 | 14231 | 15665 | 2.35/2.38 | 1.00 | SMART +10% |
| 3 | 16635 | 17017 | 2.45/2.46 | 1.00 | SMART +2.3% |
| 4 | **4557** | 19783 | P:1.81/S:2.47 | P:**0.12**/S:0.89 | 🐛 PESS worker-miss коллапс; SMART здоров |
| 5 (STEP) | **25047** | 24050 | — | | endpoint = текущий флагман (ЛУЧШИЙ); PESS>SMART тут |

**Два РАЗНЫХ сбоя:**
1. **X=1 = 0 (оба предиктора)** — `used_async=1.0` (воркер НЕ промахивается), `agents_with_staged=9995`
   (staged НЕ пустой), но `avg_staged_size=1.00` — воркер публикует **depth-1 (myopic) план** всем.
   Детерминированно. НЕ метастабильный worker-miss gridlock (planning-53) — это ДРУГОЙ баг.
   Гипотеза: roll на X тиков оставляет агентов mid-primitive (progress=X) → `primitive_lock` форсит
   op[0]=continuation → при X=1 все агенты залочены на 4 тика вперёд → планер не может
   перенаправить → depth-1. Трейс-агент проверяет (в т.ч. не пере-продвигает ли roll в progress=1
   вместо fresh=0 — off-by-one). **← ЧИНИМ ЭТО (запрос юзера).**
2. **X=4 PESSIMISTIC = 4557** — `uasync=0.12` (воркер промахивается 88% boundary'ев) = worker-miss
   коллапс. SMART на X=4 здоров (uasync=0.89, 19783). Отдельный баг, ниже приоритетом.

**Предиктор — ЗАВИСИТ ОТ X (нюанс!):**
- mid-X (2,3,4): **SMART ≥ PESSIMISTIC** (X=2 +10%, X=3 +2.3%, X=4 +334% — PESS ловит worker-miss).
- **STEP (X=5=флагман): PESSIMISTIC 25047 > SMART 24050 (~4%, возможно шум)** — обратный знак!
- X=0 (SYNC): равны (forward-roll нет → предиктор no-op).

Механизм: fulfill-A delay 2-8 (avg~5). При STEP roll=5 тиков delayed-агент почти наверняка стоит
весь roll → PESSIMISTIC (морозит, delay_left=6>5) точнее. При коротком mid-X roll агент может
«проснуться» внутри окна → SMART точнее. → **«SMART как глобальный дефолт» НЕ безопасно**: на
STEP-картах (фактический флагман fulfill-A/B/iron/bos/rand) может слегка вредить. Нужно мерить
предиктор per-map НА ФАКТИЧЕСКОМ режиме карты (для STEP-карт — при X=ac), не только на mid-X.
⚠ 1-run, fulfill ~1-3% шум → 25047 vs 24050 требует 2-го замера для уверенности.

**Форма кривой (SMART, без X=1-дыры):** 9289 → [0] → 15665 → 17017 → 19783 → **STEP=25047**.
Монотонно растёт к STEP. **STEP (X=5=25047) — пик; LEAD mid-period НЕ бьёт STEP на fulfill-A**
(даже без дыры X=1 кривая монотонна к STEP). Флагман STEP (25047) > plain-EPIBTX STEP (23176,
baseline doc) — LNS сильнее. → **для fulfill-A LEAD-override НЕ нужен, оставляем STEP.** X=1-дыра
всё равно баг (чиним для чистоты режима + другие карты могут любить low-X). Ждём X=5 SMART
(должен ≈ 25047, предиктор на STEP влияет только на delayed).
