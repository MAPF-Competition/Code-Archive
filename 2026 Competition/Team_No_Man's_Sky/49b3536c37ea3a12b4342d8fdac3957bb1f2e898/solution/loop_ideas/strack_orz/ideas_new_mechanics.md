# S-track orz — NEW scheduler mechanics beyond spatial-spread (scheduling-2x)

Цель: механики scheduler-стороны, которые СТЕКаются со spatial-spread active set
(подтверждён +5.8–8.3%, R5/R6) или самостоятельно двигают orz-throughput к
конкуренту (9915 finished тем же stock-планером; наш потолок throttle ~3767).
Ограничение карты: коридоры БЕЗАЛЬТЕРНАТИВНЫ (объезда нет → reroute −61%).
Единственные физические рычаги одно-полосной пропускной способности: (a) меньше
head-on конфликтов, (b) direction-serialization (one-way по времени), (c)
corridor-capacity admission (не переполнять полосу), (d) меньше пересечений
chokepoint'ов (снизить спрос на коридор), (e) держать агента на своей стороне
узла.

---

## ЧТО SCHEDULER РЕАЛЬНО ВИДИТ (проверено по коду, не по прозе)

Все пути ниже проверены в `topk_hungarian_greedy_scheduler.cpp` /
`scheduler_dispatch.cpp` / `dp_scheduler.hpp` / `environment/*`:

ДОСТУПНО:
- **Позиция каждого агента**: `robots[r].pos.get_pos()` (1-based cell),
  `.get_row()`, `.get_col()`, `.get_dir()` (`Position`, `position.hpp`).
  Уже используется: throttle spatial-spread (`topk...:811`), stuck-zone
  (`track_stagnation:576`). `robots[r].node` — вход HM.
- **Waypoint'ы задач**: `task.targets` (весь остаток), `robots[r].targets`,
  `task_target[t]` = первый waypoint. (`task.hpp`, `robot.hpp`).
- **Статическая карта (стены)**: `get_map().is_free(cell)`, `get_rows()`,
  `get_cols()`, `get_size()` (`map.hpp`). → scheduler МОЖЕТ построить топологию
  коридоров/chokepoint'ов оффлайн один раз.
- **Walls-only оракул дистанции**: `get_hm().get(node, target_pos)` — O(1)
  на orz (Precomputed/GoalRows, `heuristic_matrix.hpp:371`), учитывает стены,
  игнорирует агентов. `hm_from_cell(cell,target)` = min по 4 dir (`topk:131`).
- **Прокси-маршрут (!!)**: `stamp_route_zones(from,to)` (`topk:674`) уже
  реализует HM-gradient спуск от клетки к клетке, wall-respecting, строго
  убывающая дистанция → терминируется. На orz (коридоры безальтернативны)
  ЕДИНСТВЕННЫЙ маршрут = HM-градиент → прокси совпадает с реальным маршрутом
  ЛЮБОГО роутера В КОРИДОРАХ (в открытых карманах расходится, но там нет
  затора → неважно). **Это снимает «scheduler не видит routes» ИМЕННО на
  unavoidable-corridor карте.**
- **Live-стагнация (persistent)**: scheduler персистентен (BACKGROUND-worker
  переиспользует инстанс). `track_stagnation` (`topk:529`) держит
  `stagnation_prev_loc_[r]` / `stagnation_ticks_[r]` / `stuck_zone_count_`
  между снапшотами по `snapshot_system_timestep_` (реальный тик). →
  scheduler ВИДИТ, кто стоит, сколько тиков и в какой зоне, БЕЗ heatmap.
  Дельта `pos - prev_loc` → фактический вектор движения агента (для direction).
- **Reassign**: не-taken задачи можно передать другому агенту (`enable_reassign`,
  BACKGROUND-apply pass2, `scheduler_dispatch:821`).

НЕ ДОСТУПНО (и что с этим делать):
- **Настоящие маршруты stock-планера** — но на коридорах прокси-маршрут (HM-grad)
  роутер-независимо-точен (одна полоса → все роутеры используют её). Механики,
  которым «нужны routes», ФЕАСИБЛ на orz именно из-за безальтернативности.
- **MovementHeatmap НЕ наполняется на S-track**: коллектор живёт в EPIBTX
  (`epibtx_solve.cpp:365`, execution-side), а на S-track планёр = stock/DEFAULT →
  heatmap пуст. Поэтому DHM/congestion-по-heatmap не просто вреден, а
  DATA-STARVED на S-track. Все механики ниже используют СТАТИКУ + позиции +
  собственную стагнацию scheduler'а, НЕ heatmap.
- **Планёрный admission-metering `admission_lambda`** (`config.hpp:1220`) —
  EPIBTX-side (FORWARD-op в коридоре), на S-track НЕ работает (планёр stock).
  Механики M2/M3 = его scheduler-side аналог, НЕ дубль (другая подсистема).

Компилируемый orz-дефолт: `active_nearest_fraction = 0.30` (TestType::ORZ,
`config.hpp:2467`), плато 0.25–0.35. Anchor результатов = 0.35 (R1–R6).

Перф-ограничение: `get_dist(r,t)` зовётся N×M раз (rebuild_dp) → в нём можно
только O(1) (region-id lookup — ок; route-walk — НЕТ). Route-walk механики
живут в `apply_active_nearest_throttle()` (после rebuild_dp, по newcomer-набору,
~тысячи агентов × route_len) — в BACKGROUND без жёсткого TL приемлемо.

---

## M1. Chokepoint-crossing penalty (region-decomposition, get_dist-рычаг) — ФЕАСИБЛ

(a) **Описание.** Оффлайн (init) декомпозируем free-space: убираем «узкие»
клетки (free-клетка со степенью ≤2 по свободным ортогональным соседям — тело
1-широкого коридора) → оставшиеся связные компоненты = «регионы» (комнаты/
открытые зоны) с id 1..K; коридорные клетки = 0. `region_id[cell]`. В `get_dist`:
если `region_id[agent_cell] != region_id[task_target]` (и оба ≠0) → `dist +=
choke_cross_penalty`. Матчер начинает предпочитать задачи В СВОЁМ регионе → net
число пересечений коридоров падает → падает СПРОС на одно-полосные chokepoint'ы.
Почему помогает безальтернативным коридорам: каждая cross-region задача ФИЗИЧЕСКИ
гонит агента через single-lane узел; уменьшая число таких назначений, снижаем
загрузку коридора у КОРНЯ — не нужен объезд (меняем КОГО с ЧЕМ, не путь).

(b) **Данные.** Только статическая карта (`is_free` + BFS по free-cells, один раз,
O(free_cells)≈97k) + `region_id` lookup O(1). Routes/heatmap НЕ нужны.
Всё доступно. **Работает в Hungarian-ветке** (через `get_dist`), в отличие от
`greedy_zone_*` (dead на orz: hungarian_share=0.994).

(c) **Скетч.** Флаг `LORR_SCHEDULER_CHOKE_CROSS_PENALTY` (double, default 0 = off,
байт-в-байт). Новое поле в `SchedulerConfig` + parse в `config.cpp`. Оффлайн-строй
`region_id` в первом `update()` (кэш `std::vector<uint32_t>`, гейт по размеру
как `stuck_map_cols_`). Anchor вставки: `get_dist` (`topk:114-116`) — после
`dist_to_target*source_weight` добавить `+ (region_id[ac]!=region_id[tt] ?
penalty : 0)`. `agent_cell = get_graph().get_pos(robots[r].node).get_pos()` или
`robots[r].pos.get_pos()`.

(d) **Ожидаемый эффект.** medium. Снижает суммарные corridor-traversals; стек с
spread (spread выбирает КОГО активировать по позиции, M1 меняет ЧТО им дают) —
ортогонально.

(e) **Риск.** Если спрос inherently cross-region (задачи всегда на другой
стороне) → штраф однороден → no-op. Может подголаживать дальнюю сторону
(fairness). Митигация: мягкий вес (свип), не хард-запрет. Риск no-op — реальный,
но проверяется одним свипом; корректность высокая (чистая статика).

---

## M2. Corridor-capacity admission control (throttle-selection, стек со spread) — ФЕАСИБЛ

(a) **Описание.** Оффлайн: сегментируем free-space на КОРИДОРНЫЕ сегменты
(maximal chain степени-2 клеток); каждый сегмент s имеет физ.ёмкость
`cap_s ≈ floor(len_s / spacing)` (одно-полосный коридор длины L держит ~L/шаг
агентов в одном направлении). `corridor_id[cell]` (0 в открытой зоне). На каждом
solve, в `apply_active_nearest_throttle`, для newcomer-кандидатов (dp-отсортированы):
идём прокси-маршрутом (HM-grad от `robots[r].pos` к `task_target[dp[r][0]]`),
складываем прогнозную загрузку по коридорам; активируем newcomer'а, пока КАЖДЫЙ
коридор на его маршруте имеет остаток `cap_s − projected_s − observed_stuck_s
> 0`; иначе паркуем (`active_eligible_[r]=0`). Почему помогает: кэпим вход в
КАЖДЫЙ коридор его физ.пропускной способностью — точечно, вместо тупого
глобального ANF-throttle (который душит всех). → больше активных агентов ТАМ, где
коридоры свободны, при защите насыщенных → выше глобальный active-count при той же
congestion → к конкуренту.

(b) **Данные.** Статический corridor-map (доступно). Прокси-маршрут: паттерн
`stamp_route_zones` уже в коде (`topk:674`) — точен НА КОРИДОРАХ by construction.
Observed stuck: `stuck_zone_count_` (собственная стагнация scheduler'а, НЕ heatmap;
`topk:571`). Всё доступно. Cost route-walk = O(newcomers × route_len); в
BACKGROUND без жёсткого TL приемлемо (митигация: cap route_len как
`greedy_zone_step_cap`).

(c) **Скетч.** Флаг `LORR_SCHEDULER_CORRIDOR_CAP` (uint, default 0 = off).
`spacing`/`step_cap` — доп.knobs (default как greedy_zone). Anchor:
`apply_active_nearest_throttle` (`topk:739`), внутри ветки
`allowed_newcomers < newcomers.size()` — ПОСЛЕ spread-выбора (или вместо, как
второй фильтр): пройти отобранных spread'ом активных, walk-route, отфильтровать
пересыщающих. Кэш `corridor_id`/`cap` строить в первом `update()`. Reversible:
при флаге 0 — набор `active_eligible_` не трогается.

(d) **Ожидаемый эффект.** ВЫСОКИЙ потенциал — это в точности рычаг конкурента
(«больше агентов продуктивны без gridlock'а»). Стек со spread: spread даёт
пространственный разнос, corridor-cap — физ. защиту полосы; вместе покрывают
«где» и «сколько».

(e) **Риск.** (1) Прокси-маршрут в открытых карманах неточен — но там нет затора,
неважно. (2) Cost route-walk на 4000 агентах — митигируется step_cap + тем, что
walk только для newcomer'ов, не для taken. (3) Взаимодействие со spread'ом:
оба пишут `active_eligible_` → надо порядок (spread → corridor-cap как
пост-фильтр), иначе двойной парк = слишком мало активных (урок R2: двойной
throttle вредит). Управляемо, но требует аккуратной интеграции.

---

## M3. Opposing-flow (head-on) admission / one-way metering по времени — ФЕАСИБЛ (риск выше)

(a) **Описание.** Для каждого коридора определяем текущее доминирующее
направление потока по occupant-агентам (дельта `pos − stagnation_prev_loc_` =
фактический вектор движения; scheduler это уже трекает). При активации newcomer'ов
паркуем тех, чей прокси-маршрут ВОШЁЛ БЫ в коридор ПРОТИВ его текущего доминантного
направления (создал бы head-on). Опция: чередовать разрешённое направление
коридора каждые K тиков (metering-эпохи; scheduler персистентен → держит
epoch-таймер по `snapshot_system_timestep_`). Почему помогает: head-on в
одно-полосном коридоре = ПОЛНЫЙ deadlock (оба стоят) — крупнейший убийца
single-lane throughput. Сериализация направления (по одной волне за раз)
максимизирует пропускную способность полосы.

(b) **Данные.** Прокси-маршрут (см. M2) + per-corridor occupant-направление из
дельт позиций (`stagnation_prev_loc_` уже есть). Доступно, но ШУМНЕЕ: дельта из
одного снапшота может быть 0 (агент mid-rotation/стоит) → dir неизвестно; нужна
робастная оценка (большинство недавних движущихся в коридоре). Epoch-таймер —
тривиально (persistent + `snapshot_system_timestep_`).

(c) **Скетч.** Флаг `LORR_SCHEDULER_CORRIDOR_ONEWAY` (uint, default 0 = off) +
`_ONEWAY_EPOCH` (K тиков; 0 = чистый anti-head-on без чередования). Anchor: тот же
`apply_active_nearest_throttle`, использует corridor-map из M2 (M3 надстраивается
над M2). Per-corridor `dominant_dir` считать в `track_stagnation` (там уже цикл по
всем роботам с prev_loc). Reversible: флаг 0 → no-op.

(d) **Ожидаемый эффект.** ВЫСОКИЙ теоретический потолок (бьёт по механизму
deadlock напрямую, а не по симптому). Может пустить ANF выше 0.30.

(e) **Риск.** ВЫШЕ M1/M2: (1) оценка direction шумная (стоящие агенты dir=0);
(2) парк about-to-enter агента НЕ убирает уже-конфликтующих внутри коридора
(taken нельзя снять) → лечит только НОВЫЕ входы; (3) stock-планёр может завести
уже-активированного агента в head-on (мы не роутим); (4) mis-tune → голодание
одной стороны → падение throughput. Феасибл по данным, слабое место — точность
инференса направления. Тестировать ПОСЛЕ M2 (переиспользует его corridor-map).

---

## M4. Adaptive-ANF feedback controller (по observed stagnation) — ФЕАСИБЛ (impact скромный)

(a) **Описание.** Вместо фиксированного ANF=0.30 модулируем эффективный active
fraction как функцию наблюдаемой глобальной стагнации: `stuck% высокий` → снизить
admission (дать коридорам ДРЕНИРОВАТЬСЯ); `stuck% низкий` → поднять. Физически:
периодический дренаж коридоров рушит стоячий gridlock; контроллер сам находит
максимальный сустейнбл active-count под ТЕКУЩЕЕ состояние карты, а не угаданный 0.30.

(b) **Данные.** `stuck%` из `stagnation_ticks_` (доля агентов со стагнацией ≥
порога, `topk:572-583`) — уже считается, доступно, дёшево (heatmap не нужен).

(c) **Скетч.** Флаг `LORR_SCHEDULER_ADAPTIVE_ANF` (default off) + gains/пороги.
Anchor: начало `apply_active_nearest_throttle` — подправить локальный
`active_nearest_fraction` перед вычислением `active_cap` по `stuck%`. Reversible.

(d) **Эффект.** medium-low. Всё ещё throttle-семейство (потолок ~3767 по R1–R6);
может снять пару % на границе плато + стек со spread. Не путь к 9915 сам по себе.

(e) **Риск.** Осцилляция контура (нужен гистерезис/сглаживание). Дёшево и
безопасно, но upside ограничен структурой congestion.

---

## УБИТО (по данным/коду — не тестировать снова на orz S-track)

- **M-KILL reroute / DHM distance-congestion** (`dhm_lambda`): −61% измерено; объезда
  НЕТ (коридоры безальтернативны) → steer некуда. + на S-track heatmap пуст →
  data-starved. Мёртв дважды. (results.md R★, config.hpp:1622).
- **M-KILL destination-zone spreading** (`sched_cong_weight`): R4 no-op —
  congestion_share не сдвинулся, т.к. штраф по зоне НАЗНАЧЕНИЯ не ловит
  traversal коридора. Заменён M2 (route-based). Не воскрешать в старой форме.
- **M-KILL SJF / task_metric_weight**: orz задачи одно-waypoint → `task_metric=0`
  (`topk:477-491`) → рычаг no-op. (results.md).
- **M-KILL greedy_zone_* / stamp_route_zones-as-penalty в greedy**: применяется
  ТОЛЬКО в `solve_greedy_heap`; orz идёт Hungarian-путём (hungarian_share=0.994)
  → <1% вызовов. (results.md код-вычёркивания). NB: сам `stamp_route_zones`
  ПЕРЕИСПОЛЬЗУЕТСЯ M2/M3 как прокси-роутер — но как congestion-penalty в greedy он
  мёртв.
- **M-KILL throttle_stuck_zone**: R2/R3 — худший throttle при любом ANF (двойной
  throttle). Мёртв.

---

## RANKED TOP-3 (feasible only)

1. **M2 Corridor-capacity admission** — прокси-маршрут HM-grad роутер-независимо
   ТОЧЕН на безальтернативных коридорах (одна полоса → любой роутер её использует),
   corridor-ёмкость берётся из статической карты, observed-stuck из собственной
   стагнации scheduler'а — все три источника в коде и НЕ требуют routes/heatmap;
   это прямой аналог рычага конкурента (больше активных без переполнения полосы).
2. **M1 Chokepoint-crossing penalty** — чистая статика (region-декомпозиция один
   раз + O(1) region-id lookup), работает В HUNGARIAN-ветке через `get_dist`
   (в отличие от dead greedy_zone), нулевой риск некорректности, дешевле всех;
   бьёт по СПРОСУ на коридор у корня. Самый безопасный первый шаг.
3. **M3 Opposing-flow / one-way metering** — данные есть (прокси-маршрут +
   direction из дельт `stagnation_prev_loc_`, epoch-таймер из persistent
   `snapshot_system_timestep_`), надстраивается над corridor-map из M2; феасибл,
   но ранг ниже из-за шумной оценки направления и что лечит только новые входы.
</content>
</invoke>
