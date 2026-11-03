# Scheduler core — improvement audit

Область: `solution/src/scheduler/{greedy,hungarian,ssp,lns}/` + `scheduler_dispatch.cpp`.
Ревью 2026-06-15. Фокус: баги/корректность/перф/фичи (НЕ стиль/dead-code).

Флагман (verified `config.hpp:1610-1633`): `TOPK_HUNGARIAN_GREEDY` с
`source_weight=5, threshold=2000, k=100, lookahead_k=0, lookahead_pct=0,
queue_depth=1, lookahead_offset_weight=1, stability_bonus=0, dhm_lambda=0`.
То есть lookahead / queue-mode / congestion-DHM / stability — **весь default-off**,
но код активен под флагами (юзер хочет их оценивать → баги в них всплывут при включении).

Подтверждено по коду: `task_id` в LoRR **монотонно растёт за весь прогон**
(`src/TaskManager.cpp:199` `task_id++`), не переиспользуется. На 10k-тиков fulfill/iron
макс. живой task_id → десятки тысяч. Это влияет на размеры `task_to_robot/task_metric/
task_target` (sized by `max_task_id+1`).

---

## BUGS / CORRECTNESS

### [HIGH] Lookahead joint-mode: задача «забирается», но никем не выполняется → потеря throughput (а не выигрыш)
`topk_hungarian_greedy_scheduler.cpp:895-905` (+ `:886-893`, `build_lookahead_pool`).
Joint-mode lookahead (`is_lookahead==1`, активен при `lookahead_k>0 && queue_depth<2`)
добавляет занятого робота `r` в `free_robots`, он выигрывает задачу `t` в Hungarian/heap
(`add(r,t)` → `task_to_robot[t]=r`, `desires[r]=t`). Затем финальный fallback (`:884-893`)
ПРОПУСКАЕТ lookahead-роботов (`if (is_lookahead[r]) continue;`), а в конце (`:900-905`)
им принудительно возвращается `desires[r]=robots[r].task_id` (текущая taken-задача). В
итоге `t` остаётся с `task_to_robot[t]=r`, но `desires[r]=current` → задача `t` НЕ попадает
в `proposed_schedule` НИ для кого И не доступна свободному роботу в этом тике (она
«claimed» занятым). Комментарий `:896-899` это оправдывает («достанется ему же, когда
освободится»), НО claim не персистентен между тиками (инстанс пересоздаётся, `task_to_robot`
сбрасывается каждый `update()`), и в ЭТОТ тик задача потеряна для свободного робота, который
мог бы её взять прямо сейчас. Чистый эффект: каждый joint-lookahead агент «крадёт» одну
задачу из текущего раунда без компенсации. Срабатывает при `LORR_TOPK_HUNGARIAN_LOOKAHEAD_K>0`.
**why:** фича задумана как расширение пула, но реализация лишь блокирует задачи для
свободных роботов внутри тика, не давая их claimer'у (он держит старую задачу). На
дефиците свободных (~40/10000) это прямой минус.
**suggestion:** не убирать выигранную задачу у свободных — joint-lookahead должен лишь
ВЛИЯТЬ на выбор (через cost), но финально отдавать задачу свободному роботу, если он был
вторым кандидатом. Либо: при restore `desires[r]=current` сразу пере-раздать освободившуюся
`t` ближайшему незанятому роботу (второй проход fallback ПОСЛЕ restore, не до). Замерить
A/B `lookahead_k∈{0,50}` именно на этот эффект (assigned-count за тик).

### [HIGH] BACKGROUND seed congestion-цепочка task_metric читается на не-владельце через get_scheduler_dynamic_hm() — но в seed congestion off; реальный риск: recompute_counter общий, и `dhm_recompute_every`-амортизация ломается при чередовании DEFAULT/seed
`topk_hungarian_greedy_scheduler.cpp:236-239`. `static uint64_t recompute_counter`
— функционально-локальный static, общий для ВСЕХ вызовов/инстансов. В чистом DEFAULT(sync)
он увеличивается каждый тик (владелец). Но при `mode=BACKGROUND` владельцем DHM является
ТОЛЬКО фоновый worker (`scheduler_dispatch.cpp:492` `congestion_owner=true`), а seed-путь
(`:677`) — НЕ владелец → `recompute_congestion` выходит на `:198` до счётчика. Это ОК для
гонки. Но если конфиг переключают DEFAULT↔BACKGROUND в одном процессе (бенч-цикл), счётчик
накапливает состояние от обоих режимов и фаза `% dhm_recompute_every` рассинхронизируется с
реальным числом владельческих вызовов. Низкая уверенность что это реально кусает на eval
(один режим за процесс), но логически счётчик должен жить НА владельце-синглтоне DHM, не в
TOPK-инстансе. Активно лишь при `dhm_lambda>0`.
**why:** амортизация пересчёта привязана к глобальному счётчику вызовов get_impl, а не к
числу владельческих recompute → при смешанных режимах "раз в N" считается неверно.
**suggestion:** перенести counter в `DynamicHeuristicMatrix` (инкремент при владельческом
recompute) либо сделать членом и сбрасывать. Перепроверить, что в чистом BACKGROUND seed
никогда не доходит до counter (доходит только worker) — тогда формально баг лишь в mixed-run.

### [MEDIUM] LNS P95_SUM: `cur_score` (pair_contribution=raw d) рассогласован с применяемыми дельтами (contrib=d−thr) → принимаются «ухудшающие» ходы
`lns_scheduler.cpp:95` vs `:1374-1377` и `:1390-1393`. `pair_contribution(d)` для P95_SUM
возвращает СЫРОЕ `d` (если `d>thr`), а `obj_delta_swap`/`obj_delta_repl` считают вклад как
`contrib(d)=d−thr`. `cur_score` поддерживается через `pair_contribution` (add/remove,
recompute_cur_score), а в lns_loop принятие хода и инкремент `cur_score += best_delta`
используют `obj_delta_*` (d−thr-базис). Две несовместимые метрики на одном `cur_score`:
после первого же P95-хода `cur_score` дрейфует. `recompute_cur_score()` (`:99`, на смене p95)
пере-считывает в raw-базисе, но дельты внутри pass'а — в (d−thr)-базисе. Срабатывает при
`LORR_LNS_OBJECTIVE=2` (default 0).
**why:** mismatch базисов → `best_delta<0` (в d−thr) может соответствовать росту raw-суммы
→ acceptance-критерий и финальный score некорректны для P95_SUM.
**suggestion:** привести `pair_contribution` к тому же базису, что `obj_delta_*` (вернуть
`d>thr ? d−thr : 0`), ИЛИ наоборот. Параллельный путь (`lns_loop_parallel`,
`recompute_local_score` `:711`) использует raw `d` для P95 — там тот же конфликт, синхронизировать.
То же в LNS2 SINGLE (`lns2_scheduler.cpp` `single_score_contribution` P95 → 0 default-branch
vs `delta_repl/swap` P95 → d−thr): `cur_score` для P95 пересчитывается `compute_objective()`
каждый pass (`:985-989`), но внутри pass инкрементится approx `d_new−d_cur` (`:1119`) — тоже
несогласованно (mitigated by per-pass recompute, риск ниже).

### [MEDIUM] LNS destroy_repair revert может НЕ восстановить исходное назначение (silent drop задачи)
`lns_scheduler.cpp:1145-1156`. При revert: сначала снимаются ВСЕ `snap_robots` с
текущих desires, затем восстанавливается `snap_desires_save[i]`, НО под условием
`if (task_to_robot[t_old] != kNoRobot) continue;` (`:1153`). Если задача `t_old` после
destroy/repair оказалась назначена ДРУГОМУ роботу (Hungarian repair мог отдать её
другому snap-роботу, который НЕ был снят, т.к. снимаются только `snap_robots` с
`desires!=kNoTask` — а если repair дал ему dummy, он уже kNoTask)... сценарий узкий, но
`continue` молча оставляет `snap_robots[i]` БЕЗ задачи, хотя before-DR у него была. Т.к.
revert вызывается только при НЕ-улучшении, итоговый score «не хуже», но кол-во assigned
может УПАСТЬ → меньше задач в этом тике. Активно лишь при `LORR_LNS_DESTROY_MAX_ITERS>0`
(default 0). Уверенность средняя — нужен trace на реальном кейсе.
**why:** revert не атомарен относительно candidate_tasks=snap_tasks; при K≥2 Hungarian-
permutation внутри snap-домена обычно безопасна (комментарий `:1096-1098`), но safety-`continue`
при коллизии теряет назначение вместо форс-восстановления.
**suggestion:** revert должен ГАРАНТИРОВАННО вернуть snapshot: снять всё в snap-домене
(robots И tasks), потом восстановить точные пары `(snap_robots[i], snap_desires_save[i])`
без условных `continue` (snap_tasks ⊆ snap-домен по построению → коллизий быть не должно;
если есть — это инвариант-баг, надо ASSERT, не молчать).

### [LOW] `solve_topk_hungarian` step-4 fallback и step-3 могут оставить `task_to_robot` несогласованным после lookahead restore (только косметика, инстанс сбрасывается)
`topk_hungarian_greedy_scheduler.cpp:900-905`. После `desires[r]=robots[r].task_id` для
lookahead_pool, `task_to_robot[grabbed_t]` остаётся `=r`, но `desires[r]!=grabbed_t` →
инвариант `task_to_robot[desires[r]]==r` нарушен для пары (r, grabbed_t). `validate()`
(`:881`) вызывается ДО этого restore, поэтому ASSERT не ловит. Инстанс уничтожается после
get_impl → не влияет на следующий тик. Косметика + потенциальная ловушка для будущего кода,
который захочет читать `task_to_robot` после solve.
**why:** restore-петля не чистит `task_to_robot[grabbed]`.
**suggestion:** в restore-петле перед `desires[r]=...` делать `task_to_robot[old_desire]=kNoRobot`
если `old_desire!=robots[r].task_id`.

---

## PERFORMANCE

### [MEDIUM] `task_to_robot`/`task_metric`/`task_target` растут до max-живого-task_id и пересоздаются каждый тик (свежий инстанс) — O(max_task_id) на тик на больших картах
Все шедулеры, напр. `topk_hungarian_greedy_scheduler.cpp:567-602`, `greedy_scheduler.cpp:266-307`.
`task_id` монотонен (`TaskManager.cpp:199`); на fulfill-B (≈20k finished за 10k тиков) /
iron живой max task_id → десятки тысяч. Инстанс шедулера СВЕЖИЙ на каждый вызов
(`scheduler.hpp:14-18`, `make_scheduler`), поэтому `task_metric/task_target/task_to_robot`
начинаются пустыми и re-grow через `resize(t+1, …)` до max_task_id КАЖДЫЙ тик. В BACKGROUND
worker зовёт get() непрерывно → ещё чаще. Аллокация+zero ~50-90k×(4..8B) = сотни КБ/вызов
+ кэш-промахи при разреженном доступе (живых задач ≪ max_id).
**why:** sized-by-id вместо sized-by-count; fresh-instance убивает межтиковое
переиспользование буферов.
**suggestion:** маппить task_id→компактный индекс (0..|free_tasks|) через `unordered_map`
или dense-remap раз за update, хранить метрики по компактному индексу. Либо разрешить
шедулеру переиспользовать буферы между вызовами (instance-reuse для метрик-кэшей, при этом
сбрасывая per-tick state) — но это противоречит текущему «fresh instance» контракту, нужен
аккуратный рефактор. Перф-выигрыш растёт с throughput (именно на fulfill/iron — целевые карты).

### [MEDIUM] `prepare_robots_and_task_pool` строит `roll` (N×State) + полный обход task_pool КАЖДЫЙ вызов шедулера; в BACKGROUND это per-worker-iteration на снапшоте
`scheduler_dispatch.cpp:204-291`. Каждый вызов: `roll` размером N (10k на fulfill/iron) с
`planning_state`+`clamp` на агента, `fill_robots_from_roll`, затем `build_straple_task_pool`
(полный обход `env->task_pool`), затем ВТОРОЙ полный обход агентов для reconciliation
(`:239-277`). В BACKGROUND worker крутит это в цикле без TL → доминирующая стоимость, если
сам матчинг дёшев (n<threshold). На больших картах два O(N) прохода + O(|task_pool|).
**why:** вся подготовка повторяется каждую итерацию воркера, хотя env-снапшот меняется
инкрементально (несколько финишей/появлений за тик).
**suggestion:** в BACKGROUND кэшировать `roll`/robots между итерациями воркера и
обновлять только дельту (агенты, сменившие state); вынести reconciliation в один проход
с build_straple_task_pool. Замерить долю prepare в `solve_ms` (метрик нет — добавить таймер).

### [LOW] `solve_topk_hungarian`: `task_to_col` и `cost` аллоцируются на каждый Hungarian-solve; `seen_tasks` unordered_set в hot-build
`topk_hungarian_greedy_scheduler.cpp:702-745`. `task_to_col` size = `task_to_robot.size()`
(=max_task_id+1, см. выше) — заполняется `numeric_limits::max()` целиком, хотя реально
используется `m_prime` колонок. `seen_tasks` (unordered_set) на построении union top-K —
хеш-аллокации в горячем пути. Hungarian-режим только n<2000 (мелкие карты, max_id меньше),
поэтому влияние ограниченное, но на rand-A (N=1500, k=100 → union до 150k вставок) заметно.
**why:** dense-vector по id + хеш-сет вместо compact-remap.
**suggestion:** `task_to_col` размером `m_prime` через локальный remap; `seen_tasks` →
отсортировать кандидатов или `std::vector<char>` маркер по компактному индексу.

### [LOW] Congestion-greedy: `path_zones_between` вызывает `pos_to_zone` пошагово (per-cell) + `std::vector tmp` аллокация на каждый (r,t) в `get_congestion_penalty` и `stamp_path`
`congestion_greedy_scheduler.cpp:103-113, 138-140, 172-174`. Линейная интерполяция
прохода с `pos_to_zone` на КАЖДОМ шаге (max(|dr|,|dc|) итераций), `tmp` vector
аллоцируется заново в `get_congestion_penalty` (зовётся в heap-revalidation цикле solve —
потенциально O(pushes·path_len)) и в `stamp_path`. На больших картах путь длинный →
дорого. CONGESTION_GREEDY не во флагмане, но это reference-impl для «congestion-aware на
больших картах» (todo §главный апсайд) — стоит ускорить перед сабмитом.
**why:** per-cell zone-walk + per-call alloc в горячем revalidation-цикле.
**suggestion:** прединкрементировать только при смене зоны (уже частично), reuse `tmp`
буфер (member, clear не free), либо считать пройденные зоны через шаг zone_size (а не 1).

---

## FEATURES / IDEAS (throughput)

### [MEDIUM] Anytime-обрыв Hungarian теряет глобальность ровно там, где Hungarian полезен (rand-A/room/maze) — добивка greedy искажает min-sum
`topk_hungarian_greedy_scheduler.cpp:632-639, 758-808`. JV прерывается на границе строки
по TL; строки i..n идут в greedy-fallback. На cold-start (все агенты free, N=1500 rand-A) JV
O(n²·m') может не успеть в половину sync-бюджета → большая доля назначений фактически greedy,
а не оптимальный матчинг. Это объясняет известную регрессию #14 rand-A/room-A vs HUN.
**suggestion:** (а) поднять долю бюджета под Hungarian (сейчас DHM ест треть остатка ДО
solve, `:248-250`); (б) кэшировать `u/v`-потенциалы между тиками как warm-start JV (на
стабильном наборе кандидатов матрица меняется мало) — даст почти-инкрементальный Hungarian
и снимет cold-start цену; (в) для n чуть выше threshold пробовать zone-decomposed Hungarian
(todo §3) вместо чистого greedy.

### [MEDIUM] `source_weight=5` для greedy-режима больших карт (orz/fulfill/iron) — против исторического оптимума
`config.hpp:1619` + `improve.md:90-95` (w=2 лучше на orz/fulfill-C/room/maze; w=1 на
fulfill-A/B). Флагман форсит sw=5 ВЕЗДЕ, а именно большие карты идут через `solve_greedy_heap`
(`:876-879`), где sw напрямую правит порядок. Известно (todo §4 "дёшево, A/B"), но не закрыто:
стоит ввести отдельный `greedy_source_weight` для fallback-ветки (≠ Hungarian-ветка),
default тот же → reversible. Гейт по типу карты запрещён, но РЕЖИМНОЕ разделение
(Hungarian-ветка sw=5 / heap-ветка sw=1) — это один scheduler-класс с двумя cost-режимами,
не диспатч по map_type.
**why:** sw — это режимный параметр (improve.md «меняет режим, не интерполирует»); единое
значение проигрывает на обеих группах.
**suggestion:** добавить `TopkHungarianGreedyConfig::greedy_source_weight` (default = source_weight
→ байт-в-байт), использовать в `get_dist` когда `solve_greedy_heap`-режим. A/B {1,2,5} на orz+fulfill.

### [LOW] Greedy heap fallback не учитывает task_metric-хвост при тай-брейке — близкие задачи с длинным dropoff-плечом предпочитаются коротким
`*_scheduler.cpp get_dist`: `dist = sw·hm(r→wp0) + task_metric[t]`. На warehouse задача =
pickup→dropoff; `task_metric` (Σ wp_i→wp_{i+1}) добавляется линейно. Но при sw=5 первый
сегмент доминирует, и робот хватает близкий pickup с далёким dropoff вместо чуть дальнего
pickup с близким dropoff (меньшее суммарное время до ОСВОБОЖДЕНИЯ → выше throughput).
**suggestion:** эксперимент: для greedy-режима больших карт взвесить `task_metric` сильнее
(или sw=1, что то же относительно). Связано с предыдущим пунктом.

---

## RISKS / TECH DEBT

### [LOW] `kUnreachablePenalty=1e6` может быть МЕНЬШЕ реального dist на больших картах (orz/iron HM до миллионов) → «нет задачи» дешевле реальной задачи
`*_scheduler.cpp` (все), напр. `greedy_scheduler.cpp:35`, `topk:37`. Penalty за `t==kNoTask`
= 1'000'000. На iron/orz `hm` (клеток миллионы) × `source_weight` легко > 1e6. Тогда в
heap/Hungarian «оставить робота без задачи» (penalty 1e6) дешевле, чем дальняя реальная
задача (dist>1e6) → робот может остаться БЕЗ задачи, хотя задача есть. В greedy-heap это
менее критично (heap всё равно раздаёт по возрастанию реальных dist, penalty не в heap), НО
в Hungarian `kNoTask`-штраф напрямую конкурирует с реальными cost'ами через cur_score, а в
LNS `pair_contribution(kUnreachablePenalty)` задаёт «стоимость пустоты». При dist>1e6 LNS
будет считать назначение ХУЖЕ пустоты → может оставить незаназначенным.
**why:** магическая константа не масштабируется к диаметру карты; на больших HM пробивается.
**suggestion:** сделать penalty = функция от max-возможного dist (напр. `2·UINT32_MAX`-clamp
или `kUnreachablePenalty = большой относительно clamp'а`). Сейчас clamp реальных dist =
UINT32_MAX (≈4.3e9) ≫ 1e6 → реальная дальняя задача в greedy-heap всё равно обрабатывается,
но проверить LNS/Hungarian acceptance на orz (где это решает, назначать ли дальнюю задачу).

### [LOW] BACKGROUND apply: задача, которую worker назначил, но которую main-thread за это время «открыл» у ДРУГОГО владельца — about-to-open guard ловит по Manhattan, но guard=0 default → при reassign=ON возможны "task opened by other" ошибки
`scheduler_dispatch.cpp:587-634`. `bg_reassign_guard` default (config) и его влияние:
при `reassign_active && guard>0` не двигаем почти-открытые. Но guard основан на Manhattan по
ЖИВЫМ позициям на момент apply, а validate в main-thread происходит ПОЗЖЕ (после
нескольких simulator.move). Известный механизм (todo §E), guard=6 в combined-track config.
Риск: на S-track (reassign=0 по todo §1) не активно; при будущем включении reassign на больших
картах — проверить, что guard достаточен (lag-errors). Не баг, но хрупкое место с реальным
риском регрессии при смене дефолтов.
**suggestion:** добавить метрику counters "reassign applied / reassign rejected by validate"
в SchedulerDispatchMetrics для наблюдаемости перед включением reassign дефолтом.
