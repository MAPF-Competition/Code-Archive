# Improvement audit — scheduler/lns

Область: `solution/src/scheduler/lns/` (`lns_scheduler.{hpp,cpp}`, `lns2_scheduler.{hpp,cpp}`).
Ревью на суть (баги/перф/фичи/риски), не чистота. Все находки верифицированы по коду.

Контекст, важный для severity:
- LNS scheduler default objective = **P95_SUM** (`config.hpp:1658` `objective_kind=2`).
- LNS2 scheduler default = **SINGLE + SOFT_MAKESPAN** (`config.hpp` l2m=0, l2o=5).
- `get_score()`/`cur_score` НЕ читается bridge'ем на выход — это **внутренняя метрика
  acceptance** для LNS-ходов (destroy_repair: `cur_score<old_score`; parallel push/pull:
  `local_score<best.cur_score`). Значит порча `cur_score` влияет на КАЧЕСТВО назначения
  (какие ходы принимаются), а в parallel-режиме и P95 — напрямую на accept/reject.
- Scheduler гоняется либо синхронно (planner-поток), либо на одном BACKGROUND worker-потоке
  (`scheduler_dispatch.cpp` AsyncScheduler, единственный поток, инстанс свежий на вызов) —
  гонок на static persistent-мапах НЕТ (один поток-владелец в любой момент). Не баг.

---

## BUGS / CORRECTNESS

### [HIGH] LNS2 default (SINGLE+SOFT_MAKESPAN): LNS-фаза — полный no-op
- **file:** `lns2_scheduler.cpp:1005-1052` (`delta_repl`/`delta_swap` в `lns_loop_single`),
  плюс `lns2_scheduler.cpp:357-369` (`compute_objective` SINGLE fallthrough),
  плюс `lns2_scheduler.cpp:149-167` (`single_score_contribution`).
- **что:** в `lns_loop_single` оба лямбда-delta (`delta_repl`, `delta_swap`) НЕ имеют ветки
  `case Lns2Objective::SOFT_MAKESPAN` → попадают в `default: return 0`. Acceptance требует
  `delta < best_delta`, а `best_delta` стартует с 0 → **ни один ход никогда не принимается**.
  После первого pass `!any_improvement` → `break`. То есть для дефолтного LNS2
  (SINGLE+SOFT_MAKESPAN) весь LNS local-search вырождается: остаётся только
  warm_start + initial_fill (Hungarian min-sum). Дополнительно `compute_objective()` в SINGLE
  не имеет SOFT_MAKESPAN-ветки → считает **P95-значение** (строки 357-369), а
  `single_score_contribution` для SOFT_MAKESPAN возвращает 0 → `cur_score` дезинформативен.
- **why:** SOFT_MAKESPAN = Σ_r L_r²; в SINGLE mode L_r = d(r,t) (K_r=1), т.е. эквивалент
  SUM_SQ. Но код не отображает это ни в delta, ни в compute_objective. Verified: enum
  `Lns2Objective` (hpp:66-78) содержит SOFT_MAKESPAN=5, config l2o=5 (дефолт), а switch'и его
  не покрывают. Это объясняет, почему «LNS2 SINGLE SOFT_MAKESPAN ~24496 vs LNS 24644» —
  LNS2 по сути Hungarian-initial без рефайнмента.
- **suggestion:** в SINGLE для SOFT_MAKESPAN считать как SUM_SQ: добавить
  `case SOFT_MAKESPAN:` рядом с `SUM_SQ` в обоих delta-лямбдах и в `compute_objective`
  (SINGLE-ветка) + в `single_score_contribution`. Либо явно запретить SOFT_MAKESPAN в SINGLE
  и форсить SUM_SQ. После фикса перемерить дефолт LNS2 (его текущий «победный» результат
  получен с inert LNS).

### [HIGH] P95_SUM: `pair_contribution` (raw d) рассинхронен с obj_delta (d−thr) → порча cur_score
- **file:** `lns_scheduler.cpp:84-96` (`pair_contribution`) vs `lns_scheduler.cpp:1374-1377`
  и `:1390-1393` (`obj_delta_swap`/`obj_delta_repl`); тот же рассинхрон в parallel:
  `:711` (`recompute_local_score`, raw d) vs `:760-765`/`:781-784` (`local_obj_delta_*`, d−thr).
- **что:** для P95_SUM `pair_contribution(d) = (d>thr)?d:0` (полное d), а delta-функции
  считают `contrib(d)=(d>thr)?d−thr:0`. `add/remove/recompute_cur_score` (и parallel
  `recompute_local_score`) живут в конвенции «raw d», а инкрементальные дельты ходов — в
  конвенции «d−thr». В пределах pass'а `recompute_cur_score()` (`:489`) сбрасывает score в
  raw-d, затем ходы добавляют (d−thr)-дельты → cur_score = смесь двух разных функционалов.
- **why:** P95_SUM — **дефолт LNS** (`config.hpp:1658`). В parallel-режиме (документированный
  win-конфиг LNS, threads>1) acceptance push/pull сравнивает `local_score < best.cur_score`
  (`:918`, `:931`, `:957`) → решения о принятии берутся по испорченной величине. В
  sequential-режиме при `destroy_max_iters>0` тот же `cur_score<old_score` (`:1138`).
  Сами per-move accept в loop'е используют корректную `best_delta<0`, поэтому output остаётся
  валидным, но island-сходимость и destroy_repair работают по мусорной метрике.
- **suggestion:** привести к одной конвенции. Проще всего — в `pair_contribution`/
  `recompute_local_score` для P95 тоже использовать `(d>thr)?d−thr:0` (как в delta). Тогда
  raw-d-recompute и delta согласованы, и `cur_score` = Σ(d−thr)+ по хвосту, монотонно
  сравнимо между воркерами.

### [MEDIUM] LNS2 MULTI MAKESPAN: cur_score используется и как «текущий max», и не поддерживается
- **file:** `lns2_scheduler.cpp:214-219` (`multi_score_delta_for_append` MAKESPAN читает
  `cur_score` как текущий max), `:276-282` (`multi_recompute_queue` НЕ обновляет cur_score
  для MAKESPAN), `:1193-1196` (recompute в начале `lns_loop_multi`).
- **что:** для MAKESPAN MULTI `cur_score` трактуется как «текущий максимум L_r». Но:
  (а) `warm_start_multi`/`initial_fill_multi` зовут `multi_append` ДО recompute (`:1195`),
  когда cur_score=0 (из update) → `max(0, L_new−0)=L_new` копится как сумма, а не max;
  (б) внутри `lns_loop_multi` ходы зовут `multi_remove_at`→`multi_recompute_queue`, который
  для MAKESPAN cur_score НЕ трогает, и `multi_append`, который через
  `multi_score_delta_for_append` добавляет `max(0,L_new−cur_score)`. Acceptance ходов —
  `cur_score < snap_score` (`:1335`) → сравнение частично-обновлённых величин.
- **why:** MAKESPAN не tracking-friendly (нужен max-heap/мультисет L_r), а код делает вид, что
  O(1) delta существует. При remove max может только упасть, но cur_score не уменьшается;
  при append берётся max от устаревшего cur_score. → accept/revert MAKESPAN MULTI неверны.
  MAKESPAN не дефолт, поэтому MEDIUM, но при включении (`LORR_LNS2_OBJECTIVE`) поведение
  некорректно.
- **suggestion:** для MAKESPAN держать явный мультисет/счётчик L_r (или просто
  `cur_score = compute_objective()` после каждого принятого хода — дорого, но корректно для
  отладки), либо задокументировать MAKESPAN MULTI как нерабочий и убрать из доступных.

### [LOW] LNS2 SINGLE: cur_score обновляется raw SUM-дельтой при не-SUM objective («approx»)
- **file:** `lns2_scheduler.cpp:1119` и `:1134` (помечено `// approx`).
- **что:** ход выбирается корректной `delta_repl`/`delta_swap` (по objective), но `cur_score`
  инкрементится `d_new−d_cur` (replacement) и `d12+d21−d_cur−d22` (swap) — это SUM-дельта,
  не дельта текущего objective (SUM_SQ/P95/MAKESPAN/SCT).
- **why:** в SINGLE acceptance внутри loop'а = `best_delta<0` (корректно), а `cur_score`
  не читается для accept (нет destroy_repair в LNS2) → влияет только на `stats.score_final`
  (репортинг). Поэтому LOW. Для P95 score_final ещё и в другой конвенции (см. HIGH выше).
- **suggestion:** инкрементить `cur_score += best_delta` (уже посчитанная objective-дельта),
  как сделано в `lns_scheduler.cpp:550`/`:564`. Тривиальный фикс, убирает «approx».

### [LOW] LNS sequential: stale dist в assigned_dist у swap-партнёра в пределах pass'а
- **file:** `lns_scheduler.cpp:563-573` (swap обновляет `assigned_dist[k]` для r, но не для r2);
  аналогично `lns2_scheduler.cpp:1129-1141`.
- **что:** при swap меняется `desires[r2]`, но если r2 присутствует в текущем top-K списке
  на позиции k'≠k, его `assigned_dist[k'].first` остаётся старым. Ранжирование/выбор worst
  в этом pass'е использует устаревший dist для r2.
- **why:** корректность сохранена — `t_cur=desires[r2]` читается свежим при обработке k'
  (`:507`/`:1079`), а task_to_robot/desires консистентны. Это только субоптимальный выбор
  worst-pair (качество поиска), не баг состояния. LOW.
- **suggestion:** при swap обновлять и `assigned_dist` партнёра (найти k' или пометить
  dirty). Эффект на throughput, вероятно, мал — мерить.

---

## PERF

### [MEDIUM] LNS2 MULTI: пересборка `edges` (все рёбра) каждый pass + `candidates` (все free_robots) на каждый worst edge
- **file:** `lns2_scheduler.cpp:1206-1212` (edges каждый pass), `:1259-1267` (candidates на
  каждый worst edge: цикл по всем free_robots + `partial_sort`).
- **что:** на каждом pass'е аллоцируется и заполняется `edges` (Σ|queue[r]| элементов), затем
  для каждого из `take` worst рёбер строится `candidates` размера |free_robots| с
  `partial_sort`. Итог за pass: O(M + take·N·log N) с аллокацией vector внутри inner-loop.
- **why:** N до 10000 (warehouse/iron), passes до max_iters=100000, take=swap_fraction(20).
  Это hot-path solve. Аллокация `candidates` (reserve(free_robots.size())) на КАЖДЫЙ worst
  edge = take аллокаций/pass. MULTI не дефолт, но при экспериментах душит бюджет.
- **suggestion:** вынести буферы `edges`/`candidates` из цикла (reuse, `clear()` вместо
  reallocation); кандидатов брать из заранее построенного per-tail kNN (как dp[r]), а не
  полным проходом по free_robots каждый раз.

### [MEDIUM] Parallel LNS: 30 полных копий desires/task_to_robot (N=robots) на воркер + копия на каждый push
- **file:** `lns_scheduler.cpp:686-687` (per-worker local copy), `:919-920` (push копирует
  оба вектора под мьютексом), `:932-934`/`:958-960` (pull копирует обратно).
- **что:** `lns_loop_parallel` поднимает `config.threads` (дефолт 30) воркеров, каждый держит
  `local_desires`/`local_task_to_robot` размера robots.size(); каждый успешный push копирует
  ОБА вектора в shared best под мьютексом, каждый pull — обратно. Для N=10000 это 30×
  20000-элементных копий в воркерах + копии на каждый accept-pass.
- **why:** на больших N (где LNS и так fallback'ит на greedy-initial) parallel-overhead
  огромен; readme уже фиксирует «#16 PARALLEL дал 6.389 (overhead 30 потоков на быстрых
  reschedule)». Корень — копирование полного состояния, а не дельт.
- **suggestion:** (а) гейтить число потоков по N (parallel только при малом N, где LNS реально
  включается); (б) пушить/пуллить ДЕЛЬТУ (список изменённых (r,t)) вместо полного вектора;
  (в) либо при N≥threshold форсить sequential `lns_loop`. Дёшево и снимает доказанный regress.

### [LOW] LNS sequential replacement: линейный `std::find` по unassigned_tasks на каждый accepted move
- **file:** `lns_scheduler.cpp:554` (и `lns2_scheduler.cpp:1123`).
- **что:** после accept replacement делается `std::find(unassigned_tasks…, best_t)` — O(U).
- **why:** U = |unassigned| может быть тысячи (warehouse: задач ≫ свободных роботов). На
  каждый accepted replacement — линейный проход. LNS гейтится на больших N, поэтому LOW, но
  при росте свободных роботов (reassign-режим) U растёт.
- **suggestion:** держать `task_pos_in_unassigned[t]` (индекс в векторе) для O(1)
  swap-remove, как в типичном LNS pool'е.

---

## FEATURES / IDEAS (throughput)

### [MEDIUM] Look-ahead кандидаты «скоро освободятся» в матрицу LNS (расширение пула)
- **file:** привязка — `lns_scheduler.cpp:402-421` (initial_fill_greedy: только free_robots),
  `update()` `:280-288` (free_robots = роботы без taken-задачи).
- **что:** пул назначения = только свободные роботы; занятые (almost-done) не участвуют. На
  warehouse свободных ~десятки на тысячи задач → матчинг беден. Идея уже есть в
  `readme/todo.md` («Look-ahead scheduling») — здесь конкретная привязка к LNS: добавить в
  `free_robots`/`dp` «виртуальных» кандидатов = занятые роботы с remaining-dist до их текущего
  таргета, со стоимостью `remaining + dist(end_node, task)`, выдавать им next-task в очередь.
- **why:** LNS — anytime, у него есть бюджет на больший пул; расширение домена напрямую
  улучшает min-sum/SCT. Это «расширение известного» (todo.md), новый угол — встроить как
  доп. строки dp с remaining-cost, а не отдельный второй проход.
- **suggestion:** прототип за флагом: top-K занятых по remaining-dist → строки в dp с
  source_node = task_end_node занятого и базовой стоимостью = remaining. Мерить на fulfill/orz.

### [LOW] Congestion-aware dist в LNS через готовый scheduler-DynamicHM
- **file:** `lns_scheduler.cpp:74-81` / `lns2_scheduler.cpp:78-88` (`get_dist` = sw·hm + metric,
  congestion-blind).
- **что:** оба LNS используют чистую `get_hm().get` — те же congestion-слепые метрики, что и
  у флагман-TOPK (см. todo.md «Large-map scheduler dispersion»). В проекте уже есть
  `get_scheduler_dynamic_hm()` (todo.md, реализован, default-off) — подключить `dyn_or_hm()`
  в `get_dist`/`get_dist_from` LNS аналогично TOPK.
- **why:** LNS на больших картах всё равно стартует с greedy-initial (как TOPK heap), значит
  страдает тем же чокпойнт-сгоном. Переиспользование готовой инфраструктуры — дёшево.
- **suggestion:** за флагом `LORR_LNS_DHM_LAMBDA` (default 0 → байт-в-байт), gate
  `*_RANDOM_ONLY`. Это extension известной DHM-линии на LNS.

---

## RISKS / TECH-DEBT

### [MEDIUM] Документация заголовков LNS противоречит дефолтам и поведению
- **file:** `lns_scheduler.hpp:46-47` («SWAP_FRACTION default 70») vs `config.hpp:1655`
  (`swap_fraction=10`); `lns_scheduler.hpp:144` (`source_weight=1` в коде поля, но docstring
  `:45` говорит «default 3»); `lns2_scheduler.hpp:52` («SWAP_FRACTION default 20» — совпадает,
  но `:50` MAX_ITERS и пр. — проверить). Также `lns_scheduler.hpp:158-160` про destroy_repair
  «-0.7%… отключаем», но это лишь часть картины.
- **что:** комментарии-дефолты в hpp разошлись с фактическими `kDefaults`. Источник правды —
  код (`config.hpp`), docstring'и врут (CLAUDE.md: «комментарии могут лгать»).
- **why:** агенты/ревьюеры, читающие hpp, получат неверную модель (например, «P95 не дефолт»,
  хотя дефолт именно P95). Это и привело бы к недооценке severity багов выше.
- **suggestion:** синхронизировать docstring'и hpp с `config.hpp` (sw=1, lns sf=10,
  objective=P95_SUM; lns2 SINGLE+SOFT_MAKESPAN), либо убрать конкретные числа из комментариев
  и сослаться на config.hpp.

### [LOW] Бесшумная порча/неполнота objective при добавлении нового enum-значения
- **file:** `lns2_scheduler.cpp` — множество `switch(objective)` с `default: return 0`
  (`:1025`, `:1049`, `:163`, `:251`, `:1315`).
- **что:** `default: return 0` (а не assert/fail) маскирует именно баг C: новый/непокрытый
  objective молча даёт нулевую дельту/contribution вместо громкого падения.
- **why:** при расширении enum (как было с SOFT_MAKESPAN) код «компилируется и работает», но
  LNS становится no-op без единого сигнала. CLAUDE.md требует «fail loud», а не тихий обход.
- **suggestion:** заменить `default: return 0` на `FAILED_ASSERT(...)` в delta/contribution
  путях (в DEBUG), либо покрыть все enum-значения явно и убрать default. Минимум — для
  SOFT_MAKESPAN (см. баг C).
