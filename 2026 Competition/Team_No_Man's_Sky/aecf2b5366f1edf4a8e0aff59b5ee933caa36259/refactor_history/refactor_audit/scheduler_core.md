# Refactor audit — scheduler core (greedy / hungarian / ssp + dispatch)

Область: `solution/src/scheduler/{greedy,hungarian,ssp}/` + `scheduler_dispatch.cpp`,
`scheduler.hpp`, `scheduler_metrics.hpp`. LNS-схедулеры (`lns/`) — отдельная область,
здесь не покрыты, но многие дубликаты (kUnreachablePenalty, kDummyCost, hungarian_min_sum,
rebuild_dp-цикл) присутствуют и в них — при экстракте хелперов их тоже можно подключить.

Все идеи верифицированы по коду (file:line указаны). Отсортировано по убыванию impact,
затем по возрастанию risk.

---

## Вынести параллельный rebuild_dp(TimePoint) в общий хелпер

Files: greedy/greedy_scheduler.cpp:117-181, greedy/multi_task_greedy_scheduler.cpp:220-277, greedy/congestion_greedy_scheduler.cpp:371-427, hungarian/hungarian_greedy_scheduler.cpp:128-183, hungarian/topk_hungarian_greedy_scheduler.cpp:432-486, ssp/ssp_greedy_scheduler.cpp:118-171

Category: dedup (extract helper)

Impact: high

Effort: M

Risk: medium

Rationale: Тело `rebuild_dp(TimePoint end_time)` повторено в 6 классах ПОЧТИ ПОБАЙТНО
(~55 строк каждое = ~330 строк дублей): `Timer`, `stats.threads_cfg`, расчёт
`rdp_budget_remaining_us`, `order = free_robots` + `std::stable_sort` по
`timestep_updated`, ранний `return` при `n == 0`, шесть атомиков
(`next_index/threads_entered/robots_processed/exit_deadline/exit_no_work/first_lambda_remaining_us`),
work-stealing лямбда в `launch_threads`, и финальная выгрузка атомиков в `stats.rdp_*`.
Различается ТОЛЬКО вызов `rebuild_dp(order[i])` (per-robot) и в какой `Stats`
писать диагностику. Дубль такого размера — главный источник дрейфа: правка work-stealing
или budget-логики в одном файле молча расходится с пятью другими.

How: Вынести в `bridge::detail` (или `straple::scheduler_detail`) свободную функцию-шаблон,
например `parallel_rebuild_rows(free_robots, timestep_updated, threads, end_time, RebuildRowFn, RdpStats&)`,
принимающую callable `void(uint32_t r)` и POD-структуру с полями `rdp_*`+`rebuild_dp_ms`
(она уже идентична во всех `Stats`). Каждый `rebuild_dp(TimePoint)` сводится к одной строке
вызова с лямбдой `[this](uint32_t r){ this->rebuild_dp(r); }`. risk=medium т.к. это hot-path
с потоками и компилировать локально нельзя (только run_remote.sh build) — поведение должно
остаться байт-в-байт (та же очередь, тот же fetch_add-порядок).

---

## Вынести boilerplate get_impl (prepare → update → rebuild_dp → solve → convert)

Files: greedy/greedy_scheduler.cpp:187-208, greedy/multi_task_greedy_scheduler.cpp:36-57, greedy/congestion_greedy_scheduler.cpp:38-59, hungarian/hungarian_greedy_scheduler.cpp:40-61, ssp/ssp_greedy_scheduler.cpp:36-57 (+ topk_hungarian частично, 43-105)

Category: dedup (extract helper)

Impact: high

Effort: M

Risk: medium

Rationale: Пять `get_impl` идентичны строка-в-строку: `prepare_robots_and_task_pool` →
`end_time = get_now() + ms(max(1, tl))` → `update(curr_timestep)` → `rebuild_dp` → `solve`
→ `get_schedule()` → `ASSERT size==num_of_agents` → блок конвертации `schedule[i]` (uint32
kNoTask→-1) в `result.proposed_schedule`. Различается ТОЛЬКО номер ASSERT-кода (217/218/219/222).
Topk добавляет `recompute_congestion` + опц-лог, но хвост-конвертация у него ТОТ ЖЕ.
Особенно блок конвертации `for i: proposed_schedule[i] = (t==kNoTask)?-1:(int)t` (≈6 строк)
повторён 6 раз и тривиально выносится.

How: Минимальный безопасный шаг — вынести только конвертацию `schedule → Result` в
свободную функцию `Result to_result(const std::vector<uint32_t>&, int num_agents)` в
`bridge::detail` (kNoTask сентинел общий). Более полный шаг — CRTP-база или шаблонный
драйвер `run_pipeline(*this, request, assert_code)`, вызывающий `update/rebuild_dp/solve`
через статический полиморфизм; тогда каждый `get_impl` = одна строка. Начать с конвертации
(effort=S, risk=low), драйвер — отдельно.

---

## Единый общий kUnreachablePenalty / kDummyCost вместо копий в каждом TU

Files: greedy/greedy_scheduler.cpp:35, greedy/multi_task_greedy_scheduler.cpp:31, greedy/congestion_greedy_scheduler.cpp:33, hungarian/hungarian_greedy_scheduler.cpp:31,35, hungarian/topk_hungarian_greedy_scheduler.cpp:37,38, ssp/ssp_greedy_scheduler.cpp:31 (+ lns/lns_scheduler.cpp:35,1031,1306, lns/lns2_scheduler.cpp:34,35)

Category: const (dedup magic constants)

Impact: medium

Effort: S

Risk: low

Rationale: `constexpr uint32_t kUnreachablePenalty = 1'000'000;` определён в анонимном
namespace в 6 файлах области (и ещё 2 в lns). `kDummyCost = (int64_t)1<<40` — в 2 файлах
области (и 2 внутри функций lns_scheduler как локальные). Это семантически ОДНА величина
(штраф «робот без задачи» / sentinel cost dummy-ячейки Hungarian), а не случайное совпадение:
все get_dist возвращают её для `t == kNoTask`, все Hungarian-матрицы инициализируют ею dummy.
Если кто-то решит поднять штраф (например из-за переполнения суммы cur_score) — надо помнить
про 8 мест. Единый источник убирает риск рассинхрона и документирует смысл в одном месте.

How: Положить обе в общий заголовок области (например `scheduler/scheduler.hpp` или новый
`scheduler/scheduler_constants.hpp`) в `namespace straple` / `bridge::detail`:
`inline constexpr uint32_t kUnreachablePenalty = 1'000'000;` и
`inline constexpr int64_t kDummyCost = int64_t{1} << 40;`. Снять локальные определения.
Заодно заменить локальные `kDummyCost` внутри функций lns_scheduler.cpp:1031/1306 на общий.

---

## hungarian_min_sum дублируется между двумя Hungarian-схедулерами

Files: hungarian/hungarian_greedy_scheduler.cpp:298-363, hungarian/topk_hungarian_greedy_scheduler.cpp:618-687

Category: dedup (extract helper)

Impact: medium

Effort: M

Risk: medium

Rationale: Реализация Jonker–Volgenant rectangular Hungarian (~60 строк: potentials u/v,
p/way, shortest-augmenting-path, восстановление assign) скопирована в оба класса. Комментарий
в `topk_hungarian_greedy_scheduler.hpp:205-206` это прямо признаёт: «вынесено как локальная
копия; та же реализация JV». Единственное отличие topk-версии — anytime-обрыв: дополнительный
параметр `end_time` и чек `if ((i & 7u)==0u && get_now() >= end_time) break;` в начале строки
(строки 632-639). Hungarian-версия = topk-версия с `end_time = TimePoint::max()`. Дубль
алгоритма с potentials — высокий риск, что фикс корректности (overflow, infeasible-матрица)
внесут в одну копию.

How: Вынести в общий хелпер (`scheduler/hungarian/hungarian_solve.{hpp,cpp}` или
`bridge::detail`) сигнатуру с дефолтным `TimePoint end_time = TimePoint::max()` и встроенным
anytime-чеком — она строго обобщает обе. `HungarianGreedyScheduler` зовёт без аргумента
(тот же эффект, что сейчас). risk=medium: hot-path, нельзя собрать локально; нужно сохранить
точный порядок обновления потенциалов (поведение match-результата чувствительно к tie-break).

---

## Голый std::cerr → DEBUG_LOG в scheduler_dispatch и topk (отладочный вывод)

Files: scheduler_dispatch.cpp:730-733, hungarian/topk_hungarian_greedy_scheduler.cpp:67-91

Category: debug→DEBUG_LOG

Impact: medium

Effort: S

Risk: low

Rationale: `refactoring_patterns.md` §1 требует отладочный вывод гнать через `DEBUG_LOG`
(zero-overhead при `-DLORR_DEBUG=OFF` на submission), а не голым `std::cerr`. Два места:
(1) `scheduler_dispatch.cpp:730` — `[sched_guard]` диагностика занулённых stale-задач
(ограничена первыми 8 через `nullified_total`), это чисто диагностика инварианта, идеальный
кандидат на DEBUG_LOG; в submission-сборке она сейчас остаётся включённой и пишет в stderr.
(2) `topk_hungarian_greedy_scheduler.cpp:67` — большой `[sched]` per-tick лог, УЖЕ гейченный
рукодельным `LORR_SCHED_LOG` env через `std::getenv` + `static bool` (строки 60-64). Это
дублирует механику `LORR_DEBUG`/`DEBUG_LOG`, но через свой флаг и голый cerr. Файл уже
НЕ инклудит `debug_log.hpp` — а `scheduler_dispatch.cpp` инклудит (строка 32) и даже
использует DEBUG_LOG в другом месте (build_straple_task_pool, под `#ifdef LORR_DEBUG`).

How: (1) `scheduler_dispatch.cpp:730` — заменить `std::cerr << ... << "\n"` на
`DEBUG_LOG("[sched_guard] tick=", env->curr_timestep, " agent=", agent_index, ...)`.
(2) topk — оставить env-гейт как есть (это feature-toggle для опт-ин подробного лога, не
просто debug), ИЛИ перевести на DEBUG_LOG если согласны, что подробный per-tick лог нужен
только в debug-сборке. Минимально-консервативно: трогать только (1); (2) задокументировать
как намеренный отдельный toggle. Проверить, не нужен ли `#include <utils/debug_log.hpp>`
в topk (сейчас его нет).

---

## Мёртвый публичный get_score() в 6 scheduler-классах (cur_score никем не читается)

Files: greedy/greedy_scheduler.{hpp:99,cpp:421}, greedy/multi_task_greedy_scheduler.{hpp:102,cpp:433}, greedy/congestion_greedy_scheduler.{hpp:94,cpp:545}, hungarian/hungarian_greedy_scheduler.{hpp:82,cpp:550}, hungarian/topk_hungarian_greedy_scheduler.{hpp:97,cpp:916}, ssp/ssp_greedy_scheduler.{hpp:84,cpp:484}

Category: dead

Impact: low

Effort: S

Risk: low

Rationale: `get_score()` объявлен и определён в 6 scheduler-классах области, но НИ ОДНОГО
вызова на этих типах нет (grep `get_score` по `src/` даёт только planner/executor — это
ДРУГИЕ классы EPIBT/EPIBTX/MSEPIBTX, не `bridge::detail::Scheduler`-наследники). То есть
для greedy/hungarian/ssp/multi/congestion/topk `get_score()` — мёртвый публичный API.
Связанное поле `cur_score` поддерживается в `add`/`remove`/`update` исключительно ради него
(нигде больше не читается — grep `cur_score` даёт только defining-файлы). Дополнительно:
инициализация `cur_score = 0; for (free_robots) cur_score += get_dist(r, kNoTask);`
(greedy_scheduler.cpp:312-315 и аналоги в 4 других update) — это O(free_robots)-цикл, который
просто вычисляет `free_robots.size() * kUnreachablePenalty`, поскольку `get_dist(r, kNoTask)`
безусловно возвращает константу `kUnreachablePenalty` (первая строка каждого get_dist). Цикл
бесполезен, кроме как для мёртвого get_score.

How: Минимально-безопасно — удалить публичные `get_score()` (объявление+определение) в этих
6 классах (lns-схедулеры НЕ трогать — там может быть свой потребитель в области lns). Полнее —
заодно убрать поле `cur_score` и его поддержку в `add/remove/update` + бесполезный
init-цикл (даёт реальное упрощение `add/remove` до одной операции присваивания). Перед удалением
поля прогнать grep ещё раз. risk=low (внешних потребителей в дереве нет), но т.к. трогает
hot-path `add/remove` и нельзя собрать локально — начать с удаления только публичного метода
(совсем безрисково), а снос `cur_score`-учёта вынести отдельным шагом с прогоном через run_remote.

---

## Извлечь дубль-цикл build free_tasks / free_robots / task-cache в update()

Files: greedy/greedy_scheduler.cpp:222-307, greedy/multi_task_greedy_scheduler.cpp:138-196, greedy/congestion_greedy_scheduler.cpp:286-341, hungarian/hungarian_greedy_scheduler.cpp:216-275, hungarian/topk_hungarian_greedy_scheduler.cpp:525-602, ssp/ssp_greedy_scheduler.cpp:196-253

Category: dedup (extract helper)

Impact: medium

Effort: L

Risk: medium

Rationale: Начало `update()` повторяет один и тот же блок во всех 6 классах: (1) цикл по
`task_pool` — `if (task.is_taken) continue; if (agent_assigned != kNoRobot){ освободить владельца }
free_tasks.push_back(t);` (идентичен 1:1); (2) цикл по роботам, разводящий free/fixed по
`task_pool.contains(t) && at(t).is_taken`; (3) task-cache `task_target[t]=targets[0]` +
`task_metric` = сумма `hm(Position(targets[i],0)→targets[i+1])` с uint64-аккумуляцией и
clamp в uint32 (греди/хунгариан/ssp побайтно идентичны; multi и congestion добавляют
end_node / path_zones, topk заменяет get_hm на dyn_or_hm); (4) init `task_to_robot`
(free→kNoRobot, fixed→r). Это десятки строк дублей в каждом update. Различия минимальны и
изолируемы (доп-кэши, источник дистанции).

How: Вынести в общий хелпер `bridge::detail` функции `collect_free_tasks(task_pool, robots, free_tasks)`,
`split_free_fixed_robots(...)` и `compute_task_target_metric(task_pool, free_tasks, task_target, task_metric, DistFn)`,
где `DistFn` = callable для внутреннего сегмента (по умолчанию `get_hm().get`, topk передаёт
`dyn_or_hm`). multi/congestion после общего вызова досчитывают свои end_node/path_zones.
risk=medium и effort=L: это hot-path (каждый scheduler-tick), много мелких различий, и
байт-в-байт совпадение критично для воспроизводимости результатов. Делать осторожно, по одному
классу, с прогоном. Можно отложить ниже двух главных дублей (rebuild_dp/get_impl).

---

## task_still_free лямбда и fallback-цикл solve() дублируются

Files: greedy/greedy_scheduler.cpp:342-353,395-408, greedy/multi_task_greedy_scheduler.cpp:292-306,395-408, greedy/congestion_greedy_scheduler.cpp:444-455,509-523, hungarian/hungarian_greedy_scheduler.cpp:459-470,526-539, hungarian/topk_hungarian_greedy_scheduler.cpp:815-823,883-893, ssp/ssp_greedy_scheduler.cpp:413-418,466-473

Category: dedup (extract helper)

Impact: low

Effort: M

Risk: medium

Rationale: Два мелких паттерна повторены в каждом solve: (а) лямбда `task_still_free(task_id)`
— проверка `used_task[task_id]` + `task_pool.contains` + `agent_assigned == kNoRobot`
(в congestion/topk/hungarian вариации с доп. `task_to_robot != kNoRobot`); (б) финальный
fallback-цикл «раздать оставшиеся free_tasks роботам с desires==kNoTask» через
`it = free_tasks.begin(); while (task_to_robot[*it]!=kNoRobot) ++it;` — почти 1:1 во всех
шести (topk добавляет skip lookahead-роботов, congestion добавляет stamp_path). Дубль
небольшой по строкам, но логика инвариантов («что значит задача свободна») размазана.

How: Вынести `task_still_free` как приватный метод/свободную функцию, принимающую
`task_pool, used_task, task_to_robot` (вариант с/без проверки task_to_robot — флагом).
Fallback-цикл сложнее обобщить из-за per-class хвостов (stamp_path/lookahead) — можно вынести
ядро итерации, оставив хвост в callable. risk=medium (hot-path solve, нельзя собрать локально).
Низкий impact — стоит делать только попутно с экстрактом update()/get_impl, не самостоятельно.
