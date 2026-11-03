# Refactor audit — planner/msepibtx

Область: `solution/src/planner/msepibtx/` (34 файла). Все идеи верифицированы по
коду (открыто тело каждой функции; cross-refs проверены grep'ом по дереву).
Категории: дублирование, мёртвый код, устаревшие комменты, magic-числа,
const-correctness. Сортировка внутри файла: по убыванию impact, затем по
возрастанию risk.

Замечания о НЕ-идеях (проверено и отвергнуто, чтобы не плодить ложные):
- `std::cerr` в `log_opsel_stats_if_enabled` (msepibtx.cpp:57, msepibtx_tick.cpp:53)
  — это НЕ raw-debug, а env-gated (`LORR_STRAPLE_OP_SELECT_STATS`) structured-stats
  эмиттер. `plan_stats.cpp` эмитит так же (`std::cerr`/`std::fprintf`, строки
  174/255/327). Конвертация в `DEBUG_LOG` сменила бы env-gate на compile-gate и
  разошлась бы с конвенцией всего epibt-семейства. Оставить как есть.
- `#ifdef`-ов / `#define`-констант в области нет. `MAX_TIMESTEP` уже constexpr (вне области).
- `available_operation_depth` в MSEPIBTX-семействе всегда `-1` (реальные значения
  присваивает только `epibtx.cpp`), поэтому `get_operation_depth(d) > available_operation_depth`
  фактически no-op во всех msepibtx-файлах. Но это поле/проверка унаследованы 1-в-1 из
  EPIBTX-порта и безвредны (всегда false → ветка не срабатывает). Трогать рискованно
  (меняет hot-path во всех solverّ; копи-точность порта важнее). НЕ предлагаю.

---

## Дедупликация тела solve() во всех PMSEPIBTX_LNS-обёртках

Files: solution/src/planner/msepibtx/pmsepibtx_lns.cpp:16-88, pmsepibtx_lns2.cpp:14-86, pmsepibtx_lns4.cpp:14-108, pmsepibtx_lns5.cpp:15-142, pmsepibtx_lns6.cpp:15-162, pmsepibtx_lns8.cpp:16-201

Category: dedup

Impact: high

Effort: M

Risk: medium

Rationale: Структура `struct ThreadResult { score; action_horizon; desires; finished; }`
определена ИДЕНТИЧНО в 7 файлах (pmsepibtx_lns, _lns2, _lns3, _lns4, _lns5, _lns6, _lns8 —
подтверждено grep'ом `struct ThreadResult`). Хвост каждого `solve()` (выбор победителя
по max score + fallback `assign(... WAIT) + best_desires = initial_desires` при
`!any_finished`) — копипаста ~20 строк × 6 файлов. Тело launch-лямбды
(`Robots local_robots(size); for copy robots[ri]; solver.solve(seed); out = {score,
horizon, desires, finished}`) повторяется в _lns, _lns2, _lns4 дословно. Плюс два
getter'а (`get_desires`/`get_action_horizon`, по 3 строки `return best_*;`) скопированы
во ВСЕ 9 pmsepibtx-файлов. Итого ~150-200 строк чистого копипаста. `pmsepibtx_lns3.cpp:25`
уже доказал, что паттерн выносится — там есть `run_solver<Solver>()` шаблон, а
`pmsepibtx_lns6/_lns8` имеют `pick_best_thread_idx()`. То есть половина файлов уже
изобрела по куску общего хелпера независимо.

How: Создать `pmsepibtx_portfolio.hpp` (header-only, в namespace `straple::pmsepibtx_detail`)
с: (1) `struct ThreadResult`; (2) `template<class Solver, class Configure> void
run_one_thread(const Robots&, TimePoint, const std::vector<uint32_t>&, uint32_t,
uint64_t seed, Configure&&, ThreadResult&)` — клон Robots + ctor + configure-hook
(для `set_neighborhood_size`) + solve + сбор результата; (3) `uint32_t
pick_best_thread_idx(const std::vector<ThreadResult>&)` (взять из _lns6/_lns8);
(4) `void apply_winner_or_fallback(...)` для финального копирования/fallback.
Простые однофазные обёртки (_lns, _lns2, _lns4) ужмутся до launch_threads + 3 вызова
хелпера. Не трогать _lns7/_lns9 (у них принципиально другой per-step master loop с
clone_state). Изменение чисто механическое (поведение бит-в-бит), но затрагивает
много файлов — отсюда medium risk; верификация только через run_remote build.

## Дедупликация opsel-stats эмиттера (msepibtx + msepibtx_tick)

Files: solution/src/planner/msepibtx/msepibtx.cpp:26-68, solution/src/planner/msepibtx/msepibtx_tick.cpp:22-64

Category: dedup

Impact: high

Effort: S

Risk: low

Rationale: Анонимные `opsel_stats_enabled()` (static-cached getenv) и
`log_opsel_stats_if_enabled(considered, accepted, multi_skip)` (с static
`cum_*`-аккумуляторами и форматом `[straple_opsel_stats] planner=...`) скопированы
байт-в-байт в обоих файлах — отличается ТОЛЬКО строковый литерал планера
("MSEPIBTX" vs "MSEPIBTX_TICK"). ~43 строки дубля. Более того, grep `opsel_stats_enabled`
показал, что та же пара живёт ещё в epibt.cpp, pepibtx.cpp, epibtx.cpp, epibtx_tick.cpp
— т.е. 6 копий по проекту. В рамках этой области устранимы 2 копии немедленно, и
хелпер станет точкой для будущей кросс-областной чистки.

How: Вынести в общий хелпер `planner/epibt/opsel_stats.hpp` (рядом с plan_stats.hpp):
`bool opsel_stats_enabled()` + `void log_opsel_stats(const char* planner_name,
uint64_t considered, uint64_t accepted, uint64_t multi_skip)`. cum-аккумуляторы
сделать function-local `static` (как сейчас) — поведение сохранится. Оба msepibtx-файла
заменяют свой анонимный namespace на `#include` + вызов с literal-именем. Риск низкий:
код вне hot-path (раз на solve), env-gated, поведение идентично.

## Устаревшие комментарии про anti_tail_phase в LNS_ALLSTEPS / PMSEPIBTX_LNS9

Files: solution/src/planner/msepibtx/msepibtx_lns_allsteps.hpp:27-46, solution/src/planner/msepibtx/msepibtx_lns_allsteps.hpp:107, solution/src/planner/msepibtx/pmsepibtx_lns9.hpp:33-45, solution/src/environment/info.hpp:119

Category: comment

Impact: medium

Effort: S

Risk: low

Rationale: Источник истины — код (refactoring_patterns §7). Комментарии описывают
несуществующий API: grep `anti_tail_phase` по ВСЕМУ дереву даёт 0 определений/вызовов
в коде — только эти комментарии. msepibtx_lns_allsteps.hpp:41-46 утверждает «`run_anti_tail_phase(step)`
— точная инверсия run_tail_phase... См. msepibtx.cpp::run_anti_tail_phase» — такой функции
НЕТ. Реальная реализация — `rewind_to()` (full-reset reservation-таблиц + re-add всех
агентов), и сам .cpp:14 это подтверждает («Альтернатива anti_tail_phase'у»). Аналогично
pmsepibtx_lns9.hpp:33-45 и info.hpp:119 ссылаются на rewind/replay через `run_anti_tail_phase`.
Плюс msepibtx_lns_allsteps.hpp:107 упоминает `clone_state_from_allsteps` — такого метода
тоже нет (grep = 0; PMSEPIBTX_LNS9 использует базовый `clone_state_from`). Читатель,
доверившись комментарию, будет искать несуществующую инверсионную функцию.

How: В msepibtx_lns_allsteps.hpp переписать блок про rewind (строки 27-46): описать
фактический механизм `rewind_to` (полный сброс used_pos/used_edge/agent_horizon +
prepare_step(target) + re-add по `order`) и `replay_forward_to` (последовательные
run_tail_phase). Убрать ссылку на `clone_state_from_allsteps` в строке 107 (заменить на
`clone_state_from`). В pmsepibtx_lns9.hpp:33-45 заменить «run_anti_tail_phase» на
«rewind_to (full reset + re-add)». В info.hpp:119 — то же (info.hpp вне области, но это
один и тот же устаревший термин; отметить как смежную правку).

## Дедупликация order / robot_power инициализации (msepibtx ↔ msepibtx_tick)

Files: solution/src/planner/msepibtx/msepibtx.cpp:605-633, solution/src/planner/msepibtx/msepibtx_tick.cpp:532-560

Category: dedup

Impact: medium

Effort: M

Risk: medium

Rationale: Первый блок `init_used_pos_edge_and_order` (построение `order` по priority,
вычисление `robot_power[r] = ((max_weight - weight[r]) / max_weight)^2` с занулением
для disabled, финальная пересортировка order по power) — `diff` показал БАЙТ-В-БАЙТ
идентичность между MSEPIBTX и MSEPIBTX_TICK (отличается только строка сигнатуры
функции). ~28 строк точного дубля нетривиальной логики приоритезации. Если формула
power поменяется в одном — второй молча разойдётся (классический источник
рассинхрона между tick и non-tick вариантами).

How: Вынести в свободную функцию в общем заголовке epibt-семейства, напр.
`planner/epibt/priority_order.hpp`:
`void build_priority_order(const Robots&, std::vector<uint32_t>& order,
std::vector<double>& robot_power)`. Оба класса вызывают её в начале
`init_used_pos_edge_and_order`. Hot-path только в ctor (раз на solve), но затрагивает
обе reservation-модели — medium risk, нужен build через run_remote. Альтернатива
меньшего риска: вынести как `protected static` метод общей базы, если таковая
появится; пока классы независимы — свободная функция.

## Дедупликация try_build / repair_multi / rollback в LNS-вариантах

Files: solution/src/planner/msepibtx/msepibtx_lns2.cpp:126-366, solution/src/planner/msepibtx/msepibtx_lns3.cpp:122-255, solution/src/planner/msepibtx/msepibtx_lns_allsteps.cpp:134-334

Category: dedup

Impact: medium

Effort: L

Risk: high

Rationale: `try_build_lns2` (lns2:126), `try_build_post` (lns3:122) и `try_build_at`
(allsteps:134, multi_mode-ветка) реализуют один и тот же destroy/repair-обход с
visited-protocol'ом, multi-mode early-ACCEPT (без consider) и cascade-skip
(`agent_active_step[to_r] != step`). `repair_multi_agents` (lns2:239),
`repair_multi_agents_post` (lns3:158), `repair_multi_agents_at` (allsteps:236) —
почти дословный pick-K → atomic-destroy → sequential-repair → two-phase-rollback,
включая идентичную лямбду `rollback_to_old` (снять все новые окна → восстановить
desired → add все старые) и `reset_in_current_iter`. `struct MultiDestroyEntry
{ robot_id; old_desired; }` определён ТРИЖДЫ (lns2.hpp:105, lns3.hpp:55,
allsteps.hpp:76 — подтверждено grep). lns3.cpp:226 сам ссылается «см. comment в
msepibtx_lns2.cpp::repair_multi_agents» — авторы знают про дубль. Суммарно
~200+ строк дублирующейся тонкой логики (atomicity/rollback), где расхождение
= скрытый баг рассинхрона score/reservation.

How: Вынести `MultiDestroyEntry` в общий заголовок (напр. в msepibtx.hpp или
новый `msepibtx_lns_common.hpp`). Сложнее — общий `repair_multi_agents`:
параметризовать step и repair-функтором (`try_build_*` различаются деталями
cascade), напр. как `protected` метод базы MSEPIBTX, принимающий `pick`-callback,
`try_repair`-callback и `step`. Risk HIGH: это hot-path LNS-логики с тонкой
атомарностью отката; рефактор требует аккуратной верификации эквивалентности и
прогона бенча (locally compile запрещён). Делать осторожно, под отдельную итерацию,
начиная с дешёвого шага — дедупликации только `MultiDestroyEntry` (S, low risk),
затем уже общий repair.

## Дедупликация derive_seed splitmix-хелперов в портфолио-обёртках

Files: solution/src/planner/msepibtx/pmsepibtx_lns5.cpp:37-44, solution/src/planner/msepibtx/pmsepibtx_lns6.cpp:35-42, solution/src/planner/msepibtx/pmsepibtx_lns8.cpp:25-32, solution/src/planner/msepibtx/pmsepibtx_lns7.cpp:17-23, solution/src/planner/msepibtx/pmsepibtx_lns9.cpp:18-24, solution/src/planner/msepibtx/pmsepibtx_lns4.cpp:25-30

Category: dedup

Impact: low

Effort: S

Risk: low

Rationale: Анонимный `pick_k_for_thread(thr)` (`thr%3 → {2,3,1}`) скопирован
дословно в 4 файлах (_lns4, _lns5, _lns6, _lns8 — подтверждено grep). Seed-микшеры
тоже размножены: `derive_seed`/`derive_thread_seed` с splitmix64-константами
(0x9E3779B97F4A7C15 / 0xBF58476D1CE4E5B9 / 0x94D049BB133111EB) определены в 5 файлах
(_lns5,6,7,8,9), причём _lns4 держит ещё и отдельный `splitmix64`. Сигнатуры чуть
расходятся (3-арг vs 2-арг), но ядро одинаковое. Низкий impact (короткие функции,
не hot-path), но это точно дубликаты по §6 refactoring_patterns.

How: Перенести `pick_k_for_thread` и каноничный `splitmix64(uint64_t)` в тот же
`pmsepibtx_portfolio.hpp` из идеи №1. `derive_seed(base, thr, phase)` оставить
тонкой обёрткой над splitmix64, общей для тех, кто использует 3-арг форму. Объединять
с идеей №1 в одном проходе (один общий header для всех portfolio-утилит).

## Magic-thresholds 1e-6 / 1e-9 в consider()/LNS-accept

Files: solution/src/planner/msepibtx/msepibtx_lns.cpp:15, solution/src/planner/msepibtx/msepibtx_lns.cpp:130, solution/src/planner/msepibtx/msepibtx_lns2.cpp:123, solution/src/planner/msepibtx/msepibtx_lns3.cpp:119, solution/src/planner/msepibtx/msepibtx_lns_allsteps.cpp:131, solution/src/planner/msepibtx/msepibtx_tick_lns.cpp:15, solution/src/planner/msepibtx/msepibtx_tick_lns.cpp:144

Category: const

Impact: low

Effort: S

Risk: low

Rationale: Голый литерал `1e-6` (accept-эпсилон в `consider(): old_score - 1e-6 <= cur_score`)
повторён в 5 LNS-файлах; `1e-9` (порог инкремента `lns_iters_accepted`) — в 2. Числа
без имени, разбросаны по копиям consider() — если калибровать accept-tolerance, легко
поправить не везде. Имя сделает смысл явным (это допуск hill-climbing «не хуже»).
Low impact (значения вряд ли часто меняют), но это именованная-константа-вместо-magic.

How: Объявить `constexpr double kLnsAcceptEpsilon = 1e-6;` и
`constexpr double kLnsImprovementEpsilon = 1e-9;` в общем заголовке LNS
(`msepibtx_lns_common.hpp` или рядом с MultiDestroyEntry из идеи №5) в namespace
`straple`. Заменить литералы. Тривиально, low risk.
