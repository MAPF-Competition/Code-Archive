# Improvement audit — область `utils` (`solution/src/utils/`)

Ревью на СУТЬ (баги/корректность/перф/throughput-фичи/риски), НЕ стиль/dead-code
(их покрывает `refactor_history/refactor_audit/utils.md`). Каждая находка
верифицирована по коду (открыто тело, прослежены вызовы грепом по `solution/src`).

Просмотрены целиком: `config.{hpp,cpp}`, `matrix.hpp`, `randomizer.{hpp,cpp}`,
`time.{hpp,cpp}`, `tools.{hpp,cpp}`, `dsu.{hpp,cpp}`, `assert.{hpp,cpp}`,
`log.hpp`, `debug_log.hpp`, `head_conflict_guard.hpp`, `head_on_f_deadlock.hpp`.

Контекст: флагман (kDefaults) = `EPIBTX_LNS` planner, STEP mode, scheduler
TOPK_HUNGARIAN_GREEDY BACKGROUND+reassign. Сортировка внутри секций: severity desc.

---

## BUG / CORRECTNESS

### [medium] `Randomizer::get(left,right)` конструирует `uniform_int_distribution` на каждый вызов — в LNS hot-loop
- **Category:** perf (с привкусом design-smell), но влияет на throughput флагмана.
- **Files:** `solution/src/utils/randomizer.cpp:18-22`; горячие вызовы:
  `solution/src/planner/epibtx/epibtx_lns.cpp:261`,
  `solution/src/planner/epibt/epibt_lns.cpp:113`,
  `solution/src/planner/epibtx/epibtx_micro_lns.cpp:142`,
  `solution/src/planner/epibtx/pepibtx_lns2.cpp:506`.
- **Описание:** `int64_t Randomizer::get(int64_t left, int64_t right)` создаёт
  локальный `std::uniform_int_distribution<int64_t> distrib(left, right)` КАЖДЫЙ
  вызов. В `EPIBTX_LNS::parallel_solve` (флагман) этот вызов стоит в `while`-цикле
  `lns_step < robots.size() * 10` → до `10·N` итераций за один solve. На dense/rand
  (N до 1500) и warehouse — десятки тысяч конструкций distribution-объекта за тик,
  плюс `get_now()` per-iteration.
- **Why (по коду):** `epibtx_lns.cpp:260-268` — тело цикла на каждой итерации зовёт
  `rnd.get(0, robots.size()-1)`; диапазон `[0, N-1]` фиксирован на весь solve, но
  distribution пересоздаётся. `uniform_int_distribution` сам по себе дёшев, но это
  лишняя работа в самом горячем месте anytime-LNS, где счёт идёт на «сколько
  try_build успеем за бюджет» — каждая сэкономленная нс = больше LNS-итераций =
  лучше план. Это прямой throughput-рычаг флагмана.
- **Suggestion:** добавить `Randomizer::get_below(uint64_t n)` через Lemire's
  bounded-multiply (`__uint128_t`-reduction) ИЛИ кэшировать диапазон. Минимально —
  заменить в hot-loop'ах `rnd.get(0, N-1)` на `rnd.get() % N` (один `% `вместо
  distribution; для перемешивания агентов bias от modulo пренебрежим). Замерить
  lns_steps/solve до/после (есть `get_lns_steps()`), throughput не должен упасть.

### [low] `parse_*_uint_env` молча усекает значения в (UINT32_MAX, LONG_MAX] (расширение известного)
- **Category:** correctness / валидация env.
- **Files:** `solution/src/utils/config.cpp:159-161` (`parse_positive_uint_env`),
  `config.cpp:216-218` (`parse_nonneg_uint_env`).
- **Описание:** `strtol` → `value = static_cast<uint32_t>(parsed)` без range-check
  и без проверки `errno==ERANGE`. `LORR_THREADS=5000000000` пройдёт `parsed > 0` и
  усечётся в мусор без warning.
- **Why:** слой существует РАДИ валидации env; тихое усечение — дыра именно в нём.
  Уже отмечено в `refactor_audit/utils.md` как low — фиксирую тут для полноты с
  тем же выводом (не дублирую effort/how).
- **Suggestion:** после `strtol` проверять `errno != ERANGE && parsed <=
  std::numeric_limits<uint32_t>::max()`, иначе warning+fallback. Лучше в общем
  numeric-helper'е (см. dedup-идею в refactor_audit).

### [low] `head_conflict_guard`: `plannedAction` читает stale `staged_actions.front()` без проверки delay — оверблок задокументирован, но шире чем кажется
- **Category:** correctness (риск-нейтральный, но стоит зафиксировать поведение).
- **Files:** `solution/src/utils/head_conflict_guard.hpp:98-117, 200-234`.
- **Описание:** Pass 2 включает ВСЕХ агентов с `counter==0 && staged.front()==FW`,
  в т.ч. находящихся в `delay` (комментарий 98-109 объясняет: иначе race с
  `simulate_delay()`). В `case 2` (2+ free-F, нет mid-F) сортировка ставит
  non-delayed первыми и блокирует «хвост». Если ВСЕ кандидаты delayed → keep
  `candidates[0]` (delayed), блок остальных; но кип-агент всё равно сделает W
  (delay) → клетка остаётся свободной ЭТОТ тик, продуктивного хода нет ни у кого.
- **Why:** это не deadlock (guard ре-ранится каждый тик, на следующем delay может
  сняться), но в сценах с высоким delay_pct (room-A, warehouse) guard может лишний
  тик «придержать» клетку, отдав её агенту, который физически не двинется.
  Throughput-нейтрально в большинстве, но на delay-heavy — мелкая потеря пропускной.
- **Suggestion:** в `case 2` при выборе кип-агента предпочитать non-delayed; если
  ВСЕ delayed — никого не «держать» как winner (всё равно W), а блокировать всех
  одинаково (они не стартуют F в этот тик из-за delay). Проверить на room-A с
  высоким pDelay, что schedule-errors не растут.

---

## PERF

### [medium] `Matrix::fill` / copy-ctor — ручной поэлементный цикл вместо `std::fill_n` / `std::copy` (огромный init-fill на iron)
- **Category:** perf.
- **Files:** `solution/src/utils/matrix.hpp:153-158` (`fill`),
  `matrix.hpp:75-78` (copy-ctor loop), `matrix.hpp:36-39` (construct loop — ок,
  это placement-new). Горячий потребитель: `epibtx.cpp:2159-2160`
  (`used_pos/used_edge.assign_shape_fill`, iron ≈ 49M+ `uint32_t` writes, см.
  коммент 2154), и per-build `pepibtx.cpp:996-998`.
- **Описание:** `fill` пишет `data_[i] = value` в ручном `for` по `linear_size()`.
  Для trivially-copyable `T` (вся область — `Matrix<uint32_t>`) это идиома под
  `std::fill_n` (libstdc++ распознаёт и опускает в `memset`-класс рутину для
  1-байтовых паттернов / векторизованный store для 4-байтовых). Ручной цикл с
  `operator=` от `const T&` оптимизатор обязан САМ распознать — не гарантировано
  под `-O2` без `-march`. Copy-ctor аналогично пишет поэлементно вместо
  `std::copy`/`memcpy` для trivially-copyable.
- **Why:** `assign_shape_fill` в ctor EPIBTX на iron = десятки млн записей
  (документировано в самом коде, :2154 «≈49M cell writes»); хоть это one-time на
  карту, оно в preprocess-бюджете (30s лимит на eval) и на iron, где память/время
  и так на грани (OOM-история в kDefaults коммент). `std::fill_n(uint32_t)`
  типично 2-4× быстрее наивного цикла на не-`-march`-сборке. pepibtx-путь —
  per-build (Phase 1), но pepibtx не флагман.
- **Suggestion:** `fill` → `std::fill_n(data_, n, value)`; copy-ctor →
  `if constexpr (std::is_trivially_copyable_v<T>) std::memcpy(...) else std::copy(...)`
  (или просто `std::copy(other.data_, other.data_+n, data_)` — для POD компилятор
  сам опустит в memcpy). Поведение идентично, выигрыш на iron preprocess + любой
  per-build Matrix-аллокации. Низкий риск (чистая замена идиомы).

---

## RISK / HYGIENE

### [medium] `build_from_env()` печатает ~108 строк в `std::cerr` БЕЗУСЛОВНО — в т.ч. в submission-сборке
- **Category:** risk (нарушает silent-submission дисциплину проекта).
- **Files:** `solution/src/utils/config.cpp:45-48, 68-71, 169-172, 203-206,
  226-229, 245-252` (каждый `parse_*_env` + `parse_enum_env`), вызываются 108 раз
  из `build_from_env` (`config.cpp:255-428`).
- **Описание:** каждый `parse_*_env` делает `std::cerr << "[straple_config] " <<
  name << " resolved to " << value << " (source=...)\n"; std::cerr.flush();`
  БЕЗ всякого гейта по `LORR_DEBUG`/`LORR_LOG_*`. `dump_config()` (config.cpp:475)
  правильно гейтится через `LOG(GENERAL,INFO,...)` (no-op в submission), НО сырой
  per-field резолв-лог — нет. Итог: ~108 строк + 108 `flush()` на старте eval-
  бинарника даже в release.
- **Why:** весь `log.hpp` построен ради zero-overhead silence в submission
  («в submission разворачивается в no-op», debug_log.hpp:7-8; правило проекта в
  CLAUDE.md). Этот резолвер обходит дисциплину: 108 синхронных `flush()` на старте
  (мелкая, но реальная задержка инициализации), плюс если eval ограничивает/
  парсит stderr — это шум поверх легитимных `[straple_bridge]`-сообщений. Каждая
  строка ещё и зовёт `flush()` отдельно (worst-case для буферизации).
- **Suggestion:** гейтить резолв-лог одним флагом (env `LORR_CONFIG_VERBOSE` или
  тем же compile-гейтом, что `LOG`). Минимально — собрать резолв в один LOG-вызов
  в конце `build_from_env` вместо 108 сырых `cerr`+`flush`. Warning'и о невалидном
  env оставить безусловными (они важны). Снимает 108 flush из старта submission.

### [low] `Randomizer` default-seed = 42 (детерминизм по умолчанию — фиче-нюанс, не баг)
- **Category:** risk (потенциальная фича / source of correlated runs).
- **Files:** `solution/src/utils/randomizer.cpp:7` (`generator(42)`).
- **Описание:** дефолтный `Randomizer()` сидится константой 42. Все LNS-солверы
  ре-сидятся явно per-solve (`epibtx_lns.cpp:259` `rnd = Randomizer(seed)`), так
  что флагман детерминирован by-design (хорошо для воспроизводимости бенча). Но
  если где-то создаётся `Randomizer()` без ре-сида и используется напрямую —
  получит одинаковую последовательность во всех инстансах/потоках.
- **Why:** грепнул — все горячие пути ре-сидятся, так что это НЕ активный баг.
  Фиксирую как риск: при добавлении нового рандом-потребителя легко забыть ре-сид
  и получить скоррелированные «случайные» выборы (особенно в multi-thread
  portfolio, где разнообразие сидов — смысл параллелизма).
- **Suggestion:** ничего срочного. Опционально — в multi-thread контекстах
  по умолчанию мешать `thread-id`/`time` в сид (как уже делает `pepibtx_lns2.cpp:548`
  `0xC0FFEE ^ 0x9E3779B9...*(i+1)`), чтобы дефолт не давал идентичные потоки.

---

## FEATURE / THROUGHPUT (utils-scoped)

### [low] `tools.hpp::launch_threads` всегда спавнит `threads_num` std::thread — нет fast-path для 1 потока
- **Category:** feature/perf (мелкий).
- **Files:** `solution/src/utils/tools.hpp:12-21`.
- **Описание:** `launch_threads(n, foo)` безусловно создаёт `vector<std::thread>(n)`
  и join'ит. При `n==1` это всё равно отдельный поток (спавн+join overhead ~10-50µs)
  вместо инлайн-вызова `foo(0)`. Используется в multi-threaded preprocess/recompute
  (dijkstra recompute «launch_threads(config.threads)», HM build).
- **Why:** на прогонах `--threads 1` (стандарт для simple/tunel/dense, см.
  bench_run_convention) каждый `launch_threads(1, ...)` платит лишний спавн/join.
  Для частых вызовов (per-boundary dijkstra recompute) это набегает. Не критично,
  но бесплатно убирается.
- **Suggestion:** в начале `launch_threads` — `if (threads_num <= 1) { foo(0);
  return; }`. Семантика идентична (foo(0) на вызывающем потоке), убирает thread
  overhead на single-thread прогонах. Низкий риск.
