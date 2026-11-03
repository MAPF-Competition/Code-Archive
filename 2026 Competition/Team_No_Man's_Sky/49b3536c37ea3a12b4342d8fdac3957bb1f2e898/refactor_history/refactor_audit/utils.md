# Refactor audit — область `utils` (`solution/src/utils/`)

Просмотрены: `config.hpp` (1806), `config.cpp`, `matrix.hpp`, `randomizer.{hpp,cpp}`,
`time.{hpp,cpp}`, `debug_log.hpp`, `head_conflict_guard.hpp`, `head_on_f_deadlock.hpp`,
`assert.{hpp,cpp}`, `dsu.{hpp,cpp}`, `tools.{hpp,cpp}`.

Каждая идея верифицирована по коду (открыт файл, прочитано тело, проверены ссылки
грепом по всему дереву `solution/src`). Сортировка: по убыванию impact, затем по
возрастанию risk.

Общая оценка: область чистая и хорошо структурированная. `Matrix` — корректный
RAII (rule-of-5, exception-safe construct), `DSU`, `assert`, `debug_log` — без
замечаний. Реальные находки ниже: дублирование в env-парсере конфига, мёртвый
template-overload рандомайзера, пара неиспользуемых include и один тихий
overflow-риск в парсинге uint-env.

---

## Дедуп env-парсеров конфига: вынести общий лог/парс в один helper

- **Files:** `solution/src/utils/config.cpp:27-229` (`parse_positive_double_env`,
  `parse_nonneg_double_env`, `parse_positive_uint_env`, `parse_nonneg_uint_env`,
  `parse_bool_env`), плюс `parse_enum_env:231-252`.
- **Category:** дублирование → extract helper (Б).
- **Impact:** medium
- **Effort:** M
- **Risk:** low
- **Rationale:** шесть функций повторяют один и тот же скелет: `getenv` → проверка
  `raw != nullptr && raw[0] != '\0'` → `trim` → попытка распарсить → при провале
  блок `std::cerr << "[straple_config] warning: " << name << "=\"" << tok << ...`
  → в конце блок `std::cerr << "[straple_config] " << name << " resolved to " <<
  ... << " (source=" << source << ")\n"; std::cerr.flush();`. Два numeric-uint
  helpera (`parse_positive_uint_env` 151-172 и `parse_nonneg_uint_env` 208-229)
  отличаются ровно предикатом `parsed > 0` vs `parsed >= 0` и текстом warning'а;
  два double-helpera — тем же предикатом для `strtod`. Это ~120 строк копипасты, где
  «resolved to … (source=…)»-логирование размазано по 6 местам — правка формата
  лога требует 6 синхронных правок. Это startup-код (резолв env один раз за
  процесс в `build_from_env`), НЕ hot-path → дедуп безопасен по перфу.
- **How:** вынести `log_resolved(name, value_str, source)` и
  `warn_bad(name, tok, expectation, fallback_str)` в две маленькие функции
  (печать + flush в одном месте). Numeric-helpers свести к одному шаблону
  `parse_int_env<T>(name, fallback, predicate, expectation_text)` /
  `parse_double_env(...)` с предикатом-лямбдой (`>0` / `>=0`). Тела `getenv/trim`
  тоже в общий пролог. Поведение и тексты сохранить байт-в-байт.

## Мёртвый код: template-overload `Randomizer::get(Container&)`

- **Files:** `solution/src/utils/randomizer.hpp:23-33` (две перегрузки
  `template<typename Container_t> auto &get(Container_t&)` и `const auto &get(const
  Container_t&)`).
- **Category:** мёртвый код (§6 refactoring_patterns).
- **Impact:** medium
- **Effort:** S
- **Risk:** low
- **Rationale:** грепнул все `rnd.get(` / `post_rnd.get(` / `ctx.rnd.get(` по
  дереву (11 сайтов) — ВСЕ вызывают либо `get()` (no-arg, randomizer.hpp:18), либо
  `get(left, right)` (numeric, :21). Container-overload (выбор случайного элемента
  контейнера через `std::next(begin, get(0, size-1))`) не вызывается нигде. Помимо
  мёртвости, реализация ещё и O(n) на не-random-access контейнерах (`std::next`
  линеен) — то есть как утилита она ещё и ловушка. Удаление снимает неиспользуемую
  зависимость от `<iterator>`-семантики и `ASSERT` 116/117.
- **How:** удалить обе перегрузки (строки 23-33). `#include <utils/assert.hpp>`
  остаётся нужен для numeric-`get` в `.cpp` (ASSERT 163) — его не трогать.

## Тихое переполнение при парсинге uint-env (нет range-check после `strtol`)

- **Files:** `solution/src/utils/config.cpp:158-160` (`parse_positive_uint_env`),
  `config.cpp:215-217` (`parse_nonneg_uint_env`).
- **Category:** корректность / UB-риск (Б).
- **Impact:** low
- **Effort:** S
- **Risk:** low
- **Rationale:** `const long parsed = std::strtol(tok, &endp, 10);` затем
  `value = static_cast<uint32_t>(parsed);`. Два пробела:
  (1) значение в (`UINT32_MAX`, `LONG_MAX`] (напр. `LORR_THREADS=5000000000`)
  пройдёт проверку `parsed > 0`/`>= 0` и молча усечётся при касте в `uint32_t` —
  пользователь получит мусорное число потоков/итераций без warning'а;
  (2) при реальном overflow самого `strtol` он возвращает `LONG_MAX` и ставит
  `errno=ERANGE`, что здесь не проверяется → тоже молча усечётся. Для слоя,
  который существует именно ради валидации env, это дыра. (Контраст: `value`
  объявлен `uint32_t`, поля конфига тоже `uint32_t`, так что верхняя граница
  реальна.)
- **How:** после `strtol` проверить `errno != ERANGE` и `parsed <=
  std::numeric_limits<uint32_t>::max()`; иначе — тот же warning-путь + fallback.
  Логичнее всего сделать это внутри общего numeric-helper'а из первой идеи (один
  range-check на оба uint-парсера).

## Запутанный round-trip каст в парсинге PRIORITY_TPG-весов

- **Files:** `solution/src/utils/config.cpp:391-398` (`dist_weight`,
  `staged_weight`, `age_weight`, `delay_weight`, `max_passes`, `chain_bonus`).
- **Category:** читаемость / магия типов (Б).
- **Impact:** low
- **Effort:** S
- **Risk:** low
- **Rationale:** паттерн вида `cfg.executor.priority_tpg.dist_weight =
  static_cast<int32_t>(parse_nonneg_uint_env("...", static_cast<uint32_t>(std::max(0,
  cfg.executor.priority_tpg.dist_weight))));`. Поле `int32_t` → `std::max(0, …)` →
  `static_cast<uint32_t>` (fallback) → парс как uint → `static_cast<int32_t>`
  (запись). Тройная конвертация туда-обратно ради неотрицательного веса читается
  тяжело и повторена 6 раз. `max_passes` (line 396) использует `std::max(1, …)` —
  легко не заметить отличие `1` от `0` в этой каше.
- **How:** добавить тонкий `parse_nonneg_int32_env(name, int32_t fallback)`
  (внутри клампит `fallback` к `>=0`, валидирует диапазон `[0, INT32_MAX]`,
  возвращает `int32_t`) и звать его в 6 местах — уйдут вложенные `static_cast` и
  `std::max`. Для `max_passes` — отдельный `parse_positive_int32_env` (fallback
  клампится к `>=1`).

## Неиспользуемый include `<cstdio>` в head_conflict_guard.hpp

- **Files:** `solution/src/utils/head_conflict_guard.hpp:4`.
- **Category:** мёртвый код / гигиена include (§6 / §7).
- **Impact:** low
- **Effort:** S
- **Risk:** low
- **Rationale:** заголовок подключает `<cstdio>`, но из него ничего не
  используется — грепнул весь файл: ни `fprintf`/`printf`/`snprintf`, ни иных
  cstdio-символов. Реально нужны `<algorithm>` (std::sort:222), `<unordered_map>`,
  `<vector>` — они есть. `<cstdio>` — остаток (вероятно от прежнего отладочного
  вывода, который уже убран). Лишний include = лишняя единица в графе зависимостей
  каждого TU, который тянет этот guard.
- **How:** удалить строку `#include <cstdio>`.

## Неиспользуемый include `<iostream>` в time.hpp

- **Files:** `solution/src/utils/time.hpp:4`.
- **Category:** мёртвый код / гигиена include (§6).
- **Impact:** low
- **Effort:** S
- **Risk:** low
- **Rationale:** `time.hpp` подключает `<iostream>`, но ни в `time.hpp`, ни в
  `time.cpp` нет ни одного `std::cout`/`std::cerr`/`<<`/`std::endl` — нужен только
  `<chrono>` (он подключён) и `<cstdint>` для `uint64_t` (приходит транзитивно
  через chrono/iostream — стоит добавить явно при удалении iostream).
  `<iostream>` — один из самых тяжёлых стандартных заголовков (тянет
  static-init `std::ios_base::Init`); таскать его в широко-инклудимый `time.hpp`
  ради нуля использований — лишняя нагрузка на компиляцию.
- **How:** заменить `#include <iostream>` на `#include <cstdint>` (для `uint64_t`
  в сигнатурах `get_ms`/`get_ns`). Проверить сборкой через `run_remote.sh`, что
  ни один потребитель `time.hpp` не полагался на транзитивный `<iostream>`.
