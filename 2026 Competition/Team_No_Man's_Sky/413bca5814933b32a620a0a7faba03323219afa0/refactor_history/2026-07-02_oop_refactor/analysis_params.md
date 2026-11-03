# Анализ зоны «Параметризация: config + info-enums + benchmark.py флаги»

Зона: `solution/src/utils/config.{hpp,cpp}` (2764+711), `solution/src/environment/info.{hpp,cpp}` (426+423),
`scripts/benchmark.py` (3673, прицельно argparse/env), `scripts/run_remote.sh` (661), `CMakeLists.txt` (445).
Ветка `refactor-1/oop-hierarchy-and-params`. Стандарт: **C++20** (CMakeLists.txt:4) — designated initializers,
`inline constexpr` легальны. Всё ниже верифицировано чтением кода и grep по всему репо (двойной проход:
анализ + повторная верификация каждого утверждения по file:line); уже известное из
`refactor_history/{refactor_audit,improvement_audit}/utils.md` и `cleanup_audit.md` НЕ переоткрываю, только ссылаюсь.

---

## Карта архитектуры

### Слои параметризации (как устроено сейчас)

1. **Enum-оси** — `environment/info.hpp`: `MapType(8)`, `PlannerType(40)`, `SchedulerType(8)`,
   `GraphGuidanceType(4)`, `PriorityFieldType(4)`, `ExecutorType(10)`, `PlannerMode(4)`, `SchedulerMode(2)`,
   `TestType(16)`. Все с sentinel `NUM`. Конвертеры — `info.cpp`: на каждый enum пара
   `X_to_string` (static `std::array<std::string>`) + `string_to_X` (static `std::map<string,X>`, промах → `NUM`),
   плюс 9 inline `operator<<` в info.hpp:402-410. Ещё 2 config-локальных enum'а
   (`OpWeightAggType`, `TrafficMode`) живут в config.hpp:60-119 со СВОИМИ конвертерами в config.cpp:71-147
   (третий стиль: if-цепочка + switch).
2. **Реестр значений** — `config.hpp`: иерархический POD `Config` (Planner/Scheduler/Guidance/PriorityField/
   Executor/HeuristicMatrix/Tests + threads), ~245 полей; `inline constexpr Config kDefaults`
   (config.hpp:1909-2716, ~810 строк с историей сабмитов в комментариях).
3. **Env-резолв** — `config.cpp::build_from_env()` (246-571): ~230 последовательных вызовов
   `parse_{positive,nonneg}_{uint,double}_env` / `parse_bool_env` / `parse_enum_env` — по строке на поле.
   `get_config()` = magic-static (config.cpp:578-587), thread-safe init, дальше hot-path читает поля как memory
   load — **виртуализации нет и не нужно**.
4. **Санкционированные мутации после init** — `set_planner_mode` / `set_planner_type` /
   `set_epibtx_congestion_disabled` (config.cpp:589-608), вызываются ровно один раз из
   `apply_test_config_overrides` (shared_env_bridge.cpp:176-224) под mutex `ensure_test_type_initialized`
   (shared_env_bridge.cpp:832-870), ДО первого solve. Env-precedence реализован повторным `getenv` тех же имён
   в bridge (проверка «задан ли», не парсинг).
5. **Декларативный per-test override** — `test_config_override(TestType)` constexpr-таблица
   (config.hpp:1841-1889) + `TestConfigOverride` (config.hpp:1812-1827).
6. **Теневой слой env МИМО реестра** — ~110 env `LORR_*` читаются напрямую `getenv` вне config.cpp
   (см. «Нарушения» §Н-1): executor_dispatch (~40 шт), epibtx_lns, pepibtx_lns2, msepibtx_lns2/3,
   heuristic_matrix, tick_*, scheduler topk и др.
7. **benchmark.py** — argparse (2839-3265): оси `--planners/-P` (+синтаксис `NAME(DEPTH[,λ,decay])`),
   `--schedulers`, `--guidances/-G`, `--executors`, `--priority-fields` (сахар над env-sweep, 3382),
   `--traffic-flow` (глобальный env, 3422), `--dhm` (composite preset, 3428-3441), `--micro-planners`,
   `--env-sweep KEY=v1,v2` (декартово, 3367-3387), `--no-reassign`, `--threads`, `--epibt-depth`.
   Маппинг флаг→env per cell: 1897-1962 (`run_env["LORR_PLANNER"]=...`, sentinel `CONFIG` = env не ставить).
   Py-стороны клоны C++ enum'ов: `ALL_PLANNERS` (953-1072, 118 имён), `ALL_SCHEDULERS`/`ALL_GUIDANCES`/
   `ALL_MICRO_PLANNERS` (1081-1084), choices `--executors` (3073-3074), `EPIBT_FAMILY_PLANNERS` (1088-1207),
   `_ENV_KEY_SHORT_NAMES` (1423-1523, короткие теги для CSV).
8. **run_remote.sh** — чистый passthrough всех флагов в benchmark.py (`run_bench`, 486-497 вырезает только
   свой `--kill-running`); осей не добавляет. CMake: `-DLORR_ENABLE_ASSERT=ON -DLORR_LOG_LEVEL=4`
   ставит benchmark.py (1333-1334); соответствие путей — CMakeLists: utils/environment/planner-каталоги через
   `file(GLOB ... CONFIGURE_DEPENDS)` (195-215), scheduler (8 файлов, 234-241), bridge (4 файла, 244-247),
   dispatch'и (248-249) и executor (178-187) — **ЯВНЫЕ списки** (переименование = правка CMake).

### Полная матрица осей: ось → enum → env → флаг benchmark.py → дефолт kDefaults

| Ось | enum (info.hpp) | env (config.cpp) | флаг benchmark.py | kDefaults | Дыры |
|---|---|---|---|---|---|
| planner.type | `PlannerType` (40 знач., :23-174) | `LORR_PLANNER` (:248) | `--planners/-P` + `NAME(N)` | `EPIBTX_LNS` (config.hpp:1979) | py-список ⊃ C++ enum: 78 мёртвых имён → silent fallback (Б-1) |
| planner.mode | `PlannerMode` DEFAULT/STEP/SYNC_STEP/TICK (:291-298) | `LORR_PLANNER_MODE` (:249) | **НЕТ флага** (только `--env-sweep`) | `STEP` (:2002) + per-test SYNC_STEP-флипы (:1841-1889) | нет оси-флага; info.hpp:290 лжёт про дефолт (У-2) |
| scheduler.type | `SchedulerType` (8, :176-187) | `LORR_SCHEDULER` (:250) | `--schedulers` | `TOPK_HUNGARIAN_GREEDY` (:2381) | help флага называет несуществующий `LORR_SCHEDULER_TYPE` (У-6) |
| scheduler.mode | `SchedulerMode` DEFAULT/BACKGROUND (:305-310) | `LORR_SCHEDULER_MODE` (:251) | **НЕТ флага** | `BACKGROUND` (:2387) | нет оси-флага |
| guidance.type | `GraphGuidanceType` DISABLE/ENABLE/FILE/PROGRAM (:189-196) | `LORR_GUIDANCE` (:252) | `--guidances/-G` | `ENABLE` (:2540) | **нет алиаса `--gg`** (запрос пользователя; memory-заметки уже пишут «--gg PROGRAM») |
| priority_field.type | `PriorityFieldType` (4, :201-209) | `LORR_PRIORITY_FIELD` (:253) | `--priority-fields` (env-sweep sugar, py:3382) | `DISABLE` (:2543) | help py:2961 «PROGRAM зарезервирован» противоречит info.hpp:205 + bridge:585 (У-8) |
| executor.type | `ExecutorType` (10, :211-250) | `LORR_EXECUTOR` (:254) | `--executors` (hardcoded choices py:3073) | `PRIORITY_TPG` (:2567) | py-choices — ручной клон enum'а |
| micro_planner | **enum удалён** (замещён `PlannerMode::TICK`, info.hpp:281) | `LORR_MICRO_PLANNER` — **НИКЕМ не читается** | `--micro-planners` | — | вся ось мёртвая (М-1) |
| traffic-flow (meta) | — (bool `tflow_follow`) | `LORR_TRAFFIC_FLOW` (:283-291, мета-тумблер: включает follow + reward=0.5) | `--traffic-flow` (single, не nargs → не свипуется флагом, py:2966) | off (:2081) | асимметрия с `--dhm` (тот умеет 2 значения = свип) |
| dhm (meta) | — (пара λ) | `LORR_EPIBTX_DIJKSTRA_LAMBDA`+`LORR_EPIBTX_STUCK_LAMBDA` | `--dhm DISABLE/ENABLE` (preset py:3429-3431) | λ=6/3 (:2189,:2153) | preset «6»/«3» захардкожен в py — клон kDefaults (К-4) |
| tests (16 шт) | `TestType` (:330-349) | `LORR_TEST_*` ×16 (:551-566) | нет флагов (env-sweep) | все true (:2662-2713) | ок |
| threads | — | `LORR_THREADS` (:568) | `--threads` | 30 (:2715) | ок |
| epibt.depth | — | `LORR_EPIBT_DEPTH` (:256) | `--epibt-depth` + `NAME(N)` | 3 (:2012) | ок |
| reassign | — | `LORR_SCHEDULER_REASSIGN` (:477) | `--no-reassign` (негативный bool, py:3181) | true (:2518) | стиль не как у осей |
| ~230 численных knobs | — | `LORR_*` (config.cpp:256-568) | только `--env-sweep` | kDefaults | покрытие поле↔env ПОЛНОЕ (проверено пофайлово, дыр нет) |
| ~110 теневых env | — | `getenv` вне config.cpp | только `--env-sweep`/`--executor-env` | **нет в kDefaults** | не резолвятся при старте, нет в dump, нет валидации (Н-1) |

Покрытие `build_from_env`: **каждое поле kDefaults имеет env-override** — сверено поле-в-поле
(EpibtConfig 38/38, EpibtxConfig ~100/100, все scheduler-конфиги, PriorityTpgConfig 40/40, HM 8/8,
Tests 16/16). Расхождений имени env с документацией в config.hpp не нашёл, кроме двух намеренных странностей:
`LORR_EPIBTX_LNS_ANNEAL_TOL_CFG` (config.cpp:404; суффикс `_CFG`, потому что старый `LORR_LNS_ANNEAL_TOL`
читается отдельно в epibtx_lns.cpp:102 и объединяется `std::max` — двойная ось, К-5) и
`LORR_STRAPLE_OP_SELECT_STATS` (не `LORR_EPIBTX_*`; задокументировано в hpp:1092).

---

## Нарушения наследования / идеала параметризации

Зона не классовая, здесь «нарушение идеала» = ось значений размазана по файлам без единого описателя.

- **Н-1. Двухэтажная система env: реестр + 108 теневых `getenv`.** config.hpp:3-14 объявляет себя
  «единой точкой истины для всех runtime-параметров», но grep `getenv("LORR_` вне config.cpp даёт 108 уникальных
  имён: executor/executor_dispatch.cpp (43: `LORR_STEP_PERIOD`, `LORR_STEP_USE_EXECUTOR`, `LORR_ASYNC_STEP_LNS*`,
  `LORR_TICK_*`, `LORR_MICRO_INHERIT*`, ...), executor/executor_priority_tpg_policy.cpp (11: `LORR_EXECUTOR_*`),
  planner/epibtx_lns/epibtx_lns.cpp (7: `LORR_LNS_ANNEAL_TOL`, `LORR_EPIBTX_LNS_PRUNE_PROB`, `LORR_LNS_CLUSTER_*`, ...),
  planner/pepibtx/pepibtx_lns2.cpp (7: `LORR_PEPIBTX_*`), msepibtx_lns2/3.cpp (3+3: `LORR_LNS2_K/PICK/SEED`,
  `LORR_LNS3_*`), planner/epibtx_snapshot/epibtx_snapshot.cpp (5), executor/async_step_planner.cpp (4),
  environment/heuristic_matrix.cpp (4: `LORR_HM_BLOCK_SIZE`, `LORR_HM_FORCE_BLOCKPDB`, `LORR_HM_BLOCKPDB_VALIDATE`, ...),
  planner/epibt/plan_stats.cpp (3), topk_hungarian_greedy_scheduler.cpp (2: `LORR_SCHED_ANYTIME_HUNGARIAN`,
  `LORR_SCHED_LOG`), scheduler_dispatch.cpp:660 (`LORR_STEP_PERIOD` — дубль чтения с executor_dispatch.cpp:3156),
  bridge/shared_env_bridge.cpp (9: пути `LORR_LOAD_GG`/`LORR_LOAD_PRIORITY_FIELD`/`LORR_HM_CONGESTION_LOAD`,
  тумблеры `LORR_DUMP_GG*`, `LORR_TEST_OVERRIDES`), tick_*/tfog-переменные. Часть — легитимный debug/trace, но
  **функциональные knobs флагманского пути** (`LORR_STEP_PERIOD`, `LORR_SYNC_STEP_FULL_BUDGET`,
  `LORR_ASYNC_STEP_LNS*`, `LORR_LNS_CLUSTER_*`, `LORR_EPIBTX_LNS_PRUNE_PROB`, `LORR_SCHED_ANYTIME_HUNGARIAN`)
  живут без дефолта в kDefaults, без резолв-лога, без dump_config и без валидации значений. Это второй,
  нерегистрируемый конфиг. (Файлы чтения — чужие зоны; ЗАПИСЬ реестра — моя: план Ш-8.)
- **Н-2. Ось enum = 6 синхронных правок.** Добавление значения PlannerType требует: info.hpp (enum),
  info.cpp (`planner_type_to_string` массив + `string_to_planner_type` map — 2 места), benchmark.py
  (`ALL_PLANNERS` + `EPIBT_FAMILY_PLANNERS`), docs. Никакой генерации; расползание уже случилось (Б-1, М-2).
- **Н-3. Третий стиль конвертеров в config.cpp:71-147** — `string_to_op_weight_agg_type` (if-цепочка) и
  `op_weight_agg_type_to_string` (switch с default) не совпадают по стилю ни друг с другом, ни с info.cpp
  (array+map). Плюс отдельные `operator<<` со switch в config.hpp:87-119. Один паттерн осей должен быть один.
- **Н-4. `parse_enum_env` при невалидном значении тихо (WARN в лог) откатывается на kDefaults**
  (config.cpp:236-239): `LORR_PLANNER=EPIBT23` (мёртвое имя) даёт прогон флагмана `EPIBTX_LNS` с CSV-меткой
  `planner=EPIBT23`. Для eval-robustness fallback правильный (env там не ставят), но для локальных
  экспериментов это ловушка мислейбла (см. Б-1).

---

## Баги

- **Б-1 [high, conf 9] benchmark.py принимает 78 несуществующих планеров → тихий мислейбл результата.**
  Цепочка: `ALL_PLANNERS` (benchmark.py:953-1072, 118 имён) содержит `EPIBT2..EPIBT37` (46 имён с
  `_LNS`-вариантами) и `EPIBTX5..EPIBTX37` (32 имени), которых НЕТ в `PlannerType` (info.hpp:23-174, ровно
  40 значений; проверено — `"EPIBT23"` как токен в solution/src отсутствует, есть только упоминания в
  комментариях идей). `parse_planner_spec` (py:1258) валидирует по этому стейл-списку и пропускает; ячейка
  получает `LORR_PLANNER=EPIBT23`; `string_to_planner_type` → `NUM` (info.cpp:139); `parse_enum_env` → WARN +
  fallback `cfg.planner.type` = `EPIBTX_LNS` (config.cpp:236-239, config.hpp:1979). Итог: CSV-строка и имя
  ячейки говорят «EPIBT23», фактически гонялся флагман. Единственный след — warning в run_*.log. Фикс:
  синхронизировать py-списки (Ш-3) + опционально громкий fail на «env задан, но невалиден» (Ш-4).
- **Б-2 [medium, conf 9] Мёртвая ось `--micro-planners`: env `LORR_MICRO_PLANNER` никем не читается.**
  benchmark.py:1907-1908 ставит `run_env["LORR_MICRO_PLANNER"]`, флаг с choices/варнингом (py:3089-3108,
  3442-3448) и осью матрицы (py:3575-3578, умножает число ячеек). В C++ `getenv("LORR_MICRO_PLANNER")` —
  0 вхождений (grep по solution/, src/, inc/, tools/, tests/); есть только другие переменные
  `LORR_MICRO_PLANNER_STABLE_PLAN` / `_FINALIZE` (executor_dispatch.cpp:1490, 4534). Пайплайн включается через `PlannerMode::TICK`
  (info.hpp:280-282: «тот же pipeline, что раньше был MICRO_PLANNER=ENABLE»). `--micro-planners DISABLE ENABLE`
  даёт две БАЙТ-ИДЕНТИЧНЫЕ ячейки под разными метками (и советуется в шапке run_remote.sh:23-28 и
  readme/tooling/benchmark_scripts.md:31 как рабочий combined-режим). driver.cpp:284 лишь эхо-печатает env.
- **Б-3 [medium, conf 9] Мёртвая машинерия EPIBT15 в benchmark.py: env `LORR_EPIBT15_HM_LAMBDA/DECAY`
  никем не читается.** Синтаксис `EPIBT15(6,1.0,0.95)` (py:1211-1285, `EPIBT15_FAMILY_PLANNERS`),
  прокидка `hm_env` (py:1911-1918) — читателя в solution/src нет (grep: только эхо в unmodifiable
  src/driver.cpp:285). Сам планер EPIBT15 удалён из enum → к тому же ловит Б-1. Заодно мёртвы ~36 ключей
  `_ENV_KEY_SHORT_NAMES` `LORR_EPIBT15..37_*` (py:1424-1459; влияет только на имена тегов, вреда нет — балласт).
- **Б-4 [low, conf 8] `X_to_string(X::NUM)` бросает `std::out_of_range` у 8 enum'ов из 9.**
  Только `map_type_to_string` обрабатывает NUM/out-of-range (info.cpp:13-20); остальные делают
  `map.at(static_cast<uint32_t>(type))` (например planner_type_to_string, info.cpp:92) — для `NUM` (=размер
  массива) это throw. Через inline `operator<<` (info.hpp:402-410) любой `LOG(..., value)` со значением-NUM
  (легальный sentinel: `TestConfigOverride.planner_mode = NUM` config.hpp:1813; `micro_planner_type = NUM`
  executor_dispatch.cpp:1124) — крэш вместо лога. Сейчас все текущие call-sites печатают только
  валидированные значения (parse_enum_env печатает fallback, bridge — внутри `!= NUM` ветки), поэтому latent.
  Фикс бесплатен в едином описателе (Ш-5): idx >= NUM → "NUM"/"INVALID".
- **Б-5 [low, conf 8] `collide_stuck_thr`: парсер противоречит контракту «0 = off».**
  config.hpp:1154-1161 документирует 0=off и default 0 (:2349), но config.cpp:452 использует
  `parse_positive_uint_env` → явный `LORR_EPIBTX2_COLLIDE_STUCK_THR=0` даёт warning «not a positive integer»
  (значение остаётся 0, поведение верное — шум и несоответствие контракту). Должен быть `parse_nonneg_uint_env`.
- **Б-6 [low, conf 8; ИЗВЕСТНОЕ, не переоткрываю] Тихое усечение uint-env > UINT32_MAX / без ERANGE** —
  config.cpp:156-158, 211-213; уже в refactor_audit/utils.md и improvement_audit/utils.md. Дополнение от меня:
  тот же путь через `static_cast<int>` затрагивает `background_time_limit_ms` (config.cpp:481: env 3e9 →
  отрицательный TL). Закрыть range-check'ом внутри общего numeric-хелпера (Ш-6).
- **Не-баг (проверено):** гонка на мутациях `set_planner_mode/type` отсутствует по построению —
  сериализовано `init_mutex` в `ensure_test_type_initialized` (shared_env_bridge.cpp:845-848) и происходит
  до старта STEP-воркера; но контракт хрупкий: `Config` не атомарен, любой новый фоновый поток, стартующий
  до `apply_test_config_overrides`, превратит это в формальный data race. Отметить в контрактах (см. ниже).

## Клоны

- **К-1. 9 × (to_string + from_string + operator<<) в info.cpp/info.hpp** — один и тот же паттерн
  скопирован 9 раз (~420 строк): static `std::array<std::string,N>` + static `std::map<string,T>` + inline `<<`.
  Ошибка синхронизации массива с enum ловится только `.at()` в рантайме. План: X-macro/шаблон (Ш-5).
- **К-2. Config-локальные enum-конвертеры** (config.cpp:71-147 + config.hpp:87-119) — четвёртая копия того же
  паттерна в другом стиле. Слить в общий механизм с К-1.
- **К-3. Py-клоны C++ enum'ов**: `ALL_PLANNERS`/`ALL_SCHEDULERS`/`ALL_GUIDANCES`/choices `--executors`
  (benchmark.py:955-1084, 3073) — ручные дубли info.hpp через языковую границу; уже разошлись (Б-1).
  Минимальный фикс — синхронизировать руками + комментарий-якорь «источник: info.hpp»; максимальный —
  экспорт значений из бинарника или генерация py-списка из info.hpp простым парсером.
- **К-4. `--dhm ENABLE` preset хардкодит λ=6/3 в python** (benchmark.py:3431) — дубль значений
  `kDefaults.epibtx.dijkstra_lambda/stuck_lambda` (config.hpp:2189, 2153). Сменится дефолт — preset тихо
  разойдётся. Минимум — комментарий-якорь в обе стороны; лучше — `ENABLE` = «не ставить env вовсе»
  (kDefaults уже λ6/3), тогда числа в py не нужны (проверить, что --dhm ENABLE сейчас используют только
  как возврат к дефолту).
- **К-5. Двойная ось anneal-tol**: `LORR_LNS_ANNEAL_TOL` (getenv в planner/epibtx_lns/epibtx_lns.cpp:102) и
  `LORR_EPIBTX_LNS_ANNEAL_TOL_CFG` (config.cpp:404), объединяются `std::max` (config.hpp:1008-1016,
  читается в epibtx_lns). Одну из осей (старую) — deprecated/удалить после grep по скриптам.
- **К-6. ~230 строк `cfg.X = parse_*_env("LORR_X", cfg.X)`** в build_from_env — механический паттерн,
  где имя поля и имя env дублируются вручную (риск typo при добавлении). Свести к таблице/макросу
  `PARSE(field, "ENV", kind)` — заодно единое место для range-check и резолв-лога. (Дедуп самих
  parse_*-хелперов уже предложен в refactor_audit/utils.md — совместить.)

## Мёртвый код

- **М-1.** Ось `--micro-planners` + `ALL_MICRO_PLANNERS` (py:1084) + столбец micro_planner в матрице/CSV +
  `LORR_MICRO_PLANNER` — мертва целиком (доказательство в Б-2: 0 читателей env в C++).
- **М-2.** 78 имён планеров в `ALL_PLANNERS`/`EPIBT_FAMILY_PLANNERS` (py:961-1043, 1092-1174) — мертвы
  (доказательство в Б-1: отсутствуют в PlannerType и в from_string-таблице info.cpp:96-137).
- **М-3.** `EPIBT15_FAMILY_PLANNERS` + lambda/decay ветка parse_planner_spec + `hm_env` (py:1211-1285,
  1911-1918) — мертвы (Б-3: env без читателя).
- **М-4.** ~36 ключей `_ENV_KEY_SHORT_NAMES` `LORR_EPIBT15..37_*`, `LORR_EPIBT17_HM_*` (py:1424-1459) — алиасы
  тегов для env, которые никто не читает (grep `LORR_EPIBT34_HM_LAMBDA` по solution+src = 0). Балласт.
- В самих config.{hpp,cpp}/info.{hpp,cpp} мёртвых полей НЕ нашёл: `epibt2_micro_cap` и `HmAggType` уже
  удалены прошлыми пассами (cleanup_audit PASS 2); все текущие поля парсятся, все enum-значения достижимы
  через from_string.

## Перф

- **П-1 [главный выигрыш зоны]. Вынести `kDefaults` из 65-файлового заголовка.** `grep -rln utils/config.hpp`
  = **65 файлов** (solution+src+inc+tools+tests); `kDefaults` (~810 строк, config.hpp:1909-2716) в коде
  читается ТОЛЬКО config.cpp (`build_from_env`:247; вне config.* — одни комментарии в bridge/msepibtx/lns_scheduler;
  проверено grep). Самая частая правка проекта —
  флип дефолта/комментария в kDefaults (вся история сабмитов пишется именно туда) — сейчас инвалидирует
  ccache/пересборку 64 TU, после переноса в config.cpp — 1 TU. Заодно снижается класс правок, задевающих
  layout-заголовок (ABI-mismatch страх, из-за которого run_remote.sh всегда сносит bench_build,
  run_remote.sh:504-512). `test_config_override` остаётся constexpr в hpp (нужен bridge). Runtime-стоимость
  нулевая: kDefaults используется один раз на старте.
- **П-2. Hot-path не трогать.** `get_config()` возвращает `const Config&` на POD — чтения полей в
  solve()/get_smart_dist — обычные load'ы. Любая «ООП-изация» конфига (виртуальные геттеры, map<string,any>,
  прослойки) — запрещённый регресс. Единый описатель осей (Ш-5) затрагивает только init/log-пути:
  from_string зовётся на старте, to_string — в логах.
- **П-3 (мелочь).** `X_to_string` возвращает `std::string` по значению из static-массива (info.cpp) — копия
  на каждый лог-вызов. При X-macro-переделке естественно вернуть `const char*`/`string_view` (операторы `<<`
  не изменятся). Не критично: только логи.
- **П-4 (мелочь).** `--micro-planners`-ось (М-1) размножает матрицу ячеек: `DISABLE ENABLE` = ×2 ячеек
  байт-идентичных прогонов — прямой расход серверного времени, если кто-то следует стейл-докам.

## Устаревшие комментарии / доки

- **У-1.** config.hpp:32-38 — списки значений: «SchedulerType: DEFAULT GREEDY», «ExecutorType: DEFAULT
  ROLLING CHAIN_PUSH SMART», «GraphGuidanceType: DISABLE ENABLE» — стейл (8/10/4 значений соответственно);
  PlannerType-строка (:33) вдобавок называет «PEPIBTX_LNS2» — такого значения в enum НЕТ (это имя
  класса-движка pepibtx_lns2.hpp, не PlannerType).
- **У-2.** info.hpp:290 «Env: LORR_PLANNER_MODE=... Дефолт: DEFAULT» — фактический дефолт kDefaults =
  `STEP` (config.hpp:2002) + per-test SYNC_STEP-флипы.
- **У-3.** config.hpp:39 «Описание каждого — solution/readme/tooling/build_and_docker.md» — файла НЕТ
  (ls solution/readme/tooling/). Ближайшие живые: benchmark_scripts.md / code_layout.md.
- **У-4.** CMakeLists.txt:42-45 — стейл-списки значений LORR_PLANNER/SCHEDULER/GUIDANCE (см. У-1);
  :48-50 и :62, :68-69 — имя `SUBMISSION_CONFIG` (реально `kDefaults`) и поле `epibt2_micro_cap`
  (удалено PASS 2); :9 — «LORR_STRAPLE_PLANNER_MODE и прочие -D» (такого -D больше нет, mode runtime).
- **У-5.** run_remote.sh:23-28 — пример combined-режима через `--micro-planners DISABLE ENABLE` (мёртвая
  ось, Б-2); readme/tooling/benchmark_scripts.md:31 — та же стейл-инструкция.
- **У-6.** benchmark.py:2930 — help `--schedulers` называет env `LORR_SCHEDULER_TYPE`; реальный env —
  `LORR_SCHEDULER` (py:1902, config.cpp:250). Имя `LORR_SCHEDULER_TYPE` живо только в историческом
  комментарии CMakeLists.txt:39.
- **У-7.** benchmark.py:2905-2915 — help `--planners` рекламирует `EPIBT2(4) EPIBT15(6,1.0,0.95)` и
  «LAMBDA/DECAY … уезжают в env LORR_EPIBT15_*» — всё мёртвое (Б-1/Б-3).
- **У-8.** benchmark.py:2961 — help `--priority-fields`: «PROGRAM (зарезервирован, нейтрально)» противоречит
  info.hpp:205-206 и живому коду (bridge shared_env_bridge.cpp:585 обрабатывает `PROGRAM`;
  environment/priority_field.hpp:36 — программный построитель). Похоже, help писан до имплементации
  PROGRAM; сверить с зоной guidance перед правкой (conf 7).
- **У-9 (awareness, не править без бенча).** kDefaults `.use_hm_distance = true` с комментарием
  «но человек поставил true, так как это выглядит правильнее» (config.hpp:2593) прямо противоречит
  sweep-выводу в комментарии выше (Manhattan лучше, hpp:2587-2592) — это осознанное решение пользователя,
  зафиксировать как есть, комментарий оставить.
- **У-10.** benchmark.py:1893-1896 — комментарий у run_env-маппинга: «Читается в solution/src/bridge/
  shared_env_bridge.cpp (resolve_*_type_once). Невалидная строка → мост возвращается к дефолту из
  solution/src/settings.hpp». Файла `settings.hpp` НЕТ (ls), символа `resolve_*_type_once` НЕТ (grep 0).
  Реальность: env резолвит config.cpp::build_from_env через parse_enum_env + info.cpp-конвертеры.
- **У-11.** benchmark.py:3065-3066 — help `--epibt-depth`: «бинарник читает в shared_env_bridge.cpp» —
  фактический читатель `LORR_EPIBT_DEPTH` — config.cpp:256; bridge лишь упоминает его в комментарии (:733).
- **У-12.** CMakeLists.txt:444 — «python_interface_test удалён вместе с поддержкой Python/pybind11»
  противоречит той же CMakeLists: pybind11 ОБЯЗАТЕЛЕН (`find_package(pybind11 REQUIRED)` :261,
  `pybind11_add_module(MAPF ...)` :274, линковка lifelong :305). Удалён только тест, не поддержка.
- **У-13.** info.hpp:252-266 — «висячий» комментарий удалённого enum'а micro-planner («По умолчанию
  (DISABLE) ... C ENABLE executor каждый тик...»): описывает DISABLE/ENABLE значения оси, которой больше
  нет (пайплайн стал `PlannerMode::TICK`, :280-282). Полезную часть (требование
  `--disableStagedActionValidation`/`--combined-mode`) перенести в комментарий TICK, остальное срезать.

---

## План рефакторинга (шаги)

Мелкие, независимые шаги; каждый компилируем/проверяем отдельно через run_remote.sh (py-шаги — smoke
`--print-config-only`). CMake-правок не требуется нигде, кроме отмеченного: utils/ и environment/ подключены
GLOB'ом (CMakeLists.txt:195-197) — новые/переименованные .cpp там подхватятся; НО config/info входят и в
цели `epibtx_replay` (:325-337), `heuristic_matrix_test`/`benchmark` (:406-441) через те же GLOB-переменные —
тоже автоматом. Call-sites вне solution/src при переименованиях публичных символов зоны:
`tools/epibtx_replay.cpp`, `tests/heuristic_matrix_benchmark.cpp` (get_config/поля), scripts/benchmark.py
(имена env), unmodifiable `src/driver.cpp:283-287` (эхо-список env — НЕ ТРОГАТЬ).

- **Ш-1. benchmark.py: ось `--gg` + оси mode.** Добавить алиас `"--gg"` в add_argument `--guidances`
  (py:2934) — синтаксис пользователя «--gg ENABLE PROGRAM FILE DISABLE» заработает сразу; добавить
  `--planner-modes` (`LORR_PLANNER_MODE`, значения DEFAULT/STEP/SYNC_STEP/TICK) и `--scheduler-modes`
  (`LORR_SCHEDULER_MODE`) как env-sweep-sugar по образцу `--priority-fields` (py:3379-3383). Файлы:
  scripts/benchmark.py, solution/readme/tooling/benchmark_scripts.md. Риск: low.
- **Ш-2. benchmark.py: выпилить мёртвую ось `--micro-planners`** (флаг py:3089-3108, ALL_MICRO_PLANNERS
  py:1084, ось матрицы py:3575-3578 + сигнатуры/прокидка через ~20 мест: CSV-колонка "micro planner"
  py:1653/2391, tag-суффикс `_mp` py:1835, `run_env["LORR_MICRO_PLANNER"]` py:1907-1908, cell-нейминг
  py:2628/2662, предупреждение py:3442-3448) + стейл-доки (run_remote.sh:23-28, benchmark_scripts.md
  секция --micro-planners, run_remote.md:204-209, info.hpp:252-266 = У-13). ВНИМАНИЕ: колонка "micro planner"
  уходит из CSV — проверить читателей CSV (analyze/сравнивалки) внутри benchmark.py. Файлы:
  scripts/benchmark.py, scripts/run_remote.sh, solution/readme/tooling/{benchmark_scripts,run_remote}.md,
  solution/src/environment/info.hpp (комментарий). Риск: low-medium (CSV-схема).
- **Ш-3. benchmark.py: синхронизировать списки планеров с info.hpp** — удалить EPIBT2..37/EPIBTX5..37 и
  EPIBT15-механику (М-2/М-3/М-4, У-7); `ALL_PLANNERS` привести 1:1 к PlannerType + `CONFIG`. Файлы:
  scripts/benchmark.py. Риск: low (валидация станет строже — это и цель).
- **Ш-4. Громкий отказ на «env задан, но невалиден»** в `parse_enum_env` (config.cpp:236-239): вместо
  WARN+fallback — `FAILED_ASSERT` (активен только при LORR_ENABLE_ASSERT=ON, т.е. в бенч-сборках; в
  submission env не ставят → путь не исполняется). Закрывает остаток Б-1 для ручных env. Файлы:
  solution/src/utils/config.cpp. Риск: medium (поведенческий флип для опечаток — согласовать с пользователем).
- **Ш-5. Единый описатель enum-оси (инфраструктура для «--gg-стиля» на каждый слой).** X-macro:
  `info_axes.def` со строками `AXIS_VALUE(PlannerType, EPIBTX_LNS)` ...; info.hpp генерит enum'ы,
  info.cpp — `to_string` (возврат `const char*`, NUM→"NUM") и `from_string` (генерённый static map),
  `operator<<` — один шаблон, включённый по трейту `is_straple_axis_enum<T>`. Сюда же переехать
  `OpWeightAggType`/`TrafficMode` из config.* (убирает К-2, Н-3; их операторы из config.hpp:87-119 удалить).
  Публичные сигнатуры `*_to_string`/`string_to_*` сохранить (обратная совместимость bridge/dispatch зон;
  вернуть `std::string` из `const char*` — неявно). Чинит Б-4 бесплатно. Файлы: solution/src/environment/
  info.hpp, info.cpp, +новый solution/src/environment/info_axes.def; config.hpp/config.cpp (перенос 2 enum).
  CMake не трогать (GLOB, .def не компилируется). Риск: medium (много текстовых совпадений — проверять
  компиляцией и сравнением имён).
- **Ш-6. config.cpp: дедуп parse_* + range-check** (слить с планом refactor_audit/utils.md): общий numeric
  parse c предикатом + `errno==ERANGE`/`<=UINT32_MAX` проверкой (закрывает Б-6), `parse_nonneg_int32_env`
  для PRIORITY_TPG-каши тройных кастов (config.cpp:505-538), `collide_stuck_thr` → nonneg (Б-5). Тексты
  резолв-логов сохранить байт-в-байт. Файлы: solution/src/utils/config.cpp. Риск: low.
- **Ш-7. Вынос kDefaults из заголовка (П-1).** `kDefaults` (config.hpp:1909-2716) → config.cpp
  (файловый `constexpr Config kDefaults = {...}` в namespace config, объявление из hpp удалить; комментарии-
  историю сабмитов перенести как есть). Проверить grep'ом, что вне config.cpp нет чтений (сейчас — только
  комментарии; компилятор подтвердит). Обновить ссылки в докстрингах benchmark.py («kDefaults из
  solution/src/utils/config.hpp» → config.cpp) и docs при задевании. Файлы: solution/src/utils/
  config.{hpp,cpp}. Риск: medium (большой текстовый перенос; поведение идентично — то же значение,
  тот же build_from_env).
  - Про дальнейший разнос config.hpp по под-заголовкам (config_planner.hpp / config_scheduler.hpp / ...):
    НЕ делать в этом PR. Все 65 включающих файлов читают агрегат `Config` (get_config().X.Y) — split не
    сокращает пересборку (агрегат тянет все под-структуры), а точку истины пришлось бы собирать include-цепочкой.
    Реальная стоимость пересборки сидит в kDefaults (самая частая правка) — её и убирает Ш-7. После Ш-7
    оставшийся config.hpp ≈ 1950 строк (структуры+доки полей) — терпимо; порядок секций уже логичный
    (enums → per-planner → per-scheduler → guidance/pf → executor → HM → tests → override → Config).
- **Ш-8. Реестр теневых env (Н-1), фаза «документируем».** В config.hpp (шапку) добавить секцию-указатель
  «env вне реестра: см. readme/tooling/env_registry.md» и сгенерить этот md из grep (список имя → файл →
  назначение). Перенос функциональных knobs внутрь Config — отдельные шаги ЧУЖИХ зон (executor/planner)
  по одному knob'у; в этой ветке не делать. Файлы: solution/readme/tooling/env_registry.md (новый),
  config.hpp (1 строка). Риск: low.
- **Ш-9. Пофиксить стейл-комментарии/доки** У-1..У-6, У-10..У-13 (+У-8 после сверки с зоной guidance):
  config.hpp:32-39, info.hpp:252-266,290, CMakeLists.txt:9,39-50,62,68-69,444,
  benchmark.py:1893-1896,2905-2915,2930,2961,3065-3066, run_remote.sh:23-28,
  benchmark_scripts.md (секция --micro-planners), run_remote.md:204-209. Риск: low (comment-only).
- **Ш-10. dump_config дополнить** (или генерить из таблицы Ш-6): сейчас не печатаются f_edge_mask,
  wait_retry_{cap,passes,push_mode}, dist_compress_{mode,scale,random_only}, congestion_{lambda,decay},
  stuck_{signal,apply,norm,path}_mode/spread_*, dijkstra_{threshold,penalty_cap,partition*,anticipatory_*},
  dyn_gg_*, heat_priority_*, pepibtx_lns2.{threads,st_construct}, topk sw/threshold/k,
  bg_reassign_guard_random, persist_dp*, lns/lns2/ssp/multi_greedy/hungarian-секции, enable_diag_asserts
  (сверял с config.cpp:638-709). Компенсация есть (per-field резолв-лог на старте), но dump — то, что
  смотрят в run-логе. Файлы: solution/src/utils/config.cpp. Риск: low.
- **Ш-11 (опционально, после Ш-5).** Убить двойную ось anneal-tol (К-5): `LORR_LNS_ANNEAL_TOL` объявить
  deprecated (читать, но WARN), основной — конфиговый; затронет epibtx_lns.cpp (чужая зона — согласовать).
  Риск: low-medium.

Порядок: Ш-1..Ш-3 (py-only, мгновенная ценность) → Ш-9 (доки) → Ш-6 → Ш-5 → Ш-7 → Ш-10 → Ш-4/Ш-8/Ш-11.

## Требования к общим контрактам

1. **Ось параметров на слой** (нужно зонам planner/scheduler/executor/guidance): контракт «одна ось = enum в
   info.hpp (+ .def-строка после Ш-5) + поле в Config + parse-строка в build_from_env + флаг/сахар в
   benchmark.py». Новые подклассы Planner/Scheduler/Executor в чужих зонах ОБЯЗАНЫ добавлять значение оси
   этим путём, не ад-хок getenv (Н-1 больше не наращивать).
2. **get_config() остаётся `const Config&` на плоскую структуру** — фабрики базовых классов
   (planner_dispatch/scheduler_dispatch/executor_dispatch) читают `get_config().X.type` один раз на создание;
   никакой виртуализации/индирекции в конфиге. Диспатч по типу — их зона; моя гарантия — стабильные enum'ы
   и дешёвое чтение.
3. **Мутации конфига после init** — только существующая тройка `set_planner_mode/set_planner_type/
   set_epibtx_congestion_disabled` под mutex `ensure_test_type_initialized` ДО старта фоновых потоков.
   Если зоны executor/scheduler вводят потоки, стартующие раньше первого plan-вызова, — нужен барьер
   (или перевод мутируемых полей в std::atomic). Зафиксировать это требование в charter.
4. **planner_dispatch base Planner / scheduler.hpp / executor.hpp** — от моей зоны изменений НЕ требуется:
   сигнатуры конвертеров и Config-структуры сохраняются; Ш-5 меняет только внутренности info.cpp.
   Единственное согласование — если чужие зоны переименовывают/выпиливают enum-значения (напр. мёртвые
   PlannerType), правится .def-файл + benchmark.py-список (Ш-3) в том же PR.
5. **CMake:** для зоны правок CMakeLists.txt не нужно (utils/environment — GLOB CONFIGURE_DEPENDS:195-197;
   .def-файл не компилируется). Чужим зонам напоминание: scheduler (:234-241), bridge (:244-247),
   dispatch'и (:248-249), executor (:178-187) — ЯВНЫЕ списки, переименования там требуют правки
   CMakeLists.txt; config/info входят также в epibtx_replay (:327-328) и heuristic_matrix_test/benchmark
   (:408-409, 429-430) через GLOB-переменные. Каталоги planner/epibtx2, epibtx2_lns, epibtx4, epibtx_astar
   в CMake НЕ перечислены — это корректно, они header-only (.hpp без .cpp, проверено find), включаются из
   planner_dispatch.cpp; при добавлении туда .cpp понадобится новый GLOB.
