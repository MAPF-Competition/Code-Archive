# TrafficFlow redesign — план (follow-the-flow guide для EPIBTX / EPIBTX_LNS)

> Статус: **ПЛАН, код не трогаем.** Документ для чтения и согласования.
> Дата: 2026-06-26. Базовый код проверен построчно (не по комментариям).
> История прошлых попыток (R6–R16, в основном регресс) — [`trafficflow_guide.md`](trafficflow_guide.md).
> Задача-родитель `todo/traffic_flow` — ЗАКРЫТА негативом и удалена из todo (2026-06-28; направление не окупилось).

---

## 1. Цель (переформулировано по уточнению заказчика)

Сделать **отдельную структуру TrafficFlow**, которая:

1. **Поддерживается в фоне отдельным потоком** (continuous recompute, не крадёт boundary-бюджет solve).
2. Строит **путь до цели каждому агенту** через iterated best-response (congestion-aware A*).
3. В A* использует **DHM, если тот включён и готов, иначе HM**.
4. Интегрируется **только в EPIBTX и EPIBTX_LNS** (не MSEPIBTX, не TFOG).
5. EPIBTX **поощряет** агента за движение по руслу и **штрафует** за сход с него → агент старается следовать TrafficFlow.

Тестируем на **simple, tunel, maze-A/B+room-A/B+rand-A/B/C/D, fulfill-A, fulfill-B**. Отдельно гоняем **с DHM и без DHM**, чтобы изолировать вклад именно TrafficFlow. Подбираем параметры построения путей и **радиус штрафа** вокруг русла.

**Не цель сейчас:** iron / orz (по картам не тестируем), замена TFOG (отдельная веха), MSEPIBTX-ветка.

---

## 2. Что в коде сейчас (проверенные факты)

**Флагман:** `EPIBTX_LNS` ([config.hpp:1507](../../../src/utils/config.hpp)) в `PlannerMode::STEP` ([config.hpp:1532](../../../src/utils/config.hpp)). `EPIBTX_LNS : public EPIBTX` → наследует `get_smart_dist_IMPL`.

**Существующий движок** `get_traffic_flow()` ([traffic_flow.cpp:80](../../../src/planner/traffic_flow/traffic_flow.cpp)) — singleton, **шарится** между MSEPIBTX-веткой и EPIBTX-веткой. Уже умеет: per-agent `paths_[r]`, `traffic_[cell]` + directed `traffic_in_`, incremental goal-only dirty-rebuild, prefix-capped GG-aware rotation-aware A*, `get_dist_via_path` / `get_alignment_score` / `get_off_path_penalty` / `traffic_at`. A* heuristic — **только `get_hm()`** ([traffic_flow.cpp:52-76, 186-192](../../../src/planner/traffic_flow/traffic_flow.cpp)), DHM не используется.

**Два триггера `compute()`:**
| Триггер | Поток | Гейт | Режим |
|---|---|---|---|
| [planner_dispatch.cpp:620](../../../src/planner/planner_dispatch.cpp) | main | `tflow_lambda>0 \|\| tflow_off_path_lambda>0 \|\| tflow_replace_hm` | DEFAULT / SYNC_STEP |
| [async_step_planner.cpp:401](../../../src/executor/async_step_planner.cpp) | STEP-worker | `tflow_guide \|\| anticipatory_dhm_enabled` | STEP |

Оба — **синхронные, перед solve**, на том же потоке, что и читатель (race-free, но крадут бюджет).

**Потребление в EPIBTX** — [epibtx_score.cpp:30-318](../../../src/planner/epibtx/epibtx_score.cpp), гейт `tflow_guide && is_ready()`, режимы 0-4 (0 ADDITIVE, 1 REPLACE [default], 2 ALIGNMENT, 3 LOCAL, 4 LOCAL-norm).

**Дефолты** ([config.hpp:1585-1607](../../../src/utils/config.hpp)): `tflow_guide=false`, `tflow_guide_mode=1`, `tflow_guide_lambda=0.5`, `tflow_prefix=600`, `iter_multiplier=3`, `congestion_weight=10`, `edge_congestion_weight=0`, `multiplicative_cost=true`, `deadline_ms=2000`, `recompute_every=1`.

### Расхождения комментарии↔код (поправить попутно)
- [async_step_planner.cpp:351-352](../../../src/executor/async_step_planner.cpp) — коммент «WAREHOUSE-only гейт», **гейта нет** (guide применяется на всех картах; в epibtx_score.cpp нет `get_map_type()`-проверки для tflow).
- [config.hpp:284-285](../../../src/utils/config.hpp) — «только на WAREHOUSE, см. warehouse-gate» — такого гейта не существует.
- [config.hpp:307-313](../../../src/utils/config.hpp) — задокументированы только режимы 0-2; в коде 0-4.
- Задачник traffic_flow (закрыт+удалён): `epibtx.cpp:590-707` → теперь `epibtx_score.cpp`; «compute только в STEP» → теперь два триггера.

### Почему отдельная структура (а не правка singleton)
Текущий `get_traffic_flow()` синхронно пишется из двух мест (main + worker) и читается из solve **на том же потоке**. Если навесить на него фоновый поток — будет гонка с MSEPIBTX-веткой и с синхронными compute. Поэтому делаем **новый, изолированный сервис** только для EPIBTX/EPIBTX_LNS. Старый singleton не трогаем (MSEPIBTX-ветка остаётся как есть, default-off).

---

## 3. Целевая архитектура

### 3.1. Новый сервис `EpibtxTrafficFlowService` (`get_epibtx_tflow()`)
Файлы: `src/planner/traffic_flow/epibtx_tflow_service.{hpp,cpp}` (рядом с существующим движком, переиспользуя `compute_one_path`-логику; вынести общий A* в helper, не дублировать).

Состоит из:
- **engine** — `TrafficFlow`-подобный расчётчик путей (можно переиспользовать класс `TrafficFlow` как внутренний движок, инстанс — приватный член сервиса, НЕ глобальный singleton).
- **background thread** — `std::thread`, крутит `service_loop()`.
- **double-buffer снапшотов** — публикация готового результата атомарно.

### 3.2. Модель publish / consume (race-safe, без кражи бюджета)

```
[planner/executor]  --publish input snapshot-->  [bg thread]  --publish output snapshot-->  [solve readers]
   (positions+targets)        (atomic swap)        (incremental compute)      (atomic swap)     (read-only)
```

- **Input slot** (`std::mutex` + `InputSnapshot{tick, start_cells, target_cells, dhm_generation}`): планер/executor на каждом boundary кладёт текущие позиции+цели (дёшево, два `vector<uint32_t>`). Bg-поток читает последнюю версию.
- **service_loop()**: ждёт новый input (condvar) → `engine.compute(...)` инкрементально → собирает `OutputSnapshot{paths, tail_to_goal, last_targets, traffic}` → публикует через `std::atomic<std::shared_ptr<const OutputSnapshot>> active_`.
- **Reader (EPIBTX::get_smart_dist_IMPL)**: в начале solve один раз берёт `auto snap = active_.load()` (shared_ptr держит снапшот живым весь solve) → читает `snap->...` без блокировок. Bg-поток никогда не мутирует опубликованный снапшот — пишет новый и свопает; старый освобождается, когда последний reader отпустит shared_ptr.

**Почему shared_ptr, а не raw double-buffer:** solve в EPIBTX_LNS/portfolio может читать из нескольких потоков и долго; shared_ptr гарантирует, что bg не переиспользует буфер под активным чтением. Цена — один atomic load на solve + refcount. (Альтернатива — 3-буферный ring с epoch-guard, если профиль покажет contention; начинаем с shared_ptr.)

**Важно — `off_path_cache_` нельзя шарить:** он `mutable` и пишется при чтении. В снапшоте его нет; `get_off_path_penalty` в reader считает HM-дистанцию **вживую** (BlockPDB/Precomputed O(1)) с **локальным per-solve кэшем** (thread_local или член EPIBTX-инстанса), не трогая снапшот. Это снимает гонку.

### 3.3. DHM-or-HM в построении путей + потокобезопасный DHM
A* построения русла (`compute_one_path`) сейчас зовёт `get_hm()`. Делаем переключатель:
```cpp
const bool use_dhm = cfg.tflow_use_dhm && get_dynamic_hm().ready();
auto h = use_dhm ? get_dynamic_hm().get(node, target) : get_hm().get(node, target);
```
(паттерн уже есть в [epibtx_score.cpp:76-77](../../../src/planner/epibtx/epibtx_score.cpp)).

**Проблема:** сейчас DHM single-thread by design ([dynamic_heuristic_matrix.hpp:40-42](../../../src/environment/dynamic_heuristic_matrix.hpp): «recompute() и get() зовутся последовательно на ОДНОМ worker-потоке, race-free, без локов»). `recompute()` **перезаписывается на STEP-worker** ([async_step_planner.cpp:418+](../../../src/executor/async_step_planner.cpp)); наш bg-поток — другой поток → нужно сделать DHM **потокобезопасным для чтения**.

**Решение (по указанию заказчика — аккуратная замена строки под atomic-локом, устаревание не страшно): per-row copy-on-write.**
Текущее хранилище — `std::unordered_map<uint32_t target, Row{dists, built_pass}>` ([dynamic_heuristic_matrix.hpp:106-110](../../../src/environment/dynamic_heuristic_matrix.hpp)). Меняем на:
```cpp
std::unordered_map<uint32_t, std::shared_ptr<const Row>> rows_;
std::mutex rows_mtx_;   // защищает ТОЛЬКО структуру map (find/insert/erase), не чтение dists
```
- **Писатель `recompute()`** (STEP-worker): строит новую `Row` в локальный `shared_ptr<const Row>` (вне лока, дорогая Дейкстра) → `lock(rows_mtx_)` → `rows_[target] = new_row` / `erase` эвиктнутых → `unlock`. Старую `Row` держит refcount читателей, освобождается после.
- **Читатель `get_row(target)` → `shared_ptr<const Row>`**: `lock(rows_mtx_)` → `find`, копия shared_ptr → `unlock`. Дальше читает `row->dists[node]` **lock-free** (Row immutable).
- **Амортизация лока:** A* строит путь к ОДНОЙ цели → берём `get_row(target)` **один раз** на путь, дальше все per-node lookup'ы без лока. Лок = один на путь, не на узел. Для `get_smart_dist_IMPL` (STEP-reader) — аналогично, handle на агента.
- **Устаревание:** если `recompute` свопнул строку, пока bg-A* держит старый handle — bg доработает по старой строке (приемлемо, заказчик подтвердил: «ничего страшного если DHM обновится пока мы что-то делали»).

Старый `get(node, target)` оставляем (внутри берёт handle на один вызов — для редких обращений); горячие циклы переводим на `get_row()`-handle.

**Scope:** потокобезопасным делаем `get_dynamic_hm()` (EPIBTX-овый). `get_scheduler_dynamic_hm()` не трогаем (у него один owner-поток).

`tflow_use_dhm` теперь может включать DHM, когда он ready (безопасно). A/B «с DHM / без DHM» из задания — отдельная ось теста (изолировать вклад TrafficFlow), а не вопрос безопасности.

### 3.4. Поощрение + штраф в EPIBTX (follow-the-flow)
В `EPIBTX::get_smart_dist_IMPL(r, desired)` ([epibtx_score.cpp](../../../src/planner/epibtx/epibtx_score.cpp)) для кандидат-операции с `start_cell` (текущая клетка) и `end_cell = path.back()`:

```
align   = snap.get_alignment_score(r, start_cell, poses_path, lookahead)   // сколько forward-клеток op совпали с руслом
off     = snap.get_off_path_penalty(r, end_cell, lookahead, penalty_cap)   // HM-дист до ближайшей клетки русла
penalty = max(0, off - free_radius)                                         // «радиус прощения» вокруг русла

dist -= reward_lambda  * align        // ПООЩРЕНИЕ за следование
dist += penalty_lambda * penalty       // ШТРАФ за сход (вне free_radius)
```

- **`free_radius`** — это и есть «в каком радиусе от точки пути штрафовать»: внутри R клеток от русла штрафа нет, дальше — линейно до `penalty_cap`.
- Поощрение и штраф **аддитивны поверх baseline-HM** (HM остаётся backbone), bounded → не инвертируют порядок операций (важный урок R10/R11: REPLACE/жёсткие режимы рушат закрытые карты). **Режим REPLACE (mode-1) не используем.**

Гейтинг: весь блок активен только при `tflow_follow && snap != nullptr`. При `tflow_follow=false` (default) — EPIBTX байт-в-байт флагман.

---

## 4. Изменения в коде (по файлам, конкретно)

| Файл | Изменение |
|---|---|
| `src/planner/traffic_flow/epibtx_tflow_service.{hpp,cpp}` (**новые**) | `EpibtxTrafficFlowService` + `get_epibtx_tflow()`; bg-поток, input/output снапшоты, shared_ptr-publish; DHM-or-HM свич в построении путей. Внутренний движок — переиспользовать `TrafficFlow::compute`/`compute_one_path` (вынести A* в общий helper). |
| [traffic_flow.cpp](../../../src/planner/traffic_flow/traffic_flow.cpp) / `.hpp` | Параметризовать heuristic-источник (HM/DHM) в `compute_one_path` (доб. аргумент/флаг), чтобы движок переиспользовался сервисом. Существующий singleton-путь не меняем по поведению. |
| [dynamic_heuristic_matrix.hpp](../../../src/environment/dynamic_heuristic_matrix.hpp) / `.cpp` | Потокобезопасность чтения (раздел 3.3): `rows_` → `unordered_map<uint32_t, shared_ptr<const Row>>` + `std::mutex rows_mtx_` (только на структуру map). Новый `get_row(target) → shared_ptr<const Row>` (handle), горячие циклы на нём. `recompute` пишет под локом, читатели держат refcount. Поведение/числа не меняются (single-thread путь идентичен), только устраняется гонка для второго читателя. |
| [epibtx.hpp](../../../src/planner/epibtx/epibtx.hpp) / [epibtx_score.cpp](../../../src/planner/epibtx/epibtx_score.cpp) | В начале solve захватить `snap = get_epibtx_tflow().active()`; в `get_smart_dist_IMPL` добавить reward+penalty блок (раздел 3.4) под гейтом `tflow_follow`. Per-solve локальный off-path кэш. |
| Точка publish input + lifecycle | В STEP-пути (executor/async_step_planner) на каждом boundary публиковать `{positions, targets}` в сервис; старт/стоп bg-потока — лениво при первом включении `tflow_follow`. Синхронные `compute()` для новой ветки **не** добавляем (всё в bg). |
| [config.hpp](../../../src/utils/config.hpp) + [config.cpp](../../../src/utils/config.cpp) | Новые runtime-поля + env-парсинг (раздел 5). Дефолты — фича OFF. |
| Коммент-фиксы | Поправить 3 устаревших коммента (раздел 2) + line-refs (задачник traffic_flow удалён). |

**Reversibility:** всё под `tflow_follow=false` по умолчанию → флагман не меняется (eval не передаёт env → submission-safe). Bg-поток не стартует, пока фича выключена.

**Чего НЕ делаем:** не трогаем `default_planner/*`, `Executor.cpp`, `SharedEnv.h` (unmodifiable). Не вводим `-DLORR_*` — только runtime config + env. Не добавляем map_type-диспатч (единый флагман).

---

## 5. Конфиг-ручки (новые + переиспользуемые)

Новые (env `LORR_EPIBTX_TFLOW_*`, все default = OFF/нейтрально):
| Поле | Смысл | Дефолт | Свип |
|---|---|---|---|
| `tflow_follow` | мастер-тумблер новой ветки (bg + reward/penalty) | `false` | 0/1 |
| `tflow_reward_lambda` | λ поощрения за следование (`-= λ·align`) | `0.0` | 0.25/0.5/1/2 |
| `tflow_penalty_lambda` | λ штрафа за сход (`+= λ·penalty`) | `0.0` | 0.25/0.5/1/2 |
| `tflow_free_radius` | радиус «прощения» вокруг русла (клетки), без штрафа | `0` | 0/1/2/3 |
| `tflow_penalty_cap` | насыщение штрафа | `5` | 3/5/8 |
| `tflow_follow_lookahead` | окно сканирования вдоль русла | `0`→auto(prefix) | 20/50/100 |
| `tflow_use_dhm` | строить пути по DHM (если ready), иначе HM | `false` | 0/1 |
| `tflow_bg_min_period_ms` | мин. период пересчёта в bg (рейт-лимит) | `0` | 0/5/20 |

Переиспользуем для построения путей (отдельные от MSEPIBTX-полей, чтобы не конфликтовать): `prefix`, `iter_multiplier`, `congestion_weight`, `edge_congestion_weight`, `multiplicative_cost`. Предлагаю завести их под префиксом `tflow_follow_*` или переиспользовать существующие `tflow_*` значения (решить при имплементации; в плане — отдельные, чтобы A/B был чистым).

---

## 6. Подбор параметров (что и как тюнить)

**Ось A — построение русла:**
- `prefix` — длина пути. Для follow важен длинный путь (как fix prefix-trap 50→600), но для bg-стоимости короче дешевле. Свип 100/300/600.
- `iter_multiplier` — глубина Frank-Wolfe (качество user-equilibrium). 1/3/5.
- `congestion_weight` — насколько русло огибает заторы. 5/10/20.
- `multiplicative_cost` true/false (counter-flow модель).
- `tflow_use_dhm` 0/1 (см. A/B DHM).

**Ось B — поощрение/штраф (форма функции следования):**
- `reward_lambda` vs `penalty_lambda` — баланс «иди по руслу» (притяжение) vs «не сходи» (отталкивание). Начать reward-only, потом penalty-only, потом комбо.
- `tflow_free_radius` — **ключевой запрос**: радиус вокруг русла без штрафа. 0 = штраф за любой сход; 2-3 = терпим небольшие объезды (важно на maze-A/B+room-A/B+rand-A/B/C/D/tunel, где жёсткое следование рушит throughput). Свип 0/1/2/3.
- `penalty_cap`, `lookahead`.

**Протокол тюнинга (по правилу проекта — покомпонентно, гипотеза→контр-эксперимент):**
1. Зафиксировать построение русла (prefix=300, mult=3, cw=10, HM), свипнуть **только** `reward_lambda` (penalty=0) → найти знак/величину поощрения.
2. Зафиксировать reward на лучшем, свипнуть `penalty_lambda × free_radius` → форма штрафа.
3. Зафиксировать форму следования, свипнуть построение русла (prefix, cw, mult).
4. Включить DHM (`tflow_use_dhm=1`) на лучшей точке — дельта от DHM.
Не свипать всё декартово сразу — дорого и нечитаемо.

---

## 7. Как тестировать и запускать

**Инварианты прогона (правила проекта):** сборка/бенч **только** через `scripts/run_remote.sh`; **10000 тиков**; **реальный delay** (НЕ `--delay disable`); threading по размеру карты; не смешивать мелкие и крупные карты в одной команде; `--build-jobs 64`; команду показать и дождаться подтверждения.

**Планеры:** `EPIBTX_LNS` (флагман) — основная цель. Дополнительно чистый `EPIBTX` (без LNS-шумa) для изоляции сигнала. Режим — STEP (дефолт флагмана).

**Матрица A/B (через `--env-sweep`, без правок benchmark.py):**
- `LORR_EPIBTX_TFLOW_FOLLOW=0,1` (off/on)
- DHM: отдельная ось — **без DHM** (DHM-флаги off, дефолт) и **с DHM** (включить `LORR_EPIBTX_DIJKSTRA_*` — уточнить точный enable-env при имплементации). Даёт 2×2: {tflow off/on} × {DHM off/on} → изолирует вклад TrafficFlow.

`run_remote.sh` подкоманда по умолчанию — `bench` (можно не писать). Специфичные сценарии — `--scenarios <key…>` (поддерживает и map-type группы `simple`/`tunel`/`maze-A/B+room-A/B+rand-A/B/C/D`, и точные имена `fulfill-A`, `fulfill-B`). Группа `maze-A/B+room-A/B+rand-A/B/C/D` = maze-A/B, room-A/B, rand-A/B/C/D.

### Команды

**Мелкие карты (simple+tunel+maze-A/B+room-A/B+rand-A/B/C/D) — одна команда, `--parallel 64 --threads 1`:**
```
./scripts/run_remote.sh --scenarios simple tunel maze-A maze-B room-A room-B rand-A rand-B rand-C rand-D \
  --planners EPIBTX_LNS --schedulers TOPK_HUNGARIAN_GREEDY --guidances DISABLE \
  --parallel 64 --threads 1 --build-jobs 64 \
  --env-sweep LORR_EPIBTX_TFLOW_FOLLOW=0,1
```

**fulfill-A + fulfill-B — отдельно, `--parallel 4 --threads 16`:**
```
./scripts/run_remote.sh --scenarios fulfill-A fulfill-B \
  --planners EPIBTX_LNS --schedulers TOPK_HUNGARIAN_GREEDY --guidances DISABLE \
  --parallel 4 --threads 16 --build-jobs 64 \
  --env-sweep LORR_EPIBTX_TFLOW_FOLLOW=0,1
```

**Свип параметров (пример — ось reward, мелкие карты):**
```
./scripts/run_remote.sh --scenarios simple tunel maze-A maze-B room-A room-B rand-A rand-B rand-C rand-D \
  --planners EPIBTX_LNS --schedulers TOPK_HUNGARIAN_GREEDY --guidances DISABLE \
  --parallel 64 --threads 1 --build-jobs 64 \
  --env-sweep LORR_EPIBTX_TFLOW_FOLLOW=1 \
  --env-sweep LORR_EPIBTX_TFLOW_REWARD_LAMBDA=0.25,0.5,1,2
```

**A/B с DHM и без (2×2):** добавить ось DHM-enable env к `--env-sweep` (`LORR_EPIBTX_TFLOW_USE_DHM=0,1` + сам DHM-enable). Прогнать раздельно мелкие (`--parallel 64 --threads 1`) и fulfill-A/B (`--parallel 4 --threads 16`).

**Шум (для вывода об улучшении):** rand-C ~0.5% within / ~2.5% between; fulfill 1-run ~1-3%. Максимум 2 прогона, среднее + явно сказать разброс. Дельта должна быть вне шума.

**Учёт результатов (обязательно):** после каждого прогона — строка в [`BENCHMARK_BASELINES.md`](../../../../BENCHMARK_BASELINES.md) (полный конфиг: sched+planner+mode+exec+guid+map+ticks+threading+delay+дата+finished) и подробный разбор в [`results.md`](results.md) этой подсистемы (таблица finished по картам, жирным — лучшее, честный вердикт). Сырьё — в `bench_results/<run>/`.

---

## 8. Критерий готовности и kill-criteria

**Готово (минимум):** `tflow_follow=true` даёт **неотрицательную** дельту на всех пяти картах (simple/tunel/maze-A/B+room-A/B+rand-A/B/C/D/fulfill-A/fulfill-B) вне шума, при default-off флагман байт-в-байт. Желательно — реальный плюс на fulfill (warehouse, где русло осмысленно) без регресса на tunel/maze-A/B+room-A/B+rand-A/B/C/D.

**Kill:** если после тюнинга (раздел 6) ни одна точка не даёт неотрицательно на всех картах — фиксируем как отрицательный результат (PR `[negative]`, раздел «Выводы»: что не сработало и почему), фича остаётся default-off. Прошлый опыт (R6–R16) говорит, что риск реален: EPIBTX goal-directed, следование руслу даётся тяжело. Мягкие reward/penalty + `free_radius` — наша ставка обойти это; bg-поток снимает compute-overhead (главный довод прошлого регресса).

---

## 9. Риски и открытые вопросы

1. **Гонка bg-поток ↔ DHM** — решается потокобезопасным DHM (раздел 3.3: per-row copy-on-write, лок только на структуру map, чтение строки lock-free через refcount-handle). Остаточная цена — один `lock`+refcount на построенный путь (амортизировано, не на узел) и доп. аллокация `shared_ptr<Row>` на recompute. Проверить, что single-thread числа DHM не поехали (поле строится той же Дейкстрой, меняется только владение строкой).
2. **Свежесть путей на high-throughput** (fulfill: цели часто меняются) — goal-only dirty-rebuild + bg непрерывный пересчёт должны успевать; инструментировать `dirty/rebuilt` (DEBUG_LOG уже есть). Если bg не успевает — рейт цели по важности/staleness.
3. **Стоимость bg-потока на 96-ядерном сервере** — занимает ядро; на мелких картах с `--parallel 64` это +64 потока. Оценить, не бьёт ли по throughput соседних ячеек (в eval — 1 инстанс, не проблема; в бенче — да). При необходимости `tflow_bg_min_period_ms` рейт-лимит.
4. **Согласованность снапшота с реальным состоянием** — bg считает по чуть устаревшим позициям; reward/penalty должны быть толерантны (alignment ищет текущую клетку в окне; off-path — дистанция, не жёсткое равенство).
5. **off_path_cache_ при многопоточном чтении** (EPIBTX_LNS portfolio) — вынести в per-solve локальный кэш (раздел 3.2).
6. **fulfill токены сценариев** — уточнить, как `run_remote.sh` раскрывает fulfill в A/B, перед прогоном.

---

## 10. Последовательность работ (когда дадут go на имплементацию)

1. **DHM потокобезопасность** (раздел 3.3): `rows_` → `shared_ptr<const Row>` + mutex + `get_row()`-handle. Отдельный мелкий шаг, проверить что single-thread DHM-числа не изменились (A/B DHM-on до/после рефактора).
2. Сервис + bg-поток + shared_ptr-publish, reward+penalty в EPIBTX, всё под `tflow_follow` (default-off). По умолчанию строим по HM; `tflow_use_dhm` подключает DHM (уже безопасно после шага 1). Компиляция через run_remote (compile-smoke `--parallel 1 --threads 1 --build-jobs 64`).
3. Honest on/off на 5 картах (reward-only, дефолтные пути, без DHM) → есть ли сигнал от чистого TrafficFlow.
4. Тюнинг по разделу 6 (reward → penalty×radius → построение русла).
5. A/B с DHM / без DHM на лучшей точке → вклад DHM поверх TrafficFlow.
6. Финал: лучшая точка, вердикт, baseline-трекинг, PR (ветка `planning-<N>/trafficflow-follow-guide`).
