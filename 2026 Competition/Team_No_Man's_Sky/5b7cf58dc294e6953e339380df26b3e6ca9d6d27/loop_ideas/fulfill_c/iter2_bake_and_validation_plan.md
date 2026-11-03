# fulfill-C iter2 — bake the sync-resolve gate into the flagship + validation

## Цель
Гейт `LORR_STEP_SYNC_RESOLVE_{DIV,REJ}` (executor_dispatch.cpp) сейчас читается
ТОЛЬКО из env с hardcoded default `-1` (off). На eval-сервере наши env не
выставляются → гейт там no-op. Чтобы он попал в shipped-бинарник, default должен
браться из `kDefaults` (config.hpp), как у scheduler BACKGROUND / dijkstra HM, а
env при наличии — переопределять. Изменение обязано быть обратимым: config-дефолт
= off-sentinel воспроизводит сегодняшнее поведение байт-в-байт.

Все факты ниже проверены по коду (config.hpp/cpp, executor_dispatch.cpp,
executor_priority_tpg_policy.cpp), не по комментариям.

---

## TASK 1 — BAKE MECHANISM (точечный патч)

### Что мы знаем про текущие ридеры (источник истины)
`solution/src/executor/executor_dispatch.cpp`:
- `step_sync_resolve_div_threshold()` — строки 1892-1901. Function-local
  `static int v`, инициализируется лямбдой: `getenv("LORR_STEP_SYNC_RESOLVE_DIV")`;
  если unset/пусто → `return -1`; иначе `std::atoi`.
- `step_sync_resolve_rej_threshold()` — строки 1913-1922. Тот же паттерн с
  `LORR_STEP_SYNC_RESOLVE_REJ`.
- Точка применения — строки 3269-3335 (`should_resolve`): гейт активен только при
  `пороге >= 0` (отрицательный → блок не исполняется → flagship неизменён).
  `divergence_count` считается на 3161-3192; `reject_count` через
  `predict_resolve_external` на 3302-3327. `next_command_micro_planner(...)` на
  3331 = тот же синхронный пересчёт, что SYNC_STEP / cold-start.

`get_config()` уже доступен в этом файле (используется на 3332:
`straple::get_config().planner.type`), так что читать конфиг из ридера можно
без новых include.

### Паттерн env-override для config-полей (проверено)
- `config.hpp`: поле в struct + строка в `kDefaults` (напр.
  `EpibtxConfig::solve_passes` объявлено ~стр.624, дефолт в kDefaults стр.1328
  `.solve_passes = 2`).
- `config.cpp::build_from_env()`: одна строка
  `cfg.X = parse_*_env("LORR_...", cfg.X);` (напр. стр.369 solve_passes;
  стр.358 dijkstra_lambda). Env wins если задан, иначе остаётся kDefaults.
- Парсеры: `parse_nonneg_uint_env` (стр.244), `parse_positive_uint_env`
  (стр.187), `parse_nonneg_double_env`, `parse_bool_env`. **Знакового парсера
  с отрицательным sentinel НЕТ.** Сигнатуры signed-int полей в проекте обходят
  это кастом через `parse_nonneg_uint_env` (config.cpp:412-419, priority_tpg
  dist_weight/max_passes), но это работает только для non-negative значений.

### Проблема и выбранное решение
Гейту нужен НАСТОЯЩИЙ отрицательный sentinel (`-1` = off), а `parse_*_uint_env`
его не выражает. Чтобы НЕ плодить новый знаковый парсер и не менять семантику
ридеров (которые остаются единственным местом, где склеиваются env + config),
делаем так:

**Config-поле задаёт default; ридер в executor_dispatch.cpp читает env, а при
его отсутствии берёт значение из `get_config()`.** То есть «env wins, иначе
config». Это ровно требуемая семантика и минимальная diff: одно поле + правка
двух ридеров. Отдельная строка в `build_from_env()` не нужна (config-поле не
переопределяется env — env консолидируется в ридере); это сохраняет инвариант
«ридер — единственный sync-resolve склеиватель» и не вводит дубль чтения.

> Замечание о консистентности стиля: остальные поля проходят через
> `build_from_env()`. Если хочется строгого единообразия — см. «Вариант B» ниже.
> Рекомендуется **Вариант A** (минимальная diff, точная семантика sentinel).

### Тип и значение поля
- Тип: `int32_t` (нужен знак для `-1`-sentinel; согласуется с уже-знаковыми
  `int32_t dist_weight/max_passes` в `PriorityTpgConfig`).
- Имя: `step_sync_resolve_div` и `step_sync_resolve_rej`.
- Дефолт (см. TASK 2): `step_sync_resolve_div = -1` (DIV off — ВСЕГДА off как
  глобальный дефолт), `step_sync_resolve_rej = 30` (REJ — shipped-гейт).
- Куда положить поле: в `EpibtxConfig` (struct, config.hpp ~стр.324-634), рядом
  с `solve_passes` / `bargaining` — это per-EPIBTX рантайм-параметр, как
  dijkstra-*. (Не в `PlannerConfig`, чтобы остаться в семье epibtx-полей,
  которые уже массово читаются ридерами этого же слоя.)

---

### ВАРИАНТ A (рекомендуемый) — config задаёт default ридера, env override в ридере

**(A1) config.hpp — объявление поля.** Anchor: внутри `struct EpibtxConfig`,
сразу ПОСЛЕ `bool bargaining;` (config.hpp:633), перед закрывающей `};`
(стр.634). Вставить:

```cpp
    // STEP sync-resolve gate (порт env LORR_STEP_SYNC_RESOLVE_{DIV,REJ},
    // executor_dispatch.cpp). На step-boundary, если воркер-горизонт построен
    // на сильно разошедшемся predicted state (DIV — доля сдвинувшихся позиций)
    // ИЛИ его первые действия невыполнимы на actual state (REJ — доля reject по
    // predict_resolve), горизонт ОТБРАСЫВАЕТСЯ и план пересчитывается СИНХРОННО
    // на actual state (тот же путь, что SYNC_STEP). Закрывает prediction-gap на
    // глубоком action_cost (fulfill-C ac=10 коллапсирует в STEP).
    // Значение = порог в %% от числа агентов. -1 → гейт ВЫКЛЮЧЕН (byte-identical
    // flagship). 0 → пересчёт при любом расхождении. 100 → практически никогда.
    // env LORR_STEP_SYNC_RESOLVE_DIV / _REJ переопределяют (env wins, иначе это
    // значение). REJ безопаснее как глобальный дефолт (см.
    // loop_ideas/fulfill_c/iter2): на картах где STEP≈SYNC план остаётся
    // выполнимым → reject≈0 → гейт дремлет; DIV сработал бы на любом сдвиге.
    int32_t step_sync_resolve_div;
    int32_t step_sync_resolve_rej;
```

**(A2) config.hpp — kDefaults.** Anchor: в блоке `.epibtx = { ... }` внутри
kDefaults, сразу ПОСЛЕ `.bargaining = false,` (config.hpp:1331), перед
закрывающей `},` (стр.1332). Вставить:

```cpp
                        // STEP sync-resolve gate (см. EpibtxConfig). SHIP:
                        // REJ=30 — гейт активен на ВСЕХ картах, но дремлет где
                        // план выполним (reject<30%), и спасает fulfill-C
                        // (reject высокий из-за ac=10 prediction-gap). DIV=-1
                        // (off): position-divergence слишком агрессивен на
                        // fulfill-A/bos/rand (там STEP≈SYNC). Откат целиком:
                        // обе = -1 (byte-identical flagship).
                        .step_sync_resolve_div = -1,
                        .step_sync_resolve_rej = 30,
```

> ВАЖНО про aggregate-init: kDefaults — `inline constexpr Config` с
> designated-инициализаторами. Designated-инициализаторы в C++ обязаны идти в
> порядке объявления полей struct. Поэтому в (A1) объявить поля ПОСЛЕ
> `bargaining`, и в (A2) инициализировать их ПОСЛЕ `.bargaining` — порядок
> совпадает. Все остальные поля EpibtxConfig в kDefaults уже перечислены, так
> что добавление двух в конце не ломает существующий порядок.

**(A3) executor_dispatch.cpp — ридеры читают config при отсутствии env.**
Anchor: тело `step_sync_resolve_div_threshold()` (стр.1892-1901). Заменить
лямбду-инициализатор:

было (1893-1900):
```cpp
    static int v = []() -> int {
        const char *p = std::getenv("LORR_STEP_SYNC_RESOLVE_DIV");
        if (p == nullptr || p[0] == '\0') {
            return -1;
        }
        return std::atoi(p);
    }();
    return v;
```
стало:
```cpp
    static int v = []() -> int {
        const char *p = std::getenv("LORR_STEP_SYNC_RESOLVE_DIV");
        if (p == nullptr || p[0] == '\0') {
            return straple::get_config().planner.epibtx.step_sync_resolve_div;
        }
        return std::atoi(p);
    }();
    return v;
```

Симметрично для `step_sync_resolve_rej_threshold()` (стр.1913-1922): заменить
`return -1;` на
`return straple::get_config().planner.epibtx.step_sync_resolve_rej;`
(env var в этом ридере — `LORR_STEP_SYNC_RESOLVE_REJ`).

Это всё. `should_resolve`-логика (3269-3335) уже гейтит на `порог >= 0`, так
что при config-дефолте `div=-1` DIV-ветка не исполняется, а `rej=30` включает
REJ-ветку. Откат — поменять (A2) на `-1/-1`.

#### Edge-cases (проверено по коду)
- `static int v` инициализируется ОДИН раз при первом вызове ридера. На этот
  момент `build_from_env()` уже отработал (config — глобальный singleton,
  строится до first plan). Подтверждение: ридер уже соседствует с другими
  static-env-ридерами в этом же файле, а `get_config()` уже зовётся на
  3332 в той же функции `next_command_step_planner`. Уверенность 8/10 — стоит
  глянуть, что `get_config()` не возвращает пустой/неинициализированный конфиг
  при самом первом боундари (если есть сомнение — Вариант B снимает вопрос).
- env по-прежнему wins: `std::atoi("0")`=0 (валидный порог), `std::atoi("-1")`
  =-1 (явно выключить через env поверх shipped). `atoi` на мусоре → 0; это
  существующее поведение ридера, не регресс.
- Знак: поле `int32_t`, `get_config()....` возвращает `int32_t`, лямбда
  возвращает `int`, неявное расширение безопасно (значения в [-1,100]).

---

### ВАРИАНТ B (если нужно строгое единообразие с build_from_env)
Добавить (A1)+(A2) как есть, плюс в `config.cpp::build_from_env()` после стр.370
(`.bargaining`) две строки со знаковым кастом через тот же приём, что
priority_tpg (config.cpp:412):

```cpp
    cfg.planner.epibtx.step_sync_resolve_div = parse_signed_threshold_env(
            "LORR_STEP_SYNC_RESOLVE_DIV", cfg.planner.epibtx.step_sync_resolve_div);
    cfg.planner.epibtx.step_sync_resolve_rej = parse_signed_threshold_env(
            "LORR_STEP_SYNC_RESOLVE_REJ", cfg.planner.epibtx.step_sync_resolve_rej);
```

Это требует НОВОГО парсера `parse_signed_threshold_env(name, int32_t fallback)`
(разрешает отрицательные; ~стр.244 рядом с `parse_nonneg_uint_env`, та же
структура с warn-логом, но без `parsed >= 0`-проверки). И тогда ридеры в
executor_dispatch.cpp должны читать `get_config()....step_sync_resolve_div`
напрямую (env уже консолидирован в конфиге) — БЕЗ собственного getenv, иначе
двойное чтение разойдётся.

Минус B: больше кода (новый парсер + переписать 2 ридера на чистое чтение
конфига), нужно убедиться, что нет ДРУГИХ мест, читающих эти env напрямую
(grep подтверждает: только executor_dispatch.cpp:1894/1915). Плюс B: гейт
виден в стандартном env-resolve-логе `[straple_config] ...`, единый стиль.

**Рекомендация: Вариант A.** Он строго минимален, точно выражает sentinel и не
меняет архитектуру (ридер остаётся единственным склеивателем sync-resolve).
Если ревью настаивает на единообразии лог-вывода — Вариант B.

---

## TASK 2 — DIV vs REJ как shipped-дефолт

### Что физически считает каждый гейт (проверено по коду)
- **DIV** (`divergence_count`, executor_dispatch.cpp:3161-3192): агент «разошёлся»
  если `actual.location != pred.location || actual.orientation != pred.orientation
  || mid_actual != mid_pred`. Это ЧИСТО сдвиг состояния — срабатывает даже когда
  план остаётся прекрасно выполнимым (агент просто оказался на полтика в другой
  фазе примитива).
- **REJ** (`reject_count`, 3302-3327): для каждого свободного (не in-delay) агента
  берём `horizon[i][0]`, прогоняем `predict_resolve_external` →
  `predict_resolve` (executor_priority_tpg_policy.cpp:623-712). Там строится
  swept-motion первого действия на ACTUAL prev_states и рекурсивный
  conflict-resolve (зеркало ActionModel). `chose_requested[i]=0` (= reject)
  ТОЛЬКО если действие физически невыполнимо: out-of-bounds (655-662),
  swept-bounds invalid / hits hard obstacle (663-672), либо проигрыш в
  conflict-resolve соседям. `reject_count` считает агентов, у кого
  `intended != W` но `chose=0`.

### Ключевой инсайт (ПОДТВЕРЖДЁН)
На картах, где `STEP ≈ SYNC` (план хорош несмотря на сдвиг — fulfill-A/B, bos,
rand, maze, room), первые действия горизонта ОСТАЮТСЯ выполнимыми на actual
state → `predict_resolve` их пропускает → `reject_count ≈ 0` → **REJ-гейт
дремлет**. А DIV-гейт сработал бы на тех же картах от одного лишь сдвига
позиции/фазы (`mid_actual != mid_pred` на каждом ac-боундари — на fulfill-C div
уже 36%, и значительная доля mid-primitive — структурный сдвиг, не «плохой
план»). То есть DIV не различает «сдвинулся, но план ок» и «сдвинулся, план
сломан»; REJ различает именно по выполнимости.

Это ровно та граница, которая нам нужна: shipped-гейт должен СПАТЬ на
fulfill-A/B/bos/rand/maze/room/iron/orz и ПРОСНУТЬСЯ на fulfill-C, где
prediction-gap (ac=10) реально делает первые действия невыполнимыми (iter1:
f_reject 4.8% в STEP-коллапсе vs 1.8% в SYNC; 90% stuck → каскад reject).

### Рекомендация
**Shipped-дефолт: REJ-гейт, `step_sync_resolve_rej = 30`, `step_sync_resolve_div
= -1` (DIV off).**
- Диапазон порога REJ: **25–40**. Ниже 20 — риск ложных срабатываний на
  транзиентных reject-всплесках на нормальных картах (лишние sync-пересчёты →
  потеря budget). Выше 50 — может не проснуться на fulfill-C на «менее грязных»
  боундари. 30 — центр, валидировать sweep'ом {20,30,40} (TASK 3).
- DIV держать `-1`: position-divergence слишком груб как глобальный дефолт;
  iter1 прямо отмечает, что wholesale STEP→SYNC стоит fulfill-A −8% / bos −5.5%
  / rand-A −3.9%, а DIV на этих картах был бы близок к wholesale (div высок
  везде, где ac>1).

### РИСК
1. **Стоимость REJ-замера.** Гейт КАЖДЫЙ боундари гоняет `predict_resolve_external`
   (O(N) + swept-motion + conflict-resolve) на ВСЕХ картах, даже где не
   срабатывает. На fulfill-A (N=10000) это заметная per-boundary добавка к
   main-thread времени. Проверить, что overhead не съедает throughput на
   плотных картах (валидация ниже ловит это как регрессию). Митигация при
   регрессии: гейт уже структурно идёт только в STEP на боундари; если дорого —
   замерять REJ раз в k боундари (НЕ в этой итерации).
2. **Порог не универсален по картам.** 30% — компромисс; теоретически возможна
   карта, где здоровый STEP даёт устойчивые ~30% reject (тогда гейт ложно
   срабатывает и тащит её к SYNC, теряя throughput). Eval-набор (orz/iron/bos)
   локально не валидируется полностью → остаточный риск; iter1 history говорит,
   что reject на здоровых картах низкий, но это надо подтвердить на тех картах,
   что доступны (см. TASK 3 dense-проверку + флаг про eval-only orz/iron).
3. **fulfill-C может не дойти до 8689 при REJ-only.** Если на части боундари
   reject < 30% но план всё равно слабый (сдвиг без формального reject), REJ
   оставит worker-горизонт и fulfill-C восстановится лишь частично. Контр-мера —
   sweep порога вниз (20). Если и на 20 недобор — это сигнал, что для fulfill-C
   нужен DIV (но DIV нельзя глобально) → тогда обсуждать map-gated включение
   (вне правил: гибрид по map_type запрещён; вместо этого — более низкий REJ
   или комбинированный OR-гейт с осторожным DIV-порогом ~50, который дремлет на
   fulfill-A). Это уже edge-решение, фиксируется по данным TASK 3.

---

## TASK 3 — VALIDATION MATRIX

### Ограничения раннера (проверено)
- `scripts/run_remote.sh` → `benchmark.py`. Хост — из `.remote_host` (env `REMOTE_HOST` либо файл, gitignored).
- `--parallel 2 --threads 16` = 2 ячейки за прогон.
- **`--env-sweep KEY=v1,v2`**: ОДИН axis = одна переменная с N значениями.
  Несколько `--env-sweep` = ДЕКАРТОВО произведение (benchmark.py:3116-3118).
  → нельзя в одном прогоне задать ДВЕ разные переменные-ИМЕНИ по двум ячейкам;
  можно: одна var с двумя значениями, ЛИБО два сценария с ОДНИМ env.
- **`--steps` (дефолт 10000) переопределяет табличный `sim_ticks`** (fulfill-C
  sim_ticks=25000 — это per-scenario дефолт benchmark.py:500). На eval fulfill-C
  идёт 25000 тиков. **FLAG:** наши прогоны на 10000 → сигнал ОТНОСИТЕЛЬНЫЙ,
  eval-абсолют ~2.5× выше (как уже отмечено в iter1). Дефолты не перезаписываем
  без нужды (steps 10000 — штатный дефолт run_remote, его держим).
- Гейт читается из shipped-конфига ТОЛЬКО после пересборки (config.hpp в
  бинарнике). Для bench-валидации БЕЗ правки kDefaults используем env-override
  (`LORR_STEP_SYNC_RESOLVE_REJ=...`) на текущем бинарнике — он эквивалентен
  тому, что даст baked-дефолт (ридер: env wins). Это позволяет валидировать ДО
  коммита config-патча. После коммита kDefaults — gate активен и без env.

### Что нужно доказать
(a) REJ-гейт восстанавливает fulfill-C к ~8689 (локально, 10k).
(b) НЕ регрессирует fulfill-A, fulfill-B (+ плотная карта rand-A как proxy
    риска), т.е. там гейт дремлет (≈ baseline STEP).
Нужны baseline-числа (гейт off) для сравнения по каждой карте.

> Все прогоны: EPIBTX/STEP flagship (текущий kDefaults), `--parallel 2 --threads
> 16`, дефолт steps=10000, реальный pDelay (НЕ `--delay disable`). Гейт
> переключается env'ом `LORR_STEP_SYNC_RESOLVE_REJ` (значение `-1` = off =
> baseline). `LORR_STEP_SYNC_RESOLVE_DIV` НЕ трогаем (остаётся off).

### Последовательность (минимум прогонов, серийно — один build-каталог)

**RUN 1 — fulfill-C: baseline vs REJ=30 (главный recovery-тест).**
Один сценарий, один env-axis с двумя значениями (off, 30) = 2 ячейки.
```
./scripts/run_remote.sh --scenarios fulfill-C --parallel 2 --threads 16 \
    --planners EPIBTX --schedulers TOPK_HUNGARIAN_GREEDY --guidances DISABLE \
    --env-sweep LORR_STEP_SYNC_RESOLVE_REJ=-1,30
```
Ждём: ячейка `-1` ≈ 4399 (baseline STEP-коллапс, iter1), ячейка `30` → к 8689.
Если `30` недобирает — RUN 1b со sweep вниз:
```
./scripts/run_remote.sh --scenarios fulfill-C --parallel 2 --threads 16 \
    --planners EPIBTX --schedulers TOPK_HUNGARIAN_GREEDY --guidances DISABLE \
    --env-sweep LORR_STEP_SYNC_RESOLVE_REJ=20,40
```
(2 ячейки: 20 и 40 — закрывает рекомендованный диапазон вместе с RUN 1.)

**RUN 2 — fulfill-A: гейт дремлет? (главный регресс-риск, ac=5).**
```
./scripts/run_remote.sh --scenarios fulfill-A --parallel 2 --threads 16 \
    --planners EPIBTX --schedulers TOPK_HUNGARIAN_GREEDY --guidances DISABLE \
    --env-sweep LORR_STEP_SYNC_RESOLVE_REJ=-1,30
```
Ждём: ячейки `-1` и `30` совпадают в пределах шума (REJ дремлет, reject≈0).
Любой минус у `30` vs `-1` > шума = гейт ложно срабатывает → понизить
приоритет 30 / разбираться с reject-профилем fulfill-A.

**RUN 3 — fulfill-B (ac=3) + rand-A (плотная, proxy для bos/rand-A −риска).**
Два сценария, ОДИН env (gate=30) в одной ячейке каждый — но нам нужны и
baseline. Поэтому два прогона по 2 ячейки, или: используем то, что 2 сценария ×
1 env = 2 ячейки для gate-on, и берём baseline из ОТДЕЛЬНОГО прогона. Минимально:

RUN 3a (оба сценария, gate ON=30):
```
./scripts/run_remote.sh --scenarios fulfill-B rand-A --parallel 2 --threads 16 \
    --planners EPIBTX --schedulers TOPK_HUNGARIAN_GREEDY --guidances DISABLE \
    --env-sweep LORR_STEP_SYNC_RESOLVE_REJ=30
```
RUN 3b (оба сценария, baseline OFF=-1):
```
./scripts/run_remote.sh --scenarios fulfill-B rand-A --parallel 2 --threads 16 \
    --planners EPIBTX --schedulers TOPK_HUNGARIAN_GREEDY --guidances DISABLE \
    --env-sweep LORR_STEP_SYNC_RESOLVE_REJ=-1
```
Сравнить 3a vs 3b по каждой карте: ждём ≈ совпадение (гейт дремлет).

> Почему так, а не одним прогоном: `--env-sweep` с двумя значениями (-1,30) ×
> двумя сценариями = 4 ячейки, но `--parallel 2` гоняет по 2 → benchmark.py
> сделает это последовательными батчами в ОДНОМ прогоне (это допустимо и
> предпочтительнее). Эквивалентная компактная форма RUN 3:
```
./scripts/run_remote.sh --scenarios fulfill-B rand-A --parallel 2 --threads 16 \
    --planners EPIBTX --schedulers TOPK_HUNGARIAN_GREEDY --guidances DISABLE \
    --env-sweep LORR_STEP_SYNC_RESOLVE_REJ=-1,30
```
> (4 ячейки, parallel 2 → 2 батча; даёт baseline и gate-on для обеих карт в
> одном прогоне. Предпочесть эту форму, RUN 3a/3b — если нужно строго по 2
> ячейки/прогон.)

### Порядок и стоимость
Серийно (общий bench_build): RUN 1 → (RUN 1b при недоборе) → RUN 2 → RUN 3.
fulfill-A 10000 тиков × 10000 агентов — самый тяжёлый; ставить последним или
давать больше времени.

### Карты наибольшего регресс-риска (по iter1 + коду)
1. **fulfill-A** — ac=5, wholesale SYNC там −8%; главный тест «дремлет ли REJ».
2. **bos** (−5.5% wholesale) и **rand-A** (−3.9%) — rand-A проксируем в RUN 3;
   bos локально дорог, но если RUN 2/3 чисто — низкий остаточный риск (REJ ≠
   wholesale). **FLAG:** bos/orz/iron на eval НЕ валидируются этими прогонами
   полностью → отметить в submission, что shipped-REJ проверен на
   fulfill-A/B/C + rand-A, а eval-only карты идут на доверии к reject-дремоте.

---

## TASK 4 — SECONDARY GAINS (кратко)

Цель: поднять fulfill-C ВЫШЕ SYNC-уровня (~8689 локально / ~11820 eval),
оставаясь EPIBTX+STEP.

### Лост 1 — `LORR_STEP_PERIOD` (чаще ре-планировать → короче open-loop окно)
Код (executor_dispatch.cpp:3121-3131): `boundary_period = step_period_override>0
? override : action_cost`; `is_step_boundary` = `ts % boundary_period == 0`. На
fulfill-C `action_cost=10`. Period < 10 → боундари чаще → горизонт короче живёт
open-loop → меньше prediction-gap.
- **Корректность/безопасность (проверено частично):** механизм формально
  допускает sub-ac period (просто чаще зовётся боундари-ветка). НО: воркер на
  fulfill-C тратит avg/max 82/122ms (iter1), а `wait_until`-бюджет на боундари =
  `action_cost*action_time-5` (3247-3248). При period<ac боундари наступают
  чаще, чем worker успевает выдать СВЕЖИЙ горизонт под предыдущее окно → риск
  чаще ловить stale/ждать → потеря тиков (move_all_wait). Также staged-консумация
  Simulator рассчитана на ac-кратные окна; period не кратный ac может рассинхрить
  consume-rule. **Уверенность в безопасности sub-ac period: 5/10 — нужна
  проверка, что Simulator staged-consume и predicted-snapshot корректны при
  period≠ac (НЕ полагаться на коммент «sweep-инструмент»).**
- **Payoff:** потенциально высокий (бьёт в корень — open-loop окно), но
  пересекается с REJ-гейтом (тот УЖЕ закрывает грязные боундари). Маржинальный
  выигрыш поверх REJ неясен.
- **РАНГ: 2** (средний payoff, средний-высокий риск корректности). Тестировать
  ТОЛЬКО после того, как REJ-гейт зафиксирован, и отдельным sweep'ом
  `LORR_STEP_PERIOD=5,7` на fulfill-C с проверкой dead_tick / stuck.

### Лост 2 — decouple dijkstra recompute budget от action_cost-кэпа
Код (async_step_planner.cpp:357-383): PRE-solve recompute budget =
`max(30ms, remaining/3)`, на WAREHOUSE `dijkstra_warehouse` СНИМАЕТ budget_ms-cap
(`warehouse_uncap`, 373-381) → warehouse уже получает полный remaining/3 (≈327ms
по постановке задачи). То есть на warehouse кэп УЖЕ снят; «decouple от 980ms
action_cost cap» — по сути уже сделано для WAREHOUSE.
- **Payoff:** низкий-нулевой именно для fulfill-C, т.к. cap уже не действует на
  warehouse (проверено по `warehouse_uncap`). Дальнейшее увеличение доли (>1/3
  remaining) кradёт solve-бюджет → риск ухудшить координацию. dijkstra-HM и так
  даёт fulfill-B +24%/fulfill-A +13% (kDefaults коммент) — это уже включено.
- **РАНГ: 3** (низкий payoff: рычаг уже выбран для warehouse; высокий риск
  кражи solve-бюджета). Не приоритет.

### Итоговый ранг рычагов
1. **REJ-гейт (TASK 1-3)** — главный, бьёт ровно в prediction-gap, восстанавливает
   до SYNC. Это «обязательная» часть, не secondary.
2. **LORR_STEP_PERIOD sub-ac** — единственный реальный кандидат поднять ВЫШЕ SYNC
   (короче open-loop), но требует верификации корректности staged-consume при
   period≠ac. Только после REJ.
3. **dijkstra budget decouple** — почти no-op для fulfill-C (cap уже снят
   warehouse_uncap'ом); пропустить.

---

## Чек-лист для имплементатора (Вариант A)
1. config.hpp: 2 поля `int32_t step_sync_resolve_div/rej` в конце `EpibtxConfig`
   (после `bargaining`). Инициализировать в kDefaults в конце `.epibtx{}` (после
   `.bargaining`): `div=-1`, `rej=30`. Порядок designated-init = порядок полей.
2. executor_dispatch.cpp: в `step_sync_resolve_div_threshold()` (1893-1900) и
   `step_sync_resolve_rej_threshold()` (1914-1921) заменить `return -1;` на
   `return straple::get_config().planner.epibtx.step_sync_resolve_{div,rej};`.
3. Сборка/валидация — ТОЛЬКО `run_remote.sh` (RUN 1-3 выше).
4. Откат: kDefaults обе = `-1` → byte-identical flagship.
5. Док: обновить этот файл результатами + отметить eval-only карты (bos/orz/iron)
   как непокрытые локальной валидацией.
