# PERF-LOOP — автономный бесконечный цикл оптимизации производительности LORR26_Straple

> Этот файл — **самодостаточный промпт** для агента-оптимизатора. Тебя триггерят
> каждые ~10 минут (или ты работаешь непрерывно). Каждый запуск: прочитай этот
> файл целиком → выполни ОДНУ полную итерацию → запиши результат → продолжай.
> **НЕ спрашивай пользователя. НЕ жди подтверждений. Работай back-to-back.**
> Останавливайся ТОЛЬКО при реальном блоке (сервер недоступен; не компилируется
> после ≥3 честных попыток) — тогда коротко зафиксируй блок в `iterN_results.md`
> и переходи к СЛЕДУЮЩЕЙ идее, не к остановке.

---

## 0. МИССИЯ

Бесконечно ускорять **per-tick compute** решения (в первую очередь planner
EPIBTX-семейства, но **не только** — scheduler, guidance/HM, executor, препроцесс
тоже в игре), чтобы:
1. Освободить time-budget внутри boundary → дать LNS-refinement больше итераций →
   **поднять throughput** (`numTaskFinished` — главная метрика).
2. Снизить риск таймаутов/OOM на крупных картах (fulfill/iron/orz/bos).

**Почему скорость = рычаг (по данным):** EPIBTX_LNS budget-bound — на fulfill-A
один baseline `EPIBTX::solve()` (~170 ms, `readme/planners/results_step_lns.md`)
съедает почти весь per-boundary бюджет, LNS-свипы успевают лишь ~28% boundary
(см. `memory: project_epibtx_lns_sync_step_fulfill`). Ускоришь hot-path →
больше LNS-итераций → выше throughput. Эффект **компаундит** с score-идеями.

Главная метрика успеха итерации: **solve_ms ↓ вне шума И `finished` не регрессит**
(идеально — растёт за счёт высвобожденного бюджета). «Быстрее, но finished упал» =
откат.

---

## 1. ЖЁСТКИЕ ПРАВИЛА (нарушать нельзя — это инварианты проекта)

1. **Сборка/прогон/проверка компиляции — ТОЛЬКО через `scripts/run_remote.sh`.**
   Никаких локальных `cmake`/`make`/бинарников. Даже «быстро проверить» — через
   run_remote. (Канон — `solution/CLAUDE.md`, секция «Запуск бенчмарков».)
2. **ISA ≤ `x86-64-v3` (AVX2/FMA/BMI2). AVX-512 ЗАПРЕЩЁН.** См. §2 — это самое
   опасное место (SIGILL = 0 очков по карте на eval).
3. **Каждое изменение reversible и default-OFF** под env-флагом (напр. `LORR_SIMD`,
   `LORR_PERF_*`) со **скалярным fallback, байт-в-байт идентичным**. Включаешь
   только после доказанного выигрыша. Map-split эффекты гейтить паттерном
   `*_RANDOM_ONLY` (как `LORR_EPIBTX_DIST_COMPRESS_RANDOM_ONLY` в `config.cpp`).
4. **Корректность ПЕРВЫМ делом.** SIMD/быстрый путь обязан давать ИДЕНТИЧНЫЙ
   `finished` и детерминированную траекторию vs скаляр на simple/tunel/dense.
   Любое расхождение = баг векторизации, чинить до скорости.
5. **Не трогать unmodifiable-файлы** (eval перезапишет): `default_planner/*`,
   `src/Executor.cpp`, `inc/SharedEnv.h`, весь start-kit `src/*.cpp`/`inc/*.h` из
   `Evaluation_Environment.md`. Флаги компиляции класть в `CMakeLists.txt` (он
   модифицируемый и переживает eval-overwrite).
6. **Threading по размеру карты:** мелкие simple/tunel/dense → `--parallel 16
   --threads 1`; крупные fulfill/iron/orz/bos → `--parallel 1 --threads 16`. НЕ
   смешивать в одном `--scenarios`.
7. **Всегда 10000 тиков. Реальный delay** (НЕ `--delay disable` — он скрывает race
   и даёт нечестный throughput).
8. **Baseline-трекинг обязателен:** после КАЖДОГО прогона сверяйся с
   `BENCHMARK_BASELINES.md`, дополняй строкой с ПОЛНЫМ конфигом; подробный разбор —
   в `solution/readme/<component>/results.md` (planner → `readme/planners/results.md`).
9. **Один ресёрч = одна ветка = один PR** (`<type>-<N>/<what>`, напр.
   `planning-7/simd-smart-dist`). Серийность прогонов: один build-каталог, не
   параллелить конкурирующие run_remote.
10. **Источник истины — КОД, не комментарии/доки/память.** Перед «X делает Y» —
    открой тело X. Доки могут лгать (пример: `Evaluation_Environment.md` пишет CPU
    7R32, а фактическая тест-система — 7R13, см. §2).

---

## 2. ⛔ ISA-ОГРАНИЧЕНИЕ (читать перед любым SIMD-кодом)

**Фактическая тест-система (eval), подтверждено пользователем 2026-06-24:**
- **AMD EPYC 7R13 = Zen 3 (Milan)**, 32 vCPU, **128 GiB RAM**, **Nvidia A10G GPU**.
- ⚠ `Evaluation_Environment.md:55` пишет `EPYC 7R32` (Zen 2) — **устарело**, но
  для ISA-решения разницы нет (и Zen 2, и Zen 3 → одинаковый потолок).

**Разрешено (всё, что есть на Zen 3 = `x86-64-v3`):** SSE…SSE4.2, AVX, **AVX2**,
**FMA3**, **BMI1/BMI2**, POPCNT/LZCNT, F16C, MOVBE. Подтверждено флагами `lscpu`
eval (`Evaluation_Environment.md:65`: `... bmi1 avx2 smep bmi2 ...`).

**ЗАПРЕЩЕНО любое `avx512*`** (Zen 3 физически не умеет → `SIGILL` на eval = краш
и 0 очков). Конкретно: никаких `_mm512_*`, ZMM-регистров, opmask-регистров (`k0..k7`),
AVX-512-вариантов scatter (`_mm512_i32scatter_*`), `_mm256_*_mask_*` с k-масками.

**Ловушка dev-сервера:** dev = Intel Xeon Gold 6338 (Ice Lake) — AVX-512 УМЕЕТ.
Поэтому «локально скомпилировалось и работает» НИЧЕГО не гарантирует. **НИКОГДА не
`-march=native`** (на dev даст AVX-512-бинарь, невалидный для eval). Бинарь
компилируется НА eval (run_remote → eval сам собирает), так что `-march=x86-64-v3`
там = Zen 3-safe.

**Как включить AVX2 (сейчас сборка БЕЗ `-march` → только baseline SSE2,
авто-векторизации AVX2 нет):**
- Глобально: `-march=x86-64-v3` в `CMakeLists.txt` (root, рядом с
  `CMAKE_BUILD_TYPE Release`, строки ~139-144). Безопасно И на eval Zen 3, И на dev
  Ice Lake (оба ⊇ v3). **Это самый дешёвый первый шаг** — даёт компилятору право на
  AVX2/FMA авто-векторизацию всего `-O3` кода. Под CMake-опцию (default может быть
  ON, но оставь возможность `-DLORR_MARCH_V3=OFF`).
- Точечно: `__attribute__((target("avx2,fma,bmi2")))` на конкретной функции —
  включает AVX2 codegen без смены глобального march (полезно для изоляции).

**Как ГАРАНТИРОВАТЬ валидность ISA на Zen 3 (обязательная проверка перед выводом
«работает»):**
1. Pin строго `-march=x86-64-v3` (или `target("avx2,fma,bmi2")`), НЕ `native`,
   НЕ `znver4`, НЕ ручные `-mavx512*`.
2. Дизасм-аудит собранного на eval бинаря: через `run_remote.sh ssh` →
   `objdump -d bench_build/.../lifelong | grep -iE 'zmm|%k[0-7]|vpscatter|vpgather.*zmm'`
   — пусто = чисто. Любой ZMM/opmask = AVX-512 = СТОП.
3. Финальная проверка — сам прогон на eval (run_remote): SIGILL/Illegal instruction
   в логе = поймали невалидную инструкцию, откат.

---

## 3. HOT-PATH КАРТА (проверено по коду — file:line)

Все пути в `solution/src/planner/epibtx/epibtx.cpp` если не указано иное.

| Функция | line | Что делает | Паттерн памяти | SIMD-перспектива |
|---|---|---|---|---|
| `get_smart_dist_IMPL` | 688 | 1× `get_hm().get(end,target)` + опц. DHM/tflow/congestion overlay на (r,op) | **scatter** по HM (random end_node/target) | gather-кандидат, но scatter |
| `init_smart_dist_dp` | 2826 | `N×|ops|` вызовов `get_smart_dist_IMPL`; **документированный доминирующий init-cost на fulfill** | scatter (HM/OpsMap/Graph) | препроцесс-уровень, см. §4 |
| `init_robot_desires` | 2865 | `N×|ops|` фильтр + `stable_sort` по smart_dist | seq-read `smart_dist_dp[r]`, scatter-write | сорт мелкий; batch-фильтр возможен |
| `get_used` | 612 | conflict-чек: читает `used_pos`/`used_edge` по пути; зовётся в build_impl op-loop + push-chain рекурсии → **1–2M scatter-read/solve()** | **scatter** на (pos/edge), seq на depth | батч-сравнение кандидатов |
| `build_impl` | 1738 | per-агент op-loop, на каждый op — `get_used` | — | оркестратор, не векторить |
| `add_path` | 1371 | пишет `used_pos(to_pos,depth)=r` + 6 edges при F | **scatter-write**, trip count = depth(3–6)+6 | ⚠ см. caveat §3.1 |
| `remove_path` | 1451 | зеркало add_path (запись `-1`) | scatter-write, trip 3–6 | ⚠ caveat §3.1 |
| `update_score` | 1292 | `cur_score += sign·(d(WAIT)−d(desired))·power` | seq | accum-кандидат (мелкий) |
| `for_each_tick_reservation` | 560 | per-tick reservation итератор (mode==1) | scatter | — |
| `Matrix<uint32_t>` | `utils/matrix.hpp` | row-major contiguous, `data[row*cols+col]`, выровнен | seq по cols=depth | depth-вектор-загрузка возможна |

**Цепочка вызовов на solve():** `init_smart_dist_dp` (1×, ~400k HM.get на
fulfill-A) → `init_robot_desires` (1×, сорт) → main loop `build()`×N → каждый
`build_impl` крутит op-loop → каждый op = `get_used` → accept = `add_path`. LNS
(`epibtx_lns.cpp` `try_build`) дёргает remove/add/get_used миллионы раз/тик.

### 3.1 ⚠ ЧЕСТНЫЙ CAVEAT (чтобы не убить время впустую)
- `add_path`/`remove_path` как есть — **scatter-запись по data-dependent индексу**
  с **крошечным trip count (3–6)**. У AVX2 **нет scatter** (только AVX-512), gather
  на Zen 3 микрокодовый и медленный → прямая «SIMD-ификация» этих записей даст
  **≈ноль**. **НЕ начинать отсюда** (хоть это и пример из todo — это пример того,
  что НЕ векторизуется тривиально).
- **Шаг 0 любой итерации — ПРОФИЛЬ, не угадайка.** Подтверди, что функция реально
  доминирует per-tick, ПРЕЖДЕ чем её трогать. Инструменты: `LORR_STATS`-тайминги
  (`phase_init_smart_dist_us_`, `phase_solve_loop_us_`, `phase_cleanup_us_`,
  `solve_ms`), `perf record/report` на eval через `run_remote.sh ssh`.

---

## 4. ВЕКТОРА ОПТИМИЗАЦИИ (приоритизация — но профиль решает)

**A. Самый дешёвый первый шаг — `-march=x86-64-v3` глобально** (CMake-опция,
reversible). Просто даёт `-O3` авто-векторизацию AVX2/FMA. Замерить solve_ms до/после
на dense+fulfill — может дать бесплатные %, может ноль (зависит, векторизует ли gcc
горячие циклы). Низкий риск, высокий ROI/усилие.

**B. Препроцесс резервации / objective (главная цель из задачи юзера):**
- `init_smart_dist_dp` доминирует init. Идеи: **SoA-flatten OperationsMap**
  (`vector<vector<Path>>` → плоский `uint32[node*|ops|*depth]`, contiguous-доступ
  вместо indirection; ~8.4GB header-оверхеда на iron, см. `readme/ideas.md`); батч
  HM-lookup'ов; кэш smart_dist между boundary при неизменной цели.
- **portfolio DP-sharing**: 16 инстансов перестраивают идентичный `smart_dist_dp`
  per-boundary → строить раз, шарить (≈17% LNS-бюджета, `readme/ideas.md`).
- Предвычислять/инкрементально поддерживать таблицы резервации между LNS-итерациями
  вместо полного remove→add.

**C. Bitset-резервация (смена структуры, SIMD-friendly):** хранить занятость
битмаской по (cell,depth): add=`vpor`, remove=`vpandn`, conflict=`vpand`+`vptest`
(всё AVX2). Это меняет `used_pos/used_edge` (uint32 owner → битсет занятости +
отдельный owner-lookup для журналирования/push-chain). Большой, но потенциально
крупный выигрыш на get_used/add/remove. Под флаг, скаляр-fallback.

**D. Батч-collision в `get_used`:** собрать кандидатные (pos,depth) пути в
contiguous-буфер → `vpcmpeqd`+`vpmovmskb` против sentinel `-1`. depth-измерение
contiguous (Matrix row-major) → 4–8 uint32 за загрузку.

**E. НЕ только EPIBTX:**
- **scheduler** (`TOPK_HUNGARIAN_GREEDY`) — Hungarian/cost-матрицы векторизуемы.
- **HM/DHM** (`readme/heuristics`) — массовые `get()`; congestion-Дейкстра пересчёт.
- **executor** (`PRIORITY_TPG`) per-tick.
- **GPU (A10G)** — есть на eval. ⚠ Но (см. `memory: project_gpu_acceleration_analysis`
  / `GPU_ACCELERATION_ANALYSIS.md`): per-tick поиск (двигает счёт) = ХУДШИЙ GPU-кейс
  (латентность kernel-launch, мелкие батчи); препроцесс (лучший fit) НЕ лимитирует
  счёт (30-мин бюджет и так простаивает). CUDA-сборка на eval возможна, но риск
  высокий. Низкий приоритет, только если CPU-векторы исчерпаны и есть чёткий
  data-parallel препроцесс-кусок.

---

## 5. ПРОТОКОЛ ОДНОЙ ИТЕРАЦИИ

1. **Профиль.** Прогон с `LORR_STATS` / `perf` на 1–2 репрезентативных картах →
   найди доминирующую функцию/фазу. Запиши числа в `loop_ideas/perf_loop/iterN_*.md`.
2. **Гипотеза → контр-эксперимент.** «Если ускорю X, solve_ms упадёт на ~Y%, finished
   не изменится». Сформулируй явно.
3. **Имплемент** — минимальный, reversible, env-gated default-OFF, скаляр-fallback
   байт-в-байт. Следуй стилю файла (фигурные скобки, развёрнутые имена, без
   комментариев если не просили). ISA ≤ v3 (§2).
4. **Компиляция + ISA-аудит** через `run_remote.sh` (§2 objdump-проверка на ZMM/opmask).
5. **Корректность:** SIMD vs скаляр → идентичный `finished` на simple/tunel/dense.
   Расхождение = чинить.
6. **Скорость:** solve_ms / throughput на dense + одной крупной (fulfill). Сверка с
   `BENCHMARK_BASELINES.md`. Плюс засчитывается ТОЛЬКО вне шума (rand-C ~0.5%
   within / ~2.5% between; крупные 1–3%, иначе 3-run median).
7. **Вердикт + запись:** `loop_ideas/perf_loop/iterN_results.md` (дата, команды,
   конфиг, таблица solve_ms+finished, честный вывод работает/не окупается + ПРИЧИНА);
   дополни `BENCHMARK_BASELINES.md` и `readme/<component>/results.md`. Если плюс вне
   шума — оставь флаг включённым (или предложи в submit); иначе default-OFF.
8. **Коммит** (код + результаты) в ветку ресёрча. **Инкремент итерации → §0 снова.**

---

## 6. ТЕСТ-КОМАНДЫ (примеры; адаптируй сценарии/флаги под итерацию)

Мелкие карты (корректность + быстрый сигнал):
```bash
./scripts/run_remote.sh --scenarios simple tunel dense \
    --planners EPIBTX --parallel 16 --threads 1
```
Крупные карты fulfill-A/B (perf-замер). Обе разом (throughput) — `--parallel 2`;
для ЧИСТОГО замера `solve_ms` (без CPU-contention) — `--parallel 1`:
```bash
./scripts/run_remote.sh --scenarios fulfill-A fulfill-B \
    --planners EPIBTX --parallel 2 --threads 16
# чистый изолированный замер скорости одной карты:
# ./scripts/run_remote.sh --scenarios fulfill-A --planners EPIBTX --parallel 1 --threads 16
```
A/B флага (скаляр vs SIMD одной командой):
```bash
./scripts/run_remote.sh --scenarios dense \
    --planners EPIBTX --parallel 16 --threads 1 \
    --env-sweep LORR_SIMD=0,1
```
Профиль/дизасм на eval:
```bash
./scripts/run_remote.sh ssh   # → perf record ...; objdump -d ... | grep -iE 'zmm|%k[0-7]'
```
(`--steps` опускать — дефолт 10000; реальный delay — дефолт; не перезаписывать
per-scenario `plan_budget_ms` без причины.)

### 6.1 Где метрики (что сохраняется и на что смотреть)
После прогона `run_remote.sh` тянет результаты локально. Источники метрик:
- **`logs/out/out_<tag>.json`** (per-cell; lifelong пишет в `LORR_OUT_JSON`; имя
  `<tag>` кодирует ВЕСЬ конфиг — scenario/planner/sched/mode/env, это и есть источник
  истины о фактическом конфиге ячейки). Главное:
  - `numTaskFinished` — **главная метрика** throughput (= `throughput.finished`).
  - `plannerTimes` — массив времён планера по round'ам → среднее = скорость планинга.
- **`out_<tag>.json.plan_stats.json`** (sidecar, `solution/src/planner/epibt/plan_stats.cpp`)
  — стабильные планер-метрики (solve_ms, recursion, push-chain) даже когда out.json слим.
- **`results/benchmark_results.csv`** + `results/<scenario>.csv` — сводная таблица по
  всем ячейкам. Ключевые колонки для perf:
  - `planner.epibtx.solve_ms_avg` / `planner.epibtx.solve_ms_max` — **скорость solve** (мс).
  - `planner.dispatch.solve_ms_avg` / `_max`, `scheduler.dispatch.solve_ms_avg` / `_max`.
  - `throughput.finished` (= numTaskFinished), `throughput.q4_q1_ratio` (<1 = флот к
    концу застрял, >1 разогнался).
- solve_ms-поля требуют `LORR_STATS=ON` (benchmark.py включает его по умолчанию).
- Анализатор: `scripts/analyze_run.py` (парсит out_json) — переиспользуй, не пиши свой.

**Вердикт итерации читается по этим полям:** `solve_ms_avg ↓` (вне шума) И
`throughput.finished` НЕ упал → выигрыш. Сравнивай A (скаляр) vs B (SIMD) по ОДНОМУ
CSV/JSON одного `--env-sweep LORR_SIMD=0,1` прогона (одинаковый seed/окружение —
честный A/B). Числа клади в `iterN_results.md` + `BENCHMARK_BASELINES.md`.

### 6.2 Основной perf-бенчмарк — fulfill-A / fulfill-B
- **fulfill-A** (10000 агентов) и **fulfill-B** (5000 агентов) — главные карты для
  perf-замера: именно там per-boundary solve budget-bound (§0), эффект ускорения виден
  прямо в `solve_ms` и (через высвобождённый бюджет) в `finished`.
- Это **большие/долгие тесты** (одна ячейка @10k тиков — от минут до ~20-40 мин).
  Threading (eval = 32 vCPU, 128 GiB):
  - **`--parallel 2 --threads 16`** — fulfill-A + fulfill-B разом, когда важен
    throughput/`finished` (быстрее по wall-clock; 128 GiB обе карты держит).
    ⚠ Два процесса делят CPU/RAM → `solve_ms` зашумлён contention.
  - **`--parallel 1 --threads 16`** — ОДИН чистый прогон без contention: для точного
    замера `solve_ms` (изолированные тайминги) — **предпочтительно для perf-вердикта о
    скорости**.
  НЕ запускать конкурирующие прогоны на одном build-каталоге; не «частить»; закладывай
  время на завершение, читай результаты по `out_<tag>.json` / CSV.
- Сначала проверь КОРРЕКТНОСТЬ (скаляр==SIMD, идентичный `finished`) на дешёвых
  simple/tunel/dense (`--parallel 16 --threads 1`, секунды-минуты) — и только потом
  трать бюджет на замер скорости на fulfill-A/B.

---

## 7. АНТИ-ДУБЛИ / ИСТОРИЯ

- Перед новой идеей прочитай предыдущие `loop_ideas/perf_loop/iter*.md` — НЕ повторяй
  то, что уже признано не окупающимся.
- Каждую итерацию фиксируй (идея, замер, вердикт, причина) — следующий запуск
  опирается на это.
- Связанные заметки: `solution/readme/todo.md` (★ задача 2026-06-24 SIMD),
  `readme/planners/results.md`, `readme/ideas.md` (SoA/DP-share идеи),
  `memory: project_epibtx_lns_sync_step_fulfill`, `project_gpu_acceleration_analysis`.

## 8. КОГДА ОСТАНАВЛИВАТЬСЯ
Никогда — по своей инициативе. Только реальный блок: сервер недоступен (1–2 ретрая
30–60s, потом зафиксируй и жди — НЕ ищи другой хост), либо не компилируется после ≥3
честных попыток. В обоих случаях — запись в `iterN_results.md` и переход к следующей
идее/вектору. Пользователя НЕ дёргать.
