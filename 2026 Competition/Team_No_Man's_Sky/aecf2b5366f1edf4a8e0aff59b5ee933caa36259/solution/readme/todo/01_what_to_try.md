# ★ ЧТО ПОПРОБОВАТЬ (приоритет) — полный каталог в [ideas.md](../ideas.md)

Здесь — курируемый шорт-лист «что пробовать сейчас». Детали, обоснования, prior-art и
слепые зоны — в [ideas.md](../ideas.md). Перед выводом «улучшили» — правила шума оттуда
(maze-A/B+room-A/B+rand-A/B/C/D ~2.5% between-run → ≥3-run median; one-step score — лжец, мерить только `finished`).

1. **[🧪 готово, нужен прогон] Spatial-spread heatmap (+4.2% maze-A/B+room-A/B+rand-A/B/C/D / +4.3% rand).** Единственная
   идея с воспроизводимым 3-rep median, уже реализована (`stuck_spread_mode=1`, `stuck_radius=2`),
   но default-off. Блокер: НЕ прогнан regression-чек — `stuck` не iron-gated, кормит penalty на
   iron (F=2.2M). Прогнать env-sweep `LORR_EPIBTX_STUCK_SPREAD_MODE=0,1`: tunel (p16×t1,
   следить tunnel-16/14/12) + iron/fulfill-A/orz (p1×t16, 10k). Чисто → флипнуть 3 int в kDefaults.
2. **[💡] At-goal heatmap poisoning fix.** PRESENCE-коллектор (executor-side) считает агентов,
   припаркованных НА цели, как congestion → MAXNORM/field_max душит реальные пробки. Баг СИГНАЛА
   выше тюнингов lambda; planner-side уже скипает at-goal (epibtx.cpp:3266), executor-side нет.
   `LORR_EPIBTX_STUCK_SKIP_AT_GOAL` (default off) → A/B rand-C×3 + fulfill-B.
3. **[💡] CPU-профиль fulfill/iron ПЕРЕД speed-идеями + nested-thread-guard.** Профиля per-tick
   hot-path нет (правило wiki нарушается); speed-идеи спорят по комментам. Снять профиль, починить
   256-thread oversubscribe — перетасует весь speed-тир (dp-reclaim, SoA) и купит бюджет, что
   компаундит со всем остальным.
4. **[🔧 cleanup, 2026-06-20] Добить `LORR_STAT()` / `LORR_STATS` — чтобы выключать ВСЮ статистику
   (ничего не считать и не сохранять).** Введён единый compile-gate
   [`solution/src/utils/stats.hpp`](../../../solution/src/utils/stats.hpp): макрос `LORR_STAT(...)` +
   тип-обёртка `StatCounter<T>` (мутации no-op / чтение 0 при OFF). CMake `option(LORR_STATS OFF)`,
   `compile.sh` → OFF (submission чистый), `benchmark.py` → `-DLORR_STATS=ON` по дефолту + флаг
   `--no-stats`. **EPIBTX** загейчен и проверен (OFF и ON компилируются; finished байт-в-байт на
   детерминир. simple-1/maze-A; OFF быстрее на budget-bound). **ОСТАЛОСЬ, чтобы `LORR_STATS=OFF`
   реально занулял ВСЁ:**
   - **(a) MSEPIBTX / plan_stats (~58 сайтов)** ещё НЕ загейчены: `_run_`/`_us_` счётчики в
     `msepibtx*.{hpp,cpp}` (→ `StatCounter`), весь `PlanStats` (vector'ы/`bucket_*` в
     `planner/epibt/plan_stats.{hpp,cpp}`) + sidecar `plan_stats.json` (→ `#ifdef LORR_STATS`).
     Non-flagship (в сабмите PEPIBTX_LNS→EPIBTX не исполняются), но для полноты.
   - **(b) Аудит «ноль при OFF»:** пройти ВСЕ stat-сайты (counters / chrono-тайминги / histograms +
     **запись metrics в `out.json`** через dispatch/`metrics.planner.*`) и убедиться, что при OFF
     ничего не вычисляется и не сериализуется.
   - **НЕ трогать функциональные счётчики** (`recursion_counter`, `visited_counter`,
     `cur_push_chain_depth_`, `multi_attempts_build_`) — они влияют на ПОВЕДЕНИЕ решения,
     загейтить их = молчаливый регресс (сборка не поймает; проверять ON==OFF на детерминир. карте).
5. **[💡] Расширить EPIBTX: резервация по ТИКАМ вместо шагов + развилка перебора ходов.** Сейчас
   EPIBTX резервирует ресурсы по step'ам (op-depth: `used_pos[pos][depth]`/`used_edge[edge][depth]`).
   Попробовать резервацию прямо по ТИКАМ (`used_pos[node][tick]`/`used_edge[edge][tick]`) — больше
   параллелизма (потоковое движение через bottleneck-клетку в разные тики). **Две развилки перебора
   возможных ходов агента:** (1) через **A\*** (поиск пути в per-tick reservation table — гибче, не
   ограничен фиксированным op-pool), (2) через **старый механизм** (operations-pool как сейчас).
   NB prior-art: per-tick reservation УЖЕ реализована в **`EPIBTX_TICK`**
   (`planner/epibtx_tick/epibtx_tick.{hpp,cpp}`, `used_pos[node][tick]` на `T = depth × action_cost`) —
   брать его как старт; новизна именно в **A\*-переборе ходов** поверх tick-модели вместо op-pool.

Остальные ~13 идей (within-partition wall-aware на iron, penalty_cap против tunnel-collapse,
anti-starvation task-age в scheduler, next-leg-progress objective, portfolio-диверсификация,
bos graceful-degradation, SoA preprocess-layout и др.) — в [ideas.md](../ideas.md) по тирам.

**★★ БАГ (2026-06-15): PEPIBTX_LNS2 крашился на fulfill-B — РЕШЁН 2026-06-16 ★★**
- Симптом: real-sim fulfill-B → PEPIBTX_LNS2 нет валидного out.json (segfault, wall~1001s),
  EPIBTX=29668 / EPIBTX_LNS=34712 работали.
- **КОРЕНЬ (НЕ optimistic-concurrency, НЕ OOM, НЕ feasibility):** `PEPIBTX_LNS2` отсутствовал в
  `async_step_lns_enabled_here()` (executor_dispatch.cpp:2154) → adaptive-бюджет НЕ включался →
  worker-бюджет = cap (period·action_time−20 ≈280ms) → consume-блок в `wait_until` > action_time
  (100ms) → `Simulator::move` штампует dead-tick `record_planned_movements` в timeout-loop →
  переполнение `chunked_planner_movements` → SIGSEGV (`std::list::_M_hook`). solve_mt сам здоров
  (verify: pos/edge_mismatch=0 на 200 снапшотах). EPIBTX_LNS/PEPIBTX_LNS были в gate → adaptive
  держал блок ≤ move budget → не падали. Тот же класс, что PEPIBTX_LNS gate-фикс.
- **ФИКС:** +`PEPIBTX_LNS2` в `async_step_lns_enabled_here()` (1 строка). Верификация
  (run_remote fulfill-B 16t 10k): MT=34732 (краша нет) ≈ EPIBTX_LNS=34789 (−0.16%, шум). См.
  `BENCHMARK_BASELINES.md`. (iron-краш MT из project_pepibtx_lns2_state — вероятно тот же корень,
  проверить отдельно.)

**★ ОТКРЫТЫЕ РЫЧАГИ (следующее, по убыванию готовности):**
1. **compact-grow на iron** — реализован (`LORR_HM_CLUSTER_COMPACT_GROW=1`, default-off), но
   score НЕ протестирован. Бенч: iron cluster10 naive vs compact (parallel1 threads16). Компактные
   кластеры → tighter block_dist → возможно ещё на iron.
2. **Лучшая кластеризация iron** — Lloyd-релаксация / farthest-point / центроидальные seeds
   (компактнее → выше скор). Идеи: `loop_ideas/iter1_clustering_quality.md`.
3. **Sparse near-store** — block_dist только для близких пар пар → cluster4-6 при безопасной
   памяти → тоньше cluster10. Большой потенциал на iron. `loop_ideas/iter1_memory_partitions.md`.
4. **within-cluster c2r** — точнее within (сейчас wall-blind manhattan). `loop_ideas/iter1_within_and_correctness.md`.
5. (Вне iron-HM: общая оптимизация сабмита — scheduler/executor/LNS — вне этой ветки.)

**★ НОВАЯ ЗАДАЧА (2026-06-16): попробовать заюзать GPU (A10G) — самое добротное DHM**
- Прочитать `wiki/gpu_acceleration.md` (полный многоагентный разбор: GPU есть в eval и
  собираем — A10G+CUDA 11.8 в Docker-базе; per-tick поиск PIBT/LNS = ХУДШИЙ GPU-кейс; препроцесс
  heuristic-matrix = лучший fit, но не лимитирует счёт (бюджет 30 мин); разгрузка CPU модест/недоказана).
- **Лучший кандидат — DHM** (`DynamicHeuristicMatrix` congestion recompute, `dynamic_heuristic_matrix.cpp`,
  amortized, сейчас default-off): batched multi-source SSSP, latency-tolerant (вне критического пути),
  ~5–15× vs CPU + позволяет пересчитывать ВСЕ строки вместо capped/stale subset (выигрыш КАЧЕСТВА, не
  только скорости — сейчас CPU режет targets-per-pass чтобы влезть в бюджет). Тот же кернел годится и для
  scheduler-DHM.
- Порт под флагом `LORR_ENABLE_CUDA` (default-off) + runtime `cudaGetDeviceCount>0` fallback (без краша
  если GPU нет); `.cu` на `CUDA_STANDARD 17` за `extern "C"` (nvcc 11.8 не умеет C++20 device); линк
  только в `lifelong`. A/B вне шума на больших картах (fulfill/iron 1-run variance 1–3%).

**✗ ЗАКРЫТО НЕГАТИВОМ (2026-06-24): SIMD-ускорение горячих циклов EPIBTX — НЕ ОКУПИЛОСЬ**
(было «★ НОВАЯ ЗАДАЧА». Полный разбор: [`loop_ideas/perf_loop/iter1_march_v3.md`](../../../../loop_ideas/perf_loop/iter1_march_v3.md),
[`iter2_profile.md`](../../../../loop_ideas/perf_loop/iter2_profile.md); сводка — `BENCHMARK_BASELINES.md` секция «perf-loop».)

> **РЕЗУЛЬТАТ perf-loop (ветка `perf-1/march-v3-avx2`, 2 итерации; код УДАЛЁН из main как негатив, разбор сохранён):**
> 1. **global `-march=x86-64-v3` (AVX2/FMA) = ноль.** finished flat (maze-A/B+room-A/B+rand-A/B/C/D Σ8 −0.25%, fulfill-A
>    +0.28% — оба в шуме), solve_ms не падает. objdump подтвердил: AVX2 эмитится (8206 инстр.),
>    но в ХОЛОДНОМ коде; 0 AVX-512 (Zen3-safe). Код (CMake `LORR_MARCH_V3` + benchmark.py `--march-v3`)
>    **УДАЛЁН** из main как не окупившийся; параметры (`-march=x86-64-v3 -ffp-contract=off`, fallback
>    haswell) и метод ISA-audit (`objdump | grep zmm/opmask`) сохранены в этом разборе для повтора.
> 2. **Профиль fulfill (diag phase_us) опроверг гипотезу «init доминирует»:** реально доминирует
>    **solve_loop / `get_used` = 56.6%** (+ seed 17%, init_smart_dist лишь 11%, cleanup 10%) →
>    **hot-path ~85% scatter / memory-latency-bound** (conflict-чек по `used_pos`/`used_edge` по
>    data-dependent индексам). Zen 3 НЕ имеет быстрого gather/scatter → классический AVX2 здесь
>    неприменим (подтверждает caveat ниже).
> 3. **Software-prefetch (MLP) в `get_used` = ноль.** maze-A/B+room-A/B+rand-A/B/C/D EPIBTX_LNS A/B (`LORR_EPIBTX_PREFETCH=0/1`):
>    Σ8 −0.27% (шум) — OoO-движок Zen3 (окно ~256) уже перекрывает мелкий trip (depth 3); плюс на
>    maze-A/B+room-A/B+rand-A/B/C/D резервации влезают в L1/L2 (промахов нет). На fulfill (used_edge ≈3.4MB > L2, промахи есть)
>    замер INCONCLUSIVE — parallel=2 даёт memory-contention. Prefetch-код в `get_used` **УДАЛЁН**
>    (не окупился, чтобы не захламлять hot-path).
> 4. **Измерение:** finished стабилен ±0.6%, solve_ms шумит ±15% между прогонами → мерить perf надо
>    через budget-bound **LNS finished**, не solve_ms.
>
> **Вывод (что НЕ пробовать снова):** глобальная авто-векторизация и точечный prefetch на
> reservation-hot-path не дают выигрыша — он scatter/memory-bound, не compute-bound. Остающиеся
> (нереализованные) рычаги, если возвращаться: bitset-резервация (cache-density used_edge на fulfill,
> §4.C-идея ниже — большой рискованный рефактор, коин-флип) / пивот на scheduler-HM contiguous-циклы /
> алгоритмическое сокращение объёма вызовов get_used. **SIMD-код удалён из main** (не окупился, не
> захламлять); метод ISA-audit и все находки — в этом разборе + `loop_ideas/perf_loop/`.

---

Исходное описание задачи (для контекста, гипотеза не подтвердилась — см. РЕЗУЛЬТАТ выше):
Цель: заиспользовать SIMD для ускорения hot-path EPIBTX-семейства (пример юзера — `add_path`,
`remove_path` и прочие), чтобы освободить per-tick бюджет (компаундит со score-идеями). Но
набор инструкций — строго тот, что есть на EVAL-железе.

- **⛔ ЖЁСТКОЕ ОГРАНИЧЕНИЕ ISA (eval = AMD EPYC 7R13 = Zen 3, выяснено 2026-06-24):**
  - Разрешено ТОЛЬКО до уровня **`x86-64-v3`**: SSE…SSE4.2, AVX, **AVX2**, **FMA3**, **BMI1/BMI2**,
    POPCNT/LZCNT, F16C.
  - **ЗАПРЕЩЕНО любое `avx512*`** — Zen 3 их физически не умеет → `SIGILL` (Illegal instruction)
    на eval = краш и 0 очков по карте. Наш dev-сервер (Intel Xeon Gold 6338 / Ice Lake) AVX-512
    УМЕЕТ → НЕ доверять локальному «скомпилировалось/работает» и НЕ собирать `-march=native` на
    dev (даст невалидный для eval бинарь).
  - Сборка СЕЙЧАС без `-march` (проверено: `CMakeLists.txt` — только `CMAKE_BUILD_TYPE=Release`;
    `benchmark.py` `configure_build` → `-DCMAKE_BUILD_TYPE=Release`, без march) → эмитится лишь
    baseline SSE2, AVX2-кода нет. Чтобы реально включить AVX2: либо глобально **`-march=x86-64-v3`**
    (безопасно И на eval Zen 3, И на dev Ice Lake — оба ⊇ v3), либо точечно
    `__attribute__((target("avx2,fma")))` на функции без смены глобального march. Бинарь
    компилируется НА eval (LORR компилит сорс) → `x86-64-v3` там = Zen3-safe. Pin к `x86-64-v3`
    (или `znver3`, если тюним только eval-codegen), **НЕ** `native`.

- **Целевые hot-path (проверено по коду):**
  - `EPIBTX::add_path` (`epibtx.cpp:1371`), `EPIBTX::remove_path` (`:1451`): пишут резервации
    `used_pos(to_pos,depth)=r` / `used_edge(edge,depth)=r` (`used_pos`/`used_edge` — `Matrix<uint32_t>`
    = robot_id, объявлены в `epibtx.hpp`). Базовый `EPIBT::add_path/remove_path` (`epibt.cpp:129/154`)
    — то же по `used_pos[to_pos][depth]`.
  - conflict-чек `get_used` (`epibtx.cpp:~631-675`) — массово читает used_pos/used_edge на детекцию
    коллизий.
  - LNS-цикл (`epibtx_lns.cpp:35-80`) дёргает add/remove миллионы раз за тик → реальный hot-path.

- **⚠ Честный инженерный caveat (проактивно — чтобы не убить время впустую):**
  - `add_path`/`remove_path` как есть — это **scatter-запись по data-dependent индексу**
    (`used_pos[poses_path[depth]][depth]`, адрес разный на каждом шаге) с **крошечным trip count**
    (`epibt.depth` ≈ 3–6, дефолт 3, `config.hpp:125`). У AVX2 **нет scatter** (scatter — только
    AVX-512) и лишь медленный микрокодовый gather на Zen 3 → прямая «SIMD-ификация» этих записей
    на eval-железе даст ≈ноль. Не начинать отсюда.
  - Где AVX2 реально выигрывает (чистые contiguous-циклы): (а) батч-подсчёт коллизий/сравнения по
    массивам кандидатов (`vpcmpeqd`+`vpmovmskb`/popcount); (б) аккумуляция `score`/`smart_dist`-дельт
    по многим роботам (целочисл. add / FMA); (в) **bitset-резервация**: хранить занятость битовой
    маской по (cell,depth) → add=`vpor`, remove=`vpandn`, conflict=`vpand`+`vptest` (SIMD-friendly),
    но это **смена структуры данных** used_pos/used_edge (uint32 robot_id → битсет занятости +
    отдельный owner-lookup для журналирования), а не «обернуть текущий цикл».
  - **Шаг 0 — ПРОФИЛЬ** (perf / `LORR_STATS`-тайминги): подтвердить, что add/remove/get_used реально
    доминируют per-tick, и мерить именно их, а не гадать. Без профиля микро-оптимизация запрещена
    правилом проекта (см. п.3 «CPU-профиль fulfill/iron» вверху файла — тот же профиль нужен и сюда).

- **Дизайн (предложение):** новый `solution/src/utils/simd.hpp` — тонкие AVX2/FMA-хелперы под
  `__attribute__((target("avx2,fma")))` + **скалярный fallback** (байт-в-байт тот же результат).
  Никаких avx512. Reversible: env `LORR_SIMD=0` → скалярный путь (A/B + откат), default = скаляр,
  пока выигрыш не доказан. SIMD-инфраструктуры в проекте сейчас НЕТ (`grep immintrin/_mm256_` пусто)
  — этот пункт её и заводит.

- **Тест.** Корректность ПЕРВЫМ делом: SIMD-путь vs скаляр обязаны давать идентичный `finished` /
  детерминированную траекторию на simple/tunel/maze-A/B+room-A/B+rand-A/B/C/D (расхождение = баг векторизации). Скорость:
  solve_ms / throughput через `scripts/run_remote.sh`, мелкие `--parallel 16 --threads 1`, крупные
  `--parallel 1 --threads 16`, 10k тиков, реальный pDelay. Сверка с `BENCHMARK_BASELINES.md`;
  «быстрее» только если solve_ms падает вне шума И `finished` не регрессит.

- **Контекст:** dev = Intel Xeon Gold 6338 (Ice Lake, AVX-512-capable, но в сборке НЕ используется),
  eval = AMD EPYC 7R13 (Zen 3, потолок AVX2). Память: `project_eval_oom_rootcause` (eval = 128 ГБ).

⚠ Threading: мелкие simple/tunel/maze-A/B+room-A/B+rand-A/B/C/D → `--parallel 16 --threads 1`; крупные fulfill/iron →
`--parallel 1 --threads 16` (см. инварианты внизу + run_remote.md).
