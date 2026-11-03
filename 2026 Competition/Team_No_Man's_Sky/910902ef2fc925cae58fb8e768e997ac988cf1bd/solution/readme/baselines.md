# Benchmark baselines — методология и реестр

Центральный вход в реестр эталонных результатов прогонов («улучшили / ухудшили»). Сами таблицы
разнесены по компонентам (см. оглавление ниже); здесь — правила пользования, шум и
flagship-дефолты. Корневой `BENCHMARK_BASELINES.md` — только указатель сюда. Правило «после
КАЖДОГО эксперимента сверься и дополни» закреплено в `solution/CLAUDE.md`
(секция «Baseline-трекинг результатов»).

## Как пользоваться
1. Прогнал эксперимент → нашёл в baselines-файле своего компонента секцию с той же картой и
   максимально близким конфигом.
2. Сравнил `finished` (главная метрика — `numTaskFinished`). Дельта > шума (см. ниже) →
   реальный плюс/минус; иначе шум.
3. Нет подходящей записи → добавь её в baselines-файл компонента (даже если это «просто
   baseline»). Указывай ВСЕ оси конфига.
4. Источник истины по тому, что реально гонялось — имя `logs/out/out_*.json` (кодирует
   `<scenario>_<idx>_<PLANNER>_d<depth>_<SCHED>_<EXEC>_<GUID>`; `CONFIG` = компилируемый дефолт) +
   CSV `logs/benchmark_results_<scenario>.csv`.

Пути в `code`-спанах во всех baselines-файлах — от корня репо.

## Оглавление реестра
- **Planner** (`planners/`):
  - [`baselines_maps.md`](planners/baselines_maps.md) — эталоны по картам: fulfill-A/B, orz, iron.
  - [`baselines_modes_depth.md`](planners/baselines_modes_depth.md) — planner mode
    (STEP/SYNC_STEP/TICK/DEFAULT) и depth: кампании, E1/E2, adaptive-TICK, depth-свипы.
  - [`baselines_reservation.md`](planners/baselines_reservation.md) — резервационная модель:
    f_edge_mask, per-tick, tick-family, EPIBTX2-коллизии.
  - [`baselines_solvers.md`](planners/baselines_solvers.md) — solve-механика (solve_passes),
    objective/приоритеты, LNS-операторы, параллельные планеры (PEPIBTX-family), EPIBTX_ASTAR.
  - [`baselines_refactors_perf.md`](planners/baselines_refactors_perf.md) — byte-identity
    рефакторы, perf-эксперименты, диагностика.
- **Scheduler** — [`scheduler/baselines.md`](scheduler/baselines.md)
- **Executor** — [`executor/baselines.md`](executor/baselines.md)
- **Guidance** — [`guidance/baselines.md`](guidance/baselines.md)
- **Heuristics / DHM / congestion** — [`heuristics/baselines.md`](heuristics/baselines.md)

Подробные разборы экспериментов — `<component>/results.md` (индекс — [`results.md`](results.md));
сырьё — `bench_results/<run>/`; итерационная история — `loop_ideas/`.

## ⚠️ Шум измерений и порог достоверности (ОБЯЗАТЕЛЬНО прочитать перед выводом «улучшили»)
**Корневая причина шума: scheduler в режиме BACKGROUND НЕДЕТЕРМИНИРОВАН.** Воркер крутится в отдельном
потоке; сколько итераций он успеет до дедлайна тика — зависит от таймингов ОС/планировщика, а НЕ от
конфига. Один и тот же бинарь+конфиг даёт разный `finished` от прогона к прогону. Это не seed — это
гонка воркера с дедлайном. (То же касается planner-STEP.)

**Замеренные величины шума (dense, p16×t1, 2026-06-19):**
- **dense Σ8, ОДИН И ТОТ ЖЕ конфиг (lookahead off)** по 5 прогонам: 51499 / 51989 / 52042 / 52096 /
  52307 → разброс ~**1.5%** чисто между прогонами.
- **Одна ячейка** между 2 прогонами скакала на **−666 задач (~3% на rand-C-классе)**; per-map шум:
  **maze-B ±7-14%(!), room ±2.5-5%, rand-A ±2-6%, rand-C/D ~1-1.5%** (maze/room практически нечитаемы
  по одной ячейке — мало задач, высокая дисперсия). fulfill (крупные) 1-run ~1-3%.

**Порог достоверности:** дельта dense Σ8 **< ~2.5%** за ОДИН прогон = ШУМ, не вывод. Для заявки об
улучшении нужна **multi-run медиана (≥3) или среднее ≥2 стабильных прогонов**. Сравнивать лучше
**within-run** (off-ячейка в ТОМ ЖЕ прогоне через `--env-sweep FLAG=0,...`) — это гасит between-run шум;
но per-cell async-шум всё равно остаётся, поэтому усреднять.

**Урок сессии 2026-06-19 (NB для будущих агентов — не наступать второй раз):** ВСЕ найденные за сессию
«+~1%» оказались ШУМОМ при проверке усреднением: source_weight 5→9 (+1.0/+1.6/+0.05% — нестабильно),
bg_reassign_guard RANDOM-gated (+0.88%, в шуме), lookahead PCT (1-run pct5 **+0.81%** → 2-run среднее
**+0.07%**, т.е. ноль; см. `loop_ideas/scheduler_throughput_2026-06-19/lookahead_dense_2run.md`). Ни один
не прошёл порог. **НЕ адоптировать sub-2.5% single-run дельты, не радоваться одиночному «+1%».**

## Flagship-дефолты (config.hpp kDefaults, верифицировано по коду 2026-06-16)
Если в строке таблицы поле = «CONFIG» — значит использован этот дефолт (не оверрайдился в CLI):
- **scheduler** = `TOPK_HUNGARIAN_GREEDY`, scheduler mode = `BACKGROUND` (config.hpp:1560,1566)
- **executor** = `PRIORITY_TPG` (config.hpp:1722)
- **guidance** = `GraphGuidance ENABLE` (config.hpp:1698)
- **planner mode** = `STEP` (async worker, config.hpp:1306)
- **depth** = 3, revisit = 10 (config.hpp:1311-1312)
- compiled planner.type по умолчанию = `EPIBTX` (2026-06-24, было `PEPIBTX_LNS`; plain
  single-thread флагман, mode STEP). Откат на портфель — `.type = PEPIBTX_LNS`.
- delay = **реальный pDelay** из JSON (НЕ `--delay disable`); lifelong: `-c 1 -s <ticks> -d 3 -p 1800000 -t 900`.

Throughput в таблицах = `finished / ticks` (для 10k: ÷10000). Главная метрика — **finished**.
