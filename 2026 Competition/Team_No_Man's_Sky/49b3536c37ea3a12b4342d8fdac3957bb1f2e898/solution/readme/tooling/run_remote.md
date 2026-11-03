# Удалённый прогон: `scripts/run_remote.sh`

Обёртка над [`scripts/benchmark.py`](../../scripts/benchmark.py), которая прогоняет бенчмарк на удалённом сервере: rsync кода туда, запуск, rsync `logs/` и `results/` обратно. Коммиты в git не нужны — синхронизируется рабочая копия репозитория.

## Стандартный прогон (фиксированная конвенция)

- **`--steps`** — дефолт **10000**, можно не писать. Применяется ко всем сценариям и переопределяет в т.ч. табличные `sim_ticks` тест-системных карт (напр. rand-A: таблица 25000 → прогон 10000). Передай явное значение, чтобы сменить.
- **⛔ СТАНДАРТ ТЕСТИРОВАНИЯ: ВСЕГДА 10000 тиков для ВСЕХ сценариев, включая
  eval-карты (fulfill-A/B/C, iron, orz, bos и т.д.). НЕ запускать 25000 тиков
  и НЕ использовать табличные `sim_ticks` как повод для длинных прогонов** — даже
  для «финальной валидации». 10к — единственная принятая длина прогона в этом
  проекте; относительный сигнал на 10к достаточен для всех решений. Просто
  опускай `--steps` (дефолт 10000). Табличный `sim_ticks=25000` у fulfill-C и
  пр. — это значение eval-СЕРВЕРА, а НЕ нашего теста; локально его не
  воспроизводим.
- **`--eval-ticks`** (2026-07-13, planning-47) — тест-системные сценарии гонятся
  на СВОЁМ табличном (eval) горизонте (maze-A 5000, maze-B 4000, room-A 3000,
  room-B 10000, fulfill-C 25000 и т.п. из `TEST_SYSTEM_PARAMS`), `--steps`
  игнорируется. **Когда нужен АБСОЛЮТНЫЙ eval-match** (а не относительный сигнал):
  10000-тиковый дефолт искажает finished vs eval (maze-B ×~1.6, room-A ×~2 — eval
  скорит на коротком горизонте). Верифицировано: EPIBTX/SYNC/d3 (= флагман сабмита
  #71) + `--eval-ticks` воспроизводит room-A −3%, maze-A +10%, room-B −11% от eval;
  maze-B остаётся +61% (см. `--delay-scale`). ⚠ Для ресёрча на maze/room ГОНЯТЬ С
  `--eval-ticks` — иначе оптимизируешь не тот горизонт. Default off (конвенция 10000
  для относительных свипов не тронута).
- **`--delay-scale K`** (2026-07-13, planning-47, UNVERIFIED на сервере) — множитель
  `pDelay×K` (clamp [0,1]) в материализованных копиях input'ов. Калибровка локального
  delay-прокси под СКРЫТЫЙ eval-delay (JSON'ы держат плейсхолдеры: maze 0.0003, room
  0.01; eval-delay выше → local finished завышен на low-action_cost картах типа
  maze-B). Гипотеза maze-B gap = delay; калибровочный свип не завершён (сервер упал).
- **`--threads 1`** — дефолт (как и `--parallel 1`), можно не писать. Single-thread, не повышаем без явной причины.
- **Map-type группы** — одно имя раскрывается в набор карт одного класса (через `--scenario`/`--scenarios`):
  - `simple` → `simple-1..simple-8`
  - `tunnel` (он же `tunnel`) → все `tunnel-*` (tunnel-2..tunnel-28)
  - `dense` → simple+tunnel+maze+room+rand (все мелкие карты)
- **Флагман** — `--planners EPIBTX --schedulers TOPK_HUNGARIAN_GREEDY` (= текущие kDefaults).
  ⚠ Guidance kDefault = **ENABLE** (`config.hpp` `.guidance.type = GraphGuidanceType::ENABLE`,
  ~str.1782), НЕ DISABLE. Чтобы тестировать флагман — НЕ передавай `--guidances` вовсе
  (ячейка пометится `CONFIG` = ENABLE). `--guidances DISABLE` даёт ДРУГОЙ конфиг
  (на maze-A/B+room-A/B+rand-A/B/C/D ~−16%: ~43k vs CONFIG/ENABLE ~52k) — это не флагман. (Верифиц. 2026-06-21.)

```bash
# Прогнать весь dense-набор на флагмане (10000 тиков, single-thread — всё дефолты):
./scripts/run_remote.sh --scenario dense \
    --planners EPIBTX --schedulers TOPK_HUNGARIAN_GREEDY --guidances DISABLE
# --steps 10000, --threads 1, --parallel 1 подставляются по умолчанию.
```

`--plan-budget-ms` тоже опционален: обычные карты (simple/tunnel) без него берут дефолт **1000 мс**, тест-системные (dense, eval-задачи) — табличный `plan_budget_ms` из [test_system.md](../problem/test_system.md). Так что `--scenario tunnel simple dense ...` без sim-флагов работает: везде 10000 тиков, budget 1000 на обычных и табличный на dense.

`simple`/`tunnel`/`dense` — обычные имена для `--scenario`/`--scenarios` (и `--scenario-group`); их можно перечислять и смешивать с конкретными ключами: `--scenario simple dense rand-C`.

## Тест-протокол («протестировать»)

Когда нужно **«протестировать»** текущее состояние — единый smoke/regression-прогон всех малых карт на флагмане:

```bash
./scripts/run_remote.sh --scenarios dense --threads 1 --parallel 16
```

- **Сценарии:** группа `dense` — superset всех малых карт: `simple-1..8` + `tunnel-2..28` + `maze-A/B` + `room-A/B` + `rand-A/B/C/D` = **50 ячеек** (дубли при перечислении нескольких групп раннер отбрасывает; имя группы `tunnel`, НЕ `tunel` — несуществующее имя роняет запуск).
- **Алгоритмы:** без явных `--planners/--schedulers/--executors/--guidances` → флагман (kDefaults из `solution/src/utils/config.hpp`, на 2026-07-04): planner **PEPIBTX_LNS** (mode STEP), scheduler **TOPK_HUNGARIAN_GREEDY** (mode BACKGROUND), executor **PRIORITY_TPG**, guidance **ENABLE** (+ PriorityField PROGRAM). В CSV такие ячейки помечены `CONFIG` (LORR_*-env не выставляется). ⚠ НЕ добавляй `--guidances DISABLE` «чтобы воспроизвести флагман» — это другой конфиг (dense ~−16%). Источник истины о фактическом конфиге прогона — `out.json["config"]`, не память.
- **Тайминг:** `--threads 1 --parallel 16`; `--steps` опускаем — дефолт уже 10000 тиков (25к не гонять); plan-budget per-scenario (обычные карты 1000 мс, тест-системные — табличный); `--delay` не трогаем (реальный pDelay из JSON, `--delay disable` — только для smoke-debug по явному запросу).
- **★ THREADING ПО РАЗМЕРУ КАРТЫ (обязательно, сервер 32 ядра / 128 ГБ = eval-CPU: 16 cores × 2 HT):**
  - **мелкие карты `simple` / `tunnel` / `maze` / `room` / `rand` / `dense`** → **`--parallel 16 --threads 1`** (много сценариев разом, по 1 потоку: карты маленькие, выгодно гнать пачкой).
  - **КРУПНЫЕ карты `fulfill` / прочие большие** → **`--parallel 2 --threads 16`** (нужен параллелизм preprocess/recompute внутри и не делить RAM на много процессов; упирается в RAM → `--parallel 1`).
  - **`orz` / `iron`** → строго серийно **`--parallel 1 --threads 30`** (`--threads 30` = `kDefaults.threads`, ровно как решение работает на eval-тест-системе; orz пик ~78 GB на инстанс — параллелить нельзя).
  - **`fulfill-C` НЕ гонять** — дорогой (табличный `sim_ticks=25000`, delay-robustness); для калибровки достаточно fulfill-A/B как прокси warehouse, C добавлять только под целевой delay-фикс.
  - **НЕ смешивать** карты разного размера в одном `--scenario`-списке: гнать РАЗНЫМИ командами с разным threading (иначе крупные карты получат неверный/медленный режим).
  - При малом `parallel*threads` (compile-smoke, серийный orz/iron) добавлять `--build-jobs 32`, иначе сборка идёт в 1-16 потоков на 32 ядрах.
- **Отчёт:** показать команду + список алгоритмов + таблицу по сценариям (`finished` / `throughput` / `schedule errors` / `planner errors`). «Зелёный» прогон = `rc=0`, `schedule errors = 0` везде, `finished > 0` (кроме заведомо deadlock-карт). `planner errors` — это per-tick F-reject/replan churn (норма на плотных картах, не падения).
- **Историческая matrix-кампания** (EPIBTX/MSEPIBTX + серия EPIBT × 4 режима на simple/tunnel/dense, методология + баг SYNC_STEP `run_micro_solver`-coverage + heatmap-инфра) — [`planner_mode_matrix_report.md`](./planner_mode_matrix_report.md).

### Последний прогон (2026-06-08, после executor-рефактора 1b08f7f + 95cffed; старый протокол — 29 ячеек, EPIBTX-эпоха)

`benchmark.py rc=0`, wall 126s, `schedule errors = 0` на всех 29; `finished > 0` на 28/29 (исключение — `tunnel-28`: полный deadlock на самом плотном тоннеле, 0 F-rejects).

**Итого по группам:**

| group | scenarios | finished | mean thr | planner ms | scheduler ms | executor ms |
|-------|----------:|---------:|---------:|-----------:|-------------:|------------:|
| simple | 8 | 843 | 0.0105 | 0.0442 | 0.1618 | 0.0160 |
| tunnel | 13 | 3871 | 0.0298 | 0.0392 | 0.1630 | 0.0162 |
| maze-A/B+room-A/B+rand-A/B/C/D | 8 | 27228 | 0.3404 | 0.0684 | 2.4941 | 0.0318 |
| **ALL** | 29 | 31942 | — | 0.0486 | 0.8057 | 0.0205 |

Детально по сценариям (время — среднее на тик, мс):

| group | scenario | agents | finished | throughput | planner ms | scheduler ms | executor ms |
|-------|----------|-------:|---------:|-----------:|-----------:|-------------:|------------:|
| simple | simple-1 | 1 | 65 | 0.0065 | 0.0505 | 0.1915 | 0.0169 |
| simple | simple-2 | 2 | 109 | 0.0109 | 0.0510 | 0.1900 | 0.0159 |
| simple | simple-3 | 3 | 146 | 0.0146 | 0.0520 | 0.1906 | 0.0153 |
| simple | simple-4 | 4 | 133 | 0.0133 | 0.0544 | 0.1783 | 0.0157 |
| simple | simple-5 | 5 | 137 | 0.0137 | 0.0451 | 0.1579 | 0.0169 |
| simple | simple-6 | 6 | 139 | 0.0139 | 0.0428 | 0.1531 | 0.0163 |
| simple | simple-7 | 7 | 97 | 0.0097 | 0.0300 | 0.1193 | 0.0160 |
| simple | simple-8 | 8 | 17 | 0.0017 | 0.0276 | 0.1136 | 0.0150 |
| tunnel | tunnel-2 | 2 | 204 | 0.0204 | 0.0481 | 0.1914 | 0.0185 |
| tunnel | tunnel-4 | 4 | 358 | 0.0358 | 0.0444 | 0.1804 | 0.0159 |
| tunnel | tunnel-8 | 8 | 506 | 0.0506 | 0.0420 | 0.1826 | 0.0158 |
| tunnel | tunnel-10 | 10 | 503 | 0.0503 | 0.0373 | 0.1762 | 0.0168 |
| tunnel | tunnel-12 | 12 | 468 | 0.0468 | 0.0364 | 0.1704 | 0.0178 |
| tunnel | tunnel-14 | 14 | 469 | 0.0469 | 0.0340 | 0.1661 | 0.0171 |
| tunnel | tunnel-16 | 16 | 136 | 0.0136 | 0.0332 | 0.1425 | 0.0159 |
| tunnel | tunnel-18 | 18 | 411 | 0.0411 | 0.0313 | 0.1615 | 0.0167 |
| tunnel | tunnel-20 | 20 | 199 | 0.0199 | 0.0415 | 0.1631 | 0.0150 |
| tunnel | tunnel-22 | 22 | 294 | 0.0294 | 0.0418 | 0.1631 | 0.0169 |
| tunnel | tunnel-24 | 24 | 259 | 0.0259 | 0.0428 | 0.1479 | 0.0157 |
| tunnel | tunnel-26 | 26 | 64 | 0.0064 | 0.0372 | 0.1397 | 0.0153 |
| tunnel | tunnel-28 | 28 | 0 | 0.0000 | 0.0393 | 0.1343 | 0.0136 |
| maze-A/B+room-A/B+rand-A/B/C/D | maze-A | 50 | 351 | 0.0351 | 0.0097 | 0.1951 | 0.0130 |
| maze-A/B+room-A/B+rand-A/B/C/D | maze-B | 50 | 669 | 0.0669 | 0.0076 | 0.1470 | 0.0108 |
| maze-A/B+room-A/B+rand-A/B/C/D | rand-A | 1500 | 4895 | 0.4895 | 0.1173 | 2.3008 | 0.0402 |
| maze-A/B+room-A/B+rand-A/B/C/D | rand-B | 1500 | 3446 | 0.3446 | 0.1463 | 5.2800 | 0.0566 |
| maze-A/B+room-A/B+rand-A/B/C/D | rand-C | 1500 | 9735 | 0.9735 | 0.1388 | 3.6443 | 0.0551 |
| maze-A/B+room-A/B+rand-A/B/C/D | rand-D | 1500 | 5933 | 0.5933 | 0.0974 | 7.4560 | 0.0437 |
| maze-A/B+room-A/B+rand-A/B/C/D | room-A | 200 | 1500 | 0.1500 | 0.0159 | 0.4377 | 0.0182 |
| maze-A/B+room-A/B+rand-A/B/C/D | room-B | 200 | 699 | 0.0699 | 0.0138 | 0.4916 | 0.0163 |

## Подкоманды

- `bench` (**default**) — `push_code` → `benchmark.py` на сервере → `pull_results`. Все аргументы после имени подкоманды прокидываются в `benchmark.py` как есть.
- `push` — только rsync кода на сервер (`--delete`, exclude-лист синхронизирован с `.gitignore`).
- `pull` — стянуть `logs/` и `results/` с `--delete` (обе зеркало сервера). `benchmark.py` сам чистит обе папки перед прогоном (если не передан `--keep-logs`), поэтому сервер = источник истины для обеих. Если нужно сохранить локальные результаты — скопировать в отдельную папку до следующего bench/pull.
- `ssh` — интерактивный shell в `REMOTE_DIR` на сервере.
- `bootstrap` — установить на сервере `apt.txt` (там и `ccache` для ускорения повторных сборок, см. [build_and_docker.md](./build_and_docker.md)) и `pip.txt` (нужен sudo для apt; pip ставится в user-site через `--user --break-system-packages`, потому что pybind11::embed в [`driver.cpp`](../../src/driver.cpp) тянет системный `python3`, а не venv).
- `-h` / `--help` / `help` — usage из шапки скрипта.

## ⚠ Остановка прогона и orphan-процессы

`bench` запускает удалённый `benchmark.py` через **`setsid`** (detached session/
group leader), чтобы прогон пережил разрыв ssh. Локальный поллер каждые
`REMOTE_POLL_INTERVAL` секунд опрашивает PID и тянет хвост лога.

**Урок (важно): остановка ЛОКАЛЬНОГО процесса НЕ убивает удалённый прогон.**
- Локальный **Ctrl-C** — ОК: trap `interrupt_remote` шлёт `SIGTERM`/`SIGKILL` на
  всю удалённую process-group (`kill -- -PID`), прогон останавливается.
- А вот **`TaskStop`/`kill` локального поллера (напр. из агент-харнесса) trap НЕ
  триггерит** → удалённый `benchmark.py` остаётся жив (orphan) и продолжает
  крутиться на сервере.

**Последствие:** если запустить НОВЫЙ `run_remote` пока прежний удалённый прогон
ещё жив — будет несколько конкурирующих прогонов на ОДНОМ `bench_build`
(нарушение серийности): каждый чистит/пересобирает каталог и пишет в один
`logs/benchmark_results.csv` → CPU-contention + порча CSV. (Per-scenario CSV и
env-override конфига уцелеют, но aggregate — нет.)

**Guard (с 2026-06-10):** `bench` теперь САМ проверяет перед стартом, не идёт ли
на сервере уже СВОЙ `benchmark.py`/`lifelong` (`pgrep -u $USER`). Если идёт —
**отказывается стартовать**, печатает что именно крутится, и просит дождаться или
перезапустить с `--kill-running`. Флаг `--kill-running` останавливает запущенное
(`pkill` только своих процессов — чужие на shared-хосте не трогает) и продолжает.
Это исключает гонку за общий `bench_build`.

**Правила:**
- Обычно ничего делать не надо — guard не даст наложить прогоны.
- Если guard отказал, а старый прогон точно не нужен: `bench --kill-running …`.
- Ручная остановка: на сервере `kill -- -$(cat .bench_runs/<id>.pid)` (PGID), либо
  локальный Ctrl-C поллера (TaskStop поллера НЕ убивает удалённый прогon — см. выше).
- Лучше всего — дождаться завершения текущего `bench` перед следующим.

## Переменные окружения

Все значения имеют дефолт, переопределяются через `env VAR=... ./scripts/run_remote.sh ...`:

| Переменная    | Дефолт                | Назначение |
|---------------|-----------------------|------------|
| `REMOTE_USER` | `evyukhnevich`        | пользователь ssh |
| `REMOTE_HOST` | _(из `.remote_host`)_  | IP/host сервера; если env пуст — читается из файла `.remote_host` в корне проекта (gitignored, шаблон — `.remote_host.example`) |
| `REMOTE_HOST_FILE` | `<repo>/.remote_host` | путь к файлу с IP/host сервера (одна строка; `#`-комментарии и пустые строки игнорируются) |
| `REMOTE_DIR`  | `LORR26_Straple`      | каталог относительно `$HOME` на сервере |
| `SSH_OPTS`    | `""`                  | доп. опции для `ssh`/`rsync -e ssh`, напр. `-i ~/.ssh/id_ed25519` |
| `PULL_LOGS`   | `1`                   | `0` — не тянуть `logs/`/`results/` назад после `bench` |

## Что исключает rsync

Из `push_code` исключены артефакты и локальщина, совпадающие с `.gitignore`: `.git/`, `.claude/`, `.vscode/`, `.DS_Store`, все варианты `build*/`/`bench_build*/`/`cmake-build-*/`/`*-build/`, `logs/`, `results/`, `proposal/`, `PlanViz/`, `python/tmp/`, `__pycache__/`, `*.pyc`, `*.o`, `*.a`, `*.so`, `Dockerfile`, `local/`, `output.json`, `viz_ticks.ndjson`. При push `logs/` и `results/` на сервере не трогаются (они в exclude). Чистка `logs/` и `results/` происходит в `benchmark.py` перед прогоном (см. `--keep-logs` в [benchmark_scripts.md](./benchmark_scripts.md)) — после прогона сервер содержит только свежий output, который при pull зеркалируется локально с `--delete`.

## Авто-инжект `--build-jobs`

Если пользователь не передал `--build-jobs`, скрипт подставляет его сам так, чтобы на фазе сборки `benchmark.py` (см. `Phase 1/2` в [benchmark_scripts.md](./benchmark_scripts.md#двухфазный-пайплайн)) эффективная нагрузка ≈ `nproc` сервера:

1. `remote_nproc` — тянет `nproc` по ssh.
2. `compute_total_cells` — импортирует `SCENARIOS`/`SCENARIO_GROUPS` из [`scripts/benchmark.py`](../../scripts/benchmark.py) и считает `|сценарии ∪ группы ∪ {custom input}| × |planners| × |schedulers| × |guidances| × |executors|` с учётом `--limit-cells`. Благодаря импорту размеры групп (`all`/`high-load`/`random-team`/`simple-team`) не рассинхронизируются с кодом.
3. `effective = min(parallel, total_cells)` — потому что `ThreadPoolExecutor` в `benchmark.py` ограничен количеством work items: при 2 ячейках и `--parallel 16` одновременно соберётся всего 2, и делить `nproc` на `parallel=16` бессмысленно.
4. `--build-jobs = ceil(nproc / effective)` — `ceil`, чтобы при нецелом делении не оставлять ядра простаивать (лёгкий overcommit компилятор переживает).

В stdout печатается строка вида `[run_remote] auto: nproc=32, parallel=8, cells=40, effective=8 → --build-jobs=4`. Если не удалось определить `nproc` или что-то из аргументов парсится неоднозначно — скрипт молча не добавляет `--build-jobs` и `benchmark.py` применяет свой дефолт.

## Взаимодействие с `ssh -t`

`run_bench` и `remote_shell` используют `ssh -t` (alloc tty): Ctrl-C в локальном терминале отправляет SIGINT серверному процессу, так что прервать долгий прогон можно привычным способом, а не `ssh`+`kill` вручную.

## Примеры

Одна map-type группа на флагмане (бенч + автоматический pull в конце):

```bash
./scripts/run_remote.sh --scenario simple \
    --planners EPIBTX --schedulers TOPK_HUNGARIAN_GREEDY --guidances DISABLE \
    --steps 10000
```

Свой ssh-ключ и нестандартный хост:

```bash
REMOTE_HOST=1.2.3.4 SSH_OPTS="-i ~/.ssh/id_ed25519" \
    ./scripts/run_remote.sh --scenario tunnel \
    --planners EPIBTX --schedulers TOPK_HUNGARIAN_GREEDY --guidances DISABLE \
    --steps 10000
```

Прогнать без симуляторных delays (input JSON копируется в `logs/inputs/<scenario>/` с `pDelay=0`):

```bash
./scripts/run_remote.sh --scenario dense \
    --planners EPIBTX --schedulers TOPK_HUNGARIAN_GREEDY --guidances DISABLE \
    --delay disable --steps 10000
```

Combined-трек: micro-planner в executor'е переписывает `staged_actions` каждый тик (env `LORR_MICRO_PLANNER`). Требует `--combined-mode`, который прокидывает `--disableStagedActionValidation` в `lifelong`:

```bash
./scripts/run_remote.sh --scenario dense \
    --planners EPIBTX --schedulers TOPK_HUNGARIAN_GREEDY --guidances DISABLE \
    --micro-planners DISABLE ENABLE --combined-mode \
    --steps 10000
```

Долгий прогон без автоматического pull (заберём позже):

```bash
PULL_LOGS=0 ./scripts/run_remote.sh --scenario simple tunnel dense \
    --planners EPIBTX --schedulers TOPK_HUNGARIAN_GREEDY --guidances DISABLE \
    --steps 10000
./scripts/run_remote.sh pull
```

Только синхронизировать код, зайти на сервер, запустить руками:

```bash
./scripts/run_remote.sh push
./scripts/run_remote.sh ssh
# уже на сервере, в $REMOTE_DIR:
python3 scripts/benchmark.py --scenarios random-1 \
    --planners EPIBT --schedulers DEFAULT --guidances DISABLE --steps 200
```

Подготовка свежего сервера (один раз):

```bash
./scripts/run_remote.sh bootstrap
```

## `--parallel` × `--threads` — какие значения когда

> **Актуальные значения threading — в блоке «★ THREADING ПО РАЗМЕРУ КАРТЫ»
> выше** (сервер 32 ядра / 128 ГБ = eval-CPU: мелкие `--parallel 16 --threads 1`,
> fulfill `--parallel 2 --threads 16`, orz/iron `--parallel 1 --threads 30`).
> Матрица ниже описывает **СТАРЫЙ** bench-сервер (4 физических ядра × 30 logical
> threads, 16 ГБ RAM) и оставлена как исторический контекст для RAM-профилей
> карт (footprint'ы актуальны, а parallel/threads — нет).

Старый bench-сервер: 4 физических ядра × 30 logical threads, 16 ГБ RAM. Правила
выбора параметров зависят от **типа карты** (memory footprint и плотности
агентов).

### Dense (random/maze/room, ≤ 1500 agents)

```bash
--parallel 10 --threads 4
```

- 10 сценариев параллельно, по 4 threads на каждый = 40 logical
  threads total — вписывается в сервер.
- Память: HM Precomputed для random64/room — < 100 MB на process.
  10 × 100 MB = 1 GB, нет проблем.
- EPIBTX internal не использует threading → threads=4 actually
  достаточно для bridge/scheduler.

### Warehouse / iron / orz / bos (≥ 5000 agents, большие карты)

```bash
--parallel 1 --threads 30
```

- **`--parallel 1`** ОБЯЗАТЕЛЬНО: один сценарий за раз.
  HM Precomputed на warehouse ≈ **11 GiB на process** (см. log
  `[HM] Precomputed backend: map_type=WAREHOUSE (~11392 MiB, F=38643)`).
  Запуск 2× параллельно = 22 GiB + EPIBTX worker буферы = OOM
  на bench-сервере (16 GB RAM).
- **`--threads 30`** — все CPU threads. EPIBTX worker thread живёт
  отдельно от main, но planner/scheduler/bridge внутренние pool'ы
  могут использовать threads для параллельного preprocess'а (HM
  building на cold start, scheduler LNS).
- Конкретные сценарии: `fulfill-A` (10000 agents), `fulfill-B`
  (5000 agents), `fulfill-C`, `iron` (10000 agents, 3.4M cells),
  `orz` (96K cells), `bos`.

### Что НЕ делать на warehouse

- ❌ `--parallel 2+ --threads 30` — параллельные процессы конкурируют
  за RAM (OOM) И за CPU threads (oversubscription) → caesные процессы
  получают мало wall-time → STEP/MICRO планнер не успевает за
  step boundary deadline → `got_async=0` → stale staged → агенты
  стоят.
- ❌ `--parallel 1 --threads 4` — недоиспользование CPU. На
  iron/orz preprocess (HM build) занимает 30+ секунд однопоточно;
  с threads=30 за 5-10 секунд.

### Validation матрица

| scenario type | parallel | threads | RAM (MiB/process) | observed got_async |
|---|---:|---:|---:|---:|
| dense (random64) | 10 | 4 | ~80 | ~99% |
| warehouse (fulfill-*) | 1 | 30 | ~11000 | TBD (ожидаем ≥95%) |
| warehouse | 2 | 30 | ~11000 × 2 | **59%** ⚠ (RAM contention) |
| iron | 1 | 30 | ~16000 | TBD |
| orz | 1 | 30 | ~74000 (74 GiB! из логов) | TBD |

### Trace для диагностики

Если `got_async` < 95% и worker не успевает — добавь
`--env-sweep LORR_STEP_TRACE=name`. NDJSON в
`logs/{name}.PID.ndjson`. Анализ полей:

```python
import json
events = [json.loads(l) for l in open('logs/name.PID.ndjson') if 'boundary' in l]
print(f"got_async rate: {sum(e['got_async'] for e in events) / len(events):.1%}")
print(f"async_solve_wall_ms: avg={sum(e['async_solve_wall_ms'] for e in events)/len(events):.1f}")
```

Подробнее в [`logging_levels.md`](logging_levels.md) §2.2.

## Коды возврата

`bench` возвращает код `benchmark.py` (`0`, если все сборки прошли; `1` при `build_failed`/`no_binary` — удобно падать в CI). `pull` после прогона вызывается всегда при `PULL_LOGS=1`, даже если симуляции упали — локально остаются логи для разбора.
