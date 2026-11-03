# Метрики и viewer — памятка (cheat-sheet)

Короткая практическая шпаргалка: как смотреть прогон во `viewer.html` и какие
команды тестирования гонялись. Подробный референс по метрикам —
[`metrics_viewer.md`](metrics_viewer.md); протокол прогонов —
[`run_remote.md`](run_remote.md).

---

## 1. Как запустить viewer

`viewer.html` рисует траектории агентов + heatmap + графики метрик из `out_*.json`.
Карту определяет САМ по имени файла (`out_<scenario>_NN_...`).

### Способ 1 — `view.sh` (рекомендуется, авто-карта + авто-открытие браузера)

```bash
scripts/view.sh <путь/к/out.json> [порт]
```

Примеры:
```bash
scripts/view.sh metrics_logs/dense_refactor_v4/out/out_rand-A_01_EPIBTX_LNS_d3_CONFIG_CONFIG_CONFIG.json
scripts/view.sh gg_logs/orz/out/out_orz_01_EPIBTX_d3_CONFIG_ENABLE_CONFIG.json 8010
```

- Сервит КОРЕНЬ репо (чтобы из браузера были доступны и json, и карты
  `example_problems/.../maps/*.map`).
- json должен лежать ВНУТРИ репо (иначе браузер не достанет его по http).
- Порт по умолчанию `8000`, занят → берёт следующий свободный.
- `Ctrl-C` — остановить сервер.

### Способ 2 — вручную

```bash
python3 scripts/serve_viewer.py 8000 --directory "$(pwd)"
# затем открыть в браузере:
#   http://localhost:8000/scripts/viewer.html?out=/<относительный/путь/к/out.json>
```

### Что показывает viewer

- Слева — поле: actual/planned пути, цели, трейлы, heatmap справа.
- Снизу — графики метрик: **ОБЩИЙ** (все меняющиеся колонки, легенда разбита по
  группам) + по-группам (environment / planner / scheduler / executor / throughput / predict).
- Сверху над графиками — **блок «Константы и агрегаты за прогон»**: всё, что не
  меняется по тикам (n_agents, нулевые счётчики, mode_used и т.п.) + скаляры-агрегаты
  (одно число на прогон) — показаны значениями, а не пустыми кривыми.
- `Highlight` (поле сверху) — подсветить один agent id.

---

## 1b. Как запустить редактор GG (`editor.html`)

`scripts/visualize_gg.py` генерирует `gg_viz/<map>/editor.html` — интерактивный
редактор весов GraphGuidance: выбор пары `dir × action`, кисти `paint` / `rect`
(brush-input задаёт вес) / `pick`, undo-redo, live-heatmap, сохранение в `.txt`,
который читается **без пересборки C++**.

```bash
# дамп GG + editor.html для карты (alias как у benchmark.py: maze-A, fulfill-A, …)
python3 scripts/visualize_gg.py maze-A
open gg_viz/maze-A/editor.html

# дамп уже есть → без локальной сборки и без прогона lifelong
python3 scripts/visualize_gg.py --from-dump gg_viz/_dumps/maze-A_gg.txt
```

В редакторе: переключать пары стрелками (←/→ dir, ↑/↓ action), красить веса,
`Cmd/Ctrl-S` → скачивается `<map>_edited_gg.txt`. Применить правки (без rebuild):

- `LORR_LOAD_GG=<путь>` для `lifelong`, **или**
- сохранить в `solution/guidance_graphs/<basename>.txt` — bridge подхватит сам
  (стартовый weights=1 файл туда кладёт `python3 scripts/init_gg.py <map>`).

Селектор `layer` → слой **"agent priority ×"**: per-cell множители приоритета
агентов (float, 1 = нейтрально). Агент, стоящий в клетке, получает
`robot_power × значение` — строится раньше «паровозика», его ход (например поворот
с перекрёстка) выигрывает захват ресурсов. Save дописывает `PRIORITY`-блок в тот же
`.txt`; в прогоне включается `LORR_PRIORITY_FIELD=FILE|ENABLE` / `--priority-fields FILE`
(зеркало `--guidances`; default DISABLE; явный
путь — `LORR_LOAD_PRIORITY_FIELD=<path>`). C++:
`solution/src/environment/priority_field.hpp` → `EPIBTX::recompute_order_and_power`.

Полный референс (все флаги, семантика `dir/action`, формат файла, `LORR_DUMP_GG`)
— [`../guidance/visualize_gg.md`](../guidance/visualize_gg.md).

---

## 2. Прогоны / тесты — ТОЛЬКО через `run_remote.sh`

**Локальная сборка/прогон ЗАПРЕЩЕНЫ.** Всё (сборка, бенч, проверка «компилится ли
код») идёт через `./scripts/run_remote.sh` (rsync → build на сервере → run → pull
логов). Сервер — из `.remote_host` (gitignored).

### Threading по размеру карты (сервер 32 ядра / 128 ГБ = eval-CPU)

| Карты | Threading |
|---|---|
| мелкие: `simple` / `tunnel` / `maze` / `room` / `rand` / `dense` (= весь малый набор) | `--parallel 16 --threads 1` |
| `fulfill` (A/B) | `--parallel 2 --threads 16` |
| `orz` / `iron` / `bos` / прочие большие | `--parallel 1 --threads 30` (серийно; t30 = kDefaults, как на eval) |

- **`fulfill-C` НЕ гонять** — дорогой (`sim_ticks=25000`, delay-robustness); только под целевой delay-фикс.
- НЕ смешивать карты разного размера в одном `--scenarios` — гнать разными командами.
- При малом `parallel*threads` (compile-smoke) добавлять `--build-jobs 32` (иначе сборка в 1 поток).
- `--planners "EPIBTX(3)"` — планер + глубина в скобках. Несколько: `--planners "EPIBTX(3)" "EPIBTX_LNS(3)"`.
- scheduler/executor/guidance не указаны → CONFIG (компилируемые дефолты, в имени файла `_CONFIG_CONFIG_CONFIG`).

### Команды, которые гонялись (эта сессия)

Compile-smoke + проверка метрик (мелкие карты, быстро):
```bash
./scripts/run_remote.sh --scenarios rand --planners "EPIBTX_LNS(3)" \
    --steps 2000 --parallel 64 --threads 1 --build-jobs 64
```

Весь малый набор, оба планера (проверка метрик после рефактора, ~85с):
```bash
./scripts/run_remote.sh --scenarios dense --planners "EPIBTX(3)" "EPIBTX_LNS(3)" \
    --steps 2000 --parallel 64 --threads 1 --build-jobs 64
```

GG-ablation (с/без GraphGuidance, обе без DHM) — крупные карты:
```bash
# fulfill (крупная → parallel 4 / threads 16)
./scripts/run_remote.sh --scenarios fulfill-A fulfill-B --planners "EPIBTX(3)" \
    --guidances DISABLE ENABLE --dhm DISABLE --steps 10000 --parallel 4 --threads 16 \
    --build-jobs 64 --csv logs/gg_fulfill.csv
# orz / bos — то же, --scenarios orz | bos
```

GG-ablation — мелкие карты (dense, parallel 64 / threads 1):
```bash
./scripts/run_remote.sh --scenarios dense --planners "EPIBTX(3)" \
    --guidances DISABLE ENABLE --dhm DISABLE --steps 10000 --parallel 64 --threads 1 \
    --build-jobs 64 --csv logs/gg_dense.csv
```

Модификаторы (зеркалят друг друга, по 2 значения = A/B-свип):
- `--guidances DISABLE ENABLE` — выкл/вкл GraphGuidance (русло-гид).
- `--dhm DISABLE ENABLE` — выкл/вкл Dynamic Heatmap (scheduler congestion).
- `--delay disable` — без симуляторных задержек.

---

## 3. Где лежат данные прогона

`run_remote.sh` тянет в `logs/`:
- `logs/out/out_<scenario>_NN_<planner>_d<depth>_<sched>_<plan>_<guid>.json` — траектории + `["metrics"]` (для viewer).
- `logs/benchmark_results*.csv` — сводка finished/throughput.
- `logs/runs/run_*.log` — per-сценарий лог.

Архивы прошлых прогонов — в `gg_logs/`, `metrics_logs/<run>/` (gitignored).

### Структура `out.json["metrics"]`

- `metrics.<comp>.series.<key>` — массивы по тикам (кривые во viewer).
- `metrics.<comp>.<type>.<key>` / `.active.*` — скаляры-агрегаты (одно число на прогон).
- Компоненты: `motion` / `planner` / `scheduler` / `executor` / `throughput` / `environment` / `predict`.

Метрики собираются под `-DLORR_STATS` (дефолт ВКЛ; в submission/`compile.sh` — OFF → no-op).

### Scheduler-метрики (актуальные имена после рефактора)

| series | смысл |
|---|---|
| `solve_time_ms` | wall-время одного scheduler-run |
| `agents_without_task` | агентов БЕЗ задачи в итоге (idle = n_agents − assigned) |
| `free_agents` | агентов без taken-задачи: idle ИЛИ с переназначаемой (= `free_robots` в dp-слое) |
| `free_tasks` | свободных задач: не назначены ИЛИ переназначаемы (не `is_taken`) |
| `mode_used` | 0 greedy-heap / 1 top-K Hungarian (только TOPK; вырожденный DEFAULT-seed в серию не пишется) |
| `budget_remaining_time_ms` | запас бюджета solve (<0 = таймаут) |

Скаляр `scheduler.active.hungarian_share` (<1 = TOPK сполз в greedy-fallback) суммирует `mode_used` за прогон.

> Все тайминги — `*_time_ms` (double, миллисекунды).

---

## 4. Быстрая инспекция json без viewer (python)

```bash
python3 - "logs/out/out_rand-A_01_EPIBTX_LNS_d3_CONFIG_CONFIG_CONFIG.json" <<'PY'
import json, sys
d = json.load(open(sys.argv[1]))
sch = d["metrics"]["scheduler"]
print("series:", [k for k in sch["series"] if k not in ("tick","active")])
print("active scalars:", {k: round(v,3) if isinstance(v,float) else v
                           for k,v in sch["active"].items()})
PY
```

`numTaskFinished` (главная метрика качества) — в корне json и в `benchmark_results*.csv`.
Реестр эталонов — [`BENCHMARK_BASELINES.md`](../../../BENCHMARK_BASELINES.md).
