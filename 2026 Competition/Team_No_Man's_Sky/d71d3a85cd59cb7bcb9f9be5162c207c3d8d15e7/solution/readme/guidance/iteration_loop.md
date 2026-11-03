# Loop оптимизации GraphGuidance под карту — практический чеклист

Это **рабочий контур** (бенчить → визуализировать → анализировать → править GG → повторять)
для итеративного улучшения программных функций
[`set_*()`](../../src/environment/graph_guidance.cpp) под конкретную карту.

Связанные документы:

- [`visualize_gg.md`](visualize_gg.md) — как именно дампить, рендерить, редактировать GG.
- [`optimize_set_function_prompt.md`](optimize_set_function_prompt.md) —
  готовый промпт для AI-агента (то же, но шаблоном).
- [`improve.md`](improve.md) — что мы знаем про каждую `set_*()` и
  где приоритеты.

## Все инструменты — где что лежит

### Дампы / загрузка GG (без перезапуска планировщика)

| что | env / скрипт |
|---|---|
| Дамп GG карты в txt-файл | `LORR_DUMP_GG=<path>` (+ `LORR_DUMP_GG_FORCE_ENABLE=1`) |
| Загрузка отредактированного GG | `LORR_LOAD_GG=<path>` |

Реализовано в [`bridge::ensure_backend`](../../src/bridge/shared_env_bridge.cpp)
(см. ссылки `LORR_DUMP_GG` / `LORR_LOAD_GG`). Дамп вызывает `exit(0)` сразу
после записи — не запускает HM/preprocess. Бит-в-бит roundtrip dump → load → dump.

### Визуализация GG

`scripts/visualize_gg.py` — end-to-end: сам собирает lifelong, сам делает дамп,
рендерит SVG / PNG / heatmap, плюс **`viewer.html`** (pan/zoom/numbers) и
**`editor.html`** (paint/rect-fill/save в `.txt` для `LORR_LOAD_GG`).

```bash
# Пересоздать всё для одной карты
python3 scripts/visualize_gg.py maze-A
open gg_viz/maze-A/editor.html
```

Артефакты: `gg_viz/<map>/` (PNG/SVG для всех 16 пар + summary + viewer.html + editor.html);
дамп `gg_viz/_dumps/<map>_gg.txt` оставляется для повторного рендера через `--from-dump`.

### Traffic heatmap'ы

`benchmark.py` пишет на каждом прогоне 4 файла в `logs/heatmap_<tag>-{wait,visit,forward,rotate}.txt`:

- **wait** — где агенты застревают (W/T тики). **Главный сигнал** congestion.
- **visit** — все тики (общая плотность визитов).
- **forward** — F-completions (источники потока).
- **rotate** — R/C-completions (где «нерешительность»).

Визуализация:

```bash
# render_heatmaps_abs.py принимает каталог(и) логов (где лежат out/out_*.json),
# реконструирует heatmap'ы и пишет PNG в <logs_dir>/heatmaps/.
python3 scripts/render_heatmaps_abs.py logs
```

### Структурный анализ

`scripts/inspect_heatmap.py` — top-K hot cells, гистограмма bucket'ов,
detection 1-cell коридоров, mismatch GG vs heatmap.

```bash
# Top hot cells
python3 scripts/inspect_heatmap.py logs/heatmap_<map>_*-wait.txt --top 30

# Mismatch GG vs heatmap (★ undershot = hot но без FW-штрафа = кандидат на penalty)
python3 scripts/inspect_heatmap.py \
    --gg /tmp/<map>_gg_base.txt \
    --heatmap logs/heatmap_<map>_*-wait.txt \
    --top 20

# Diff baseline vs after-tweak
python3 scripts/inspect_heatmap.py \
    --diff /tmp/<map>_wait_base.txt logs/heatmap_<map>_*-wait.txt --top 20

# 1-cell коридоры в карте
python3 scripts/inspect_heatmap.py \
    --bottlenecks example_problems/<domain>/<map>.json --top 20
```

### Бенч карты

Бенчи прогоняются через [`scripts/run_remote.sh`](../../../scripts/run_remote.sh)
(rsync кода → `benchmark.py` на сервере → rsync `logs/` и `results/` обратно).
Все аргументы после `bench` пробрасываются в `benchmark.py` как есть.

```bash
./scripts/run_remote.sh \
    --scenarios <map> \
    --planners "MSEPIBTX(3)" \
    --schedulers GREEDY \
    --guidances ENABLE \
    --executors PRIORITY_TPG \
    --parallel 1
```

`--steps` для серверных карт обычно не нужен — `benchmark.py` подставляет
`sim_ticks` и `plan_budget_ms` из `TEST_SYSTEM_PARAMS` в
[`benchmark.py`](../../../scripts/benchmark.py).

Артефакты после `run_remote.sh` (синхронизированы локально):

- `results/benchmark_results.csv` — `finished tasks`, `throughput`, motion-метрики.
- `logs/heatmap_<map>_*-{wait,visit,forward,rotate}.txt` — 4 traffic-хитмапа.
- `logs/out_<map>_*.json` — actual paths.
- `logs/run_<map>_*.log` — stdout/stderr lifelong.

## Loop GG-итерации (5 шагов)

```
[ baseline ] → [ visualize+analyze ] → [ edit GG ] → [ rebuild+rerun ] → [ accept/reject ]
                                                                              ↑
                                                                              └──── повтор
```

### Шаг 0. Один раз перед началом

```bash
# Сборка и любой запуск lifelong (включая LORR_DUMP_GG-дамп карты)
# идут ТОЛЬКО через scripts/run_remote.sh — он сам собирает код на
# сервере и тянет артефакты обратно. Локальный ./compile.sh /
# ./build/lifelong запрещены (см. AGENTS.md §0.0.1).

# Подготовь чистый каталог под итерации
mkdir -p iter/<map>
```

### Шаг 1. Baseline: бенч + визуализация GG + сохрани snapshot

```bash
# (а) Бенч карты — получаем baseline finished tasks + heatmap'ы.
#     run_remote.sh сам делает push кода на сервер, запускает там
#     benchmark.py и тянет logs/ + results/ обратно с --delete.
./scripts/run_remote.sh \
    --scenarios <map> \
    --planners "MSEPIBTX(3)" \
    --schedulers GREEDY --guidances ENABLE --executors PRIORITY_TPG \
    --parallel 1

# (б) Сохраняем baseline для diff'ов следующих итераций
cp logs/heatmap_<map>_*-wait.txt    iter/<map>/baseline_wait.txt
cp logs/heatmap_<map>_*-visit.txt   iter/<map>/baseline_visit.txt
cp logs/heatmap_<map>_*-forward.txt iter/<map>/baseline_forward.txt
cp logs/heatmap_<map>_*-rotate.txt  iter/<map>/baseline_rotate.txt
cp results/benchmark_results.csv    iter/<map>/baseline.csv

# (в) Дамп текущего GG (не запускает планировщик — только дамп карты).
#     Прогоняется через run_remote.sh; LORR_DUMP_GG задаётся в env
#     удалённого lifelong. Дамп вызывает exit(0) сразу после записи.
LORR_DUMP_GG=iter/<map>/baseline_gg.txt LORR_DUMP_GG_FORCE_ENABLE=1 \
    ./scripts/run_remote.sh --scenarios <map> --parallel 1

# (г) Render визуализацию GG (опционально)
python3 scripts/visualize_gg.py --from-dump iter/<map>/baseline_gg.txt \
    --out-dir iter/<map>/gg_viz_baseline

# (д) Render traffic heatmap'ов в PNG (опционально).
#     render_heatmaps_abs.py принимает каталог логов (out/out_*.json) и
#     пишет PNG в <logs_dir>/heatmaps/.
python3 scripts/render_heatmaps_abs.py logs
```

### Шаг 2. Анализ baseline

```bash
# Где hot cells
python3 scripts/inspect_heatmap.py iter/<map>/baseline_wait.txt --top 30

# Узкие 1-cell коридоры
python3 scripts/inspect_heatmap.py \
    --bottlenecks example_problems/<domain>/<map>.json --top 20

# ★ Главный сигнал: какие cells горячие в heatmap, но GG их не штрафует
python3 scripts/inspect_heatmap.py \
    --gg iter/<map>/baseline_gg.txt \
    --heatmap iter/<map>/baseline_wait.txt \
    --top 30
```

### Шаг 3. Изменение GG (один из двух путей)

#### Путь A (рекомендуемый для воспроизводимости): C++

Правишь `set_<map_type>()` в
[`solution/src/environment/graph_guidance.cpp`](../../src/environment/graph_guidance.cpp),
затем прогоняешь бенч через `run_remote.sh` — сборка C++ происходит на
сервере автоматически (локальный `./compile.sh` не нужен и запрещён,
см. AGENTS.md §0.0.1).

#### Путь B (ad-hoc): editor.html → `.txt` → `LORR_LOAD_GG`

```bash
# (a) сгенерить editor.html (если ещё нет)
python3 scripts/visualize_gg.py --from-dump iter/<map>/baseline_gg.txt \
    --out-dir iter/<map>/gg_viz_baseline
open iter/<map>/gg_viz_baseline/editor.html

# (b) В editor.html: править → Cmd/Ctrl-S → скачать <map>_edited_gg.txt
mv ~/Downloads/<map>_edited_gg.txt iter/<map>/iter1_gg.txt

# (c) Прогон с этим GG (без пересборки C++).
#     LORR_LOAD_GG прокидывается в env удалённого lifelong через --env LORR_LOAD_GG=...:
LORR_LOAD_GG=iter/<map>/iter1_gg.txt \
    ./scripts/run_remote.sh \
        --scenarios <map> \
        --planners "MSEPIBTX(3)" --schedulers GREEDY \
        --guidances ENABLE --executors PRIORITY_TPG --parallel 1
```

> ⚠ Путь B пробрасывает `LORR_LOAD_GG` через локальный env, а
> `run_remote.sh` запускает `lifelong` на удалённом сервере. Если у
> `run_remote.sh` нет автопроброса env — придётся либо скопировать
> `iter1_gg.txt` на сервер вручную (`scp`) и задать env через
> `ssh ... LORR_LOAD_GG=... ...`, либо собрать с C++-правкой (Путь A).
> На практике Путь A проще для удалённого пайплайна.

В обоих путях `--guidances ENABLE` обязателен.

### Шаг 4. Повторный бенч и diff

```bash
# Прогон уже сделан в шаге 3 (Путь A — через run_remote.sh).
# Сохрани новые heatmap'ы для следующего diff
cp logs/heatmap_<map>_*-wait.txt iter/<map>/iter1_wait.txt
cp results/benchmark_results.csv iter/<map>/iter1.csv

# Diff: какие cells остыли / нагрелись
python3 scripts/inspect_heatmap.py \
    --diff iter/<map>/baseline_wait.txt iter/<map>/iter1_wait.txt --top 20

# Сравни finished tasks / throughput
python3 -c "
import csv
b = list(csv.DictReader(open('iter/<map>/baseline.csv')))[0]
n = list(csv.DictReader(open('iter/<map>/iter1.csv')))[0]
print(f\"baseline: tasks={b['finished tasks']}  thr={b['throughput']}\")
print(f\"iter1:    tasks={n['finished tasks']}  thr={n['throughput']}\")"
```

### Шаг 5. Accept / reject

- **Accept**: правка `set_<map_type>()` закоммичена;
  `iter1_*.txt` становится новым baseline'ом для **этой же карты**.
  Повторить шаги 2-5.
- **Reject**: откатить правку; baseline остаётся. Сделать другую гипотезу
  → шаг 3.

> Каждая `set_<map_type>()` затрагивает только свой `MapType` (см. диспатч
> в [`graph_guidance.cpp::GraphGuidance(MapType, Map)`](../../src/environment/graph_guidance.cpp)),
> поэтому правка `set_game()` не может задеть warehouse/iron/maze/room/random/city
> карты — кросс-карт acceptance check для одной карты НЕ нужен.
> Регрессии могут появиться только если ты правишь общий `set_grid()`
> (вызывается из set_city/random/room/maze) — тогда всё-таки прогони все
> карты, использующие этот хелпер.

## Что обычно работает (heuristic gut feel)

- **wait hot-spot, не штрафуемый GG** (undershot) — главный кандидат на
  повышение FW-веса в этой клетке.
- **1-cell коридор + wait hot** — повысить ROTATE-вес в коридоре, чтобы
  агенты разворачивались до входа в коридор (см. `set_game()`
  BFS-density bump).
- **2-сторонний поток в одном коридоре** — снейк-флоу через FW penalty
  (alternating dirs) как в `set_grid()` / `set_warehouse()` /
  `set_maze()`.
- **Open-area centre с 1500+ агентов** — radial penalty от центра
  (см. `set_random()`).

## Тонкости / ловушки

- HM хранит расстояния в `uint16_t`. На больших картах (orz/iron) используй
  **soft веса** (penalty ≤ 10), иначе overflow на длинных путях.
- W-вес (action=3) **не влияет** на HM-Dijkstra (`build_row` обходит только
  FW/CR/CCR), но влияет на **планировщик** при выборе wait. На E-track sub
  W-вес имеет смысл для priority_tpg.
- `LORR_DUMP_GG_FORCE_ENABLE=1` обязателен если `kDefaults.guidance.type ==
  DISABLE` — иначе дамп будет нейтральным (все 1).
- Размер дампа на iron — 120+ MB (1912×1800 × 16 planes × 6-8 bytes/число).
  В git-репо коммитить **не нужно**.
- `editor.html`-сохранение использует тот же формат что `GraphGuidance::operator<<`
  + те же `MAP_TYPE/MAP_NAME/...`-заголовки сверху, поэтому `LORR_LOAD_GG`
  принимает его без правок.

## Связанные хуки в коде

| Что | Файл |
|---|---|
| Программные `set_<MapType>()` | [`graph_guidance.cpp`](../../src/environment/graph_guidance.cpp) |
| Диспатч по MapType | [`graph_guidance.cpp::GraphGuidance(MapType, Map)`](../../src/environment/graph_guidance.cpp) |
| `LORR_DUMP_GG` / `LORR_LOAD_GG` | [`shared_env_bridge.cpp::ensure_backend`](../../src/bridge/shared_env_bridge.cpp) |
| Запись heatmap'ов | [`scripts/analyze_run.py::write_traffic_heatmap_files`](../../../scripts/analyze_run.py) |
| Сериализатор GG | [`graph_guidance.cpp::operator<<`](../../src/environment/graph_guidance.cpp) |
