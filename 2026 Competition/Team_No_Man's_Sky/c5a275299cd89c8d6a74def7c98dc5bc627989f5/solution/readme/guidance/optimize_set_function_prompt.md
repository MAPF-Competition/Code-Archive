# Промпт: оптимизация `set_*()` функции GraphGuidance под конкретную карту

> Этот документ — готовый промпт-шаблон для AI agent (или человека-агента),
> которому нужно улучшить программный генератор GG для одной из карт.
> В отличие от [`optimize_guidance_map_prompt.md`](optimize_guidance_map_prompt.md)
> (который про legacy static `.txt` файлы), здесь речь про правки C++
> функций `set_random` / `set_room` / `set_maze` / `set_warehouse` /
> `set_game` / `set_city` в
> [`solution/src/environment/graph_guidance.cpp`](../../src/environment/graph_guidance.cpp).

## Готовый промпт (copy-paste в чат)

```
Улучши GraphGuidance для карты <X> (например: orz / fulfill-A / maze-A / ...).

Цель — увеличить total finished tasks на этой карте (CSV колонка
`finished tasks`, JSON-поле `numTaskFinished`). Acceptance: +5% к baseline
без регрессии > 5% на любой другой карте из server-config (bos, fulfill-A,
fulfill-B, fulfill-C, iron, maze-A, maze-B, orz, rand-A, room-A, room-B).

Правила:
- Меняй только `set_<X>()` в solution/src/environment/graph_guidance.cpp
  (и helper'ы внутри; не трогай set_grid() и API GraphGuidance).
- Делай **точечные правки** (десятки-сотни клеток за итерацию), не
  переписывай весь домен сразу.
- На каждой итерации обязательно — bench, diff heatmap'ов, и **либо
  закрепляй, либо откатывай** правку (3-run median if budget позволяет).

Workflow:
1. Прочитай: solution/readme/guidance/improve.md (3 способа видеть
   heatmap), solution/readme/guidance/visualize_gg.md (как дампать GG),
   solution/src/environment/graph_guidance.cpp:103-... (текущая реализация
   set_<X>).
2. Получи baseline:
   а) Дамп GG для <X> (через run_remote.sh; LORR_DUMP_GG в env удалённого
      lifelong — локальный ./build/lifelong запрещён, AGENTS.md §0.0.1):
      LORR_DUMP_GG=/tmp/<X>_gg_base.txt LORR_DUMP_GG_FORCE_ENABLE=1 \
        ./scripts/run_remote.sh --scenarios <X> --parallel 1
   б) Bench для baseline traffic heatmap (см. команду ниже).
3. Анализируй: Read .txt файлы heatmap'ов (или PNG через
   render_heatmaps_abs.py), запусти inspect_heatmap.py с --gg + --heatmap
   для поиска undershot cells (hot, но baseline FW-вес).
4. Сделай правку set_<X>() — повышай вес FW в hot-без-штрафа cells
   (или в детектированных bottleneck'ах).
5. Прогони bench через run_remote.sh (сборка C++ — на сервере; локальный
   ./compile.sh запрещён).
6. inspect_heatmap.py --diff baseline.txt new.txt — измерь cooled/heated
   counts. Сравни total finished tasks.
7. Если win — закрепляй; если регрессия или шум — откати правку.
8. Повтори 3-5 раз, пока не наберёшь устойчивый прирост.

Финальный отчёт: diff в graph_guidance.cpp, числа bench (baseline vs
final, 3-run median желательно), список правок с обоснованием.
```

## Команды запуска

### A. Baseline + dump GG (один раз перед началом)

```bash
# Дамп GG (для inspect_heatmap.py --gg). Не запускает планировщик.
# Сборка и запуск — на сервере через run_remote.sh; LORR_DUMP_GG
# задаётся в env удалённого lifelong. Локальный ./compile.sh /
# ./build/lifelong запрещены (AGENTS.md §0.0.1).
LORR_DUMP_GG=/tmp/<X>_gg_base.txt LORR_DUMP_GG_FORCE_ENABLE=1 \
    ./scripts/run_remote.sh --scenarios <X> --parallel 1
```

`<domain>` соответствует MapType:
- `bos` → `city.domain`
- `fulfill-A/B/C` → `warehouse.domain`
- `iron` → `iron_harvest.domain`
- `maze-A/B` → `maze.domain`
- `orz` → `game.domain`
- `rand-A` → `random64.domain`
- `room-A/B` → `room.domain`

### B. Bench для traffic heatmap'ов (на каждой итерации)

Параметры зафиксированы (как в основном P-track bench пользователя):

```bash
./scripts/run_remote.sh \
    --scenarios <X> \
    --planners "MSEPIBTX(3)" \
    --schedulers GREEDY \
    --guidances ENABLE \
    --executors PRIORITY_TPG DEFAULT \
    --steps 10000 \
    --parallel 10 \
    --threads 4
```

После прогона в `logs/` появятся (по 2 набора, для PRIORITY_TPG и DEFAULT —
test_id 00/01 в имени):
- `out_<X>_<id>_*_DEFAULT.json` и `out_<X>_<id>_*_PRIORITY_TPG.json` —
  результаты симуляции (`numTaskFinished` внутри).
- `heatmap_<X>_<id>_*_<EXEC>-wait.txt`,
  `heatmap_<X>_<id>_*_<EXEC>-visit.txt`,
  `heatmap_<X>_<id>_*_<EXEC>-forward.txt`,
  `heatmap_<X>_<id>_*_<EXEC>-rotate.txt` — 4 heatmap'а на каждый executor.
- `heatmap_w_<X>_<id>_*_<EXEC>.txt` — старый формат wait (дублирует `-wait`).
- `run_<X>_<id>_*_<EXEC>.log` — stdout/stderr lifelong.

★ **Главный анализ ведём на PRIORITY_TPG** — это наш target executor для
E-track sub. Hot-spot'ы и mismatch'и ищем в `*_PRIORITY_TPG-wait.txt`.
DEFAULT — для cross-check: правка GG не должна регрессировать на
default-стэке > 5%, иначе ломаем backward-compat без причины.

### C. Анализ baseline

★ **Главный анализ — на PRIORITY_TPG executor** (наш target для E-track sub).
DEFAULT — для cross-check (правка должна не регрессировать на нём, иначе
GG ломает что-то для default-стэка).

```bash
# ★ Top hot cells в wait heatmap (PRIORITY_TPG — главный)
python3 scripts/inspect_heatmap.py logs/heatmap_<X>_*_PRIORITY_TPG-wait.txt --top 30

# ★ Mismatch GG vs heatmap: hot cells без FW-штрафа = candidates для penalty
python3 scripts/inspect_heatmap.py \
    --gg /tmp/<X>_gg_base.txt \
    --heatmap logs/heatmap_<X>_*_PRIORITY_TPG-wait.txt \
    --top 20

# Cross-check на DEFAULT (тот же mismatch — убедиться что не сломаем)
python3 scripts/inspect_heatmap.py \
    --gg /tmp/<X>_gg_base.txt \
    --heatmap logs/heatmap_<X>_*_DEFAULT-wait.txt \
    --top 20

# Геометрия: 1-cell коридоры (для bottleneck-list)
python3 scripts/inspect_heatmap.py \
    --bottlenecks example_problems/<domain>/<X>.json --top 20

# Visual проверка (если AI хочет посмотреть PNG).
# render_heatmaps_abs.py принимает каталог логов (out/out_*.json) и пишет
# PNG в <logs_dir>/heatmaps/.
python3 scripts/render_heatmaps_abs.py logs
python3 scripts/visualize_gg.py <X> --out-dir /tmp/<X>_gg_viz
# затем Read("logs/heatmaps/heatmap_<X>-wait.png") и т.д.
```

### D. После правки set_<X>() — diff

```bash
# 1. Сохрани baseline heatmap'ы (DEFAULT — главный, PRIORITY_TPG — cross-check)
cp logs/heatmap_<X>_*_DEFAULT-wait.txt /tmp/<X>_wait_def_base.txt
cp logs/heatmap_<X>_*_PRIORITY_TPG-wait.txt /tmp/<X>_wait_prio_base.txt

# 2. Поправь set_<X>() в graph_guidance.cpp (сборка C++ — на сервере
#    через run_remote.sh ниже; локальный ./compile.sh запрещён).

# 3. Прогон с новой GG (тот же config — оба executor'а)
./scripts/run_remote.sh \
    --scenarios <X> \
    --planners "MSEPIBTX(3)" \
    --schedulers GREEDY \
    --guidances ENABLE \
    --executors PRIORITY_TPG DEFAULT \
    --steps 10000 \
    --parallel 10 \
    --threads 4

# 4. Diff на каждом executor'е: какие cells остыли / нагрелись
python3 scripts/inspect_heatmap.py \
    --diff /tmp/<X>_wait_def_base.txt logs/heatmap_<X>_*_DEFAULT-wait.txt --top 20
python3 scripts/inspect_heatmap.py \
    --diff /tmp/<X>_wait_prio_base.txt logs/heatmap_<X>_*_PRIORITY_TPG-wait.txt --top 20

# 5. Сравни finished tasks по обоим executor'ам
python3 -c "
import csv
rows = list(csv.DictReader(open('results/benchmark_results_<X>.csv')))
for r in rows:
    print(f\"{r['executor']:14s} tasks={r['finished tasks']:>6s} thr={r['throughput']:>10s}\")"
```

**Critical:** главный таргет — **PRIORITY_TPG** (E-track sub flagship).
Правка хороша если PRIORITY_TPG показывает явный win и DEFAULT не
регрессирует > 5%. Diff PRIORITY_TPG-heatmap'а — главный сигнал
(cooled cells в wait = снижение congestion).

### E. Финальный 3-run median (когда правка стабильна)

```bash
for i in 1 2 3; do
  ./scripts/run_remote.sh \
      --scenarios <X> \
      --planners "MSEPIBTX(3)" \
      --schedulers GREEDY \
      --guidances ENABLE \
      --executors PRIORITY_TPG DEFAULT \
      --steps 10000 \
      --parallel 10 \
      --threads 4
  mkdir -p results/<X>_run_$i
  cp results/benchmark_results_<X>.csv results/<X>_run_$i/
done
# Median (отдельно для каждого executor'а):
python3 -c "
import csv, statistics
buckets = {'PRIORITY_TPG': [], 'DEFAULT': []}
for i in (1,2,3):
    rows = list(csv.DictReader(open(f'results/<X>_run_{i}/benchmark_results_<X>.csv')))
    for r in rows:
        if r['executor'] in buckets:
            buckets[r['executor']].append(int(r['finished tasks']))
for ex, v in buckets.items():
    print(f'{ex:14s} runs={v} median={statistics.median(v) if v else None}')
"
```

### F. Acceptance: проверка регрессии на других картах

Перед финальным закреплением — прогон на полном test-system'е (11 карт):

```bash
./scripts/run_remote.sh \
    --scenarios bos fulfill-A fulfill-B fulfill-C iron maze-A maze-B orz rand-A room-A room-B \
    --planners "MSEPIBTX(3)" \
    --schedulers GREEDY \
    --guidances ENABLE \
    --executors PRIORITY_TPG DEFAULT \
    --steps 10000 \
    --parallel 10 \
    --threads 4
```

11 maps × 2 executors = 22 cells × 1 run.

Acceptance:
- На целевой карте `<X>`: PRIORITY_TPG ≥ baseline + 5% (★ main signal),
  DEFAULT не регрессирует > 5% (cross-check).
- На остальных 10 картах: PRIORITY_TPG ≥ 95% от baseline; DEFAULT
  желательно тоже ≥ 95%, но критично только PRIORITY_TPG (это наш
  E-track sub).

## Карты и их `set_*()` функции

| Карта | Domain | MapType | set_*() | Текущий статус |
|--|--|--|--|--|
| `bos` | city | CITY | `set_city()` (=`set_grid()`) | пустой |
| `fulfill-A/B/C` | warehouse | WAREHOUSE | `set_warehouse()` | snake-flow + col-sections |
| `iron` | iron_harvest | IRON_HARVEST | `set_iron()` | snake-flow (PENALTY 10 / OK 1) по rows+cols |
| `maze-A/B` | maze | MAZE | `set_maze()` | soft 80/20 + snake + BFS-distance |
| `orz` | game | GAME | `set_game()` | snake-flow 8:1 (PENALTY 8 / OK 1) + BFS-density ROTATE bump |
| `rand-A` | random64 | RANDOM | `set_random()` | snake + radial penalty |
| `room-A/B` | room | ROOM | `set_room()` | doors + BFS-distance |

`set_grid()` — baseline snake-flow (чередование FW по строкам/колонкам),
вызывается в начале большинства `set_*()`.

## Связанные документы

- [`improve.md`](improve.md) — обзор GG-направлений, ★ orz corridor penalty
  как главная гипотеза.
- [`visualize_gg.md`](visualize_gg.md) — `LORR_DUMP_GG` workflow и
  editor.html для интерактивной правки.
- [`heuristic_matrix.md`](heuristic_matrix.md) — как GG-веса попадают в
  HM-Dijkstra (через `Graph(get_map(), get_gg())`).
- [`../problem/submission.md`](../problem/submission.md) — секции #10/#11
  (snake-flow на warehouse дал +20%) — пример удачной точечной правки GG.
