# Визуализация и редактирование GraphGuidance (GG)

`scripts/visualize_gg.py` — end-to-end утилита. Сам собирает `lifelong`, сам
запускает с `LORR_DUMP_GG=...`, сам рендерит:

- **SVG / pixel-PNG / matplotlib heatmap** — статичный обзор всех 16 пар
  (направление × действие).
- **`viewer.html`** — интерактивный pan/zoom canvas, числа автоматически
  появляются при достаточном zoom. Один файл ~1-5 MB на любой карте.
- **`editor.html`** — полноценный редактор GG: click/drag-fill веса, undo/redo,
  динамическая heatmap, save в `.txt` совместимый с `LORR_LOAD_GG=<path>`.

Workflow для **редактирования** GG (без пересборки C++):

```bash
# 1. Сгенерировать дамп + editor.html для нужной карты
python3 scripts/visualize_gg.py maze-A
open gg_viz/maze-A/editor.html

# 2. В editor.html: переключаться между парами (стрелки), менять веса
#    (click/drag), Cmd/Ctrl-S → скачивается maze-32-32-2_edited_gg.txt

# 3. Запустить planner с отредактированным GG
LORR_LOAD_GG=~/Downloads/maze-32-32-2_edited_gg.txt \
    ./build/lifelong --inputFile example_problems/maze.domain/maze-A.json \
    --simulationTime 5000 -o /tmp/out.json

# 4. Сравнить score с оригинальным GG
```

## Запуск

```bash
# одна карта (alias)
python3 scripts/visualize_gg.py maze-A

# несколько карт
python3 scripts/visualize_gg.py maze-A maze-B room-A room-B

# все 11 серверных карт сразу
python3 scripts/visualize_gg.py --all

# не пересобирать (бинарник уже свежий)
python3 scripts/visualize_gg.py maze-A --no-build

# форсить пересборку с нуля
python3 scripts/visualize_gg.py maze-A --rebuild

# уже есть готовый дамп — пропустить шаги сборки и запуска
python3 scripts/visualize_gg.py --from-dump gg_viz/_dumps/maze-A_gg.txt

# произвольный input.json (не из 11 серверных)
python3 scripts/visualize_gg.py --json example_problems/maze.domain/maze-example_50.json
```

Доступные alias'ы (те же что у `benchmark.py --scenarios`): `bos`, `fulfill-A`,
`fulfill-B`, `fulfill-C`, `iron`, `maze-A`, `maze-B`, `orz`, `rand-A`,
`room-A`, `room-B`.

## Что получится

Корень: `gg_viz/` (или `--out-dir <path>`).

```
gg_viz/
├── _dumps/                            — txt-дампы (для повторного рендера)
│   ├── maze-A_gg.txt
│   └── ...
├── maze-A/
│   ├── summary_grid.png               — все 16 пар на одном PNG (4x4 grid)
│   ├── dir0_EAST_>__action0_FORWARD_F.svg          ← native vector SVG
│   ├── dir0_EAST_>__action0_FORWARD_F_heatmap.png
│   └── ... (всего 32 файла = 16 пар × 2 формата)
└── iron/
    ├── summary_grid.png
    ├── dir0_EAST_>__action0_FORWARD_F.svg          ← SVG с embedded PNG
    ├── dir0_EAST_>__action0_FORWARD_F_heatmap.png
    └── ...
```

### SVG для всех карт

SVG генерируется ВСЕГДА, на любой карте. Скрипт автоматически выбирает один
из двух режимов:

**Маленькие/средние (≤ 100k клеток) — нативный vector SVG.** В каждой
свободной клетке напечатан числовой вес (rect + text). Открывается в
Chrome / VS Code preview / Inkscape / Safari — zoom без потери качества. На
картах больше ~8000 клеток числа автоматически отключаются (становятся
нечитаемыми), но SVG остаётся вектором.

**Большие (> 100k клеток, например iron 1912×1800 = 3.4M) — SVG с embedded
base64-PNG** + `image-rendering: pixelated`. Нативный SVG получился бы
290+ MB на файл из-за миллионов rect-элементов. Embedded-PNG approach даёт
~70 KB SVG (PNG ~50 KB + ~33% накладных от base64). Открывается во ВСЕХ
SVG-просмотрщиках (Chrome, Safari, Inkscape, VS Code preview), при zoom
каждый пиксель = клетка масштабируется через nearest-neighbor без блюра.

Порог переключения — `--svg-max-cells` (default 100000). Параллельно с SVG
всегда пишется heatmap PNG (matplotlib).

### Heatmap PNG

matplotlib-картинка с цветовой шкалой и подписями осей. Полезно для быстрого
общего обзора.

### summary_grid.png

4×4 grid: строки = действия (F/R/C/w), столбцы = направления (>/v/</^).
Все 16 пар видны одновременно на одной картинке — лучший способ за 5 секунд
понять, что генерирует guidance для конкретной карты.

### viewer.html — интерактивный просмотр

- canvas pan (drag) / zoom (mouse wheel, anchor on cursor)
- селекторы пары (dir/action) + переключение стрелками (←/→ dir, ↑/↓ action)
- **числа автоматически** появляются когда `cellSize >= 14 px` (или по N для
  принудительного включения)
- статус-бар внизу: текущая пара, диапазон весов
- размер: ~15 KB на 32×32, ~700 KB на iron 1912×1800

### editor.html — полноценный редактор

Всё из viewer + редактирование:

- Все 16 пар загружаются eager (можно безопасно менять любую без
  переключения).
- **Tools:** `paint` (click → set weight in cell), `rect` (drag → fill region
  with brush weight), `pan` (move map), `pick` (eyedropper — copy weight to
  brush input).
- **Brush input** — задаёт текущий вес для paint/rect.
- **Undo/Redo** — Cmd/Ctrl-Z, Cmd/Ctrl-Shift-Z. Хранится до 200 действий.
- **Reset pair / Reset all** — вернуть текущую пару (или все 16) к оригиналу.
- **Save** (`Cmd/Ctrl-S` или кнопка) — скачивает `<map>_edited_gg.txt` в
  формате, который читается через `LORR_LOAD_GG=<path>` в bridge без
  пересборки.
- **Heatmap обновляется в реальном времени** при любом изменении.

### LORR_LOAD_GG workflow

`bridge::ensure_backend` после построения `GraphGuidance` проверяет
`LORR_LOAD_GG=<path>`. Если задан, читает файл (формат как у dump), парсит
секцию после маркера `GG\n`, и заменяет ею `get_gg()`. Размеры должны
совпадать с map (`rows × cols`), иначе `exit(1)`.

Это позволяет **итеративно подбирать GG для конкретной карты без
пересборки**: открыл editor.html → отредактировал → сохранил → запустил
бенч — повторил.

```bash
# полный roundtrip без C++ rebuild
LORR_DUMP_GG=/tmp/gg_iter1.txt LORR_DUMP_GG_FORCE_ENABLE=1 \
    ./build/lifelong --inputFile <map>.json --simulationTime 1 -o /tmp/o.json
# отредактировать /tmp/gg_iter1.txt в editor.html → /tmp/gg_iter2.txt
LORR_LOAD_GG=/tmp/gg_iter2.txt \
    ./build/lifelong --inputFile <map>.json --simulationTime 5000 -o /tmp/o.json
# сравнить score с оригиналом
```

Roundtrip-test: dump → load → dump даёт идентичный файл (бит-в-бит).

## Семантика индексов

| dir | enum    | глиф |
|-----|---------|------|
| 0   | EAST    | `>`  |
| 1   | SOUTH   | `v`  |
| 2   | WEST    | `<`  |
| 3   | NORTH   | `^`  |

| action | enum           | глиф |
|--------|----------------|------|
| 0      | FORWARD        | `F`  |
| 1      | ROTATE         | `R` (CW) |
| 2      | COUNTER_ROTATE | `C` (CCW) |
| 3      | WAIT           | `w`  |

→ всего 16 пар. Дешевле вес = «выгоднее это действие в данной клетке/направлении».

Палитра: **зелёный = низкий вес** (выгодно), **жёлтый = средний**, **красный
= высокий вес** (penalty), **чёрный = стена**.

## Параметры скрипта

| флаг               | назначение                                                           |
|--------------------|----------------------------------------------------------------------|
| `--all`            | прогнать все 11 серверных карт                                       |
| `--from-dump PATH` | использовать готовый дамп (повторяемо), пропустить сборку и lifelong |
| `--json PATH`      | произвольный input.json (повторяемо)                                  |
| `--out-dir DIR`    | корень для вывода (default: `<repo>/gg_viz`)                          |
| `--no-build`       | не собирать lifelong                                                 |
| `--rebuild`        | снести `build/` и собрать с нуля                                     |
| `-j/--jobs N`      | параллельных потоков для `cmake --build` (default: nproc)            |
| `--cell-size N`    | размер клетки в пикселях SVG (default 24)                             |
| `--no-svg`         | пропустить SVG, оставить только heatmap                              |
| `--no-heatmap`     | пропустить heatmap, оставить только SVG                              |
| `--no-numbers`     | в SVG не подписывать веса цифрами                                    |
| `--no-summary`     | не делать `summary_grid.png`                                         |
| `--no-viewer`      | не делать `viewer.html`                                              |
| `--no-editor`      | не делать `editor.html`                                              |
| `--svg-max-cells N`| порог переключения SVG → pixel-PNG (default 100000)                  |
| `--pixel-upscale N`| upscale factor для pixel-PNG (default 1)                             |

## Внутренности

C++ hook в [`bridge::ensure_backend`](../../src/bridge/shared_env_bridge.cpp:543):
после построения `GraphGuidance` если `LORR_DUMP_GG=<path>` set, сериализует в
файл (используя `GraphGuidance::operator<<`) + размеры карты + grid + map_type
и `exit(0)` — НЕ запускает preprocess HM, ничего не планирует. Время одного
дампа = время загрузки JSON + построения Map + GraphGuidance(MapType, Map)
≈ доли секунды на любой карте, включая iron.

`LORR_DUMP_GG_FORCE_ENABLE=1` форсит `GraphGuidance(MapType, Map)` даже если в
config'е `kDefaults.guidance.type == DISABLE` — иначе пользователь увидел бы
neutral-GG со всеми весами `1`, что неинформативно.

Формат файла:

```
MAP_TYPE <enum>
MAP_NAME <basename>
GUIDANCE_ENABLED 0|1
ROWS <r>
COLS <c>
MAP_GRID
<r строк по c символов: '.'=free, '@'=wall>
GG
<r> <c>           # дублирующая шапка от GraphGuidance::operator<<
<r*c чисел>       # 16 строк = 4 dir × 4 action
...
```

## Что обычно видно

- **MAZE**: snake-flow для FW (чередующиеся зелёные/красные строки и
  колонки) с soft contrast 80/20. R/C нейтральны (вес ≈1). W показывает
  BFS-distance от центра карты.
- **RANDOM 64×64**: snake-flow для FW. R/C/W радиально штрафуются от центра
  (`CENTER_PEAK=28/20/12`) — Dijkstra маршрутизирует по краям.
- **WAREHOUSE** (`fulfill-*`, `bos`): soft 90/20, cols-направления делятся на
  6 секций с alternating flip — snake-flow с многократной сменой направления
  вдоль длинной колонки. R/C/W нейтрально.
- **ROOM**: `set_grid()` + явные двери в стенных линиях (низкий FW сквозь
  проход) + BFS-distance от центра карты в виде R/C/W penalty.
- **IRON_HARVEST**: `set_iron()` — snake-flow для FW с собственными весами
  `PENALTY=10`/`OK=1`, R/C/W единичные.
- **GAME** (`orz`): `set_game()` — snake-flow для FW 8:1
  (`PENALTY=8`/`OK=1`) плюс ROTATE-penalty в узких клетках (BFS-density
  R=3, free<30% → `+16` к R/C). Значит R/C **не** нейтральные. W единичный.
- **CITY** (`bos`): `set_grid()` для FW, остальные нейтральные.

Какая карта какой `set_*()` использует — секция «Карта `MapType` → методы»
в [`graph_guidance.hpp`](../../src/environment/graph_guidance.hpp:53-58).

## Связанные хитмапы — реальный трафик из run'ов

GG = «как должно быть»; traffic-хитмапы = «как реально было». Сравнение
двух показывает, где `set_*()` упускает bottleneck или штрафует лишнее.

`benchmark.py` на каждом прогоне пишет 4 текстовых хитмапа в `logs/`:

- `heatmap_<tag>-wait.txt` — где агенты застревают (W/T тики).
- `heatmap_<tag>-visit.txt` — общая плотность визитов (все тики в каждой клетке).
- `heatmap_<tag>-forward.txt` — F-completions (откуда выехал) — источники потока.
- `heatmap_<tag>-rotate.txt` — R/C-completions (где много поворотов).

Также `heatmap_w_<tag>.txt` (старый формат, дублирует wait) — для
совместимости. Format: первая строка `rows cols`, далее N строк ASCII-палитры
(`@` стена, `' '·+x▒▓█'` 7-уровневый log-градиент).

Визуализация — [`scripts/render_heatmaps_abs.py`](../../../scripts/render_heatmaps_abs.py),
формат вывода — PNG с matplotlib (palette `turbo`, walls в чёрном):

```bash
# рендер каталога прогона → PNG в <logs_dir>/heatmaps/
python3 scripts/render_heatmaps_abs.py <logs_dir>

# несколько каталогов сразу
python3 scripts/render_heatmaps_abs.py <logs_dir1> <logs_dir2>
```

Для числового обзора одиночных `.txt` (top-K hot cells, diff, undershot
vs GG) — [`scripts/inspect_heatmap.py`](../../../scripts/inspect_heatmap.py):

```bash
python3 scripts/inspect_heatmap.py logs/heatmap_orz_*-wait.txt --top 20
```

См. [`improve.md` §«План пилотирования»](improve.md) — workflow
использования хитмапов при оптимизации `set_*()` функций.
