# PlanViz: оффлайн-визуализация прогона

PlanViz — питоновский Tk-визуализатор, лежит в [`PlanViz/`](../../../PlanViz/). Берёт на вход карту (`.map`) и план-лог (`out_*.json` в нашем формате `2026 LoRR`) и показывает покадровое движение агентов, паузу/перемотку, пути, коллизии и события Start-Kit. См. оригинальный мануал [`PlanViz/PlanViz.md`](../../../PlanViz/PlanViz.md).

Это **отдельный** инструмент: на сборку `lifelong` он никак не влияет и не нужен ни на сервере, ни в CI. Запускается локально на машине с GUI (на сервере без X-сессии не поднимется — `tkinter` требует дисплея).

## Зависимости

- **Python 3.10+** (см. `PlanViz/README.md`); проверить — `python3 --version`.
- **Tk**: на macOS идёт с `python.org`-сборкой и Homebrew (`brew install python-tk`). На Ubuntu/Debian — `sudo apt install python3-tk`.
- Пакеты из [`PlanViz/requirements.txt`](../../PlanViz/requirements.txt): `matplotlib`, `numpy`, `pandas`, `pillow`, `scipy`, `numba`. Ставить лучше в venv, чтобы не конфликтовать с системными версиями (`numba 0.64.0` тащит pinned `numpy<2.3`):

```bash
cd PlanViz
python3 -m venv venv
source venv/bin/activate     # Windows: .\venv\Scripts\activate
pip install -r requirements.txt
```

Дальше команды ниже запускаются из активированного venv; полный путь к `python3`/`script/run.py` работает и из корня репозитория.

## Быстрый запуск

С PlanViz идёт только план-лог `PlanViz/example/warehouse_small_2026.json`
(200 агентов, формат `2026 LoRR`) — **карта (`.map`) в репозитории не лежит**,
её нужно указать своей. Под `PlanViz/` нет ни одного `.map`-файла, и поля
`mapFile` в этом плане тоже нет, так что `--map` обязателен и должен
указывать на реальный файл карты:

```bash
python3 PlanViz/script/run.py \
  --map <путь к подходящей .map> \
  --plan PlanViz/example/warehouse_small_2026.json
```

Готовые карты лежат в [`example_problems/`](../../example_problems/) (см.
таблицу соответствий ниже) — но размер сетки карты должен совпадать с
координатами плана, иначе агенты лягут не на свои клетки. Если хочется
самодостаточной пары «карта + план», проще прогнать свой сценарий через
`benchmark.py` (раздел ниже): он кладёт `out_*.json` рядом с известной картой.

## Запуск на выходе бенчмарка

Скрипт [`scripts/benchmark.py`](../../scripts/benchmark.py) пишет каждую ячейку матрицы в `logs/out_<tag>.json` (см. [benchmark_scripts.md](./benchmark_scripts.md#двухфазный-пайплайн)). Имя файла — `out_<scenario>_<NN>_<PLANNER>_<SCHEDULER>_<GUIDANCE>_<EXECUTOR>.json`. Карту берём из соответствующего сценария в [`example_problems/`](../../example_problems/).

Например, после прогона `--scenarios random64-500 --planners DEFAULT EPIBT2 ...`:

```bash
python3 PlanViz/script/run.py \
  --map example_problems/random64.domain/maps/random-64-64-10.map \
  --plan logs/out_random64-500_00_DEFAULT_GREEDY_DISABLE_DEFAULT.json
```

Соответствие тег сценария → `.map` (поле `mapFile` сценарного JSON в [`example_problems/`](../../example_problems/), синхронизировано с `SCENARIOS` из [`scripts/benchmark.py`](../../scripts/benchmark.py)):

| Тег сценария                                            | `--map`                                                                |
|---------------------------------------------------------|------------------------------------------------------------------------|
| `random-1`, `random-100`…`random-800`                   | [`example_problems/random32.domain/maps/random-32-32-20.map`](../../example_problems/random32.domain/maps/random-32-32-20.map) |
| `random64-1`, `random64-100`…`random64-800` (шаг 100), `random64-1000`…`random64-3500` (шаг 500) | [`example_problems/random64.domain/maps/random-64-64-10.map`](../../example_problems/random64.domain/maps/random-64-64-10.map) |
| `simple-1`…`simple-9`                                   | [`example_problems/simple.domain/maps/simple.map`](../../example_problems/simple.domain/maps/simple.map) |
| `city`                                                  | [`example_problems/city.domain/maps/Boston_0_256.map`](../../example_problems/city.domain/maps/Boston_0_256.map) |
| `warehouse-small`, `warehouse-large`, `sortation`       | [`example_problems/warehouse.domain/maps/warehouse_long_corridor_large.map`](../../example_problems/warehouse.domain/maps/warehouse_long_corridor_large.map) |
| `game`                                                  | [`example_problems/game.domain/maps/orz900d.map`](../../example_problems/game.domain/maps/orz900d.map) |
| `room-1`, `room-100`…`room-800` (с шагом 100, плюс `room-150`, `room-250`) | [`example_problems/room.domain/maps/room-64-64-16.map`](../../example_problems/room.domain/maps/room-64-64-16.map) |
| `maze-1`, `maze-40`, `maze-50`, `maze-80`, `maze-120`…`maze-600` | [`example_problems/maze.domain/maps/maze-32-32-2.map`](../../example_problems/maze.domain/maps/maze-32-32-2.map) |
| `iron-10000`                                            | [`example_problems/iron_harvest.domain/maps/scene_mp_2p_01.map`](../../example_problems/iron_harvest.domain/maps/scene_mp_2p_01.map) |

Для `--input PATH` (свой JSON) карта берётся из его поля `mapFile` относительно директории сценария.

## Полезные флаги

Полный список — в [`PlanViz/PlanViz.md`](../../../PlanViz/PlanViz.md). На практике чаще всего нужны:

- `--version "2026 LoRR"` — обычно подхватывается из поля `version` в JSON; принудительно указывать стоит, только если открываешь старый `out_*.json` без поля.
- `--n N` — показать только первых `N` агентов (быстрее на больших командах).
- `--start T` / `--end T` / `--window N` — обрезать окно по времени; `--window` ограничивает, сколько шагов реально загрузится в память (default `50000` — хватает почти всегда, но на сценариях с миллионом тиков урезай).
- `--static` — нарисовать стартовые позиции агентов (по умолчанию выключено).
- `--ca` — сразу подсветить красным всех агентов, попавших в коллизии (имеет смысл, если в `out_*.json` ненулевой `numPlannerErrors`).
- `--tid` — показать индексы задач (по умолчанию отображаются только индексы агентов).
- `--event-limit N` — длина списка «Most recent events» в правой панели (default 10).

## Типичные сценарии отладки

- **Проверить, валиден ли свежий прогон** — запустить с `--ca`. Если ни один агент не покраснел, в логе `numPlannerErrors=0` и `numScheduleErrors=0` — план без коллизий.
- **Понять, где падает throughput на high-load** — открыть с `--start <около просадки>` и посмотреть на скопления агентов; правый клик по агенту покажет его путь, по errand с Ctrl — связанные события.
- **Сравнить два планировщика на одном сценарии** — два терминала с одной и той же `--map`, разными `--plan` (`logs/out_<scenario>_*_EPIBT2_..._.json` vs `..._EPIBT3_..._.json`).

## Известные шероховатости

- На macOS системный `tkinter` иногда не дружит с venv: если `import tkinter` падает в venv, удобнее ставить deps глобально (`pip3 install --user -r PlanViz/requirements.txt`) и запускать системным `python3`.
- На сервере (без GUI) PlanViz запускать бессмысленно: тяните `out_*.json` локально (`scripts/run_remote.sh pull` — см. [run_remote.md](./run_remote.md)) и открывайте на своей машине.
- `numba 0.64.0` из `requirements.txt` фиксирован под старый `numpy`; обновление любой из этих двух библиотек по отдельности ломает импорт. Если совсем не нужны фичи numba (например, тяжёлые heatmaps в legacy-режиме), `numba` можно не ставить — основной 2026 UI работает без него.
