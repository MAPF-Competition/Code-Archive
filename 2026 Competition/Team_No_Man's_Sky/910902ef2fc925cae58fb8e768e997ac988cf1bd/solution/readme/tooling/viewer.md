# Agent-replay viewer (scripts/viewer.html + scripts/view.sh)

Реплей движения агентов по тикам из `out_*.json` прогона: позиции, цели, повороты,
overlay'и (Congestion / Wait / Stuck / heatmap) и панель диагностических метрик
(`metrics.*.series`, синхронены со слайдером тиков). Это НЕ GG-редактор
(тот — `scripts/visualize_gg.py`) и НЕ отдельный metrics-viewer
([metrics_viewer.md](metrics_viewer.md)) — здесь реплей + метрики в одном окне.

## Как открывать (единственный правильный способ)

```
scripts/view.sh <out.json> [port]
```

`view.sh` поднимает Range-aware HTTP-сервер (`serve_viewer.py`) на корне репо и
открывает `viewer.html?out=/<rel>` в браузере. Карта определяется автоматически по
имени файла (`out_<scenario>_...`). **Открывать именно по http://localhost:PORT**,
НЕ через `file://` — при `file://` браузер блокирует fetch (auto-load падает
"Unexpected end of JSON input" / "file:// fetch заблокирован").

## Большие прогоны: ВСЕ агенты, без OOM (важно!)

Сырой `out.json` на fulfill/iron (10000 агентов × 20-60k тиков) раздувается до
**500 MB+** в основном за счёт `errors` (per-tick лог невалидных действий, ~300 MB)
и `plannerPaths` (~120 MB). Это упирается в **лимит длины JS-строки браузера
(~536 MB, V8/Chrome)** → `viewer.html` не может fetch'нуть файл.

**НЕ прорежать агентов** (`downsample_run.py --stride`) для анализа congestion —
если половины флота не видно, картина пробок/путей ВРЁТ. Вместо этого:

`view.sh` **сам** ужимает файл >400 MB до **lean-копии** (`*.viewer_lean.json`) через
[`lean_out_for_viewer.py`](../../../scripts/lean_out_for_viewer.py): срезает
`errors`/`plannerPaths`/`plannerSchedule`/`predict*`, оставляя **ВСЕ 10000 агентов**
(actualPaths байт-в-байт), цели, назначения, meta и `metrics` (для панели диагностики).
Результат ~130 MB → грузится штатно. `VIEW_NO_LEAN=1 scripts/view.sh …` — отключить.

Кап памяти в viewer.html — `MAX_BYTES = 4e9` (10000×20000 typed ≈ 1.8 GB влезает;
поднят с 1.6e9). Downsample агентов оставлен ТОЛЬКО как крайняя мера для сверх-больших
(iron 10000×60000); для fulfill он НЕ нужен.

## Панель метрик внутри viewer.html

Если в out.json есть `metrics.*.series` (bench-сборка под `-DLORR_STATS`; пишет
`src/motion_metrics.cpp` пост-сим), появляется панель «Диагностика по тикам» — кривые
planner/scheduler/executor/throughput/environment/loiter по sim-тикам, синхронены со
слайдером (курсор на текущем тике). Панель скрыта, если поля `metrics` нет
(submission-сборка) ИЛИ если `metrics` срезали из файла (lean его СОХРАНЯЕТ).

## Гочи (что уже ломалось)
- `file://` → fetch заблокирован. Всегда через http://localhost (view.sh).
- Файл >536 MB → "Unexpected end of JSON input" (лимит строки). Решает авто-lean.
- `downsample_run.py --stride 2` показывает лишь каждого 2-го агента (viewer-index i =
  оригинальный агент i*stride; events хранят ОРИГИНАЛЬНЫЕ id) — для congestion-анализа
  НЕ использовать, только для сверх-больших прогонов, где lean не спасает.
- Обязательные поля для загрузки: `start` + `actualPaths` (lean их сохраняет).

## Связанное
- [metrics_viewer.md](metrics_viewer.md) — отдельный per-tick metrics-viewer (только графики).
- [planviz.md](planviz.md) — офиц. PlanViz (desktop).
- GG-редактор/визуализация — `scripts/visualize_gg.py` (--from-dump для рендера без сборки).
