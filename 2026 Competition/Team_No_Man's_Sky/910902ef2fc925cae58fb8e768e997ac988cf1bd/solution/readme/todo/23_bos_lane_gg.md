# BOS: lane-GG свип на Boston_0_256

Продолжение lane-GG (правило «стена справа») — прототип, весовая модель и оси описаны в задаче
[18](18_orz_vein_guidance.md) (orz). Здесь — та же атака на bos.

## Сетап
- Карта `example_problems/city.domain/maps/Boston_0_256.map`; сценарий `bos.json` = 2000 агентов
  (есть и `bos-example_600`). Конфиг замера: **EPIBTX(3), 10k тиков**.
- Варианты гнать через `LORR_LOAD_GG=<дамп>` без пересборки. Дампы генерит
  `scripts/lane_gg.py --map example_problems/city.domain/maps/Boston_0_256.map <флаги>`,
  тег из параметров: `gg_viz/Boston_0_256_lanes/Boston_0_256_lanes_<tag>.txt`.
- Baseline: текущий CITY-дефолт (ENABLE-файл `guidance_graphs/Boston_0_256.txt`), PROGRAM
  (`set_city` = слепой `set_grid` 200/20) и DISABLE.
- Галереи 24 вариантов закоммичены: `gg_viz/Boston_0_256_lanes/gallery_*.png`.

## Оси свипа
- хиральность: `right` / `left` / `random` пачкой сидов (5-10 шт) × `--flip-prob` 0.3/0.5/0.7 —
  ищем лучшую сеть эмерджентных односторонних улиц;
- `--median-neutral` on/off (нейтральная осевая между встречными полосами);
- `--open-radius` 3/5/8/16 (глубина полос: только у стен ↔ вся карта расчерчена);
- узкие проходы: `--narrow-mode` twolane/oneway × `--narrow-span` 3/4/6 × `--narrow-against`
  8/16/100/0 (=блок; есть авто-проверка directed-связности) × `--narrow-dir` snake/random;
- веса по типам движений `--w-*` (along/cross/against/neutral/rotate/wait; 0 = блок) +
  `--align-threshold`; `--open-mode` neutral/voronoi/snake/vortex × сиды для открытых зон.

## Контекст bos (из задачи [08](08_reclaim_orz_bos.md))
- bos = 28 физических компонент; split connectivity-verify обязателен (введён на #40 `bd4cac8`).
- Наш ★ best — сабмит #43 `1611f23`: plain EPIBTX + STEP + BACKGROUND-scheduler; LNS bos
  просаживает.
- Threading: крупная карта → `--parallel 4 --threads 16` (меньше parallel при нехватке RAM),
  10k тиков, реальный pDelay, только через `scripts/run_remote.sh`.

## Финализация
Лучший вариант: порт построения в C++ (`set_city`, веса/сид параметрами как
`WarehouseZoneWeights`) + строка в baselines-файл guidance + разбор в
[`guidance/results.md`](../guidance/results.md).
