# ORZ: guidance «по венам» — единая сторона движения

## Baseline (замер юзера: 4000 агентов, 10k тиков, action_cost 3, budget 3000ms, executor CONFIG)

| планер | mode | guidance | finished |
|---|---|---|---|
| EPIBTX(3) | SYNC_STEP | program | **6307** |
| EPIBTX(3) | SYNC_STEP | file | 6276 |
| EPIBTX(3) | STEP | file | 6164 |
| EPIBTX(3) | STEP | program | 5828 |
| EPIBTX_LNS(3) | SYNC_STEP | program | 5333 |
| EPIBTX_LNS(3) | STEP | program | 5307 |
| EPIBTX_LNS(3) | SYNC_STEP | file | 5265 |
| EPIBTX(3) | SYNC_STEP | disable | 5239 |
| EPIBTX_LNS(3) | STEP | file | 5180 |
| EPIBTX(3) | STEP | disable | 4941 |
| EPIBTX_LNS(3) | STEP | disable | 4745 |
| EPIBTX_LNS(3) | SYNC_STEP | disable | 4549 |
| PEPIBTX(3) | STEP | file | 3456 |
| PEPIBTX(3) | STEP | program | 3309 |
| PEPIBTX(3) | STEP | disable | 3170 |
| PEPIBTX(3) | SYNC_STEP | program | 2869 |
| PEPIBTX(3) | SYNC_STEP | file | 2836 |
| PEPIBTX(3) | SYNC_STEP | disable | 2754 |

Выводы: (1) orz — карта, где планер «не справляется с реальной толкучкой»; guidance двигает
результат сильнее всего остального (EPIBTX SYNC_STEP: disable 5239 → program 6307, +20%);
(2) PEPIBTX — провал (−44%, задача [16](16_pepibtx_quality.md)); (3) EPIBTX_LNS хуже EPIBTX
(−15%, задача [17](17_lns_sweep_count.md)).

## Идея (юзер)
Агенты должны ходить «по венам» с **единым правилом стороны движения** на всей карте
(right-/left-hand traffic). Тогда на повороте полосы одного направления перетекают сами в
себя (внешняя дуга / внутренняя дуга), как на двухполосной дороге, — без пересечения потоков.
Первый конкретный шаг на текущем file-guidance: **развернуть полосы моста — верх → на запад,
низ → на восток; артерию не трогать.**

## Что есть по коду
- `GraphGuidanceType`: DISABLE / ENABLE / FILE / PROGRAM
  ([`environment/info.hpp:181-188`](../../src/environment/info.hpp)); ENABLE = файл
  `guidance_graphs/<map>.txt` если есть, иначе программный.
- FILE-вариант orz: [`solution/guidance_graphs/orz900d.txt`](../../guidance_graphs/orz900d.txt)
  (символы `>` `<` `^` `v`; загрузка `GuidanceMap::load_guidance_file` →
  [`environment/guidance_map.cpp`](../../src/environment/guidance_map.cpp), конверсия в веса —
  `GraphGuidance(GuidanceMap)`).
- PROGRAM-вариант: `GraphGuidance::set_game()`
  ([`environment/graph_guidance.cpp:188-260`](../../src/environment/graph_guidance.cpp)) —
  глобальный snake-flow 8:1 по чётности ряда/столбца + rotate-bump 16 в узких клетках
  (free < 30% в Chebyshev R=3). **Топологию карты (вены) он не знает** — направление
  назначается чётностью координаты, на нерегулярной game-карте полосы рвутся на стыках и
  не образуют непрерывных русел.
- Хранилище весов: `graph[pos][dir][action]`
  ([`environment/graph_guidance.hpp`](../../src/environment/graph_guidance.hpp)), уходит в HM.

## Что делать
1. **[прототип готов]** [`scripts/lane_gg.py`](../../../scripts/lane_gg.py) — lane-GG по правилу
   «стена справа»: nearest-wall transform → цвет полосы (какая стена ближе) → направление
   (поворот вектора на 90°) → веса (по потоку 1 / против 8 / нейтраль 1, uint16-палитра).
   Полосу получают 79% клеток, narrow (шир. 1) 0.3% и open (дальше 8 от стен) 20.6% нейтральны.
   Скрипт дампит GG в формате `LORR_LOAD_GG` (`gg_viz/orz900d_lanes/orz900d_lanes.txt` — дампа
   в репо нет, регенерится скриптом) + PNG-визуализации цветов/направлений/весов.
2. **A/B на orz — следующий шаг:** EPIBTX(3), 10k тиков, через `LORR_LOAD_GG=<дамп>` — C++ порт
   для A/B не нужен. Сравнение: STEP file 6164 / program 5828 / disable 4941; SYNC_STEP
   program 6307 (baseline-таблица выше).
3. **Свип осей скрипта (все реализованы):**
   - веса по типам движений `--w-along / --w-cross / --w-against / --w-neutral` (FW по/поперёк/
     против потока и вне полос, 0 = блок) + `--w-rotate / --w-wait` + `--align-threshold` —
     свипать, в т.ч. штраф поперёк потока;
   - `--open-mode neutral|voronoi|snake|vortex --vortex-count K` — GG в открытых зонах: нейтраль /
     вороной-обтекание до упора (+median-швы) / snake-ряды / K случайных вихрей от сида;
   - `--median-neutral` — нейтральная срединная полоса на осевой линии (стык встречных полос);
   - `--chirality right|left|random --seed N --flip-prob p` — каждому зданию (wall-компоненте)
     своя хиральность обхода → эмерджентные односторонние улицы, каждый сид = другое поле
     потоков (лобовых встреч нет по построению). Генерить пачку сидов + `--narrow-dir random`,
     гнать все через `LORR_LOAD_GG` (дампы `<map>_lanes_<tag>.txt` per-вариант), искать лучший.
   Открытые оси: narrow-коридоры шир. 1 (нейтраль vs направить по глобальному правилу);
   отдельный дорогой разворот строго против потока (как rot=500 в fulfill v9) — при порте в C++.
4. **Если дамп даёт плюс — порт построения в C++** (`set_game()`, веса/сид параметрами как
   `WarehouseZoneWeights`). Валидация топологии до бенча: PNG-визуализации скрипта, проверить
   отсутствие клеток, из которых все выезды penalty («тупики» guidance).
5. Это конкретизация идеи GG-05 (статич. contraflow) из
   [`graph_guidance_research.md`](../guidance/graph_guidance_research.md) — там же литература
   (TFOG/CMPP) и карты.
6. **bos тем же скриптом** — отдельная задача [23](23_bos_lane_gg.md).

## Тест-протокол
- orz `--parallel 1 --threads 16` СТРОГО СЕРИЙНО (RAM пик ~78GB — память
  [[project_orz_ram_serial]]), 10k тиков. Конфиг сравнения: EPIBTX + SYNC_STEP (baseline
  6307 program / 6276 file); каждая итерация guidance — одна команда, дельта vs 6307.
- Связь: [08_reclaim_orz_bos.md](08_reclaim_orz_bos.md) (рекордный конфиг #25),
  [16](16_pepibtx_quality.md), [17](17_lns_sweep_count.md).
