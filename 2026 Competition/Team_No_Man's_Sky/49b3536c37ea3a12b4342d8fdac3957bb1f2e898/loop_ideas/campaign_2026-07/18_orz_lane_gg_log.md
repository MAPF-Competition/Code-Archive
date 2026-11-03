# Task 18 — lane-GG orz log (campaign 2026-07)

Цель: побить ОБА baseline'а orz (EPIBTX d3, 10k, p1×t16 серийно):
STEP file **6164**, SYNC_STEP program **6307** (замер юзера из task-файла);
свежая точка 2026-06-30: FILE-GG (ENABLE) 6442 на flagship CONFIG (STEP, BACKGROUND sched).
A/B через `LORR_LOAD_GG=<дамп>` (уважается во всех режимах guidance, bridge:533).

## Подготовка (2026-07-02)

- `scripts/lane_gg.py` дефолт на orz900d (656×1491, 96603 free): полосу получают 79.1%
  клеток (wall-N/S/E/W), narrow 0.3%, open 20.6%. PNG-валидация: полосы непрерывны,
  двухцветные ленты вдоль стен корректны.
- Дампы (30MB каждый, gg_viz/orz900d_lanes/, НЕ в git):
  - `orz900d_lanes.txt` — дефолт (open=neutral, chirality right, веса 1/1/8/1)
  - `_vor` — `--open-mode voronoi` (open 20.6% → 0, всё в полосах)
  - `_vor_med` — voronoi + `--median-neutral`
  - `_vor_rnd_s1`, `_vor_rnd_s2` — voronoi + `--chirality random --seed 1|2 --flip-prob 0.5`
- Сверка формата дампа с `GraphGuidance::operator>>` (graph_guidance.cpp:1470) — ок
  (маркер GG, rows cols, 16 строк dir×action по pos 1..N, 'x' = BLOCKED).
- PROGRAM-baseline (`set_game`, graph_guidance.cpp:588): snake 8:1 по чётности row/col
  + rotate-bump 16 в узких клетках (free<30% Chebyshev R=3), env LORR_GG_GAME_*.
  Замечание для свипа: у lane_gg.py `--w-rotate` ГЛОБАЛЬНЫЙ, таргетированного
  narrow-rotate-bump нет — кандидат на улучшение скрипта при порте.

## План раунда 1 (6 ячеек, серийно p1×t16, ~15мин/ячейка)

| # | guidance | planner mode | что меряет |
|---|---|---|---|
| 1 | FILE (auto guidance_graphs/orz900d.txt) | STEP | baseline replication 6164 |
| 2 | PROGRAM (set_game) | SYNC_STEP | baseline replication 6307 |
| 3 | LOAD_GG lanes default | STEP | базовый lane-эффект |
| 4 | LOAD_GG lanes default | SYNC_STEP | то же в sync |
| 5 | LOAD_GG lanes _vor | STEP | + voronoi open-зоны |
| 6 | LOAD_GG lanes _vor | SYNC_STEP | то же в sync |

Раунд 2 по результатам: chirality-сиды, median-neutral, веса (w-against 4/16,
w-cross 2/4), narrow-dir; затем LNS-флагман контроль.

## Runs

### Round 1a — локальные baselines (EPIBTX d3, SYNC_STEP, orz p1×t16 серийно)
Команда (готова к запуску после cong-подтверждения задачи 22):
```
PULL_JSON=0 ./scripts/run_remote.sh --scenarios orz \
    --planners EPIBTX --epibt-depth 3 --guidances DISABLE PROGRAM FILE \
    --env-sweep LORR_PLANNER_MODE=SYNC_STEP \
    --parallel 1 --threads 16 --build-jobs 64
```
3 ячейки серийно (~7мин/ячейка): DISABLE / PROGRAM / FILE. Мода SYNC_STEP.

**Результат (EPIBTX d3, SYNC_STEP, orz):**

| guidance | finished | user-таблица | Δ local vs user |
|---|--:|--:|--:|
| DISABLE | 5043 | 5239 | −3.7% |
| **PROGRAM (set_game)** | **6439** | 6307 | +2.1% |
| FILE (orz900d.txt) | 6039 | 6276 | −3.8% |

Локальные эталоны ≈ таблице юзера (тот же порядок program>file>disable). **Бар для
lane-вариантов = PROGRAM 6439** (наш локальный лучший). FILE 6039 — второй.
На нашей машине PROGRAM > FILE (у юзера почти паритет 6307/6276).

### Round 1b — lane-варианты (после 1a)
```
PULL_JSON=0 ./scripts/run_remote.sh --scenarios orz \
    --planners EPIBTX --epibt-depth 3 --guidances DISABLE \
    --env-sweep LORR_PLANNER_MODE=SYNC_STEP \
    --env-sweep LORR_LOAD_GG=gg_viz/orz900d_lanes/orz900d_lanes.txt,gg_viz/orz900d_lanes/orz900d_lanes_vor.txt,gg_viz/orz900d_lanes/orz900d_lanes_vor_rnd_s1.txt \
    --parallel 1 --threads 16 --build-jobs 64
```
3 lane-дампа vs local baselines. Если выигрыш → round 2 (сиды/median/веса) + STEP-мода +
LNS-контроль.

**⚠️ Баг benchmark.py (исправлен):** multi-value `--env-sweep LORR_LOAD_GG=<пути>` со
слэшами ломал имя run_*.log (FileNotFoundError). Фикс: `_env_short_val` санитизирует
значение в tag/имени (basename без .txt, не-[A-Za-z0-9._-]→'-'); env в бинарь из
отдельного dict (полный путь сохранён). scripts/benchmark.py, уедет в guidance-1.
**⚠️ Сервер ребутнулся** посреди 1-го lane-прогона (SSH-таймауты) → перезапуск после
поднятия (188GB свежие).

**Результат round 1b (EPIBTX d3, SYNC_STEP, orz) — ЛУЧШЕ PROGRAM:**

| вариант | finished | vs PROGRAM 6439 | vs DISABLE 5043 |
|---|--:|--:|--:|
| lanes_default (open=neutral) | 6108 | −5.1% | +21% |
| lanes_vor (voronoi open) | 6448 | +0.1% (tie) | +28% |
| **lanes_vor_rnd_s1** (voronoi+rnd-chir s1) | **6692** | **+3.9%** | +33% |

**Round 2 (seed spread + s1/vor 2-run) — +3.9% НЕ устоял, шум:**

| вариант | round1 | round2 | vs PROGRAM 6439 | vs FILE 6039 |
|---|--:|--:|--:|--:|
| vor(det) | 6448 | 6211 | −3.5% | +2.8% |
| vor_rnd_s1 | 6692 | 6517 | +1.2% | +7.9% |
| vor_rnd_s2 | — | 6292 | −2.3% | +4.2% |
| vor_rnd_s3 | — | 6249 | −3.0% | +3.5% |
| vor_rnd_s4 | — | 6251 | −2.9% | +3.5% |

Between-run шум ~3% (vor 6448→6211, s1 6692→6517). Честно: **lane-GG ≈ ПАРИТЕТ с
PROGRAM** (s1 лучший, +1.2% в шуме; сиды −2..−3%), но **ВСЕ бьют FILE 6039 на +3..+8%**.
Первый +10.8% раздут шумом. **Вывод: (1) простой orz-вин = ENABLE→PROGRAM вместо FILE
(6439 vs 6039, +6.6%) — убрать orz900d.txt; (2) lane не бьёт PROGRAM → generic
wall-on-right исчерпан. ПИВОТ (совет юзера): читать wait-heatmap, чинить GG точечно
в hotspot'ах застоя.**

### 🎯 ГЛАВНАЯ НАХОДКА (wait-heatmap): shipped FILE-GG ХУЖЕ set_game на +4.3%

Wait-heatmap FILE vs PROGRAM (EPIBTX d3 SYNC_STEP): оба имеют ОДНИ пурпурные (макс-wait)
блобы — **широкие (~30-40 клеток) winding ОТКРЫТЫЕ чокпоинты** между кластерами, где
трафик с двух сторон пересекается без lane-дисциплины → gridlock всей ширины. Ни FILE, ни
PROGRAM их не чинят; PROGRAM чуть зеленее в кластерах (global parity-snake структурирует
открытое).

**2 замера каждого:** PROGRAM 6439/6407 (стабилен **~6420**), FILE 6039/6273 (**~6156**).
Gap PROGRAM−FILE = **+4.3%, вне шума** (PROGRAM разброс 0.5%, FILE 3.8%). Флагман orz
(config.hpp:1917: SYNC_STEP+EPIBTX, guidance ENABLE) авто-грузит `guidance_graphs/orz900d.txt`
= FILE 6156 — а этот hand-edited файл ХУЖЕ программного set_game на +4.3%.

**Round 3 (open-mode, целит блобы): snake 6401 / vortex 6259 / deep-r24 6164** — все
≤ PROGRAM 6420, все > FILE 6156. Ни один не бьёт set_game.

### ФИНАЛ ЗАДАЧИ 18 — lane-GG = ПАРИТЕТ set_game, значимого orz-вина НЕТ

За 3 раунда протестировано ~12 вариантов lane-GG (default / voronoi / 5 сидов
random-chirality / snake / vortex / deep-radius / median): ВСЕ в диапазоне 6100-6520,
**паритет-или-ниже PROGRAM (set_game) ~6420**, все выше FILE 6156. Generic wall-on-right
GG НЕ бьёт программный set_game на orz.

**Root cause (wait-heatmap):** доминирующие точки застоя = широкие (~30-40 клеток)
winding ОТКРЫТЫЕ чокпоинты между кластерами. Двунаправленный трафик пересекается без
lane-дисциплины → gridlock всей ширины. Статический GG это НЕ чинит: one-way блокирует
возврат (единственные links), lane-split (voronoi/median) = то что уже даёт паритет.
set_game (global parity-snake) уже near-оптимален среди static-GG.

**FILE→PROGRAM:** local +4.3% (6420 vs 6156), НО eval ~паритет (user-таблица program
6307 vs file 6276 = +0.5%) → gap машинозависим, не значимый ship-вин.

**Вердикт: [negative] для lane-GG.** Полезный побочный продукт: багфикс benchmark.py
(`_env_short_val` — multi-value LOAD_GG со слэшами). Вывод для orz-gap: static GG
исчерпан (≈set_game), рычаг orz — НЕ guidance (планер/congestion/dynamic-GG, согласуется
с research). Не тратить больше на static lane-GG для orz.

---
[архив round 1] Random-chirality voronoi бьёт snake-flow set_game на +3.9% (лучший orz-результат сессии);
детерм. voronoi ≈ паритет; open=neutral хуже (глубокое открытое без русел). 1-run на
грани orz-шума (1-3%) → **round 2: подтвердить s1 + больше сидов (s2-s5) + median.**

**🎯 Ship-контекст (config.hpp:1917 test_config_override ORZ):** флагман гоняет orz в
`SYNC_STEP + EPIBTX + disable_congestion`, guidance ENABLE → auto-FILE orz900d.txt.
Значит фактический orz-baseline флагмана = **FILE 6039** (мой замер в ТОЧНО этом режиме).
lanes_vor_rnd_s1 6692 = **+10.8% над реальным orz-конфигом флагмана** (не только +3.9% над
PROGRAM). **Ship-путь без C++:** заменить `guidance_graphs/orz900d.txt` победившим дампом →
флагман авто-загрузит (ENABLE). Round 2 робастность по сидам решает.
