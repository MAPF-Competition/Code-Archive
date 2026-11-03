# 54. Автотюнинг программного Graph-Guidance для fulfill (веса зон)

**Цель:** автономно подобрать КАЧЕСТВЕННУЮ программную зональную раскраску GG для
fulfill (warehouse) под throughput — обойти hand-tuned файловый GG и держать плюс на
fulfill-A/B/C под РЕАЛЬНЫМ delay. Агент сам выбирает веса, продумывает какие оси
разрабатывать, гоняет цикл, фиксирует в `results.md`.

## Контекст / что уже сделано

Программный GG строится в коде: `LORR_GUIDANCE=PROGRAM` (или warehouse-дефолт, см. ниже)
→ `GraphGuidance::set_warehouse(map, weights)` классифицирует клетки на зоны
(H_TUNNEL / V_TUNNEL / CROSS — внутренние аислы; HIGHWAY / BAY / POCKET / OPEN —
магистрали/периметр) и красит веса по классам. Вес = FW-стоимость (along по потоку-змейке /
against против) + rotate + wait. Меньше вес = дешевле = агенты предпочитают.

- Код: [`solution/src/environment/graph_guidance.cpp`](../../src/environment/graph_guidance.cpp)
  (`set_warehouse` тело + `warehouse_zone_weights_for_test` пресет), дефолты структуры —
  [`graph_guidance.hpp`](../../src/environment/graph_guidance.hpp) (`WarehouseZoneWeights`).
- Ручки (env, все `LORR_GG_WH_*`): `OK`(внутри along) / `OUTSIDE_OK`(снаружи along) /
  `{H_TUNNEL,V_TUNNEL,CROSS,HIGHWAY,BAY}_AGAINST`(против потока) /
  `{H_TUNNEL_ROT_ALONG,H_TUNNEL_ROT_ACROSS,V_TUNNEL_ROT,CROSS_ROT,OPEN_ROT}`(rotate) /
  `{TUNNEL,CROSS,HIGHWAY,BAY,POCKET}_WAIT` / `{V,H}_TUNNEL_ALONG`(per-tunnel along) /
  `{CORRIDOR,VTUNNEL}_PHASE`/`{ROW,COL}_PHASE`(чётность направления змейки).
- ⚠ `against=0` → BLOCKED; полный one-way на этой карте РВЁТ связность (3659 замороженных
  агентов) → катастрофа. `set_warehouse` авто-деградирует BLOCKED до penalty при разрыве
  сильной связности (обход `LORR_GG_WH_ALLOW_DISCONNECT=1`).

**Стартовая инфраструктура (uncommitted, 2026-07-13):** пресет **v2** зашит дефолтом для
FULFILL_A/B/C в `warehouse_zone_weights_for_test`, и warehouse при флагмане `ENABLE` строит
программный GG вместо файлового auto-load (`shared_env_bridge.cpp`, откат
`LORR_GG_WAREHOUSE_FILE=1`). **НЕ скомпилировано / НЕ провалидировано на eval** — первый шаг
задачи: compile-smoke + A/B (программный vs файловый) на РЕАЛЬНОМ delay.

**Пресет v2** (`ok=2/против=100 внутри, снаружи outside_ok=1/против=5, rotate=2,
tunnel+cross wait=2, остальное дефолт`) = **+4.5% над файловым GG** (42509/42223 vs 40662)
на **fulfill-C-D2H, no-delay, EPIBTX(3) SYNC_STEP, 10k**. Суть схемы: дёшево ехать везде,
умеренный штраф против потока, без пере-штрафа проезда ПО аислам.

## Уроки (не повторять) — из planners/results.md §fulfill-C-D2H

- **v1 провал** (`ok=10`, `v_tunnel_along=100`, против=1000) = −37.5%: задирание along ВНУТРИ
  аислов душит проезд по вертикальным аислам, которые агентам необходимы → заторы. **Держать
  along дешёвым (= база `ok`), per-tunnel `*_ALONG` НЕ задирать.**
- **OK-свип:** оптимум `ok=2` (1→39584, 2→40394, 3→37970, 4→36950 на p2×t16). Ниже/выше — хуже.
- **⚠ THREADING-конфаунд:** тот же конфиг даёт 42509 на `p1×t30` vs 40394 на `p2×t16` (5% от
  threading через wall-clock plan-budget). **A/B сравнивать ТОЛЬКО при ОДНОМ threading.**
  Память [[project_threading_plan_budget_throughput]].

## Оси для разработки (продуманный порядок, гипотезы)

Приоритет по ожидаемому impact × дешевизне пробы:

1. **against внутри (контрпоток) 80–200** — баланс «пускать против потока для гибкости
   объезда» vs «жёсткая полосность». v2=100. Гипотеза: fulfill плотный → мягче (80) может
   помочь объездам, жёстче (150-200) — чище потоки. Первый свип.
2. **outside_ok (снаружи along) 1–3** — дешевизна периметра/магистралей относительно аислов.
   v2=1. Гипотеза: чуть дороже (2-3) прижмёт агентов внутрь аислов (короче пути).
3. **Раздельно H vs V against** — карта 140×500 (длинные горизонтальные коридоры): H-туннели
   (вдоль) и V-туннели (поперёк) несут разный трафик. Разный контрпоток H≠V может выиграть.
4. **highway/bay against (снаружи контрпоток) 5–50** — v2=5 (мягко). Свип: жёстче магистрали?
5. **rotate внутри 2–10** — v2=2 (дёшево). Повороты в аислах: дороже = меньше виляния, но
   меньше гибкости на перекрёстках. Осторожно H_TUNNEL_ROT_ALONG (дефолт 500!).
6. **wait (tunnel/cross) 1–3** — v2=2. Стоимость sacrificial-ожидания (уступить дорогу).
7. **flow-phase чётность** (`CORRIDOR_PHASE`/`VTUNNEL_PHASE` 0/1) — переворачивает направление
   змейки (какие аислы налево/направо). Может радикально сменить паттерн потоков — дешёвая
   проба с потенциально большим эффектом.

## Механика цикла (как гонять)

Тем же макаром, что тюнинг v2 (одна ось = 2 значения → 2 ячейки за прогон, сравнить
`finished` с baseline, сохранить лучший out.json, дописать `results.md`). Шаблон (fulfill-C-D2H
стенд, no-delay наблюдательный — БЫСТРАЯ итерация по осям):

```
LORR_SMOKE_DEBUG=1 ./scripts/run_remote.sh --scenario fulfill-C-D2H --planners "EPIBTX(3)" \
  --env-sweep LORR_PLANNER_MODE=SYNC_STEP --env-sweep LORR_SMOKE_DEBUG=1 \
  --env-sweep LORR_GUIDANCE=PROGRAM \
  --env-sweep LORR_GG_WH_OK=2 --env-sweep LORR_GG_WH_OUTSIDE_OK=1 \
  --env-sweep LORR_GG_WH_H_TUNNEL_AGAINST=100 --env-sweep LORR_GG_WH_V_TUNNEL_AGAINST=100 \
  --env-sweep LORR_GG_WH_CROSS_AGAINST=100 \
  --env-sweep LORR_GG_WH_HIGHWAY_AGAINST=5 --env-sweep LORR_GG_WH_BAY_AGAINST=5 \
  --env-sweep LORR_GG_WH_H_TUNNEL_ROT_ALONG=2 --env-sweep LORR_GG_WH_H_TUNNEL_ROT_ACROSS=2 \
  --env-sweep LORR_GG_WH_V_TUNNEL_ROT=2 --env-sweep LORR_GG_WH_CROSS_ROT=2 \
  --env-sweep LORR_GG_WH_OPEN_ROT=2 \
  --env-sweep LORR_GG_WH_TUNNEL_WAIT=2 --env-sweep LORR_GG_WH_CROSS_WAIT=2 \
  --env-sweep LORR_GG_WH_<ТЮНИНГ_ОСЬ>=<знач1>,<знач2> \      ← 2 значения = 2 ячейки
  --delay disable \
  --steps 10000 --plan-budget-ms 3000 --parallel 2 --threads 16 --build-jobs 32
```

Baseline (fulfill-C-D2H, no-delay, 10k): файловый GG **40662** (обойти), v2 рекорд **42509/42223**
на p1×t30 (текущий best), DISABLE 22316. Шум fulfill 1-run ~1-3% → уверенный плюс при дельте
>~1300 + 2-й прогон.

## Валидация перед сабмитом (ОБЯЗАТЕЛЬНО)

no-delay стенд = быстрый прокси для ПЕРЕБОРА осей, но НЕ доказательство для eval:

1. **REAL delay** (не `--delay disable`) — no-delay завышает; fulfill-C delay-bound (задача
   [51](51_fulfill_c_delay_robustness.md)) → GG-плюс может испариться под delay.
2. **Flagship-планер PEPIBTX_LNS STEP** (не только EPIBTX(3) SYNC_STEP-прокси) — на eval
   работает флагман; проверить, что программный GG не хуже файлового именно на нём.
3. **fulfill-A/B** (planning-bound, +82-91% над S-track → GG-чувствительны сильнее C) — главная
   цель переноса; C — вторично (delay-bound).
4. Один threading для A/B пары (fulfill → `p2×t16`, при OOM `p1`).

## Критерий успеха

Программный GG-пресет, который на **REAL delay flagship** держит ≥ файлового на fulfill-A/B/C
(в идеале +% вне шума). Иначе — оставить откат `LORR_GG_WAREHOUSE_FILE=1` дефолтным (файловый)
и закрыть негативом с разбором.

## Ссылки

- Разбор v1/v2/OK-свип/threading: [`planners/results.md` §fulfill-C-D2H](../planners/results.md).
- GG-литература + 32 идеи: [`guidance/graph_guidance_research.md`](../guidance/graph_guidance_research.md).
- Родня: fulfill главный eval-разрыв — [51](51_fulfill_c_delay_robustness.md) /
  [52](52_competitor_score_gap.md); lane-GG (orz) — [38](38_lane_gg_orz.md).
- Память: [[project_threading_plan_budget_throughput]], уроки GG в этом файле.
