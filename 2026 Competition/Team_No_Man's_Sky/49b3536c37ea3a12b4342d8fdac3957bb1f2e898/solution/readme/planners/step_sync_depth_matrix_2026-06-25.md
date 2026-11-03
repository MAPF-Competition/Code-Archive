# STEP vs SYNC_STEP × depth — где какой режим планировщика (2026-06-25)

> **Что мы тут разбираем.** Цель сессии — понять, **где включать `PlannerMode::STEP`, а где
> `SYNC_STEP`** на текущем флагмане, и как на это влияет глубина EPIBT-горизонта (`depth`).
> Гипотеза заказчика была «на больших картах STEP, на мелких SYNC_STEP». Прогнали честный A/B по
> режимам на группах `simple` / `tunel` / `maze-A/B+room-A/B+rand-A/B/C/D`, сначала на дефолтной `depth=3`, затем на `depth=4`.
> Вывод: **режим и глубина взаимодействуют** — на мелких/средних побеждает SYNC_STEP, на плотных
> (maze-A/B+room-A/B+rand-A/B/C/D) знак переворачивается с глубиной (d3 → SYNC, d4 → STEP), а на крупных warehouse (fulfill,
> протестировано 2026-06-25, см. §3) **STEP доминирует** (+13…+30%, depth=3). То есть гипотеза «на
> больших картах STEP, на мелких SYNC_STEP» — подтверждена.

---

## 1. Что именно сравниваем

`PlannerMode` (см. `solution/src/environment/info.hpp`, env `LORR_PLANNER_MODE`):

- **STEP** — солвер крутится в **async worker-потоке** на *предсказанном* будущем состоянии; main-thread
  не блокируется (overlap «считаем следующий горизонт, пока исполняется текущий»). Минус — predict-mismatch
  при delays.
- **SYNC_STEP** — солвер синхронно в **main-thread** на *фактическом* состоянии, без предсказания.
  Точнее, но без overlap.

Оба отдают пустой план из bridge и зовут солвер на каждом step-boundary (раз в `action_cost` тиков).
Глубина — env `LORR_EPIBT_DEPTH` (читается в `solution/src/utils/config.cpp:253`, применяется к
`planner.epibt.depth` безусловно, не зависит от planner-флага).

## 2. Конфиг прогонов (оба идентичны, кроме depth)

- **Флагман (kDefault, всё `CONFIG`):** planner `EPIBTX_LNS`, резервация mask=51, scheduler
  `TOPK_HUNGARIAN_GREEDY`, executor `PRIORITY_TPG`, guidance `ENABLE`. Меняются только
  `LORR_PLANNER_MODE` и `LORR_EPIBT_DEPTH` через env-sweep.
- **Сценарии:** `simple` (simple-1..8) + `tunel` (tunnel-2..28) + `maze-A/B+room-A/B+rand-A/B/C/D` (maze-A/B, room-A/B,
  rand-A/B/C/D) = 29 ячеек × 2 режима = 58 ячеек на прогон.
- **Тики:** 10000. **Delay:** реальный pDelay (НЕ disable). **Single-run.**
- **Threading:** `--parallel 64 --threads 1`. **Сервер:** 96 ядер / 188 GB (load ≈ 57 при p64 —
  не oversubscribe).
- **Команды:**
  ```bash
  # depth=3
  ./scripts/run_remote.sh --scenarios simple tunel maze-A maze-B room-A room-B rand-A rand-B rand-C rand-D --threads 1 --parallel 64 \
      --env-sweep LORR_PLANNER_MODE=STEP,SYNC_STEP
  # depth=4
  ./scripts/run_remote.sh --scenarios simple tunel maze-A maze-B room-A room-B rand-A rand-B rand-C rand-D --threads 1 --parallel 64 \
      --env-sweep LORR_EPIBT_DEPTH=4 --env-sweep LORR_PLANNER_MODE=STEP,SYNC_STEP
  ```
- **Wall:** depth=3 ≈ 960 s, depth=4 = 972 s, оба rc=0.

## 3. Полные результаты по тестам (finished, жирным — лучший из 4 в строке)

### simple (агенты 1–8)

| тест | аг | STEP·d3 | SYNC·d3 | STEP·d4 | SYNC·d4 |
|---|--:|--:|--:|--:|--:|
| simple-1 | 1 | 64 | **78** | 57 | 75 |
| simple-2 | 2 | 111 | 137 | 113 | **139** |
| simple-3 | 3 | 153 | 185 | 155 | **189** |
| simple-4 | 4 | 172 | **207** | 167 | 204 |
| simple-5 | 5 | 179 | 206 | 185 | **213** |
| simple-6 | 6 | 175 | 181 | 171 | **195** |
| simple-7 | 7 | 126 | 142 | 157 | **165** |
| simple-8 | 8 | 3 | 48 | 23 | **85** |
| **Σ simple** | | 983 | 1184 | 1028 | **1265** |

### tunel (агенты 2–28)

| тест | аг | STEP·d3 | SYNC·d3 | STEP·d4 | SYNC·d4 |
|---|--:|--:|--:|--:|--:|
| tunnel-2 | 2 | 192 | 212 | 193 | **220** |
| tunnel-4 | 4 | 335 | 372 | 350 | **407** |
| tunnel-8 | 8 | 523 | 565 | 546 | **627** |
| tunnel-10 | 10 | 566 | 604 | 579 | **663** |
| tunnel-12 | 12 | 554 | 582 | 586 | **652** |
| tunnel-14 | 14 | 522 | 552 | 627 | **674** |
| tunnel-16 | 16 | 530 | 547 | 615 | **663** |
| tunnel-18 | 18 | 519 | 526 | 582 | **688** |
| tunnel-20 | 20 | 413 | 476 | 576 | **656** |
| tunnel-22 | 22 | 392 | 416 | 486 | **564** |
| tunnel-24 | 24 | 192 | 304 | 345 | **442** |
| tunnel-26 | 26 | 70 | 122 | 70 | **228** |
| tunnel-28 | 28 | 0 | 0 | 0 | 0 (deadlock) |
| **Σ tunel** | | 4808 | 5278 | 5555 | **6484** |

### maze-A/B+room-A/B+rand-A/B/C/D (агенты 50–1500)

| тест | аг | STEP·d3 | SYNC·d3 | STEP·d4 | SYNC·d4 |
|---|--:|--:|--:|--:|--:|
| maze-A | 50 | 440 | 450 | 428 | **453** |
| maze-B | 50 | 915 | 936 | **959** | 894 |
| room-A | 200 | 1454 | **1475** | 1465 | 1420 |
| room-B | 200 | **796** | 789 | 774 | 777 |
| rand-A | 1500 | 17723 | 18603 | **18844** | 16979 |
| rand-B | 1500 | 7893 | **8603** | 8318 | 7686 |
| rand-C | 1500 | 28966 | 30170 | **31556** | 27838 |
| rand-D | 1500 | 14651 | 15011 | **15757** | 12950 |
| **Σ maze-A/B+room-A/B+rand-A/B/C/D** | | 72838 | 76037 | **78101** | 68997 |

### Итог по группам

| группа | STEP·d3 | SYNC·d3 | STEP·d4 | SYNC·d4 | лучший |
|---|--:|--:|--:|--:|---|
| simple | 983 | 1184 | 1028 | **1265** | SYNC·d4 |
| tunel | 4808 | 5278 | 5555 | **6484** | SYNC·d4 |
| maze-A/B+room-A/B+rand-A/B/C/D | 72838 | 76037 | **78101** | 68997 | STEP·d4 |
| **ALL Σ29** | 78629 | 82499 | **84684** | 76746 | STEP·d4 |

### Wall-time (s) по режиму (почему STEP «дорогой»)

| группа | STEP wall | SYNC wall |
|---|--:|--:|
| simple | ~895 | ~81 |
| tunel | ~938 | ~161 |
| maze-A/B+room-A/B+rand-A/B/C/D | ~900–966 | ~82–311 |

`avg step time` на simple-1: STEP **89 ms** vs SYNC **8 ms** — STEP в async-worker жжёт почти весь
per-tick plan-budget (LNS budget-bound), SYNC-LNS выходит рано.

### fulfill (warehouse, КРУПНЫЕ карты — threading p4×t16, 2026-06-25)

Отдельный прогон (fulfill тяжёлые, ~31 мин wall): `--scenarios fulfill-A fulfill-B --parallel 4
--threads 16 --steps 10000 --env-sweep LORR_EPIBT_DEPTH=3,4 --env-sweep LORR_PLANNER_MODE=STEP,SYNC_STEP`.
rc=0. plan-budget per-scenario (A=5000ms, B=900ms).

| тест | аг | STEP·d3 | SYNC·d3 | STEP·d4 | SYNC·d4 |
|---|--:|--:|--:|--:|--:|
| fulfill-A | 10000 | **22997** | 17627 | 20123 | 12650 |
| fulfill-B | 5000 | 35042 | 30822 | **35193** | 29157 |

**Знак ПЕРЕВЁРНУТ vs мелкие карты — на warehouse STEP сильно доминирует SYNC:**
- fulfill-A: STEP·d3 **+30.5%** над SYNC·d3; STEP·d4 **+59%** над SYNC·d4.
- fulfill-B: STEP·d3 **+13.7%** над SYNC·d3; STEP·d4 **+20.7%** над SYNC·d4.
- **depth=4 на fulfill НЕ окупается:** fulfill-A d4 ХУЖЕ d3 (STEP −12.5%, SYNC −28%); fulfill-B d4≈d3
  (STEP +0.4% шум, SYNC −5.4%). Лучший fulfill-конфиг = **STEP·d3** (A) / STEP·d3≈d4 (B).
- **SYNC нестабилен на fulfill-A:** schedule errors **581** (d3) / 335 (d4) — синхронный solve не
  успевает за 10000 агентов на boundary, агенты замораживаются. STEP: 0–3 ошибки. На fulfill-B
  (5000 аг) обоим 0 — нагрузка ниже.
- wall: STEP ~1010–1075s vs SYNC ~390–413s (STEP ~2.6× — budget-bound async, но overlap = качество плана).
- **Sanity vs эталон 2026-06-22 (d3):** STEP fulfill-A 21419→**22997**, fulfill-B 34546→**35042** —
  направление и масштаб совпали (текущий код чуть выше; mask=51 поднял и SYNC: A 13993→17627, B 26888→30822).

## 4. Анализ

### 4.1 Режим (при равной depth)
- **simple / tunel → SYNC_STEP** на обеих глубинах, почти в каждом тесте (исключения simple-1/4 —
  SYNC·d3 на ±шум при 1–4 агентах). Причина STEP-проигрыша: async-worker планирует на *предсказанном*
  состоянии, с реальными delays `[predict] pos_miss = 95–100%` (видно в run-логах) → горизонт под
  неверный мир. Плюс budget-bound LNS раздувает wall в 3–11×.
- **maze-A/B+room-A/B+rand-A/B/C/D (depth=3) → SYNC_STEP** (+4.4% Σ, все rand за SYNC).
- **maze-A/B+room-A/B+rand-A/B/C/D (depth=4) → STEP** (+13.2% над SYNC·d4 Σ; rand-A/C/D + maze-B за STEP).

### 4.2 Глубина (при равном режиме)
- **STEP:** depth=4 помогает **везде** (simple +4.6%, tunel +15.5%, maze-A/B+room-A/B+rand-A/B/C/D +7.2%, ALL +7.7%).
- **SYNC:** depth=4 помогает на simple/tunel (+6.8% / +22.8%), но **вредит на maze-A/B+room-A/B+rand-A/B/C/D (−9.3%)** → ALL −7.0%.

### 4.3 Почему на maze-A/B+room-A/B+rand-A/B/C/D знак переворачивается
`EPIBTX_LNS` **budget-bound** (выжигает весь plan-budget каждый solve). Согласуется с depth-sweep
2026-06-20: LNS любит **мелкую** глубину.
- В **SYNC·d4** EPIBT-solve дороже (глубже) → на фиксированном budget остаётся меньше LNS-итераций →
  меньше рефайна → maze-A/B+room-A/B+rand-A/B/C/D проседает.
- В **STEP·d4** async-worker не «доплачивает» tax синхронного solve и выигрывает от **глубокого
  горизонта** на плотных rand (исторический «EPIBTX STEP +20% на dense rand», `planner_modes.md`).

## 5. Вывод — карта-гейт «где какой режим»

| карта | рекомендация |
|---|---|
| **simple / tunel** | **SYNC_STEP**, depth 3–4 (depth=4 чуть лучше) |
| **maze-A/B+room-A/B+rand-A/B/C/D** | depth=3 → **SYNC_STEP**; depth=4 → **STEP** (STEP·d4 = лучший maze-A/B+room-A/B+rand-A/B/C/D-вариант вообще) |
| **fulfill / warehouse** | **STEP, depth 3** (замерено 2026-06-25: STEP·d3 fulfill-A 22997 = +30.5% над SYNC; d4 не окупается; SYNC даёт schedule-errors на fulfill-A). Знак ПРОТИВОПОЛОЖЕН мелким картам. |
| **orz (game)** | **SYNC_STEP** (отдельный замер 2026-06-24: +33%) |

## 6. Оговорки
- **Single-run.** simple/tunel дельты (+15…+23%) далеко вне шума; maze-A/B+room-A/B+rand-A/B/C/D — шумнее (~2.5% between-run).
  Перевес `STEP·d4` над `SYNC·d3` на maze-A/B+room-A/B+rand-A/B/C/D = **+2.7%** (на грани шума) — для submission-решения нужен
  **3-run median**. Перевес `STEP·d4` над `SYNC·d4` (+13.2%) — вне шума.
- **Wall-time.** STEP платит ~900s wall против ~80–310s у SYNC (budget-bound LNS в async-worker). На
  eval есть лимит времени — `STEP·d4` на крупных картах = **practical-риск таймаута**, отдельно от
  throughput-выигрыша.
- Привязка к planner = `EPIBTX_LNS` (kDefault на 2026-06-25). Знак «SYNC>STEP на мелких» держится и
  для plain EPIBTX, но wall-разрыв раздут именно LNS budget-bound.
- `tunnel-28` 0/0 у всех — полный deadlock самого узкого тоннеля, норма.
- ⚠ Устаревший комментарий `info.hpp:240` «Дефолт: DEFAULT» — реальный kDefault `config.hpp:1523` = STEP.

## 7. Ссылки
- Сводка в реестре: [`BENCHMARK_BASELINES.md`](../../../BENCHMARK_BASELINES.md) — секции «STEP vs SYNC_STEP
  на флагмане EPIBTX_LNS» + «depth=4 — ПЕРЕВОРОТ знака на maze-A/B+room-A/B+rand-A/B/C/D».
- Component-история: [`results.md`](results.md) — секции «STEP vs SYNC_STEP на текущем флагмане» +
  «depth=4 — режим × глубина взаимодействуют».
- Предыстория: [`planner_modes.md`](planner_modes.md), кампания mode×family и E1/E2 в `BENCHMARK_BASELINES.md`.
