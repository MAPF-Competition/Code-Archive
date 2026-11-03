# S-track orz congestion — журнал прогонов (scheduling-21)

Фрейм: orz, S-track (`LORR_TRACK=SCHEDULER` + `LORR_PLANNER_MODE=DEFAULT`), `--planners CONFIG
--schedulers CONFIG --guidances DISABLE`, 10k тиков, real delay, plan-budget 3000ms, p2×t16,
PULL_JSON=0. Метрика = `finished tasks` (CSV). Локальный якорь (2026-07-05): 0.4=3325, 0.35=3604;
шум ±10% single-run.

## R1 — baseline throttle-плато (2026-07-11)
`ANF=0.4,0.35`, все идеи off.

| ANF | finished | thrpt | stuck% | congestion_share | agents_wo_task |
|---|---:|---:|---:|---:|---:|
| 0.40 | 3473 | 0.347 | 94.98 | 0.984 | 2400 |
| 0.35 | **3767** | 0.377 | 96.68 | 0.983 | 2600 |

Вывод: фрейм валиден (оба ~+4.5% над якорём = в шуме). **0.35 = лучший throttle**, беру как якорь
для идей. congestion_share≈0.98 → заторы доминируют → congestion-механизмы обоснованы.

## R2 — stuck_zone поверх throttle 0.35 (2026-07-11)
`ANF=0.35` const, `park_owners=1`, sweep `THROTTLE_STUCK_ZONE=0,16`.

| config | finished | agents_wo_task | stuck% |
|---|---:|---:|---:|
| sz=0 (baseline repeat) | 3482 | 2600 | 96.28 |
| sz=16, park_owners=1 | **3255** (−6.5% vs A) | 2944 | 93.15 |

Вердикт: **ВРЕДИТ** — точечный throttle поверх агрессивного глоб. throttle 0.35 = двойной
throttle, ещё меньше активных. Механизм активен (припарковал больше). baseline 0.35 шум:
R1=3767 vs R2=3482 → полоса ≈3480–3770. Пивот: throttle кэпит throughput; конкурент 9915 =
умное назначение. Дальше R3 (stuck_zone при высоком ANF = замена глоб.throttle), затем sched_cong.

## R3 — stuck_zone при высоком ANF (2026-07-11)
`sz=16, park_owners=1` const, sweep `ANF=1.0,0.7`.

| config | finished | vs плато 3767 |
|---|---:|---:|
| ANF=1.0 + sz=16 | 2276 | −40% |
| ANF=0.7 + sz=16 | 2613 | −31% |

Вердикт: **`throttle_stuck_zone` МЁРТВ** — при любом ANF хуже чистого throttle-плато 3767.
Точечный throttle = просто худший throttle. Закрыт (впервые проверен на сервере).

## Код-вычёркивания (проверено 2026-07-11)
- **`greedy_zone_*` = no-op на orz:** `hungarian_share=0.994` → scheduler идёт венгерским путём;
  `greedy_zone_penalty` применяется ТОЛЬКО в `solve_greedy_heap` (<1% вызовов). Не тестировать.
- Применимые к венгерскому пути assignment-рычаги (в `get_dist`): **`sched_cong_weight`** (spreading
  по зоне-назначению), `task_metric_weight` (SJF), `dhm_lambda` (reroute — бриф: вредит orz).

## R4 — sched_cong поверх throttle 0.35 (2026-07-11)
`ANF=0.35, czone=16` const, sweep `SCHED_CONG_WEIGHT=0,40`.

| config | finished | congestion_share | solve_ms |
|---|---:|---:|---:|
| scw=0 (baseline) | 3472 | 0.9838 | 181.9 |
| scw=40 | 3306 (−4.8%) | 0.9839 | 213.5 |

Вердикт: **не работает.** congestion_share НЕ сдвинулся → destination-spreading не разгружает
корридоры. baseline 0.35 3-й сэмпл=3472 → среднее ~3570 (3767 = верх шума).

## ★ КОРНЕВАЯ ПРИЧИНА (todo/37 строка 49): orz корридоры БЕЗАЛЬТЕРНАТИВНЫ
«reroute-подход (DHM/congestion-penalty) на orz ИЗМЕРЕННО вреден (−61%): коридоры
безальтернативны, объезда нет». → любой assignment/reroute бессилен (steer некуда).
Только throttle (меньше агентов в коридоре) реально снижает нагрузку → потолок ~3767.

## Env-рычаги Группы 1 — ИСЧЕРПАНЫ (все negative/no-op)
| рычаг | вердикт |
|---|---|
| throttle (ANF) | работает, потолок ~3767 @0.35 (плато 0.25–0.35) |
| throttle_stuck_zone | МЁРТВ (худший throttle при любом ANF) |
| greedy_zone | no-op (Hungarian path, hungarian_share=0.994) |
| sched_cong | не сдвигает congestion (нет объезда) |
| task_metric (SJF) | no-op (orz задачи одно-waypoint → metric=0) |
| dhm_lambda (reroute) | −61% (нет объезда); не тестирую |

→ Переход к Группе 2 (код). Кандидат #6 **spatial-spread active set**: держать активными
РАЗНЕСЁННЫЙ набор (не F·N ближайших) → агенты по РАЗНЫМ параллельным коридорам → выше Σ
throughput при том же ANF. Не требует объезда. Флаг default-off.

## ★ R5 — spatial-spread active set (НОВЫЙ КОД, 2026-07-11) — ПОЛОЖИТЕЛЬНО
Флаг `LORR_SCHEDULER_SPREAD_ACTIVE_ZONE` (default-off). `ANF=0.35`, sweep `SPREAD=0,64`.

| config | finished | thrpt | stuck% | wo_task |
|---|---:|---:|---:|---:|
| spread=0 (baseline) | 3531 | 0.353 | 95.8 | 2600 |
| spread=64 | **3825** | 0.383 | 92.8 | 2600 |

**+8.3% in-run**, 3825 > вся baseline-полоса (3472–3767). Тот же active-count (wo_task=2600),
но throughput↑ stuck%↓ → разнос активных по параллельным коридорам поднимает Σ throughput.
ПЕРВЫЙ рычаг сверх throttle-потолка. Нужно 2-run подтверждение (orz ±10%). → R6 повтор 0,64.

## ★ R6 — spatial-spread ПОДТВЕРЖДЕНИЕ (2-run, 2026-07-11)
Повтор `ANF=0.35, SPREAD=0,64`.

| прогон | spread=0 | spread=64 | Δ in-run |
|---|---:|---:|---:|
| R5 | 3531 | 3825 | +8.3% |
| R6 | 3511 | 3714 | +5.8% |

baseline стабилен (3531/3511 → ~3520), spread=64 (3825/3714 → ~3770) стабильно +5.8–8.3%.
**ПОДТВЕРЖДЁН вне шума.** → R7: sweep ANF со spread (пускает ли spread выше 0.35?).

## Очередь докрутки spread (агент-1, код-верифиц. 2026-07-11)
- Бага в spread-коде НЕТ. Инсайт: round-robin НЕ разносит ВНУТРИ зоны → zone=64
  вероятно слишком крупный (корридоры 14–48) → мельче лучше.
- **Q1 (0 кода): zone-свип** {16,24,32,48,96,128} @ANF0.35 vs anchor 64. Highest ROI.
- **Q2 (новый флаг `SPREAD_KEY`): destination-zone spread** — бакетить по зоне цели
  `task_target[dp[r][0].second]` (не позиции). Троттлит active COUNT на коридор-цель
  (sched_cong штрафовал COST=reroute→провал; count — untried). ~0 стоимость.
- **Q3 (новый флаг `SPREAD_CAPACITY_WEIGHT`): capacity-weighted** — слоты/зона ∝ free-cell
  count (широкие корридоры больше активных). O(rows·cols) precompute, cached by zsize.
- Q4 sticky anti-flap, Q5 soft cost/zone blend — дешёвые. farthest-point ОТВЕРГНУТ (O(kn), cost-blind).
- ⚠ Компилируемый orz-дефолт ANF=0.30 (test_config_override); R5/R6 пинили 0.35 через env — держать 0.35 при свипе.

## Новые механики поверх spread (агент-2, код-верифиц. 2026-07-11)
Инсайт: `stamp_route_zones()` даёт proxy-маршрут, router-независимо точный на безальтернативных
коридорах → corridor-aware механики реализуемы. MovementHeatmap на S-track пуст (сток-планер) →
DHM голоден (почему reroute мёртв). orz компилируемый дефолт ANF=0.30.
- **M2 corridor-capacity admission** (`CORRIDOR_CAP`, в throttle): кап коридора по физич. throughput,
  больше активных. Прямой аналог рычага конкурента. Данные: proxy-маршрут+static map+stagnation.
- **M1 chokepoint-crossing penalty** (`CHOKE_CROSS_PENALTY`, в `get_dist:114`): static region-декомп +
  O(1) region_id. Hungarian-путь (не мёртвый greedy). Дёшево, низкий риск.
- **M3 one-way metering** (`CORRIDOR_ONEWAY`): направление из `stagnation_prev_loc_` дельт. Высокий
  потолок (head-on), но шумно.
Убито (не ретестить): DHM/reroute, sched_cong, SJF, greedy_zone, stuck_zone.

## R7 — spread НЕ масштабирует ANF (2026-07-11)
`SPREAD=64` const, sweep `ANF=0.5,0.6`.

| config | finished | throttle-only ref |
|---|---:|---:|
| ANF=0.5 spread=64 | 3299 | 3301 (=нет выигрыша) |
| ANF=0.6 spread=64 | 2922 | 2800 |

Вердикт: при высоком ANF коридоры насыщаются везде → spread не помогает (≈throttle-only).
**Оптимум = ANF=0.35 + spread.** Ось ANF ЗАКРЫТА. Тюню spread только @0.35 (zone + dest-spread).

## R8 — zone-свип spread @ANF0.35 (2026-07-11)
`ANF=0.35`, sweep `SPREAD_ACTIVE_ZONE=32,48`.

| zone | finished | vs baseline ~3520 |
|---|---:|---:|
| 32 | 3849 | +9.3% |
| 48 | **3884** | +10.3% |
| 64 (R5/R6) | ~3770 | +7% |

Мельче 64 лучше, но 32/48/64 в пределах шума (~3800±) → zone плоский [32,64], беру 48.
Дальше тюнинг zone не окупается → dest-spread + новые механики.

## R9 — dest-spread A/B @zone48 (2026-07-11)
`ANF=0.35, zone=48`, sweep `SPREAD_KEY=0,1`.

| key | finished |
|---|---:|
| 0 source | 3875 |
| 1 destination | 3920 (+1.2%, в шуме) |

Вердикт: dest-spread нейтрально (в пределах ±10% шума). key=0 (source) остаётся дефолтом.
key=0=3875 подтверждает zone=48≈3880. **spatial-spread итог: +10% робастно, плато.**
→ Ставка: capacity-weighted spread (слоты/зона ∝ free-cells; сейчас wall-зоны over-allocated).

## Анализ M1/M2/M3 (confinement/corridor-cap/directional) — почему не тестирую
Проверено по `map_topology::bridge_edges`: на orz убрать bridge-рёбра → фрагментация на
МНОГО крошечных регионов (каждый коридор=мост); бо́льшая часть карты связана ТОЛЬКО через
коридоры. → **region-confinement (M1) заморит задачи** (локальных почти нет), soft-penalty =
мёртвый sched_cong (перейти коридор всё равно надо). corridor-cap/directional (M2/M3) требуют
контроля МАРШРУТА/ВРЕМЕНИ входа — scheduler на S-track их не выражает (сток-планер роутит).
Та же стена «нет объезда». → рычаги только: throttle (СКОЛЬКО) + spatial-spread (КАК распределены).
Оба оптимизированы. **Потолок scheduler-only ≈ +10% (spatial-spread). Конкурент 9915 = flow-контроль,
недоступный на S-track.** M1/M2/M3 задокументированы как future work с этим caveat.

## R10 — capacity-weighted spread A/B @zone48 (2026-07-11)
`ANF=0.35, zone=48, key=0`, sweep `SPREAD_CAPACITY=0,1`.

| capacity | finished |
|---|---:|
| 0 (uniform round-robin) | 3778 |
| 1 (∝ free-cells/зона) | **3912** (+3.5% in-run) |

capacity=1=3912 — лучшее одиночное. +3.5% < шума; source-spread сэмплы 3875/3884/3778 (~3846).
Направление верное (чинит over-allocation wall-зон). → R11 повтор 0,1 для 2-run подтверждения.

## R11 — capacity 2-run подтверждение (2026-07-11)
| прогон | cap=0 | cap=1 | Δ |
|---|---:|---:|---:|
| R10 | 3778 | 3912 | +3.5% |
| R11 | 3826 | 3821 | −0.1% |

Вердикт: **capacity НЕЙТРАЛЬНО** (среднее +1.7% < шума). default-off. spatial-spread итог:
**+9-10% (baseline ~3520 → spread ~3850)**, zone/key/capacity/ANF плоские. Лучший конфиг:
ANF=0.35(или 0.30 плато), spread_active_zone=48. → wiring в orz S-track override.

## V1 — spread на САБМИТ-throttle ANF=0.30 (2026-07-11)
`ANF=0.30` (сабмит-throttle), sweep `SPREAD_ACTIVE_ZONE=0,48`.

| config | finished | Δ |
|---|---:|---:|
| spread=0 | 3426 | — |
| spread=48 | **3900** | **+13.8%** |

Вердикт: **spread работает на сабмит-throttle 0.30 сильно (+13.8%, вне шума)**. Вшито per-map orz
(override spread=48). → V2: env-off проверка что override применяется (CSV ANF=0.30+spread=48).

## V2 — env-off wiring верификация (2026-07-11)
env-off (только TRACK+PLANNER_MODE), sweep `LORR_TEST_OVERRIDES=0,1`.

| overrides | ANF (CSV) | spread (CSV) | finished |
|---|---:|---:|---:|
| 0 (off) | 1.0 | 0 | 1931 (kDefaults) |
| 1 (on) | **0.30** | **48** | 3749 |

Вердикт: **override применяется** — ячейка B конфиг ANF=0.30+spread=48 из per-map override (без env).
Полный вшитый сабмит = ~3749–3900 vs 3426 throttle-only. Wiring end-to-end OK. ГОТОВО к PR.

## Кап rebuild_dp ВРЕДИТ orz (2026-07-11)
`ANF=0.4, spread=48`, sweep `PERSIST_DP_REBUILD_BUDGET_MS=0,300`.
| cap | finished | hung_share | rebuild_dp |
|---|---:|---:|---:|
| 0 | 3891 | 1.0 | 160ms |
| 300 | 3356 (−14%) | 1.0 | 150ms |
orz rebuild влезает (150ms) → коллапса нет; budget>0 активирует persist → вредит BACKGROUND-динамике −14%.
→ кап сделан ПЕР-МАП (fulfill-A only), глобальный откатан. orz baseline с текущим конфигом (0.4+spread48, cap off) = 3891.

## Пересмотр «capped»: corridor-cap route-admission (агент, 2026-07-11)
Вывод «+10% capped» опирался на неверную посылку («нет route-контроля»). Проверено по коду:
`stamp_route_zones()` proxy-маршрут router-НЕЗАВИСИМО точен на безальтернативных коридорах;
`bridge_edges()` даёт коридоры бесплатно; провал sched_cong (репрайс COST по dest-зоне) НЕ опровергает
route-admission (убирает агента ИЗ проходимого коридора). **Spread разносит ИСТОЧНИКИ, но агенты
из разных source-зон воронятся в один trunk-коридор — вот что spread пропускает.**
→ **idea #1 CORRIDOR_CAP** (route-load admission, та же квота, балансировка per-corridor): реализуется
(имплемент-агент). #2 CORRIDOR_ONEWAY (head-on). Не гарантир. >25%, но бьёт механизм gap'а, untested.
