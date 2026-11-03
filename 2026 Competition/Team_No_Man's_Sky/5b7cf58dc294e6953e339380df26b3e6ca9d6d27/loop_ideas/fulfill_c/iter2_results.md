# fulfill-C iter2 — DIV-gate thrashing, REJ-gate test

Все прогоны: `run_remote.sh --scenarios fulfill-C --parallel 2 --threads 16`,
10000 тиков (дефолт; eval=25000), EPIBTX/STEP флагман + dijkstra HM.

## Бенч #2: RESOLVE_DIV={25,35}
| config | finished | thr | wait_share | f_reject | dead_tick |
|---|---:|---:|---:|---:|---:|
| baseline STEP (iter1) | 4399 | 0.440 | 0.378 | 4.8% | 0.108 |
| **SYNC_STEP** (iter1, цель) | **8689** | 0.869 | 0.207 | 1.8% | 0.0002 |
| RESOLVE_DIV=25 | 5591 | 0.559 | 0.397 | 3.1% | 0.188 |
| RESOLVE_DIV=35 | **3662** | 0.366 | 0.602 | 3.8% | 0.109 |

[PRED] div≈34% (среднее). loc 14-17%, ori 9-10%, mid-primitive 57-64%.

## Вывод: DIV-gate НЕ работает — intermittent firing → thrashing
- DIV=25 (5591) — лишь частичное восстановление (далеко от SYNC 8689).
- **DIV=35 (3662) ХУЖЕ baseline 4399.** div≈34% — это СРЕДНЕЕ; гейт срабатывает
  на подмножестве boundary (где div>порога), остальные применяют плохой
  async-горизонт. Смесь sync/async per-boundary вредит сильнее, чем чистый async.
- Position-divergence интермиттентна по своей природе → не годится как триггер.

## Гипотеза для REJ-gate
Чистый SYNC_STEP = 8689 (+97.5%) — доказанный потолок. Гейт должен срабатывать
**консистентно** (≈каждый boundary на fulfill-C), иначе тот же thrashing.
REJ меряет инфизибилити плана (predict_resolve). Если на fulfill-C предсказание
структурно плохо КАЖДЫЙ boundary → reject стабильно высок → REJ срабатывает
консистентно → чистый SYNC. Если интермиттентно → thrashing как DIV.

## Бенч #3 (идёт): RESOLVE_REJ={0,30}
- REJ=0: срабатывает каждый boundary (любой reject) → диагностика: должно дать
  ~8689, если нет interaction-бага (гейт-каждый-boundary == чистый SYNC).
- REJ=30: shippable порог. Если ≈8689 → reject стабильно >30% → чистое
  восстановление, кандидат на ship. Если ≪8689 → reject интермиттентен у 30%.

## Запасной план, если REJ тоже thrash'ит
1. Sticky/hysteresis-гейт: при детекте prediction-hostile залипать в sync на N
   boundary (map-agnostic, не dispatch).
2. Эскалация юзеру: mode=SYNC_STEP при action_cost≥K (НЕ map_type — это
   timing-regime split; fulfill-A/B/C все WAREHOUSE, разный action_cost).
