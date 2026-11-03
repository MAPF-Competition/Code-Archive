# Per-tick replan — iter3: прокси-тест «цена статичного smart_dist» (решающий no-go)

Контекст: period=1 упирается в budget (preprocess=79.7ms из них init_smart_dist=65.8ms > budget
80ms при period=1 → 89% empty → краш). Идея egor: вырубить динамику (op_inherit bias + DHM),
тогда smart_dist = f(node,target,HM-статич) = константа для неподвижных → инкрементальный кэш
(пересчёт только ~10% сдвинувшихся/тик) влезет в budget.

**Прокси-тест ДО написания кэша (0 кода):** какова цена вырубания inherit+DHM САМА ПО СЕБЕ,
без budget-проблемы (period=action_cost)? Прогон 6, fulfill-C, EPIBTX(3), 10k, p4×t16.
Команда: `--env-sweep LORR_EPIBTX_OP_INHERIT=1,0 --env-sweep LORR_EPIBTX_DIJKSTRA_LAMBDA=6,0`.

| op_inherit | DHM (djl) | finished | vs baseline |
|---|---|---:|---:|
| 1 | 6 | **11029** | baseline |
| 1 | 0 | 10328 | −6.4% |
| 0 | 6 | 10790 | −2.2% |
| **0** | **0** | **9568** | **−13.2%** ← кэшируемый статичный smart_dist |

## Вывод: NO-GO для кэш+period=1

Статичный smart_dist (нужный для кэша) стоит **−13.2%** floor (11029→9568) ещё ДО period=1.
Кэш решил бы budget, но стартовая точка = 9568, и period=1 должен отыграть +15%+ — а per-tick
во ВСЕХ замерах даёт минус: period=1 краш (iter2), zero_predict −25% (iter «zp×period»),
SIM_SYNC oracle −10% (results.md). Оценка успеха кэш+period=1 <15%.

**Корень (сходятся все 6 прогонов):** EPIBTX держится на speculative predict + op_inherit + DHM
— резервирует будущее («сосед уедет → займу»); на плотном fulfill эта координация даёт больше,
чем свежесть per-tick отнимает. «План от реального состояния каждый тик» разбирает то, на чём
стоит throughput. Проскальзывание реально, но его цена < выгоды координации. Дешёвого фикса в
этой архитектуре НЕТ — доказано экспериментом.

## Итог pertick_replan (закрыт)
- fulfill-C: тупик (budget starvation + mid-primitive gridlock + потеря speculative coord).
- Побочный плюс: `LORR_STEP_PERIOD_RANDOM_ONLY` (default-off) — rand +8.3% (rand-A +12.7% LH,
  rand-B +19.6%). Кандидат на отдельный submit.
- Вычёркиваем из поиска fulfill-C: per-tick, zero_predict, вырубание inherit/DHM, resolve-гейты
  (iter7), SIM_SYNC. Все = минус.
