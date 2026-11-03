Статус: отрицательный

## Гипотеза
EPIBTX2 = EPIBTX, где на разрешённых глубинах (`depth >= collide_from_depth`) агент вправе
занять ресурс, занятый другим (count-матрица + телескопический штраф `collide_penalty`),
вместо рекурсивного push; на `depth < collide_from_depth` — строгий push, как EPIBTX.
Параметры `LORR_EPIBTX2_*`: `COLLIDE_FROM_DEPTH` (K), `COLLIDE_PENALTY`, `COLLIDE_EDGES`,
`COLLIDE_EMIT_SAFE` (эмит только строгого префикса `[0,K)`), `COLLIDE_PREFER_FREE` (коллизия
как last-resort — только для агентов, иначе встающих в WAIT). EPIBTX2_LNS = EPIBTX_LNS поверх
(LNS максимизирует `cur_score` со штрафом → «оптимизирует коллизии»). Всё default-off:
K=3 == EPIBTX. Гипотеза: коллизии релаксят координацию → меньше gridlock / больше движений.

## Что сделано
- Новые `PlannerType`: `EPIBTX2` (подкласс EPIBTX, collide_enabled), `EPIBTX2_LNS`
  (подкласс EPIBTX_LNS). Логика коллизий в базовом EPIBTX под `collide_enabled_`
  (флагман байт-в-байт). Count-матрицы `collide_*_count_`, телескопич. штраф в add/remove.
- Фикс: оба добавлены в `planner_is_epibt_family` (без этого ensure_backend не поднимал
  operations → all-WAIT). prefer-free (build_impl: коллизия только как fallback застрявшим).
- Заодно: убрана опечатка `tunel`→`tunnel` во всех скриптах/tooling-доках; актуализирован
  комментарий `dense` (= весь малый набор) в run_remote.sh.

## Чистота и скорость
- K=3 (collide off) == EPIBTX: dense +0.58% within-noise; 1-агентные карты совпадают.
- EPIBTX2 solve ≈ EPIBTX (малые 0.30 vs 0.28ms; fulfill 232 vs 206ms) — count-матрицы не bottleneck.

## Результаты (finished vs EPIBTX / EPIBTX_LNS baseline)
| карта | baseline | EPIBTX2 naive | EPIBTX2 prefer-free |
|-------|----------|---------------|---------------------|
| simple (dense SYNC_STEP) | 1028 | −67% | **−4%** |
| tunnel | 4799 | −99.7% | −65% |
| fulfill-A (STEP p4t16) | 20409 | −99.5% | −55% |
| fulfill-B | 30578 | −99.2% | **−10%** |

K-свип (dense SYNC_STEP): K=2 −94%, K=1 −99% (больше глубин коллизят → хуже). STEP-режим
(пробовали по хинту) НЕ спасает: prefer-free в STEP тоже −49% на small.
EPIBTX2_LNS fulfill (prefer-free): −94.8%/−92.2% — LNS УСУГУБЛЯЕТ (при низком штрафе
оптимизирует objective ЗА СЧЁТ коллизий). penalty-свип simple: =1 −62%, =8 −17%, =50 −16% —
высокий штраф deter'ит коллизии, но ПЛАТО на −16%: паритета с EPIBTX_LNS НЕ достигает.

## Вывод: регресс / отрицательный
Коллизии не улучшают throughput НИГДЕ. Механизм (по данным):
1. Сила EPIBTX = планер разрешает конфликты push-цепочкой → глобально-согласованный план,
   front-действия взаимно удовлетворимы per-tick TPG-executor'ом. Коллизия = планер НЕ пушит
   → разрешение перекладывается на executor-greedy (хуже) → стопит агентов (wait_share 0.82
   при agents_wait_final≈0).
2. MAPF-симулятор отвергает исполненные коллизии; emit_safe их не эмитит, но потеря lookahead-
   координации остаётся (тесные tunnel −65% даже с prefer-free).
3. Планер НЕ time-bound (fulfill solve 92-206ms << budget) → «коллизии экономят время» неверно.

## Выводы (что вычёркиваем)
Релаксация координации EPIBTX через коллизии вредна под collision-rejecting симулятором +
coordination-dependent TPG-executor — best case prefer-free даёт нейтрал (не улучшение).
Единственный теоретич. путь к выигрышу — collision-TOLERANT executor (отдельный крупный
проект). Реализация EPIBTX2/EPIBTX2_LNS сохранена (чистая, параметризуемая, default-off) для
будущих экспериментов. Детали: solution/readme/planners/results.md +
solution/loop_ideas/epibtx2_collision/campaign.md.
